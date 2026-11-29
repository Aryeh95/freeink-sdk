#include "EpdiyDriver.h"

#include <BoardConfig.h>

#if FREEINK_DRIVER_EPDIY
#include <MetalioPlusEpdBoard.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <atomic>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>

// Use the firmware serial logger when available; IDF logs may use another console.
#if __has_include(<Logging.h>)
#include <Logging.h>
#else
#define LOG_INF ESP_LOGI
#define LOG_ERR ESP_LOGE
#endif

#include <cstring>

extern "C" {
#include <epd_display.h>
#include <epd_highlevel.h>
#include <epdiy.h>
#include <waveforms/my_waveform.h>
}
#endif

namespace freeink {

#if FREEINK_DRIVER_EPDIY
namespace {

constexpr const char* TAG = "epdiy_drv";

#ifndef FREEINK_METALIO_EINK4_PLUS_DU_BURST
#define FREEINK_METALIO_EINK4_PLUS_DU_BURST 0
#endif

EpdiyHighlevelState g_hl;
bool g_started = false;
bool g_resyncPending = false;
// The boot clear leaves a faint ghost of a dark standing image (the sleep
// cover), and a differential first frame never drives the pixels that stay
// white. So the first frame after begin() drives every pixel (as Half) whatever
// the wake reason; skipInitialResync() does not cancel it.
bool g_firstFrameAllPixels = false;
// False after a failed draw: the glass then differs from the front buffer, so
// an unchanged next frame must still be drawn.
bool g_glassMatchesFront = false;
// True while the glass holds a Du frame's snapped black/white approximation
// of grey targets (the short DU table has no intermediate levels). The next
// 16-level request must then converge instead of skipping as "already shown";
// any successful whole-panel pass clears it, and with it the strict
// g_glassMatchesFront mismatch below.
bool g_grayApprox = false;
// A grayscale base staged by displayGrayscaleBase() and not drawn yet, and the
// refresh mode it asked for.
bool g_basePending = false;
RefreshMode g_baseMode = RefreshMode::Fast;
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
// Rails held for a burst of interactive DU passes: the ~85 ms TPS65185
// power-up ramp is skipped while the window is hot, and the pass worker
// drops the rails when it lapses. Opt-in per build, like the X4's fast-DU
// shortcut: holding VCOM between frames is what EPDiy advises against, so the
// hold is bounded to this window. CrossPoint enables the flag in the
// metalio_eink4_plus env pending on-glass ghosting validation.
constexpr int64_t kDuBurstWindowUs = 1500 * 1000;
std::atomic<int64_t> g_railsHotUntilUs{0};
// True while any drawFront is mid-pass (worker or inline caller); the worker
// never drops the held rails under a live scan, even if its wait snapshot
// was computed from a window that an inline pass has since re-armed.
std::atomic<bool> g_passActive{false};
#endif

// One 1-bpp byte (MSB = leftmost pixel, set = white) as four 4-bpp bytes.
// EPDiy stores the even pixel in the low nibble.
uint32_t g_expand[256];

void buildExpandTable() {
  for (int b = 0; b < 256; ++b) {
    uint32_t out = 0;
    for (int pair = 0; pair < 4; ++pair) {
      const uint8_t even = (b & (0x80 >> (2 * pair))) ? 0x0F : 0x00;
      const uint8_t odd = (b & (0x40 >> (2 * pair))) ? 0xF0 : 0x00;
      out |= static_cast<uint32_t>(even | odd) << (8 * pair);
    }
    g_expand[b] = out;
  }
}

// Returns how many 8-pixel groups differ from the frame EPDiy last drew. The
// front buffer still holds that frame until it is overwritten here.
uint32_t expandFrame(const uint8_t* fb) {
  const PanelGeometry geom = epdiyDriver().geometry();
  auto* front = reinterpret_cast<uint32_t*>(epd_hl_get_framebuffer(&g_hl));
  const uint32_t total = geom.bufferSize;
  uint32_t changed = 0;
  for (uint32_t i = 0; i < total; ++i) {
    const uint32_t next = g_expand[fb[i]];
    changed += front[i] != next;
    front[i] = next;
  }
  return changed;
}

// Overlay grey levels on EPDiy's 0 (black) .. 15 (white) scale, and the two
// 1-bpp selector planes the facade sends (PSRAM, allocated on first use).
// A flatbed scan of a 16-level ramp drawn with MY_WAVEFORM's GC16 put level 3
// at about 22% of the way from black to the paper, 5 at 40%, 7 at 62% and 10 at
// 86%. With 0x5/0xA the light grey nearly matched the paper and text looked
// aliased. 3 and 5 are slightly bold; 4 and 7 would split the range evenly, but
// the difference needs a magnifier.
constexpr uint8_t kGrayDark = 0x3;
constexpr uint8_t kGrayLight = 0x5;
uint8_t* g_lsb = nullptr;
uint8_t* g_msb = nullptr;

uint8_t* planeBuffer(GrayPlane plane) {
  uint8_t*& buf = plane == GrayPlane::Lsb ? g_lsb : g_msb;
  if (!buf) {
    buf = static_cast<uint8_t*>(heap_caps_calloc(epdiyDriver().geometry().bufferSize, 1, MALLOC_CAP_SPIRAM));
    if (!buf) LOG_ERR(TAG, "grey plane allocation failed");
  }
  return buf;
}

// Paint the planes' grey pixels over the B/W base the last display() left in
// the front buffer. The facade's framebuffer holds the last plane by now, not
// the page (see LgfxEpdDriver's overlayCanvasGray), so it is not used.
// Returns false when the planes select no pixel.
bool overlayGray() {
  if (!g_lsb || !g_msb) return false;
  bool any = false;
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const uint32_t total = epdiyDriver().geometry().bufferSize;
  for (uint32_t i = 0; i < total; ++i) {
    const uint8_t l = g_lsb[i];
    const uint8_t m = g_msb[i];
    if ((l | m) == 0) continue;
    any = true;
    uint8_t* px = front + i * 4;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      const uint8_t mask = 0x80 >> bit;
      if (((l | m) & mask) == 0) continue;
      const uint8_t level = (m & mask) && !(l & mask) ? kGrayLight : kGrayDark;
      uint8_t& pair = px[bit / 2];
      pair = (bit & 1) ? static_cast<uint8_t>((pair & 0x0F) | (level << 4)) : static_cast<uint8_t>((pair & 0xF0) | level);
    }
  }
  return any;
}

// A 16-level image's ink (0 white .. 15 darkest, even steps) to the waveform
// level that shows it, interpolated from the ramp scan above (levels 3/5/7/10
// at 22/40/62/86% of the way from black to the paper).
constexpr uint8_t kInkLevel[16] = {15, 13, 10, 9, 8, 8, 7, 6, 6, 5, 4, 4, 3, 2, 1, 0};

// Changed 8-pixel groups at or below this fraction of the panel take the DU
// small-change pass; larger changes keep the whole-panel passes, where DU
// left ghosts.
constexpr uint32_t kLargeChangeDivisor = 4;

// 16-level images are drawn with the calibration table (setGray16Levels),
// built from these numbers.
bool g_tuned = false;
uint8_t g_tunedPaths[16][3] = {};
// The glass holds ink from an every-pixel pass of the built-in table (the boot
// image, a Half or Full frame). It is driven deeper than the calibration
// table's clearing reaches, so the next calibrated frame starts from a clear.
bool g_deepInk = false;

// Map a 16-level image into EPDiy's front buffer (see displayGray16Image),
// counting changed 2-pixel bytes and whether any changed pixel holds a
// non-endpoint level, which a Du pass would snap to black or white.
uint32_t mapGray16Image(const uint8_t* levels, bool& approx) {
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const uint32_t total = epdiyDriver().geometry().bufferSize * 4;
  uint32_t changed = 0;
  approx = false;
  for (uint32_t i = 0; i < total; ++i) {
    const uint8_t left = levels[i] >> 4, right = levels[i] & 0x0F;
    // The calibration table defines every level itself: ink i is level 15 - i.
    const uint8_t next = g_tuned ? static_cast<uint8_t>((15 - left) | ((15 - right) << 4))
                                 : static_cast<uint8_t>(kInkLevel[left] | (kInkLevel[right] << 4));
    if (front[i] != next) {
      changed++;
      approx = approx || (left > 0 && left < 15) || (right > 0 && right < 15);
    }
    front[i] = next;
  }
  return changed;
}

// mapGray16Image for one window: the window's rows are mapped across the full
// line width (the scan's column masking honors the window's x extent), so the
// caller must pass image rows that are current for the whole width of those
// rows. Rows outside the window are left untouched in the front buffer.
uint32_t mapGray16ImageWindow(const uint8_t* levels, const uint16_t winY, const uint16_t winH, bool& approx) {
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const PanelGeometry geo = epdiyDriver().geometry();
  const uint32_t rowBytes = geo.width / 2;  // two 4-bit pixels per byte
  uint32_t changed = 0;
  approx = false;
  for (uint16_t r = 0; r < winH; ++r) {
    uint8_t* frontRow = front + (static_cast<uint32_t>(winY) + r) * rowBytes;
    const uint8_t* levelsRow = levels + (static_cast<uint32_t>(winY) + r) * rowBytes;
    for (uint32_t i = 0; i < rowBytes; ++i) {
      const uint8_t left = levelsRow[i] >> 4, right = levelsRow[i] & 0x0F;
      const uint8_t next = g_tuned ? static_cast<uint8_t>((15 - left) | ((15 - right) << 4))
                                   : static_cast<uint8_t>(kInkLevel[left] | (kInkLevel[right] << 4));
      if (frontRow[i] != next) {
        changed++;
        approx = approx || (left > 0 && left < 15) || (right > 0 && right < 15);
      }
      frontRow[i] = next;
    }
  }
  return changed;
}

// How a frame reaches the glass.
enum class Draw : uint8_t {
  Gc16Reinforced,  // trimmed transitions with gentle black/white same-color reinforcement
  Gc16All,      // every pixel, unchanged ones included: cleans residue, flashes
  Clean,        // black/white clear cycles, then every pixel from white (vendor's deep clean)
  Tuned,        // calibration table: changed pixels cleared to white, then driven to their level
  TunedClean,   // clear cycles, then every pixel from white with the calibration table
  Du,           // changed pixels driven straight to black/white: a few frames, grey lands as its nearest tone
};

// Which pass a B/W request wants. `changed` counts 8-pixel groups of `total`;
// false when the glass already shows the frame and nothing needs driving.
bool planDraw(const RefreshMode mode, const uint32_t changed, const uint32_t total, Draw& how) {
  how = mode == RefreshMode::Full ? Draw::Clean : mode == RefreshMode::Half ? Draw::Gc16All : Draw::Gc16Reinforced;
  if (g_resyncPending || g_firstFrameAllPixels) {
    how = Draw::Gc16All;
    g_resyncPending = false;
    g_firstFrameAllPixels = false;
    return true;
  }
  if (mode != RefreshMode::Fast) return true;
  // CrossPoint's Half is its periodic and screen-change cleanup, so it drives
  // every pixel (the vendor firmware draws its GC16 that way too); driving only
  // the changed ones left traces of earlier DU frames in areas that stayed white.
  if (changed == 0 && g_glassMatchesFront) return false;  // nothing to drive
  if (changed <= total / kLargeChangeDivisor) {
    // A keypress or a list move changes a sliver of the screen; DU drives
    // those pixels in a few frames instead of sweeping the whole panel.
    how = Draw::Du;
  }
  return true;
}

// Which pass a 16-level image wants. `changed` counts 2-pixel bytes of
// `total`; false when the glass already shows the image. An approximated Du
// frame does not count: a zero-change request over one falls through to the
// initial whole-panel pass, which redraws the snapped grey edges exactly.
bool planGray16(const bool fast, const uint32_t changed, const uint32_t total, Draw& how) {
  how = g_tuned ? (fast ? Draw::Tuned : Draw::TunedClean) : (fast ? Draw::Gc16Reinforced : Draw::Gc16All);
  if (g_resyncPending || g_firstFrameAllPixels) {
    how = Draw::Gc16All;
    g_resyncPending = false;
    g_firstFrameAllPixels = false;
  } else if (g_tuned && g_deepInk) {
    how = Draw::TunedClean;
  } else if (fast && changed == 0 && g_glassMatchesFront && !g_grayApprox) {
    return false;  // already on the glass
  } else if (fast && changed > 0 && changed <= total / kLargeChangeDivisor) {
    // Same small-change rule as planDraw(): interactive edits take DU on the
    // changed pixels, and grey targets snap to their nearest tone until a
    // whole-panel pass redraws them.
    how = Draw::Du;
  }
  return true;
}

// Deferred refresh (see the member displayStart/displayFinish): wait out a
// pass in flight; queuePass (below) stages the next one for the worker task.
void waitPass();

bool drawFront(Draw how, const bool grayApprox = false, const EpdRect* window = nullptr) {
  const int64_t startUs = esp_timer_get_time();
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
  const bool railsHot = g_railsHotUntilUs.load() > startUs;
  if (!railsHot) epd_poweron();
  g_passActive.store(true);
#else
  epd_poweron();
#endif
  if (!metalioplus::panelPowerGood()) {
    LOG_ERR(TAG, "panel power failed; frame not drawn");
    epd_poweroff();
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
    g_railsHotUntilUs = 0;
    g_passActive.store(false);
#endif
    g_glassMatchesFront = false;
    return false;
  }
  const int temperature = static_cast<int>(epd_ambient_temperature());
  // The trimmed table reinforces same-color endpoints; cleanup keeps the full erase/redraw table.
  const EpdWaveform* fast = my_waveform_fast();
  // The stock DU mode sweeps 20 phases (~420 ms measured); the short DU table
  // drives the same black/white endpoints in 8, which interactive edits need.
  const EpdWaveform* shortDu = my_waveform_short_du();
  const EpdWaveform* waveform = how == Draw::Du && shortDu
                                     ? shortDu
                                     : how == Draw::Gc16Reinforced && fast ? fast : &MY_WAVEFORM;
#ifdef MY_WAVEFORM_HAS_TUNED
  if ((how == Draw::Tuned || how == Draw::TunedClean) && my_waveform_tuned()) waveform = my_waveform_tuned();
#endif
  epd_hl_waveform(&g_hl, waveform);
  const auto run = [&]() -> enum EpdDrawError {
    switch (how) {
      case Draw::Tuned:
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::TunedClean: {
        const enum EpdDrawError cleared = epd_clear_checked();
        return cleared == EPD_DRAW_SUCCESS ? epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature) : cleared;
      }
      case Draw::Du:
        return window != nullptr ? epd_hl_update_window(&g_hl, MODE_DU, temperature, *window)
                                  : epd_hl_update_screen(&g_hl, MODE_DU, temperature);
      case Draw::Gc16Reinforced:
        // Only the trimmed table has gentle diagonals; retain differential fallback on allocation failure.
        return fast ? epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature)
                    : epd_hl_update_screen(&g_hl, MODE_GC16, temperature);
      case Draw::Gc16All:
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::Clean: {
        const enum EpdDrawError cleared = epd_clear_checked();
        return cleared == EPD_DRAW_SUCCESS ? epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature) : cleared;
      }
    }
    return EPD_DRAW_SUCCESS;
  };
  enum EpdDrawError err = run();
  if (err & EPD_DRAW_EMPTY_LINE_QUEUE) {
    // A line-stream fault aborts the waveform partway, leaving pixels half
    // driven. EPDiy only records a frame as drawn when it succeeds, so running
    // it again drives the same pixels from their recorded level to the target.
    LOG_ERR(TAG, "line stream fault; redrawing frame");
    err = run();
    // Still failing: drive every pixel on the next frame.
    if (err != EPD_DRAW_SUCCESS) g_resyncPending = true;
  }
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
  // A successful DU pass holds the rails for the burst window (skip the next
  // interactive pass's power-up ramp); every other outcome drops them now.
  if (how == Draw::Du && err == EPD_DRAW_SUCCESS) {
    g_railsHotUntilUs.store(esp_timer_get_time() + kDuBurstWindowUs);
  } else {
    epd_poweroff();
    g_railsHotUntilUs.store(0);
  }
  g_passActive.store(false);
#else
  // Leaving the TPS65185 rails up between frames holds VCOM on the glass, which
  // EPDiy advises against, so they are dropped after every frame.
  epd_poweroff();
#endif
  static const char* const kDrawNames[] = {"GC16 reinforced", "GC16 all", "clean", "tuned", "tuned clean", "DU"};
  const char* waveName = how == Draw::Du ? "short" : how == Draw::Gc16Reinforced && fast ? "trimmed" : "full";
  LOG_INF(TAG, "%s%s frame: %lld ms waveform=%s skipped=%d result=0x%x", kDrawNames[static_cast<uint8_t>(how)],
          window != nullptr ? " window" : "",
          static_cast<long long>((esp_timer_get_time() - startUs) / 1000),
          waveName, epd_last_leading_skip(),
          static_cast<unsigned>(err));
  if (window == nullptr) {
    // Panel-wide bookkeeping: only a full pass speaks for the whole glass.
    // A window pass drove just its rows, so it neither re-establishes a
    // panel-wide match nor clears a panel-wide approximation.
    g_glassMatchesFront = err == EPD_DRAW_SUCCESS;
    // A Du frame that snapped grey targets to their nearest tone left the
    // glass approximating the front buffer; record that (a later unchanged
    // request then converges instead of skipping) and keep the match false.
    if (err == EPD_DRAW_SUCCESS) g_grayApprox = how == Draw::Du && grayApprox;
    if (g_grayApprox) g_glassMatchesFront = false;
    if (err == EPD_DRAW_SUCCESS) g_deepInk = how == Draw::Gc16All || how == Draw::Clean;
  }
  if (err != EPD_DRAW_SUCCESS) LOG_ERR(TAG, "EPDiy update failed: 0x%x", static_cast<unsigned>(err));
  return err == EPD_DRAW_SUCCESS;
}

// One pass in flight at a time: the displayStart()/displayGray16ImageStart()
// entries stage the frame into EPDiy's front buffer inline and hand the
// waveform to this pinned worker, so the UI loop keeps polling input while the
// panel scans; displayFinish() drains the flight. The facade serializes
// display calls, so this task's queue has a single producer.
constexpr int kPassStackSize = 4096;
constexpr int kPassTimeoutMs = 10000;
TaskHandle_t g_passTask = nullptr;
SemaphoreHandle_t g_passDone = nullptr;
volatile bool g_passInFlight = false;
Draw g_queuedDraw = Draw::Gc16All;
bool g_queuedGrayApprox = false;
EpdRect g_queuedWindow = {0, 0, 0, 0};
bool g_queuedWindowed = false;

void epdiyPassTask(void*) {
  for (;;) {
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
    // While the rails are held for a burst, wait only the rest of the window:
    // if no follow-up pass arrives, drop them here (drawFront only arms). The
    // deadline is re-read at wake — an inline caller may have re-armed it — and
    // a live pass (g_passActive) always wins over the drop.
    const int64_t nowUs = esp_timer_get_time();
    const int64_t deadlineUs = g_railsHotUntilUs.load();
    const TickType_t wait = deadlineUs > nowUs ? pdMS_TO_TICKS((deadlineUs - nowUs) / 1000 + 1) : portMAX_DELAY;
    if (ulTaskNotifyTake(pdTRUE, wait) == 0) {
      if (!g_passActive.load() && esp_timer_get_time() >= g_railsHotUntilUs.load()) {
        epd_poweroff();
        g_railsHotUntilUs.store(0);
      }
      continue;
    }
#else
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#endif
    drawFront(g_queuedDraw, g_queuedGrayApprox, g_queuedWindowed ? &g_queuedWindow : nullptr);
    g_passInFlight = false;  // before the give, so the next queue waits on the semaphore
    xSemaphoreGive(g_passDone);
  }
}

bool ensurePassTask() {
  if (g_passTask) return true;
  g_passDone = xSemaphoreCreateBinary();
  if (!g_passDone) return false;
  if (xTaskCreatePinnedToCore(epdiyPassTask, "epdiy_pass", kPassStackSize, nullptr, 2, &g_passTask, 0) != pdPASS) {
    vSemaphoreDelete(g_passDone);
    g_passDone = nullptr;
    return false;
  }
  return true;
}

// Block until an in-flight pass finishes. The worker gives a token after
// every pass, waited or not; the loop drains a stale one so a completed
// pass can't satisfy the wait for a live one. On timeout the flight stays
// pending (later waits retry) and a resync is forced once the hardware
// recovers, rather than corrupting a scan that may still be running.
void waitPass() {
  while (g_passInFlight) {
    if (xSemaphoreTake(g_passDone, pdMS_TO_TICKS(kPassTimeoutMs)) != pdTRUE) {
      LOG_ERR(TAG, "deferred pass timed out; forcing a resync");
      g_resyncPending = true;
      g_glassMatchesFront = false;
      return;
    }
  }
}

// Hand a planned pass to the worker. False (and nothing drawn) when the task
// could not be created; callers then fall back to the blocking path.
bool queuePass(Draw how, bool grayApprox, const EpdRect* window = nullptr) {
  waitPass();
  if (!ensurePassTask()) return false;
  g_queuedDraw = how;
  g_queuedGrayApprox = grayApprox;
  g_queuedWindowed = window != nullptr;
  if (window != nullptr) g_queuedWindow = *window;
  g_passInFlight = true;
  xTaskNotifyGive(g_passTask);
  return true;
}

}  // namespace

PanelGeometry EpdiyDriver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  const uint16_t wb = w / 8;
  return {w, h, wb, static_cast<uint32_t>(wb) * h};
}

void EpdiyDriver::begin(EpdBus& bus) {
  (void)bus;
  if (g_started) return;
  g_started = true;
  buildExpandTable();
  // EPD_LUT_64K selects the S31 pixel-pair lookup; the 1K lookup underruns the
  // LCD stream on this panel (see libs/display/Epdiy/NOTICE.md).
  epd_init(&metalioplus::epdBoard(), &E0470A14_AF, EPD_LUT_64K);
  epd_set_vcom(metalioplus::DEFAULT_VCOM_MV);
  epd_set_rotation(EPD_ROT_LANDSCAPE);
  my_waveform_init();
  g_hl = epd_hl_init(&MY_WAVEFORM);
  // Skip leading phases only when none of the selected transitions drive a pixel.
  epd_set_leading_skip(true);
  // EPDiy assumes the glass starts white. Make it so, as the vendor firmware
  // does at boot, so the first differential update has a true baseline. Not
  // epd_fullclear(): it asserts on a draw error, which would reboot every boot.
  epd_hl_set_all_white(&g_hl);
  epd_poweron();
  if (metalioplus::panelPowerGood()) {
    const enum EpdDrawError err = epd_clear_checked();
    if (err != EPD_DRAW_SUCCESS) LOG_ERR(TAG, "boot clear failed: 0x%x", static_cast<unsigned>(err));
  } else {
    LOG_ERR(TAG, "panel power failed; boot clear skipped");
  }
  epd_poweroff();
  if (!ensurePassTask()) LOG_ERR(TAG, "pass task unavailable; refreshes stay blocking");
  g_firstFrameAllPixels = true;
}

void EpdiyDriver::requestResync(uint8_t settlePasses) {
  // One full GC16 pass already drives every pixel to its target here.
  (void)settlePasses;
  g_resyncPending = true;
}

void EpdiyDriver::skipInitialResync() { g_resyncPending = false; }

void EpdiyDriver::deepSleep(EpdBus& bus) {
  (void)bus;
  // Match wake's clear and full GC16 redraw, using the completed sleep image.
  waitPass();
  if (g_started && g_glassMatchesFront) drawFront(Draw::Clean);
  epd_poweroff();
#if FREEINK_METALIO_EINK4_PLUS_DU_BURST
  g_railsHotUntilUs = 0;
#endif
}

void EpdiyDriver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;
  (void)turnOff;  // the rails are always dropped below
  waitPass();
  if (!g_started || !fb) return;
  const uint32_t changed = expandFrame(fb);
  g_basePending = false;  // a plain frame replaces any staged grayscale base
  Draw how;
  if (!planDraw(mode, changed, geometry().bufferSize, how)) return;
  drawFront(how);
}

bool EpdiyDriver::supportsAsyncDisplay() const { return g_passTask != nullptr; }

bool EpdiyDriver::displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)prev;
  // Power-down sequencing stays on the caller: it has to complete before the
  // caller's next step, so deferring it buys nothing.
  if (turnOff) {
    display(bus, fb, prev, mode, turnOff);
    return false;
  }
  waitPass();
  if (!g_started || !fb) return false;
  const uint32_t changed = expandFrame(fb);
  g_basePending = false;  // a plain frame replaces any staged grayscale base
  Draw how;
  if (!planDraw(mode, changed, geometry().bufferSize, how)) return false;
  if (queuePass(how, /*grayApprox=*/false)) return true;
  drawFront(how);  // no worker: complete inline, as a false return promises
  return false;
}

void EpdiyDriver::displayFinish(EpdBus& bus, const uint8_t* fb) {
  (void)bus;
  (void)fb;  // EPDiy keeps its own front buffer; the host frame is not re-read
  waitPass();
}

void EpdiyDriver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
  uint8_t* dst = planeBuffer(GrayPlane::Lsb);
  if (dst && lsb) memcpy(dst, lsb, geometry().bufferSize);
}

void EpdiyDriver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  (void)bus;
  uint8_t* dst = planeBuffer(GrayPlane::Msb);
  if (dst && msb) memcpy(dst, msb, geometry().bufferSize);
}

void EpdiyDriver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                           uint16_t numRows) {
  (void)bus;
  uint8_t* dst = planeBuffer(plane);
  if (!dst || !rows) return;
  const PanelGeometry geom = geometry();
  memcpy(dst + static_cast<uint32_t>(yStart) * geom.widthBytes, rows, static_cast<size_t>(numRows) * geom.widthBytes);
}

void EpdiyDriver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                              bool factoryMode) {
  (void)bus;
  (void)fb;
  (void)turnOff;
  (void)lut;
  (void)factoryMode;
  waitPass();
  if (!g_started) return;
  const bool grey = overlayGray();
  if (!grey && !g_basePending) return;
  // One waveform for the staged base and grey pixels, using the base refresh mode.
  Draw how = Draw::Gc16Reinforced;
  if (g_basePending) {
    if (g_baseMode == RefreshMode::Full) how = Draw::Clean;
    if (g_baseMode == RefreshMode::Half) how = Draw::Gc16All;
    if (g_resyncPending || g_firstFrameAllPixels) {
      how = Draw::Gc16All;
      g_resyncPending = false;
      g_firstFrameAllPixels = false;
    }
    g_basePending = false;
  }
  drawFront(how);
}

void EpdiyDriver::displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
  (void)bus;
  (void)turnOff;
  waitPass();
  if (!g_started || !fb) return;
  expandFrame(fb);
  g_basePending = true;
  g_baseMode = fallback;
  // Until displayGray() draws it, the glass no longer matches the front buffer.
  g_glassMatchesFront = false;
}

bool EpdiyDriver::setGray16Levels(EpdBus& bus, const uint8_t (*paths)[3]) {
  (void)bus;
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!g_started) return false;
  waitPass();  // never rebuild a table a queued pass may read
  if (!paths) {
    g_tuned = false;
    return true;
  }
  // The image's level l is EPDiy level 15 - l.
  my_tuned_level_t levels[16];
  for (int ink = 0; ink < 16; ++ink) levels[15 - ink] = {paths[ink][0], paths[ink][1], paths[ink][2]};
  if (my_waveform_tuned_set(levels) == 0) return false;
  memcpy(g_tunedPaths, paths, sizeof(g_tunedPaths));
  g_tuned = true;
  return true;
#else
  (void)paths;
  return false;
#endif
}

bool EpdiyDriver::getGray16Levels(uint8_t (*paths)[3]) const {
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!g_started || !paths) return false;
  if (!g_tuned) {
    my_tuned_level_t levels[16];
    my_waveform_tuned_defaults(levels);
    for (int ink = 0; ink < 16; ++ink) {
      paths[ink][0] = levels[15 - ink].black;
      paths[ink][1] = levels[15 - ink].pull;
      paths[ink][2] = levels[15 - ink].clear;
    }
    return true;
  }
  memcpy(paths, g_tunedPaths, sizeof(g_tunedPaths));
  return true;
#else
  (void)paths;
  return false;
#endif
}

bool EpdiyDriver::displayGray16Image(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast) {
  (void)bus;
  (void)turnOff;  // the rails are always dropped after a frame
  waitPass();
  if (!g_started || !levels) return false;
  bool approx = false;
  const uint32_t changed = mapGray16Image(levels, approx);
  g_basePending = false;  // the image replaces any staged grayscale base
  Draw how;
  if (!planGray16(fast, changed, geometry().bufferSize * 4, how)) return true;
  const bool duApprox = how == Draw::Du && approx;
  // The renderer falls back to its B/W frame on false, which would draw over a
  // gray image the glass already shows exactly or as an accepted approximation.
  const bool shown = drawFront(how, duApprox);
  return shown && (g_glassMatchesFront || duApprox);
}

bool EpdiyDriver::displayGray16ImageStart(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast, bool* consumed) {
  (void)bus;
  // The rails are always dropped inside the pass (see the blocking variant), so
  // turnOff needs no caller-side sequencing here and never blocks deferral.
  (void)turnOff;
  waitPass();
  if (!g_started || !levels) {
    if (consumed) *consumed = false;
    return false;
  }
  bool approx = false;
  const uint32_t changed = mapGray16Image(levels, approx);
  g_basePending = false;  // the image replaces any staged grayscale base
  Draw how;
  if (!planGray16(fast, changed, geometry().bufferSize * 4, how)) {
    if (consumed) *consumed = true;  // the glass already shows it
    return false;
  }
  const bool duApprox = how == Draw::Du && approx;
  if (queuePass(how, duApprox)) {
    if (consumed) *consumed = true;
    return true;
  }
  const bool shown = drawFront(how, duApprox);  // no worker: complete inline, as a false return promises
  if (consumed) *consumed = shown && (g_glassMatchesFront || duApprox);
  return false;
}

bool EpdiyDriver::supportsGray16ImageWindow() const {
  return g_started;
}

bool EpdiyDriver::displayGray16ImageWindowStart(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast,
                                                uint16_t x, uint16_t y, uint16_t w, uint16_t h, bool* consumed) {
  (void)bus;
  (void)turnOff;  // the rails drop inside the pass, as in the blocking variant
  (void)fast;     // a window request is by construction a fast interactive edit
  waitPass();
  const PanelGeometry geo = geometry();
  if (x >= geo.width || y >= geo.height || w == 0 || h == 0) {
    if (consumed) *consumed = false;
    return false;
  }
  if (x + w > geo.width) w = geo.width - x;
  if (y + h > geo.height) h = geo.height - y;
  if (!g_started || !levels || g_resyncPending || g_firstFrameAllPixels || (g_tuned && g_deepInk)) {
    // A pending resync or deep-ink cleanup wants a whole-panel pass; let the
    // caller take the full path that handles it.
    if (consumed) *consumed = false;
    return false;
  }
  bool approx = false;
  const uint32_t changed = mapGray16ImageWindow(levels, y, h, approx);
  g_basePending = false;  // the image replaces any staged grayscale base
  if (changed == 0 && g_glassMatchesFront && !g_grayApprox) {
    if (consumed) *consumed = true;  // the glass already shows the window
    return false;
  }
  const EpdRect window = {x, y, w, h};
  if (queuePass(Draw::Du, approx, &window)) {
    if (consumed) *consumed = true;
    return true;
  }
  const bool shown = drawFront(Draw::Du, approx, &window);
  // The inline draw already put the window on the glass; the panel-wide
  // match flag may legitimately still be false (an earlier approximation), so
  // success here speaks only for the window.
  if (consumed) *consumed = shown;
  return false;
}

PanelDriver& epdiyDriver() {
  static EpdiyDriver instance;
  return instance;
}

#endif  // FREEINK_DRIVER_EPDIY

}  // namespace freeink
