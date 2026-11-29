#!/usr/bin/env python3
"""Exercise the production sleep cleanup and draw waveform selection with recording stubs."""
from pathlib import Path
import subprocess
import tempfile
s=(Path(__file__).resolve().parents[2]/"src/driver/EpdiyDriver.cpp").read_text()
a=s.index("enum class Draw")
b=s.index("}  // namespace",a)
c=s.index("void EpdiyDriver::deepSleep(")
d=s.index("void EpdiyDriver::display(",c)
code=r"""
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <string>
using EpdWaveform=int;
// The sliced namespace block references the epdiy geometry rect.
struct EpdRect { int x; int y; int width; int height; };
enum class RefreshMode {Full,Half,Fast};
static int g_hl,MY_WAVEFORM,fastWave,shortDWave;
static int lastMode;
static bool g_started=true,g_glassMatchesFront=true,g_resyncPending,g_deepInk,powerGood=true;
static bool g_firstFrameAllPixels,g_grayApprox,g_tuned;
constexpr uint32_t kLargeChangeDivisor = 4;
static std::string calls;
static const EpdWaveform* selected;
enum EpdDrawError {EPD_DRAW_SUCCESS=0, EPD_DRAW_EMPTY_LINE_QUEUE=1, FAILED=2};
static EpdDrawError clearError=EPD_DRAW_SUCCESS,drawError=EPD_DRAW_SUCCESS;
#define LOG_INF(tag, ...) ((void)std::printf(__VA_ARGS__))
#define LOG_ERR(...) ((void)0)
static constexpr int MODE_GC16=0,MODE_DU=1;
static int64_t esp_timer_get_time(){return 0;}
static void epd_poweron(){calls+='+';}
static void epd_poweroff(){calls+='-';}
namespace metalioplus {bool panelPowerGood(){return powerGood;}}
static int epd_ambient_temperature(){return 25;}
static const EpdWaveform* my_waveform_fast(){return &fastWave;}
static const EpdWaveform* my_waveform_short_du(){return &shortDWave;}
static void epd_hl_waveform(int*,const EpdWaveform* wave){selected=wave;}
static EpdDrawError epd_hl_update_screen_full(int*,int,int){calls+='D';return drawError;}
static EpdDrawError epd_hl_update_screen(int*,int mode,int){calls+='D';lastMode=mode;return drawError;}
static EpdDrawError epd_hl_update_screen_from_white(int*,int,int){assert(selected==&MY_WAVEFORM);calls+='R';return drawError;}
static EpdDrawError epd_hl_update_window(int*,int mode,int,EpdRect){calls+='W';lastMode=mode;return drawError;}
static EpdDrawError epd_clear_checked(){calls+='C';return clearError;}
static int epd_last_leading_skip(){return 0;}
// FreeRTOS stubs: the pass task never runs on the host, and deepSleep's
// waitPass() drains nothing (no pass is ever in flight in this test).
using TaskHandle_t=void*; using SemaphoreHandle_t=void*; using BaseType_t=int; using UBaseType_t=unsigned;
#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY 0
#define pdMS_TO_TICKS(x) (x)
static SemaphoreHandle_t xSemaphoreCreateBinary(){return (void*)1;}
static void vSemaphoreDelete(SemaphoreHandle_t){}
static BaseType_t xSemaphoreTake(SemaphoreHandle_t,int){return 1;}
static void xSemaphoreGive(SemaphoreHandle_t){}
static void xTaskNotifyGive(TaskHandle_t){}
static int ulTaskNotifyTake(int,int){return 0;}
static BaseType_t xTaskCreatePinnedToCore(void(*)(void*),const char*,int,void*,UBaseType_t,TaskHandle_t*,UBaseType_t){return 1;}
struct EpdBus {};
struct EpdiyDriver {void deepSleep(EpdBus&);};
"""+s[a:b]+s[c:d]+r"""
int main(){
 EpdBus bus; EpdiyDriver driver;
 driver.deepSleep(bus);assert(calls=="+CR--" && g_glassMatchesFront);
 calls.clear();g_started=false;driver.deepSleep(bus);assert(calls=="-");
 calls.clear();g_started=true;g_glassMatchesFront=false;driver.deepSleep(bus);assert(calls=="-");
 calls.clear();g_glassMatchesFront=true;powerGood=false;driver.deepSleep(bus);
 assert(calls=="+--" && !g_glassMatchesFront);
 calls.clear();powerGood=true;g_glassMatchesFront=true;clearError=FAILED;driver.deepSleep(bus);
 assert(calls=="+C--" && !g_glassMatchesFront);
 calls.clear();g_glassMatchesFront=true;clearError=EPD_DRAW_SUCCESS;drawError=FAILED;driver.deepSleep(bus);
 assert(calls=="+CR--" && !g_glassMatchesFront);
 // Interactive small changes draw with the short DU table, not the 20-phase stock mode.
 calls.clear();drawError=EPD_DRAW_SUCCESS;selected=nullptr;drawFront(Draw::Du);
 assert(calls=="+D-" && selected==&shortDWave && lastMode==MODE_DU && g_glassMatchesFront);
 puts("Sleep uses checked clear then full GC16 from white; DU draws use the short table; failures handled");
}
"""
with tempfile.TemporaryDirectory(prefix="epdiy-sleep-") as tmp:
 p=Path(tmp);(p/"test.cpp").write_text(code)
 subprocess.run(["c++","-std=c++17","-Wall","-Wextra","-Werror","-fsanitize=address,undefined",str(p/"test.cpp"),"-o",str(p/"test")],check=True)
 subprocess.run([str(p/"test")],check=True)
