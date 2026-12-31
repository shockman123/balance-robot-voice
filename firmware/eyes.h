#pragma once
/*
 * eyes.h — NV3007 2.79" 142×428 横屏「卡通眼睛」显示模块（可插拔）
 * ============================================================================
 * ★★★ 这是一个【独立模块】：主程序只要三件事 ——
 *      1) #include "eyes.h"
 *      2) setup() 里 eyesInit();
 *      3) loop() 里给 eyeMood / eyeLookX / eyeLookY 赋值
 *   不想带屏幕：删掉 include 和 eyesInit() 即可，其余全部是空实现，编得过。
 *
 * 硬件（沿用 TFT_EYES 已实测定型的结论，别改）：
 *   SCK=GPIO11  MOSI=GPIO14  DC=GPIO41  RST=GPIO42  CS=GND  BL=3V3
 *   rotation=1(MX|MV) + offY=14 + offX=0 + ips=false
 *   ★必须用厂家 init 序列（库默认序列是 NV3006A1N 变体，伽马/电源段全不同 → 灰阶压死发灰）
 *
 * 为什么单独一个任务、钉在 core0：
 *   test_balance2 的 400Hz 控制环跑在 core1（Arduino loop 默认核）。
 *   一帧眼睛渲染 ≈ 25~35ms（5 万像素浮点），绝不能混进控制环。
 *   所以和 WebServer 一起放 core0，优先级 1，靠 vTaskDelay 主动让出。
 *   ★★屏幕坏了（begin 失败 / 没接线）只打印一行然后【关掉自己】，绝不阻塞平衡。
 *
 * 性能要点（照抄 TFT_EYES 的结论）：
 *   Arduino_GFX 的 draw16bitRGBBitmap 是逐像素+每像素重发地址窗口的慢路径，动画禁用。
 *   正确姿势 = startWrite() → writeAddrWindow(整块一次) → bus->writePixels(行) → endWrite()。
 *   另外本模块【每像素不调 powf/sinf】（超椭圆半高按列预计算），纹理靠色块 + 高光表达。
 *
 * 卡通化的来源（对比"死板"的老版，详见 eyesRenderOne 上方注释）：
 *   ① 比例：虹膜撑满上下眼睑，眼白只在左右留一条 —— 这是"像眼睛"的第一前提
 *   ② 眼形：超椭圆(n=2.4) ∩ 上睑 ∩ 下睑，两端是圆的，不是柠檬尖
 *   ③ 眼睑权重 w=0.35+0.65(1-ex²)：中间压得狠、两端留 35%，杜绝眼角白楔
 *   ④ ★表情由机器人状态驱动（不是永远随机游移）：停/走/滑冰/庆祝/摔倒各有表情
 */
#include <Arduino.h>

#if defined(__has_include)
#  if __has_include(<Arduino_GFX_Library.h>)
#    define EYES_HW 1
#  endif
#endif
#ifndef EYES_HW
#  define EYES_HW 0
#endif

// ===================== 对外接口（永远可用，与是否装了库无关）=====================
enum EyeMood : uint8_t {
  EYE_OFF = 0,   // 停机 → 闭眼
  EYE_CALM,      // 站稳待机 → 平静，缓慢游移
  EYE_FOCUS,     // 在走 / 在转向 → 轻微眯眼、瞳孔缩小、看行进方向
  EYE_HAPPY,     // 动作中（庆祝/起立）→ 弯月笑眼
  EYE_EXCITED,   // 滑冰中 → 睁大、瞳孔放大、视线快速游移
  EYE_SLEEPY,    // 静止很久 → 半闭、外眼角下垂
  EYE_DIZZY      // 摔倒 → 瞳孔缩小、视线画圈
};
volatile uint8_t eyeMood  = EYE_CALM;
volatile float   eyeLookX = 0.0f;   // -1..1 外部强制注视方向（FOCUS/EXCITED 生效）
volatile float   eyeLookY = 0.0f;
volatile bool    eyeOn    = true;   // 运行开关（串口 eyes 命令切）
volatile int8_t  eyeForceMood = -1;  // >=0 时强制表情（串口 emood=，-1=跟随机器人状态）
// ★★2026-12-04 语音换表情：`face=N` 让机器人"笑一个/生气/难过"，8 秒后自动交回状态机。
//   ★0 = 永不过期（emood= 调试用就是这个语义），所以不能用 0 当"到期"。
volatile uint32_t eyeForceUntil = 0;
#define EYE_FACE_HOLD_MS 8000u
/* ★★2026-12-05 睡脸（用户："退下之后机器人休眠，但是眼睛还是有画面的，
 *   不如就直接切换到闭眼的画面吧"）。
 *   true = 睡下：表情强制成 EYE_OFF（闭眼），灯珠自然灭（EYE_OFF 的 RGB 是 0,0,0）。
 *   ★和 eyeScreenOff（整屏黑）是两件事，别混：
 *     · eyeScreenOff = fillScreen(0)，什么都看不见，像断电；
 *     · eyeSleepy    = 只换一张脸，字幕 / 电量小字照样能显示 ——
 *       所以低电量提醒、"先让我躺下再录"这类只靠屏幕的话术仍然看得见。
 *   ★它不是第 8 个表情：mood 只借用 EYE_OFF 的几何（闭眼），
 *     不占表情包下标，三套画风（经典/Q版/眼镜）都自动支持。 */
volatile bool eyeSleepy = false;
// ★★2026-12-04 表情包：0 = 经典（赛璐璐大虹膜，默认）/ 1 = Q版卡通（正圆白眼+黑瞳+嘴+腮红）
//   由主程序参数 pack 驱动（NVS 持久化），切换时整屏重画一次。
volatile uint8_t eyePack = 0;
// ★电池电量显示（2026-12-18 清理：eyeVolt/eyeVoltLim 已删 —— 中间电压竖条 UI
//   2026-12-04 移除后这两个量只写不读，只剩误导；电量文字仍用 eyeBattPct）。
//   主程序每帧写这些值，屏幕任务按变化才重画 —— 写 volatile 是因为跨核。
//   eyeBattPct = 电量百分比 0~100（-1=未采到），按电池图标旁的文字显示
volatile int8_t  eyeBattPct = -1;
/* ★★2026-12-05 整屏模式：把屏当尺子 / 水平尺用。用户口径：
 *   「屏显示成一把尺子，我们屏幕总共 428 像素宽，那么显示一个这么长的尺子，
 *    屏幕总长度是 65mm 的显示区域，1mm 刻度。然后还能变成水平尺，
 *    利用陀螺仪读取的值画出上下两个区域，不同颜色，就知道现在的水平角度了。」
 *   ★屏幕长边（428px）本身就是【左右】方向，和"横着量东西"的姿势天然一致 ——
 *     所以尺子横着画，不需要旋转屏幕。
 *   ★这是**整屏互斥模式**（和眼睛、和尺子本身都互斥），但**字幕优先级更高**：
 *     提醒/对话的字幕来了照样显示，字幕退场后自动把尺子重画回去（见 eyesTask）。
 */
#define EYE_VIEW_EYES   0
#define EYE_VIEW_RULER  1
#define EYE_VIEW_LEVEL  2
#define EYE_VIEW_WORD   3          // ★背单词：整屏只放一个英文单词（内置 ASCII 字体放大）
#define EYE_VIEW_HOURGLASS 4       // ★2026-12-25 沙漏计时器（roll 侧倾触发倒计时）
// ★9.58：EYE_VIEW_GAME(5) 已删——顶牛不画 UI，就留在表情页换脸（业主口径）
// ★2026-12-21：EYE_VIEW_PICK(语音方案选择页)/EYE_VIEW_LINK(直连状态页) 已随
//   Sophon 直连整体移除 —— 语音只剩 PC 网关一条路，不再有选择页。
volatile uint8_t eyeViewV = EYE_VIEW_EYES;
// ★★背单词页的文本（2026-12-05）。只放英文，所以**不用 GB2312 字库** ——
//   内置 5x7 ASCII 字体按长度自适应放大，6 个字母能放到 size13（约 390×104px）。
static char          eyeWordText[40] = "";
static volatile bool  eyeWordDirty    = false;   // 换词了（同一 view 内也要重画）
static portMUX_TYPE  eyeWordMux = portMUX_INITIALIZER_UNLOCKED;
/* 水平尺读数：由主程序每帧算好写进来（见 ino 的 levelUpdate）。
 *   ★为什么角度在 ino 算、不在 eyes.h 算：eyes.h 看不到 ax/ay/az（那些声明在 ino 中段），
 *     而"哪个轴是屏幕长边 / 短边 / 法线"取决于 IMU 的实际装配方向 —— 那是硬件问题，
 *     应该由掌握 IMU 数据的一方负责，并且必须能在现场用串口调（见 lvlax 命令）。
 *   deg   = atan2(长边方向的重力分量, −法线方向的重力分量) × 57.2958，范围 −90..90
 *   valid = false 表示屏面太竖（法线接近水平）→ 读数在物理上没有意义，屏幕上直接
 *           显示"请放平"。不做这个判断的话，站立时它会满屏乱跳一个 ±90° 的数。 */
volatile float  eyeLevelDeg   = 0.0f;
volatile bool   eyeLevelValid = false;
// ★★2026-12-26 颗粒填充计时器状态（由主程序 hourglassUpdate() 写，eyesTask 读来绘制）
//   state: 0=off 2=running（命令即开算，旧"等侧倾"的 1 已废弃） 3=done
volatile uint8_t  eyeHgState    = 0;
volatile uint32_t eyeHgTotalMs  = 0;
volatile uint32_t eyeHgRemainMs = 0;
volatile float    eyeHgRollDeg  = 0.0f;   // 晃动输入：横向重力角（hgflip 镜像在固件做）
// ★9.58：eyeGm* 镜像已随"顶牛不画 UI、只换表情"整体移除（表情走 eyeForceMood）。

// ★2026-12-21：eyePickWait/Deg/Ready/Sec 与 eyeLink* 已随 Sophon 直连整体移除。

#if !EYES_HW
// 没装 Arduino_GFX：全部空实现，主程序照常编、照常跑
inline void eyesInit()        { Serial.println(F(">> eyes: Arduino_GFX 库未安装，跳过屏幕")); }
inline void eyesPrintState()  {}
inline void eyesSetOn(bool)   {}
inline void eyesSelftest(uint8_t) { Serial.println(F(">> eyes: 没有屏幕硬件（库未安装），无法自检")); }
// ★中文字幕：没屏时是空实现，主程序照常调
inline void eyesCaption(const char*, uint8_t, uint32_t) {}
inline void eyesCaptionClear() {}
#else
// ============================================================================
//                              以下需要 Arduino_GFX
// ============================================================================
#include <Arduino_GFX_Library.h>
// ★宋体 16px / GB2312 全库点阵（自动生成，见 font_zh16.h 头注释）
#include "font_zh16.h"
// ★英文字模 96px / 1bpp（自动生成，见 gen_font_en.py）—— 背单词页专用。
//   不用内置 5x7 点阵：`setTextSize(14)` 是把一个像素放大成 14×14 的方块，
//   用户原话「就好像一个二维码的图了，很难辨认」。原生 96px 字模没有方块感。
#include "font_en96.h"
#include "logo_mb.h"      // ★开机 logo 位图（gen_logo.py 生成，RGB565 自然字节序）
// ★2026-12-04：眼睛/字幕缓冲优先放 PSRAM（见下方 eyeBufAlloc）
#include <esp_heap_caps.h>

#define TFT_SCK   11
#define TFT_MOSI  14
#define TFT_DC    41
#define TFT_RST   42
#define TFT_SPEED 80000000   // ★本机飞线实测能稳定跑 80MHz（TFT_EYES 独立工程同款路径能正常亮）。
                             //   之前着地闪/黑的真凶是排针虚焊（接触电阻大、负载/振动时断续），不是 SPI 抗噪问题，
                             //   故诊断用的 40MHz 降速已撤掉。若日后换更长飞线出现花屏/不亮，再降到 40/27MHz 试。

/* ---- 板载 WS2812 灯珠（2026-12-04 新增）：跟着表情换颜色 ----
 * ★用户口径："48号不是可以控制那个ws2812的灯珠么，我们切换表情的时候最好也能够也切换颜色"。
 * ★驱动用 Arduino core 自带的 rgbLedWrite(pin,r,g,b)：
 *   它内部走 RMT 通道（本项目 RMT 没被别的东西占用：TFT=SPI、舵机=LEDC、电机=PWM/I2C/SPI），
 *   不需要装 Adafruit_NeoPixel/FastLED。★别用已废弃的 neopixelWrite()，它会打 deprecation 警告。
 * ★调用点只在【表情切换那一刻】（eyesTask 里比对 mood），不是每帧都写：
 *   每次 rgbLedWrite 都会 rmtInit 一次，频率高了纯属浪费。
 * ★亮度刻意压到 55%：全亮三色 ≈ 60mA，这台是电池供电，灯只是装饰，不能抢电机的电。
 */
#define EYE_LED_ENABLE 1     // 0 = 连灯效代码都不编译（灯珠焊坏/太耗电时用）
#define EYE_LED_PIN   48     // ★ESP32-S3 常见 DevKit 的板载 WS2812 就在 GPIO48；共阳=RMT 单线
#define EYE_LED_PCT   55     // 亮度百分比（0..100）。觉得晚上太亮就往下调，别超过 70
#define EYE_BOOT_SPLASH 1    // ★开机 splash：MakerBaby logo 居中显示 3 秒（2026-12-04 换掉了原来的三色闪）。
                             //   ★原来红→绿→蓝 各 350ms 是"排障用"的（肉眼区分屏通不通 vs 眼睛画没画），
                             //     用户明确要求去掉。**诊断能力没有丢**：串口 `scr=0..4` 照样能
                             //     全屏刷红/绿/蓝/白/黑 4 秒自查，见 eyesSelftest()。
                             //   改成 0 = 连 logo 也不显示（开机直接进表情页，省 3s）。

/* ★★★数据总线选择（2026-11-05 经用户实测修正）：
 *   用户单独烧录 TFT_EYES（Arduino_ESP32SPI + 80MHz）能正常显示眼睛 —— 说明在这块板子上，
 *   寄存器直驱的 Arduino_ESP32SPI 是【已验证可用】的基线，之前"它有隐患、换成 HWSPI 更稳"的
 *   推断在本机不成立（TFT_EYES 同款路径实测能亮）。故默认回退到 0，与 TFT_EYES 完全一致。
 *   0 = Arduino_ESP32SPI（★默认：与 TFT_EYES 同款，已实测能亮）
 *   1 = Arduino_HWSPI   （标准 SPIClass；若 ESP32SPI 在集成环境偶发花屏可试）
 *   2 = Arduino_SWSPI   （纯 GPIO 翻转；最慢但不可能"假成功"，作最终兜底）
 *   ★改这个数只需重编译，不用动别的；配合 screen_test 的 A~H 方案一次定案。
 */
#define EYE_BUS_MODE 0
#if   EYE_BUS_MODE == 0
#  define EYE_BUS_NAME "ESP32SPI-reg(旧)"
#elif EYE_BUS_MODE == 1
#  define EYE_BUS_NAME "HWSPI-SPIClass(标准)"
#else
#  define EYE_BUS_NAME "SWSPI-bitbang(软件)"
#endif

/* ★★★CS 接线说明（2026-11-05 经用户实测修正）：
 *   上面三条总线【全部】传 cs = GFX_NOT_DEFINED —— 软件完全不控制 CS，
 *   库的 CS_LOW()/CS_HIGH() 是空操作。这成立的前提只有一个：屏的 CS 引脚【硬件可靠接 GND】。
 *   ★用户已实测 TFT_EYES 单独烧录能正常显示眼睛，硬件接线（含 CS→GND、BL→3V3、VCC→3V3）已确认无误，
 *     本工程直接复用同一套接线，无需改动硬件。
 *   ★若日后换屏/改线导致 CS 悬空或接了 3V3（CS 恒高 = 芯片永不选中 = 全黑），
 *     可把 EYE_CS_PIN 设成一个空闲 GPIO，由软件开机拉低并一直保持（构造里仍传 -1，不冲突）。
 *     本机已占用：1/2(舵机) 4~7/15~18(电机) 8/9/12/13(I2C) 11/14/41/42(屏) 10(分压已坏)。
 *     避开 0/3/45/46(strapping)、19/20(USB)、43/44(UART0)；可考虑 21 / 38 / 39 / 40 / 47 / 48。
 */
#define EYE_CS_PIN -1   // -1 = 依赖硬件把 CS 接 GND；>=0 = 用该 GPIO 主动拉低 CS（构造里仍传 -1）

#define SW 428   // 逻辑屏宽（rotation=1 后）
#define SH 142   // 逻辑屏高

// 双眼几何：★★2026-10-30 第四版（大虹膜）。
//   眼形不是椭圆而是**超椭圆**（EYE_SUPERN=2.4，方中带圆）：椭圆被上下睑一切，
//   两端会收成尖角 → 像爬行动物的眼；超椭圆两端是圆的，才是"卡通"。
//   虹膜横向 0.82×半宽、纵向撑满眼睑开口 → 眼白只在左右各留约 11px。
#define EYE_CY  71
#define EYE_RX  66
#define EYE_RY  56
#define EYE_SUPERN 2.4f   // 超椭圆指数：2.0=椭圆(尖角) 2.4=圆角矩形(卡通) 3.0=太方
#define EYE_CX0 110
#define EYE_CX1 318
#define BOX_MX  8
#define BOX_MY  8
#define BOX_W   (EYE_RX * 2 + BOX_MX * 2)   // 148
#define BOX_H   (EYE_RY * 2 + BOX_MY * 2)   // 128
#define BOX0_X  (EYE_CX0 - EYE_RX - BOX_MX) // 36
#define BOX1_X  (EYE_CX1 - EYE_RX - BOX_MX) // 244
#define BOX_Y   (EYE_CY - EYE_RY - BOX_MY)  // 7

// ★★表情包 ②（Q版卡通）的几何：眼睛缩小成正圆，把屏幕下半部让给嘴。
//   经典包的眼睛几乎占满 428×142（半径 66×56），根本画不出嘴 —— 这正是两套包"差异大"的来源：
//   经典 = 赛璐璐大虹膜（只有眼），Q版 = 简笔卡通（眼 + 嘴 + 腮红 + 泪滴）。
#define Q_R      44
#define Q_CY     52
#define Q_CX0    126
#define Q_CX1    302
#define Q_BOX_MX 8
#define Q_BOX_W  (Q_R * 2 + Q_BOX_MX * 2)     // 104
#define Q_BOX_H  (Q_R * 2 + Q_BOX_MX * 2)     // 104
#define Q_BOX0_X (Q_CX0 - Q_R - Q_BOX_MX)     // 74
#define Q_BOX1_X (Q_CX1 - Q_R - Q_BOX_MX)     // 250
#define Q_BOX_Y  (Q_CY - Q_R - Q_BOX_MX)      // 0
// 嘴：正好塞在两眼中间的空隙（眼内缘 170 / 258），不与眼盒重叠
#define M_CX     214
#define M_CY     114
#define M_BOX_W  72
#define M_BOX_H  44
#define M_BOX_X  (M_CX - M_BOX_W / 2)         // 178
#define M_BOX_Y  (M_CY - M_BOX_H / 2)         // 94

// ★★2026-12-04 表情包 ③（方框眼镜）的几何 —— 从圆框改成【方框】。
//   用户原话：「眼镜也画的不好看 眼镜腿断了的感觉 不如换成方框的那种眼镜 跟我的机器人更搭配一些」。
//   ★为什么方框能治"腿断了"：圆框最外侧只有【一个点】（恰好在 cy 高度），镜腿要接在 cy-20 就接不上，
//     中间 20px 是空的 → 看着就是断的。方框侧面是一段【垂直线】（cy±(HH-RAD) = 43..99），
//     镜腿从这段里任意高度伸出都是连着的。
//   ★顺带解决气质：方框更硬，跟轮腿机器人的金属/电子感搭；圆框偏可爱，和 Q 版那套撞。
//   ★盒宽 120（50..170 / 258..378），刻意避开中间 184..243 的电压竖条。
#define GL_CX0    110
#define GL_CX1    318
#define GL_CY     71
#define GL_HW     48.0f                        // 镜片半宽（总宽 96）
#define GL_HH     40.0f                        // 镜片半高（总高 80）
#define GL_RAD    12.0f                        // 圆角半径（16 太圆，像圆角按钮）
#define GL_FRAME  6.0f                         // 镜框厚度
#define GL_RX     34.0f                        // 眼睛横半轴
#define GL_RY     24.0f                        // 眼睛纵半轴（扁！正圆压下去只显得"小"）
#define GL_N      2.2f                         // 超椭圆指数
#define GL_BOX_W  120
#define GL_BOX_H  120
#define GL_BOX0_X (GL_CX0 - GL_BOX_W / 2)      // 50
#define GL_BOX1_X (GL_CX1 - GL_BOX_W / 2)      // 258
#define GL_BOX_Y  (GL_CY - GL_BOX_H / 2)       // 11
// 镜架（鼻梁 + 镜腿）
// ★★鼻梁必须和镜腿错开 15px 以上，否则鼻梁 + 两条镜腿连成一条贯穿全脸的横杠（试过 46/57，只差 11px，很难看）
#define GL_BR_X0  (GL_CX0 + (int)GL_HW - 1)    // 157 = 左框内缘
#define GL_BR_X1  (GL_CX1 - (int)GL_HW + 1)    // 271 = 右框内缘
#define GL_BR_Y   (GL_CY - 22)                 // 49
#define GL_BR_H   8
#define GL_TEMP_Y (GL_CY - 2)                  // 69（框侧面垂直线段 43..99 内，一定接得上）
#define GL_TEMP_H 7
#define GL_TEMP_DX 44                          // 镜腿向外伸出长度

// ★★2026-12-04 晚：中间那条 60px 电压竖条【已删除】，改成右上角一个小字电量百分比。
//   用户：「原来是显示的是 7.9V 这样子 不要这样子了 在右上角显示 100% 小一点的字就可以」。
//   ★顺带的好处：184..243 那块不再被占，**眼镜的鼻梁终于可以连成完整一条**（之前被迫分两段）。
#define BATT_X 392        // 经典包右眼盒最右到 391 为止 → 392 起是永久安全区（三套包都不会 blit 到这）
#define BATT_H 11         // 只用 0..10 这 11 行，剩下的像素让给眼睛/镜框

// ★字幕行常量（2026-12-04 从字幕模块上移）：eyeBufAlloc 要用 CAP_LH，而 #define 必须先于使用点。
//   ★判读 check.py 只看它自己打印的 `EXIT = `：shell 的 $? 是管道末端退出码（恒 0），
//     且头文件里的 error 会被它的过滤器吞掉（当时就是 'CAP_LH' 未声明没显示出来）。
#define CAP_LINES    7     // 142px / 18px = 7 行（16px 汉字 + 2px 行距）
#define CAP_LH       18
#define CAP_TOP      8     // (142 - 7*18) / 2

#define EYE_FRAME_MS 90      // 目标 ~11fps（且只在画面变化时才真渲染）

/* ★2026-12-18 eyes 心跳行静音门控（README 9.33.1）：quiet 或 imutest 期间不打，
 *   否则每 2s 一行会把诊断输出顶没。quiet/imuTestStage 定义在 .ino 里（同编译单元）。 */
extern bool     quiet;         // .ino:1160 定义（quiet 命令切换）
extern uint8_t  imuTestStage;  // .ino:1190 定义（0=不在 imutest）

/* ============================================================================
 * 厂家初始化序列（逐字节转写自厂家 Arduino 例程 TFT_Init）—— 勿改动
 * ==========================================================================*/
static const uint8_t eye_init_mfg[] = {
    BEGIN_WRITE,

    WRITE_C8_D8, 0xff, 0xa5, // 解锁私有寄存器

    WRITE_C8_D8, 0x9a, 0x08,
    WRITE_C8_D8, 0x9b, 0x08,
    WRITE_C8_D8, 0x9c, 0xb0,
    WRITE_C8_D8, 0x9d, 0x16,
    WRITE_C8_D8, 0x9e, 0xc4,
    WRITE_C8_D16, 0x8f, 0x55, 0x04,
    WRITE_C8_D8, 0x84, 0x90,
    WRITE_C8_D8, 0x83, 0x7b,
    WRITE_C8_D8, 0x85, 0x33,

    //// GAMMA (V0..V63) — 厂家面板专用曲线 ////
    WRITE_C8_D8, 0x60, 0x00,
    WRITE_C8_D8, 0x70, 0x00,
    WRITE_C8_D8, 0x61, 0x02,
    WRITE_C8_D8, 0x71, 0x02,
    WRITE_C8_D8, 0x62, 0x04,
    WRITE_C8_D8, 0x72, 0x04,
    WRITE_C8_D8, 0x6c, 0x29,
    WRITE_C8_D8, 0x7c, 0x29,
    WRITE_C8_D8, 0x6d, 0x31,
    WRITE_C8_D8, 0x7d, 0x31,
    WRITE_C8_D8, 0x6e, 0x0f,
    WRITE_C8_D8, 0x7e, 0x0f,
    WRITE_C8_D8, 0x66, 0x21,
    WRITE_C8_D8, 0x76, 0x21,
    WRITE_C8_D8, 0x68, 0x3A,
    WRITE_C8_D8, 0x78, 0x3A,
    WRITE_C8_D8, 0x63, 0x07,
    WRITE_C8_D8, 0x73, 0x07,
    WRITE_C8_D8, 0x64, 0x05,
    WRITE_C8_D8, 0x74, 0x05,
    WRITE_C8_D8, 0x65, 0x02,
    WRITE_C8_D8, 0x75, 0x02,
    WRITE_C8_D8, 0x67, 0x23,
    WRITE_C8_D8, 0x77, 0x23,
    WRITE_C8_D8, 0x69, 0x08,
    WRITE_C8_D8, 0x79, 0x08,
    WRITE_C8_D8, 0x6a, 0x13,
    WRITE_C8_D8, 0x7a, 0x13,
    WRITE_C8_D8, 0x6b, 0x13,
    WRITE_C8_D8, 0x7b, 0x13,
    WRITE_C8_D8, 0x6f, 0x00,
    WRITE_C8_D8, 0x7f, 0x00,

    //// 电源 / VCOM ////
    WRITE_C8_D8, 0x50, 0x00,
    WRITE_C8_D8, 0x52, 0xd6,
    WRITE_C8_D8, 0x53, 0x08,
    WRITE_C8_D8, 0x54, 0x08,
    WRITE_C8_D8, 0x55, 0x1e,
    WRITE_C8_D8, 0x56, 0x1c,

    //// GOA / 扫描 ////
    WRITE_COMMAND_8, 0xa0,
    WRITE_BYTES, 3, 0x2b, 0x24, 0x00,
    WRITE_C8_D8, 0xa1, 0x87,
    WRITE_C8_D8, 0xa2, 0x86,
    WRITE_C8_D8, 0xa5, 0x00,
    WRITE_C8_D8, 0xa6, 0x00,
    WRITE_C8_D8, 0xa7, 0x00,
    WRITE_C8_D8, 0xa8, 0x36,
    WRITE_C8_D8, 0xa9, 0x7e,
    WRITE_C8_D8, 0xaa, 0x7e,
    WRITE_C8_D8, 0xB9, 0x85,
    WRITE_C8_D8, 0xBA, 0x84,
    WRITE_C8_D8, 0xBB, 0x83,
    WRITE_C8_D8, 0xBC, 0x82,
    WRITE_C8_D8, 0xBD, 0x81,
    WRITE_C8_D8, 0xBE, 0x80,
    WRITE_C8_D8, 0xBF, 0x01,
    WRITE_C8_D8, 0xC0, 0x02,
    WRITE_C8_D8, 0xc1, 0x00,
    WRITE_C8_D8, 0xc2, 0x00,
    WRITE_C8_D8, 0xc3, 0x00,
    WRITE_C8_D8, 0xc4, 0x33,
    WRITE_C8_D8, 0xc5, 0x7e,
    WRITE_C8_D8, 0xc6, 0x7e,
    WRITE_C8_D16, 0xC8, 0x33, 0x33,
    WRITE_C8_D8, 0xC9, 0x68,
    WRITE_C8_D8, 0xCA, 0x69,
    WRITE_C8_D8, 0xCB, 0x6a,
    WRITE_C8_D8, 0xCC, 0x6b,
    WRITE_C8_D16, 0xCD, 0x33, 0x33,
    WRITE_C8_D8, 0xCE, 0x6c,
    WRITE_C8_D8, 0xCF, 0x6d,
    WRITE_C8_D8, 0xD0, 0x6e,
    WRITE_C8_D8, 0xD1, 0x6f,
    WRITE_C8_D16, 0xAB, 0x03, 0x67,
    WRITE_C8_D16, 0xAC, 0x03, 0x6b,
    WRITE_C8_D16, 0xAD, 0x03, 0x68,
    WRITE_C8_D16, 0xAE, 0x03, 0x6c,
    WRITE_C8_D8, 0xb3, 0x00,
    WRITE_C8_D8, 0xb4, 0x00,
    WRITE_C8_D8, 0xb5, 0x00,
    WRITE_C8_D8, 0xB6, 0x32,
    WRITE_C8_D8, 0xB7, 0x7e,
    WRITE_C8_D8, 0xB8, 0x7e,

    //// 伽马正/负 ////
    WRITE_C8_D8, 0xe0, 0x00,
    WRITE_C8_D16, 0xe1, 0x03, 0x0f,
    WRITE_C8_D8, 0xe2, 0x04,
    WRITE_C8_D8, 0xe3, 0x01,
    WRITE_C8_D8, 0xe4, 0x0e,
    WRITE_C8_D8, 0xe5, 0x01,
    WRITE_C8_D8, 0xe6, 0x19,
    WRITE_C8_D8, 0xe7, 0x10,
    WRITE_C8_D8, 0xe8, 0x10,
    WRITE_C8_D8, 0xea, 0x12,
    WRITE_C8_D8, 0xeb, 0xd0,
    WRITE_C8_D8, 0xec, 0x04,
    WRITE_C8_D8, 0xed, 0x07,
    WRITE_C8_D8, 0xee, 0x07,
    WRITE_C8_D8, 0xef, 0x09,
    WRITE_C8_D8, 0xf0, 0xd0,
    WRITE_C8_D8, 0xf1, 0x0e,
    WRITE_C8_D8, 0xF9, 0x17,
    WRITE_COMMAND_8, 0xf2,
    WRITE_BYTES, 4, 0x2c, 0x1b, 0x0b, 0x20,
    WRITE_C8_D8, 0xe9, 0x29,
    WRITE_C8_D8, 0xec, 0x04,

    //// TE / 像素格式 ////
    WRITE_C8_D8, 0x35, 0x00,
    WRITE_C8_D16, 0x44, 0x00, 0x10,
    WRITE_C8_D8, 0x46, 0x10,
    WRITE_C8_D8, 0xff, 0x00,
    WRITE_C8_D8, 0x3a, 0x05, // 16bit 565

    WRITE_COMMAND_8, NV3007_SLPOUT, // 退出睡眠（放在寄存器之后，厂家顺序）
    END_WRITE,
    DELAY, 220,
    BEGIN_WRITE,
    WRITE_COMMAND_8, NV3007_DISPON, // 开显示
    END_WRITE};

// 子类：开放 writeAddrWindow，注入地址偏移（rotation=1 时 offY=14 适配）
class NV3007_Tunable : public Arduino_NV3007
{
public:
  using Arduino_NV3007::Arduino_NV3007;
  int offX = 0, offY = 14;
  void writeAddrWindow(int16_t x, int16_t y, uint16_t w, uint16_t h) override
  {
    // ★对齐能亮的 TFT_EYES 基线（用户实测正常）：只注入 offY=14 偏移，不做任何越界钳制。
    // 之前自作主张加了"钳到 _width/_height"的裁剪，把整屏窗口砍短 —— 逻辑全屏 y=0..141
    // 经偏移后本应写面板行 14..155，钳制却把 h 砍成 128（只写 14..141），最底 14 行（≈1/10 高）
    // 永远没被清 → 留下上电默认的纯色带（用户报的"底部色带"）。TFT_EYES 不钳制也正常，
    // 说明面板 GRAM 行地址 14..155 全部有效，照抄即可。
    int16_t x0 = x + _xStart + offX;
    int16_t y0 = y + _yStart + offY;
    _bus->writeC8D16D16(NV3007_CASET, (uint16_t)x0, (uint16_t)(x0 + w - 1));
    _bus->writeC8D16D16(NV3007_RASET, (uint16_t)y0, (uint16_t)(y0 + h - 1));
    _currentX = x;
    _currentY = y;
    _currentW = w;
    _currentH = h;
    _bus->writeCommand(NV3007_RAMWR);
  }
};

static Arduino_DataBus *eyeBus = nullptr;
static NV3007_Tunable   *eyeGfx = nullptr;

/* ============================ 颜色 / 数学 ============================ */
static inline constexpr uint16_t eyeRGB(int r, int g, int b)
{
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
// RGB565 分量插值（纯整数，比解包成 float 快一个量级）
static inline uint16_t eyeMix(uint16_t a, uint16_t b, float t)
{
  if (t <= 0.0f) return a;
  if (t >= 1.0f) return b;
  const int ar = (a >> 11) & 0x1F, ag = (a >> 5) & 0x3F, ab = a & 0x1F;
  const int br = (b >> 11) & 0x1F, bg = (b >> 5) & 0x3F, bb = b & 0x1F;
  const int r = (int)(ar + (br - ar) * t + 0.5f);
  const int g = (int)(ag + (bg - ag) * t + 0.5f);
  const int l = (int)(ab + (bb - ab) * t + 0.5f);
  return (uint16_t)((r << 11) | (g << 5) | l);
}
static inline float eyeClamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// 眼睛配色：★赛璐璐分层 —— 每一层都是【纯色硬边】，不做逐像素渐变。
//   原理：小屏幕上"渐变"= 脏。动画片在小面积上从来不用渐变，只用 3~4 个色块拼接。
//   背景固定纯黑（不画任何眼周辉光：黑底上加淡灰 = 一圈擦不掉的圈痕）。
static const uint16_t C_SCLERA = eyeRGB(243, 248, 254);  // 眼白（不用纯白，刺眼）
static const uint16_t C_OUT    = eyeRGB(16, 22, 36);     // 眼白内缩描边（黑底上不画外轮廓，只把边缘压暗收边）
static const uint16_t C_PUPIL  = eyeRGB(8, 9, 14);       // 瞳孔
static const uint16_t C_HL     = eyeRGB(255, 255, 255);  // 高光（纯白，硬边圆）
static const uint16_t C_RIM    = eyeRGB(24, 80, 142);    // 虹膜外圈（细暗边）
static const uint16_t C_BODY   = eyeRGB(54, 152, 220);   // 虹膜主体
static const uint16_t C_INNER  = eyeRGB(150, 230, 252);  // 虹膜下方内反光（月牙，不是环）
static const uint16_t C_ARC    = eyeRGB(150, 168, 200);  // 闭眼 / 关机的那一条弧
static const uint16_t C_DIZZY_X= eyeRGB(22, 30, 48);     // 经典包「晕」的 X（深藏青，画在白眼上）

/* ============================ 渲染缓冲 ============================ */
/* ★2026-12-04 由静态数组改成运行时分配、优先 PSRAM。
 *   原来 eyeBuf 75,776B + eyeCapBuf 15,408B = 89KB 钉死在 .bss 里，
 *   内部 RAM 327,680B 被静态 151KB + 运行时 140KB 吃满 → 堆只剩 3.8KB → 下行 pbuf
 *   分不到 → 语音成片丢包。搬到 PSRAM 后内部堆从 176KB 回到 284KB。
 *   三级降级：ps_malloc → heap_caps_malloc(INTERNAL) → 停用绘制（眼睛是装饰，不拖整机）。
 *   ★不靠"调小画面"解决：那只是 89KB→60KB，治不了根；PSRAM 有 8MB。
 */
static uint16_t* eyeBuf[2]  = {nullptr, nullptr};
static uint16_t* eyeCapBuf  = nullptr;
static uint16_t* eyeMBuf    = nullptr;   // Q版嘴部（M_BOX_W×M_BOX_H）
static bool      eyeBufPsram = false;   // true = 确实落在 PSRAM（串口会报出来便于确认）
static bool      eyeBufOk    = false;   // false = 一块都没拿到 → 所有绘制直接跳过

/* 分配三块缓冲（双眼各一 + 字幕整行）。★必须在 eyeGfx->begin() 之后、任何渲染之前调一次。 */
static bool eyeBufAlloc()
{
  const size_t eyeBytes = (size_t)BOX_W * (size_t)BOX_H * 2u;   // 每只眼 148×128×2 = 37,888 B
  const size_t capBytes = (size_t)SW * (size_t)CAP_LH * 2u;    // 字幕整行 428×18×2 = 15,408 B

  eyeBuf[0] = eyeBuf[1] = nullptr;
  eyeCapBuf = nullptr;
  eyeBufPsram = false;
  eyeBufOk    = false;

  // ① PSRAM（首选）
  if (psramFound())
  {
    eyeBuf[0] = (uint16_t *)ps_malloc(eyeBytes);
    eyeBuf[1] = (uint16_t *)ps_malloc(eyeBytes);
    eyeCapBuf = (uint16_t *)ps_malloc(capBytes);
    if (eyeBuf[0] && eyeBuf[1] && eyeCapBuf) eyeBufPsram = true;
  }

  // ② 任一块没拿到就全部释放、整体退回内部 RAM（不留半 PSRAM 半内部的混搭）
  if (!eyeBufPsram)
  {
    if (eyeBuf[0]) { free(eyeBuf[0]); eyeBuf[0] = nullptr; }
    if (eyeBuf[1]) { free(eyeBuf[1]); eyeBuf[1] = nullptr; }
    if (eyeCapBuf) { free(eyeCapBuf); eyeCapBuf = nullptr; }
    eyeBuf[0] = (uint16_t *)heap_caps_malloc(eyeBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    eyeBuf[1] = (uint16_t *)heap_caps_malloc(eyeBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    eyeCapBuf = (uint16_t *)heap_caps_malloc(capBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }

  if (!eyeBuf[0] || !eyeBuf[1] || !eyeCapBuf)
  {
    Serial.printf(">> eyes: 缓冲分配失败 psram=%d eye0=%p eye1=%p cap=%p heap=%u -> 停用绘制\n",
                  (int)psramFound(), (void *)eyeBuf[0], (void *)eyeBuf[1], (void *)eyeCapBuf,
                  (unsigned)ESP.getFreeHeap());
    return false;
  }

  eyeBufOk = true;
  // ★★2026-12-04 嘴部缓冲（只有 Q版表情包用）：6,336 B。
  //   ★它失败【不】停用眼睛 —— 嘴是装饰，眼睛是主体，降级成"只画眼睛"比整体黑屏好。
  {
    const size_t mBytes = (size_t)M_BOX_W * (size_t)M_BOX_H * 2u;
    eyeMBuf = eyeBufPsram ? (uint16_t *)ps_malloc(mBytes)
                          : (uint16_t *)heap_caps_malloc(mBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!eyeMBuf) Serial.println(F(">> eyes: 嘴部缓冲没拿到 -> Q版只画眼睛不画嘴"));
  }
  Serial.printf(">> eyes: 缓冲 %u+%u B 在 %s | psram total=%uKB free=%uKB heap=%u\n",
                (unsigned)(eyeBytes * 2u), (unsigned)capBytes,
                eyeBufPsram ? "PSRAM" : "内部RAM(PSRAM 未启用!)",
                (unsigned)(ESP.getPsramSize() >> 10), (unsigned)(ESP.getFreePsram() >> 10),
                (unsigned)ESP.getFreeHeap());
  if (!eyeBufPsram)
    Serial.println(F("   ★建议：Tools -> PSRAM -> OPI PSRAM（N16R8 模组必须选 OPI），可再放出 89KB 内部 RAM"));
  return true;
}

/* ============================ 表情参数 ============================ */
// ap 眼睑总开度（只用来做眨眼/"睁大"）/ lidDrop 上睑下压 / squint 下睑被"脸颊"顶上推
// pupilK 瞳孔缩放 / gazeK 视线幅度 / jit 眼震强度
// ★ lidTilt（外眼角上扬）已删除：它会让上下睑与虹膜不同心，在眼角漏出白色楔形缺口，
//   是前三版"缺角"的直接来源。情绪改由 lidDrop/squint/pupil/gaze 表达，形状恒定干净。
struct EyeParam
{
  float aperture, lidDrop, squint, pupilK, gazeK, jit;
  float xEye;      // ★2026-12-04 晚：1 = 不画虹膜，改在眼白上打一个深色 X（"晕"）
};
// ★2026-10-30 第四版标定（按"大虹膜"重算）：
//   ap 只负责眨眼与"睁大"（EXCITED 1.06），"眯/困"全部交给 lidDrop / squint。
// ★★2026-12-04 按"每套 5 个常用表情 + 晕 + 闭眼"重新标定，且 **日常(CALM) = 开心的样子**。
//   口径（三套包统一）：0闭眼 1日常/开心 2生气 3更开心 4惊喜 5难过 6晕。
//   ★旧版 CALM 完全不笑（lidDrop 0.08 / squint 0）→ 站着的 90% 时间机器人看起来是"呆"的。
//     现在日常就带笑：下睑上推 0.46（约 1/3 眼高），一眼能看出弯月；HAPPY 再加到 0.78 压成月牙。
//   ★FOCUS（生气）必须是"上睑压 + 下睑抬"两个动作同时做，只压上睑会读成"困"。
static const EyeParam MOODS[7] = {
    /*OFF    */ {1.00f, 0.00f,  0.30f, 1.00f, 0.0f, 0.0f, 0.0f},   // ap 在 eyesTask 里强制 0 → 走闭眼弧
    /*CALM   */ {1.00f, 0.00f,  0.46f, 1.06f, 0.8f, 0.6f, 0.0f},   // ★日常 = 微笑（弯月笑眼）
    /*FOCUS  */ {1.00f, 0.40f,  0.34f, 0.68f, 1.0f, 0.25f, 0.0f},  // 生气：上下睑一起压 = 眯眼不悦
    /*HAPPY  */ {1.00f, 0.00f,  0.78f, 1.06f, 0.55f, 0.8f, 0.0f},  // 笑开：压成月牙
    /*EXCITED*/ {1.10f, 0.00f, -0.12f, 1.34f, 1.0f, 2.0f, 0.0f},   // 惊喜：睁大 + 放大瞳
    /*SLEEPY */ {0.95f, 0.62f, -0.10f, 0.88f, 0.35f, 0.2f, 0.0f},  // 难过：眼皮下垂 + 眼神低
    // ★晕：虹膜整个不画，**白眼 + 大深色 X**。原来的"瞳孔散大"现场读不出"晕"
    //   （用户："第一个表情包的晕感觉画的不好 重新画"）。
    /*DIZZY  */ {1.00f, 0.12f,  0.02f, 1.00f, 0.5f, 0.0f, 1.0f},
};
/* ==================== 表情包 ②：Q版卡通（2026-12-04）====================
 * 和经典包（赛璐璐大虹膜）的差异是【整张脸】，不是调参：
 *   · 眼睛缩小成正圆（半径 44），屏下半部让给嘴 —— 经典包眼睛占满整屏，物理上画不出嘴
 *   · 眼白亮白 + 内侧细暗边，虹膜换成 **纯黑大瞳孔 + 两颗白高光**（经典包是蓝色大虹膜）
 *   · 新增三层：嘴（笑/撇嘴/张嘴）、腮红、泪滴 —— 喜怒哀乐全靠这三层表达
 * 喜怒哀乐的映射（复用现有 7 个 mood，不新增枚举，主程序的状态机一行不用改）：
 *   喜 = HAPPY（弯月笑眼 + 腮红 + 上扬嘴角）
 *   乐 = EXCITED（睁大 + 张嘴大笑 + 满腮红）
 *   哀 = SLEEPY（半闭 + 泪滴 + 抿嘴下垂）
 *   怒 = FOCUS（上睑压成平顶 + 缩瞳 + 平嘴）★FOCUS 在 q 包里就是"严肃/生气"的脸
 *   平静 = CALM；晕 = DIZZY；闭眼 = OFF
 */
struct QFace
{
  float aperture, lidDrop, squint, pupilK, gazeK, jit;   // 与 EyeParam 同义
  float mOpen;     // 嘴张开 0..1
  float mCurve;    // 嘴形 -1 撇嘴 .. +1 大笑
  float blush;     // 腮红 0..1
  float tear;      // 泪滴 0..1
  float mWave;     // ★2026-12-04 晚：嘴叠正弦 = 波浪嘴（苦/晕），0..1.2
  float spiral;    // ★2026-12-04 三版：瞳内白色蚊香（螺旋）= 晕。0/1
};
// ★★2026-12-04 与 pack0 同口径重标定：日常(CALM) 就是"微笑 + 轻腮红"，一眼开心。
//   ★旧版 CALM 的 mCurve 只有 0.45、blush 0.08 → 现场看就是"没表情"。
static const QFace QMOODS[7] = {
    /*OFF    */ {1.00f, 0.00f,  0.20f, 1.00f, 0.0f, 0.0f, 0.00f,  0.30f, 0.00f, 0.00f, 0.0f, 0.0f},
    /*CALM   */ {1.00f, 0.04f,  0.34f, 1.06f, 0.8f, 0.6f, 0.02f,  0.62f, 0.50f, 0.00f, 0.0f, 0.0f},  // ★日常 = 微笑
    /*FOCUS  */ {1.04f, 0.20f,  0.04f, 0.50f, 1.0f, 0.20f, 0.00f, -0.30f, 0.00f, 0.00f, 0.0f, 0.0f},  // 生气
    /*HAPPY  */ {1.00f, 0.00f,  0.64f, 1.08f, 0.5f, 0.60f, 0.10f,  0.95f, 0.95f, 0.00f, 0.0f, 0.0f},
    /*EXCITED*/ {1.06f, 0.00f, -0.08f, 1.20f, 1.0f, 1.60f, 0.90f,  0.80f, 1.00f, 0.00f, 0.0f, 0.0f},
    /*SLEEPY */ {0.95f, 0.52f,  0.00f, 0.95f, 0.3f, 0.10f, 0.00f, -0.45f, 0.00f, 0.30f, 0.0f, 0.0f},  // 难过（带泪）
    // ★★★晕（第三版，2026-12-04）—— 用户："眼镜珠子看不到了快 重新画一下"。
    //   ★旧版错在【把瞳孔缩到 0.38】：rpx = 0.58r×0.38 ≈ 0.22r ≈ 10px，
    //     在 428px 的屏上就是一颗小点，读成"眼睛空了"，不是"晕"。
    //   ★现在反过来：瞳孔【撑到最大】(pupilK 1.05)，珠子清清楚楚；
    //     "晕"交给**瞳内的白色蚊香（spiral）** + 波浪嘴。和"生气"（小瞳+撇嘴）一眼能分开。
    /*DIZZY  */ {1.00f, 0.00f,  0.00f, 1.05f, 0.5f, 0.00f, 0.26f, -0.05f, 0.00f, 0.00f, 1.0f, 1.0f},
};
static const uint16_t C_Q_SCLERA = eyeRGB(248, 252, 255);  // Q版眼白（更亮，卡通要通透）
static const uint16_t C_Q_RIM    = eyeRGB(96, 112, 138);   // 眼白内侧细边
static const uint16_t C_Q_PUPIL  = eyeRGB(14, 16, 24);     // 黑瞳（实心）
static const uint16_t C_Q_SPIRAL = eyeRGB(232, 244, 255);  // ★蚊香：瞳孔纯黑，必须近白才看得见
static const uint16_t C_Q_MOUTH  = eyeRGB(255, 96, 118);   // 嘴
static const uint16_t C_Q_TONGUE = eyeRGB(255, 150, 168);  // 口腔内侧
static const uint16_t C_Q_BLUSH  = eyeRGB(255, 150, 172);  // 腮红
static const uint16_t C_Q_TEAR   = eyeRGB(120, 205, 255);  // 泪滴
static const uint16_t C_Q_DARK   = eyeRGB(96, 26, 40);      // 口腔暗底（张嘴时先铺这层）

/* ==================== 表情包 ③：戴眼镜版（2026-12-04）====================
 * 用户口径："第三套表情包要带眼镜的"。原来的像素风整块废弃（"画得不好"）。
 * 和前两套的差别是【整张脸】：
 *   · 圆框银边眼镜（镜片+镜框+鼻梁+两条镜腿），眼睛缩到 44×30 待在玻璃后面
 *   · 虹膜换成**青绿色**（另两套是蓝 / 黑），加 45° 镜片反光斜带 —— 一眼是"AI 眼镜"不是"大眼球"
 *   · 有嘴（复用 Q 版的嘴渲染），但没有腮红（戴眼镜要"斯文"，腮红会显幼稚）
 * 五个表情（全工程统一：日常=开心 / 生气 / 惊喜 / 难过 / 晕）：
 *   开心 = CALM  扁眼压成月牙 + 上扬嘴角
 *   生气 = FOCUS 上下睑压成一条水平缝 + 小瞳 + 撇嘴（★和"难过"的区别：这里是【均匀压平】）
 *   惊喜 = EXCITED 大睁 + 大瞳 + 张嘴
 *   难过 = SLEEPY 上睑斜垂 + 眼下大泪滴 + 嘴角下垂
 *   晕   = DIZZY X 眼（★深青 X 画在白眼球上；白色 X 画白眼等于没画）
 */
struct GlassFace
{
  float aperture, lidDrop, squint, pupilK;   // 与 EyeParam 同义
  float mOpen, mCurve;                       // 嘴（同 QFace）
  float mWave;                               // 波浪嘴（苦/晕），0..1.2
  float tear;                                // 泪滴 0/1
  float xEye;                                // 1 = 瞳孔换成 X（晕）
};
static const GlassFace GMOODS[7] = {
    /*OFF    */ {1.00f, 0.00f,  0.00f, 1.00f, 0.00f,  0.30f, 0.0f, 0.00f, 0.0f},
    /*CALM   */ {1.00f, 0.02f,  0.62f, 0.82f, 0.05f,  0.72f, 0.0f, 0.00f, 0.0f},  // ★日常=开心
    /*FOCUS  */ {1.00f, 0.44f,  0.46f, 0.58f, 0.00f, -0.40f, 0.0f, 0.00f, 0.0f},  // 生气
    /*HAPPY  */ {1.00f, 0.00f,  0.70f, 0.84f, 0.10f,  0.90f, 0.0f, 0.00f, 0.0f},  // 更开心（合并到 CALM）
    /*EXCITED*/ {1.15f, 0.00f, -0.15f, 1.05f, 0.82f,  0.60f, 0.0f, 0.00f, 0.0f},  // 惊喜
    /*SLEEPY */ {0.95f, 0.62f, -0.06f, 0.90f, 0.00f, -0.52f, 0.0f, 1.00f, 0.0f},  // 难过
    // ★晕：X 眼 + 波浪嘴 —— 三套包统一用「X 眼 / 波浪嘴」这两个符号，用户不用重新认
    /*DIZZY  */ {1.00f, 0.20f,  0.00f, 0.00f, 0.22f, -0.05f, 1.0f, 0.00f, 1.0f},
};

static const uint16_t GL_C_LENS    = eyeRGB(10, 20, 36);     // 镜片玻璃底
static const uint16_t GL_C_LENS_HI = eyeRGB(16, 30, 52);     // 玻璃中间稍亮（曲面感）
static const uint16_t GL_C_FRAME   = eyeRGB(176, 196, 222);  // 银色镜框
static const uint16_t GL_C_FRAME_HL= eyeRGB(232, 244, 255);  // 镜框高光（上边/左边）
static const uint16_t GL_C_FRAME_IN= eyeRGB(108, 126, 150);  // 镜框内侧暗边（没这道边框就是一张贴纸）
static const uint16_t GL_C_REFL    = eyeRGB(216, 236, 255);  // 镜片反光
static const uint16_t GL_C_SCLERA  = eyeRGB(238, 246, 255);  // 眼白
static const uint16_t GL_C_BODY    = eyeRGB(72, 214, 200);   // 青绿虹膜
static const uint16_t GL_C_INNER   = eyeRGB(176, 252, 242);  // 虹膜内反光
static const uint16_t GL_C_RIM     = eyeRGB(16, 92, 100);    // 虹膜外圈（也是 X 眼的颜色）
static const uint16_t GL_C_PUPIL   = eyeRGB(6, 10, 16);      // 瞳孔
static const uint16_t GL_C_HL      = eyeRGB(255, 255, 255);  // 瞳孔高光（纯白，玻璃后面要够亮）
static const uint16_t GL_C_TEAR    = eyeRGB(120, 205, 255);  // 泪

// ---- 圆角矩形的有符号距离：<0 在内部，=0 在边上（方框镜片的全部判定都靠它）----
static inline float glSdBox(float dx, float dy, float hw, float hh, float r)
{
  const float qx = fabsf(dx) - (hw - r);
  const float qy = fabsf(dy) - (hh - r);
  const float ax = (qx > 0.0f) ? qx : 0.0f;
  const float ay = (qy > 0.0f) ? qy : 0.0f;
  const float mx = (qx > qy) ? qx : qy;
  const float mn = (mx < 0.0f) ? mx : 0.0f;
  return sqrtf(ax * ax + ay * ay) + mn - r;
}

// ---- 眼镜单眼：镜片 → 眼睛 → 泪 → 反光（反光最后，因为玻璃在最前面）----
//   逐行对齐 _preview_pack.py 的 render_glass_eye()，改一边必须改另一边。
static void eyesRenderGlass(uint16_t *buf, int boxX, int boxY, float cx, float cy,
                            const GlassFace &g, float gx, float gy, float apIn, float outSign)
{
  if (!buf) return;
  const float rx = GL_RX, ry = GL_RY;
  const float ap = eyeClamp(apIn, 0.0f, 1.2f);
  const float openAmt = (1.0f - ap) * 1.15f;
  const float lidDrop = eyeClamp(g.lidDrop, 0.0f, 0.75f);
  const float squint  = eyeClamp(g.squint, -0.2f, 0.85f);
  const float pupilK  = eyeClamp(g.pupilK, 0.0f, 1.6f);
  const bool  shut    = (ap < 0.02f);
  const bool  xEye    = (g.xEye >= 0.5f);
  const float tear    = eyeClamp(g.tear, 0.0f, 1.0f);
  const float tcx = cx + outSign * rx * 0.62f, tcy = cy + ry * 1.18f;

  // 超椭圆下半高按列预算一次（比逐像素 powf 省一半以上）
  float seArr[GL_BOX_W];
  for (int xx = 0; xx < GL_BOX_W; xx++)
  {
    const float ax = fabsf(((float)(boxX + xx) - cx) / rx);
    seArr[xx] = (ax >= 1.0f) ? 0.0f : powf(1.0f - powf(ax, GL_N), 1.0f / GL_N);
  }

  for (int yy = 0; yy < GL_BOX_H; yy++)
  {
    const int py = boxY + yy;
    const float dy = (float)py - cy;
    uint16_t *row = buf + (uint32_t)yy * GL_BOX_W;

    for (int xx = 0; xx < GL_BOX_W; xx++)
    {
      const int px = boxX + xx;
      const float dx = (float)px - cx;
      const float d2 = dx * dx + dy * dy;
      uint16_t c = 0;
      bool inLens = false;

      // ---- ⓪ 镜架（镜腿 / 鼻梁）在这只眼盒【内部】的那一段 ----
      //   ★★这是"动的时候镜腿闪烁"的正解，别再用 fillRect 去补盒内那一段：
      //   眼盒 blit 是"整块覆盖"（含大量纯黑），盒内那 16px 镜腿每帧先被刷黑、
      //   再被 fillRect 补回来 —— 两次 SPI 事务之间有可见的时间窗，运动时（每帧都重绘）
      //   就表现为"镜腿在闪"。现在盒内段跟着缓冲一起 blit，盒外段才用 fillRect，
      //   两块区域【不重叠】，任何一帧都不会出现"缺一段"的中间态。
      const bool frLeg = (fabsf(dy - (float)(GL_TEMP_Y - GL_CY)) <= GL_TEMP_H * 0.5f) &&
                         ((outSign < 0)
                            ? (dx >= -((float)GL_HW + GL_TEMP_DX) && dx <= -((float)GL_HW - 4.0f))
                            : (dx >=  ((float)GL_HW - 4.0f) && dx <=  ((float)GL_HW + GL_TEMP_DX)));
      const bool frBridge = (fabsf(dy - (float)(GL_BR_Y - GL_CY)) <= GL_BR_H * 0.5f) &&
                            ((outSign < 0) ? (dx >=  (float)GL_HW - 1.0f)
                                           : (dx <= -((float)GL_HW - 1.0f)));
      if (frLeg || frBridge) { row[xx] = GL_C_FRAME; continue; }

      // ---- ① 镜片玻璃 + ② 镜框（圆角矩形距离场，一次 sqrt 判三层）----
      const float sd = glSdBox(dx, dy, GL_HW, GL_HH, GL_RAD);
      if (sd <= -GL_FRAME)
      {
        // 玻璃：靠边深、中间稍亮 = 曲面感
        const float t = eyeClamp((-sd - GL_FRAME) / (GL_HW - GL_FRAME), 0.0f, 1.0f);
        c = eyeMix(GL_C_LENS_HI, GL_C_LENS, t * t);
        inLens = true;
      }
      else if (sd <= 0.0f)
      {
        // 框：内侧 2px 压暗（厚度感）；外侧 1/3 提亮 = 金属反光
        if (sd > -2.0f)
        {
          c = GL_C_FRAME_IN;
        }
        else
        {
          const bool hl = (sd > -GL_FRAME * 0.55f) &&
                          (((fabsf(dy) >= GL_HH - GL_FRAME - 1.0f) && (dy < 0.0f)) ||
                           ((fabsf(dx) >= GL_HW - GL_FRAME - 1.0f) && (dx < 0.0f)));
          c = hl ? GL_C_FRAME_HL : GL_C_FRAME;
        }
      }
      else
      {
        row[xx] = 0;
        continue;
      }

      // ---- ③ 眼睛（只在镜片里画）----
      if (inLens)
      {
        const float ex = dx / rx;
        const float ax = fabsf(ex);
        const float ey = dy / ry;
        if (shut)
        {
          if (ax <= 0.66f)
          {
            const float arc = 0.06f + 0.26f * ex * ex;
            const float dd = fabsf(ey - arc) * ry;
            if (dd <= 3.2f)
            {
              const float q = ax / 0.66f;
              c = eyeMix(c, C_ARC, eyeClamp((1.0f - dd / 3.2f) * 1.2f, 0.0f, 1.0f) * (1.0f - q * q * q));
            }
          }
        }
        else
        {
          const float se = seArr[xx];
          if (se > 0.0f && fabsf(ey) <= se)
          {
            const float w = 0.40f + 0.60f * (1.0f - ex * ex);
            const float upY = -se * (1.0f - lidDrop * w) + openAmt * se;
            const float loY = se * (1.0f - squint * w) - openAmt * se;
            float dEdge = (se - fabsf(ey)) * ry;
            const float e1 = (1.0f - ax) * rx;
            const float e2 = (ey - upY) * ry;
            const float e3 = (loY - ey) * ry;
            if (e1 < dEdge) dEdge = e1;
            if (e2 < dEdge) dEdge = e2;
            if (e3 < dEdge) dEdge = e3;
            if (dEdge > 0.0f)
            {
              const float alpha = eyeClamp(dEdge / 1.3f, 0.0f, 1.0f);
              const float halfOpen = (loY - upY) * 0.5f * ry;
              const float rpx = rx * 0.48f * eyeClamp(pupilK, 0.3f, 1.5f);
              float rpy = halfOpen * 0.92f;
              if (rpy > rpx) rpy = rpx;
              const float icy = cy + (upY + loY) * 0.5f * ry;
              const float ox = dx, oy = (float)py - icy;
              uint16_t ec = GL_C_SCLERA;
              if (xEye)
              {
                // 晕：两条粗 X。圆域内 |dx|-|dy| 近似 0 的两条带
                const float adiff = fabsf(fabsf(ox) - fabsf(oy));
                if (adiff < 2.8f && sqrtf(ox * ox + oy * oy) < rx * 0.82f) ec = GL_C_RIM;
              }
              else if (rpx > 0.5f && rpy > 0.5f)
              {
                const float u = ox / rpx, v = oy / rpy;
                const float rr = u * u + v * v;
                if (rr < 1.0f)
                {
                  const float t = eyeClamp(sqrtf(rr), 0.0f, 1.0f);
                  ec = eyeMix(GL_C_INNER, GL_C_BODY, t);
                  if (t > 0.84f) ec = eyeMix(GL_C_BODY, GL_C_RIM, eyeClamp((t - 0.84f) / 0.16f, 0.0f, 1.0f));
                  const float pr = rpx * 0.50f;
                  if (ox * ox + oy * oy < pr * pr) ec = GL_C_PUPIL;
                  const float hx = (float)px - (cx - rpx * 0.34f);
                  const float hy = (float)py - (icy - rpy * 0.42f);
                  if (hx * hx + hy * hy < (rpx * 0.28f) * (rpx * 0.28f)) ec = GL_C_HL;
                }
              }
              c = eyeMix(c, ec, alpha);
            }
          }
        }

        // ---- ④ 泪（只给"难过"）----
        //   ★半径 4.4px：第一版 2.6px 在 428×142 上就是个"青点"，现场只会说"没有泪"
        if (tear > 0.02f)
        {
          const float f1 = (dx - (tcx - cx)) * (dx - (tcx - cx)) + (dy - (tcy - cy)) * (dy - (tcy - cy));
          const float lx = dx - (tcx - cx), ly = dy - (tcy - cy) + 6.6f;
          const float f2 = (lx * lx) / (1.7f * 1.7f) + (ly * ly) / (4.8f * 4.8f);
          if (f1 < 4.4f * 4.4f || f2 < 1.0f)
            c = eyeMix(c, GL_C_TEAR, tear * 0.92f);
        }

        // ---- ⑤ 镜片反光：两条 45° 平行斜带，压在眼睛上面 ----
        {
          const float s = dx + dy;
          float ra = 0.0f;
          if (s >= -GL_HW * 1.05f && s <= -GL_HW * 0.58f) ra = 0.30f;
          else if (s >= -GL_HW * 0.50f && s <= -GL_HW * 0.40f) ra = 0.16f;
          if (ra > 0.0f && sd < -GL_FRAME - 1.0f) c = eyeMix(c, GL_C_REFL, ra);
        }
      }
      row[xx] = c;
    }
  }
}

// ---- 镜架：鼻梁 + 两条镜腿（跨两只眼，只能画在眼盒【之后】，否则被眼盒的整块 blit 盖掉）----
//   ★不用缓冲、只用 fillRect：这几条是纯色矩形，为它们再开一块 PSRAM 缓冲不值得；
//     代价是每帧多 5 次 SPI 事务（8.5fps 下可忽略）。★fillRect 自含 start/endWrite，不能外包。
static void eyesDrawGlassFrame()
{
  // ★★只画【眼盒之外】的那几段 —— 盒内的段由 eyesRenderGlass() 画进缓冲一起 blit。
  //   混在一起画就会闪（见 eyesRenderGlass 里 ⓪ 那段注释）。
  //   左盒 50..169、右盒 258..377；所以"盒外"就是 0..49 / 170..257 / 378..427。
  //
  // 鼻梁：170..257 这一段现在【连通了】—— 中间那条 60px 电压竖条已经删掉（电量挪到右上角），
  //   所以不用再分两段绕开它。这是删电压条顺带赚到的。
  eyeGfx->fillRect(GL_BOX0_X + GL_BOX_W, GL_BR_Y - GL_BR_H / 2,
                   GL_BOX1_X - (GL_BOX0_X + GL_BOX_W), GL_BR_H, GL_C_FRAME);
  // 镜腿盒外段：左 18..49、右 378..410（各 32px）
  for (int side = -1; side <= 1; side += 2)
  {
    const int cx   = (side < 0) ? GL_CX0 : GL_CX1;
    const int xIn  = cx + side * (GL_BOX_W / 2);          // 盒边界（左 50 / 右 378）
    const int xOut = cx + side * ((int)GL_HW + GL_TEMP_DX);
    const int x0 = (xIn < xOut) ? xIn : xOut;
    const int x1 = (xIn < xOut) ? xOut : xIn;
    eyeGfx->fillRect(x0, GL_TEMP_Y - GL_TEMP_H / 2, x1 - x0, GL_TEMP_H, GL_C_FRAME);
  }
}


//   outSign: -1 = 这只眼在脸的左半（腮红/泪滴往外侧 = 左），+1 = 右半
// ---- 快速极角（±π）----
//   ★蚊香必须"按角度分带"，最直白是 atan2f；但瞳孔里每帧上万像素，atan2f 太贵。
//   这里用经典多项式近似（误差 < 0.002 rad，画白带完全够用）。
//   ★只对【瞳孔内部】的像素调用，数量 ~2×2000，一帧只算一次（脏检测会跳过静止帧）。
static inline float eyeAtan2Fast(float y, float x)
{
  const float ax = fabsf(x), ay = fabsf(y);
  const float mx = (ax > ay) ? ax : ay;
  if (mx < 1e-6f) return 0.0f;
  const float mn = (ax > ay) ? ay : ax;
  const float a  = mn / mx;                                  // 0..1
  float r = 0.785398f * a - a * (a - 1.0f) * (0.2447f + 0.0663f * a);
  if (ay > ax) r = 1.570796f - r;
  if (x < 0.0f) r = 3.141593f - r;
  return (y < 0.0f) ? -r : r;
}

static void eyesRenderOneQ(uint16_t *buf, int boxX, int boxY, float cx, float cy,
                           float gx, float gy, float apIn, const QFace &q, float outSign)
{
  if (!buf) return;
  const float r = (float)Q_R;
  const float ap = eyeClamp(apIn, 0.0f, 1.06f);
  const float openAmt = (1.0f - ap) * 1.15f;
  const float lidDrop = eyeClamp(q.lidDrop, 0.0f, 0.62f);
  const bool  shut = (ap < 0.02f);

  // 腮红 / 泪滴的圆心（盒内，靠外侧）
  //   ★★2026-12-04 首版预览踩的坑：原来圆心 (0.66r,0.58r) 落在眼眶【里面】，
  //     椭圆被"眼睛内部不涂"的分支切掉大半，剩下的部分在眼球外缘贴出一圈暗红月牙 ——
  //     看起来像"眼睛旁边有块污渍"，不像腮红。现在圆心推到眼圆之外（距离 1.02r），
  //     椭圆整体落在眼下外侧，才是腮红该有的位置。
  //   ★再修一轮：腮红要落在【眼球下缘之外】才不会被切成月牙 —— 眼圆最低点是 cy+1.00r，
  //     所以圆心取 cy+0.95r、纵半轴 0.16r，椭圆顶正好与眼圆相切，形状完整。
  const float bx = cx + outSign * r * 0.55f, by = cy + r * 0.95f;
  const float rxB = r * 0.34f, ryB = r * 0.16f;
  const float tx = cx + outSign * r * 0.58f, ty = cy + r * 0.86f;
  const float rT = r * 0.20f;
  const float blushA = eyeClamp(q.blush, 0.0f, 1.0f) * 0.80f;
  const float tearA  = eyeClamp(q.tear, 0.0f, 1.0f);

  float seArr[Q_BOX_W];
  for (int xx = 0; xx < Q_BOX_W; xx++)
  {
    const float ex = ((float)(boxX + xx) - cx) / r;
    const float ax = fabsf(ex);
    seArr[xx] = (ax >= 1.0f) ? 0.0f : sqrtf(1.0f - ax * ax);   // ★正圆（经典包是超椭圆）
  }

  for (int yy = 0; yy < Q_BOX_H; yy++)
  {
    const float py = (float)(boxY + yy);
    const float ey = (py - cy) / r;
    uint16_t *row = buf + (uint32_t)yy * Q_BOX_W;

    for (int xx = 0; xx < Q_BOX_W; xx++)
    {
      const float px = (float)(boxX + xx);
      const float ex = (px - cx) / r;
      const float ax = fabsf(ex);

      // ---- 闭眼 / OFF：一条两端收细的弧 ----
      if (shut)
      {
        uint16_t c0 = 0;
        if (ax <= 0.62f)
        {
          const float arc = 0.02f + 0.30f * ex * ex;
          const float dd  = fabsf(ey - arc) * r;
          if (dd <= 3.4f)
          {
            const float q2 = ax / 0.62f;
            c0 = eyeMix(0, C_ARC,
                        eyeClamp((1.0f - dd / 3.4f) * 1.2f, 0.0f, 1.0f) * (1.0f - q2 * q2 * q2));
          }
        }
        row[xx] = c0;
        continue;
      }

      const float se = seArr[xx];
      const bool inside = (se > 0.0f) && (fabsf(ey) <= se);

      // 腮红：画在眼形【外面】的黑底上（眼眶里不涂，否则显脏）
      const float bd = (px - bx) * (px - bx) / (rxB * rxB) + (py - by) * (py - by) / (ryB * ryB);

      if (!inside)
      {
        float ba = 0.0f;
        if (blushA > 0.01f && bd < 1.0f)
        {
          ba = blushA * (1.0f - bd) * 1.5f;   // 中间浓、边缘淡
          if (ba > 1.0f) ba = 1.0f;
        }
        row[xx] = (ba > 0.0f) ? eyeMix(0, C_Q_BLUSH, ba) : 0;
        continue;
      }

      // ---- 形状：圆 ∩ 上睑 ∩ 下睑 ----
      const float w   = 0.38f + 0.62f * (1.0f - ex * ex);
      const float upY = -se * (1.0f - lidDrop * w) + openAmt * se;
      const float loY =  se * (1.0f - q.squint * w) - openAmt * se;

      float dEdge = (se - fabsf(ey)) * r;
      float t2 = (1.0f - ax) * r;
      if (t2 < dEdge) dEdge = t2;
      t2 = (ey - upY) * r; if (t2 < dEdge) dEdge = t2;
      t2 = (loY - ey) * r; if (t2 < dEdge) dEdge = t2;
      if (dEdge <= 0.0f) { row[xx] = 0; continue; }

      const float alpha = eyeClamp(dEdge / 1.3f, 0.0f, 1.0f);
      uint16_t c = C_Q_SCLERA;
      if (dEdge < 2.6f) c = eyeMix(C_Q_SCLERA, C_Q_RIM, eyeClamp((2.6f - dEdge) / 2.0f, 0.0f, 1.0f));

      // ---- 黑瞳：撑满开口的 0.86，卡通比例（眼白只留一圈）----
      const float halfOpen = (loY - upY) * 0.5f * r;
      const float rpx = r * 0.58f * eyeClamp(q.pupilK, 0.3f, 1.4f);
      float rpy = halfOpen * 0.88f * eyeClamp(q.pupilK, 0.3f, 1.4f);
      if (rpy > rpx) rpy = rpx;
      const float icx = cx + gx * r * 0.24f;
      const float icy = cy + (upY + loY) * 0.5f * r;
      const float dx = px - icx, dy = py - icy;
      if ((dx * dx) / (rpx * rpx) + (dy * dy) / (rpy * rpy) < 1.0f)
      {
        c = C_Q_PUPIL;
        // ★★晕：瞳内白色蚊香（螺旋）。归一化到瞳孔椭圆后按极坐标取 2.4 圈白带。
        //   带厚 = 0.34/2.4 ≈ 0.14 半径 ≈ 3.8px —— 再细远处看不见，再粗就糊成一片黑团。
        //   外端止于 0.90r：到 1.00r 时白带会和眼白连成一片，看着像"瞳孔裂了个口子"。
        if (q.spiral > 0.5f)
        {
          const float nx = dx / rpx, ny = dy / rpy;
          const float rr = sqrtf(nx * nx + ny * ny);
          if (rr > 0.15f && rr < 0.90f)
          {
            const float ss = rr * 2.4f - eyeAtan2Fast(ny, nx) * 0.15915494f;   // 1/(2π)
            if ((ss - floorf(ss)) < 0.34f) c = C_Q_SPIRAL;
          }
        }
        else
        {
          const float h1x = px - (icx - rpx * 0.32f), h1y = py - (icy - rpy * 0.36f);
          if (h1x * h1x + h1y * h1y < (r * 0.19f) * (r * 0.19f)) c = C_HL;
          const float h2x = px - (icx + rpx * 0.30f), h2y = py - (icy + rpy * 0.32f);
          if (h2x * h2x + h2y * h2y < (r * 0.085f) * (r * 0.085f)) c = C_HL;
        }
      }
      row[xx] = (alpha < 1.0f) ? eyeMix(0, c, alpha) : c;
    }
  }

  // ---- 泪滴：眼外角下方一颗水滴（圆头 + 上尖），直接写缓冲，越界跳过 ----
  if (tearA > 0.02f)
  {
    for (int yy = 0; yy < Q_BOX_H; yy++)
    {
      const float py = (float)(boxY + yy);
      uint16_t *row = buf + (uint32_t)yy * Q_BOX_W;
      for (int xx = 0; xx < Q_BOX_W; xx++)
      {
        const float px = (float)(boxX + xx);
        const float dxs = (px - tx) / rT;
        const float dy1 = (py - ty) / rT;
        const float dy2 = (py - (ty - rT * 1.9f)) / (rT * 0.85f);
        const float dx2 = (px - (tx + outSign * rT * 0.30f)) / (rT * 0.34f);
        const float d1 = dxs * dxs + dy1 * dy1;
        const float d2 = dx2 * dx2 + dy2 * dy2;
        if (d1 >= 1.0f && d2 >= 1.0f) continue;
        uint16_t base = row[xx];
        row[xx] = eyeMix(base, C_Q_TEAR, tearA * 0.92f);
      }
    }
  }
}

// ---- Q版嘴：由 mCurve(上下) + mOpen(张合) 两个量决定全部嘴型 ----
// ★2026-12-04 拆成"收参数"的版本：Q版和眼镜版共用同一张脸的下半部分（嘴），
//   只是各自传自己的 mOpen/mCurve。★别为眼镜版再抄一份嘴 —— 两份必然调歪一份。
static void eyesRenderMouth(uint16_t *buf, float mOpenIn, float mCurveIn, float mWaveIn)
{
  if (!buf) return;
  const float mx = (float)M_CX, my = (float)M_CY;
  const float halfW = 32.0f;
  const float open  = eyeClamp(mOpenIn, 0.0f, 1.0f);
  const float curve = eyeClamp(mCurveIn, -1.0f, 1.0f);
  // ★mWave：在基础弧度上叠一条正弦 = 波浪嘴（"苦/晕"的标准符号）。振幅 ±5px、2.2 个波。
  //   ★为什么要这个量：Q 版/眼镜版的"晕"原来只靠缩瞳 + 撇嘴，和"生气"几乎分不出来
  //     （用户："跟第二个差不多 没啥意思"）。波浪嘴是唯一让人一眼读出"难受/发晕"的嘴形。
  const float wave  = eyeClamp(mWaveIn, 0.0f, 1.2f);
  // ★基础厚度 2.2→4.6：太细的时候整张脸看起来"没有嘴"，只剩一条红线（首版预览的实况）。
  const float thick = 6.0f + 12.0f * open;     // 总张合高度

  for (int yy = 0; yy < M_BOX_H; yy++)
  {
    const float py = (float)(M_BOX_Y + yy);
    uint16_t *row = buf + (uint32_t)yy * M_BOX_W;
    for (int xx = 0; xx < M_BOX_W; xx++)
    {
      const float px = (float)(M_BOX_X + xx);
      const float u = (px - mx) / halfW;
      if (fabsf(u) > 1.0f) { row[xx] = 0; continue; }
      const float uu = u;
      // 屏幕 y 向下：curve>0 → 中间往下沉 = 微笑（U 形）；curve<0 → 中间上拱 = 撇嘴（∩ 形）
      const float arc = curve * (1.0f - uu * uu) * 12.0f
                      + wave * sinf(uu * 3.14159265f * 2.2f) * 5.0f;
      const float ctr = my + arc;
      const float top = ctr - thick * 0.35f;
      const float bot = ctr + thick * 0.65f;
      const float dIn = fminf(py - top, bot - py);
      if (dIn < 0.0f) { row[xx] = 0; continue; }
      const float a = eyeClamp(dIn / 1.3f, 0.0f, 1.0f) * eyeClamp((1.0f - fabsf(uu)) * 7.0f, 0.0f, 1.0f);
      uint16_t c = C_Q_MOUTH;
      if (open > 0.45f)
      {
        c = C_Q_DARK;                                      // 口腔：先铺暗底
        if (py - top < thick * 0.26f) c = C_HL;            // 上排牙
        else if (py - top > thick * 0.72f) c = C_Q_TONGUE; // 舌头
      }
      row[xx] = eyeMix(0, c, a);
    }
  }
}


/* ============================ 单眼渲染（赛璐璐 v4：大虹膜）============================ */
// ★★★2026-10-30 第四版。前三版"丑"的共同病根不是细节，是【比例】：
//   眼白占 90%、虹膜缩在中间一小团 → 不管怎么描边都像"白底上贴了个蓝片"。
//   卡通眼睛的真实比例是：**虹膜几乎撑满上下眼睑，眼白只在左右两侧留一条**。
//
//   本文件所有渲染都必须遵守的 5 条规则（改参数别破坏它们）：
//   ① 眼形 = 超椭圆(n=2.4) ∩ 上睑 ∩ 下睑。半高**按列预计算**，不做逐像素 powf。
//      用椭圆(尖角)两端会收成"柠檬形"，看起来像爬行动物；超椭圆是圆角矩形，最"卡通"。
//   ② 眼睑权重 w = 0.35 + 0.65(1-ex²)：中间压得最狠，两端仍保留 35%。
//      两端归零(旧式 w=1-ex²)会让眼睑在眼角脱离虹膜 → 漏出白色楔形缺口。
//   ③ 虹膜 = 横向 0.82RX 的椭圆，纵向 min(开口半高×1.02, 1.04×横向) → 永远压到眼睑下面，
//      眯眼时只会被裁掉上下边，不会从中间被切成两截。
//   ④ 黑底上**不画外轮廓**（画了看不见），只在眼白内侧 2.4px 描暗边收边 → 形状不发飘。
//   ⑤ 闭眼/关机 = 一条两端收细的短弧，**不画椭圆**（否则像"黑椭圆里拉了条线"）。
static void eyesRenderOne(uint16_t *buf, int boxX, int boxY, float cx, float cy,
                          float gx, float gy, float apIn, const EyeParam &p)
{
  if (!buf) return;   // ★缓冲区没分配成功（见 eyeBufAlloc）→ 直接跳过，绝不写空指针
  const float rx = (float)EYE_RX, ry = (float)EYE_RY;
  const float ap = eyeClamp(apIn, 0.0f, 1.06f);
  const float openAmt = (1.0f - ap) * 1.15f;   // ap=0 正好合拢，ap=0.5 是半闭（旧值 2.0 会在 ap=0.5 就全黑、眨眼只闪 1 帧）
  const float lidDrop = eyeClamp(p.lidDrop, 0.0f, 0.55f);
  const bool  shut = (ap < 0.02f);

  // ---- 按列预计算超椭圆半高 se(ex)：每帧每眼 148 次 powf，代价可忽略（逐像素算才是灾难）----
  float seArr[BOX_W];
  for (int xx = 0; xx < BOX_W; xx++)
  {
    const float ex = ((float)(boxX + xx) - cx) / rx;
    const float ax = fabsf(ex);
    seArr[xx] = (ax >= 1.0f) ? 0.0f
                             : powf(1.0f - powf(ax, EYE_SUPERN), 1.0f / EYE_SUPERN);
  }

  for (int yy = 0; yy < BOX_H; yy++)
  {
    const float py = (float)(boxY + yy);
    const float ey = (py - cy) / ry;
    uint16_t *row = buf + (uint32_t)yy * BOX_W;

    for (int xx = 0; xx < BOX_W; xx++)
    {
      const float px = (float)(boxX + xx);
      const float ex = (px - cx) / rx;
      const float ax = fabsf(ex);

      // ---------- 闭眼 / 关机：一条两端收细的短弧，其余纯黑 ----------
      if (shut)
      {
        if (ax > 0.66f) { row[xx] = 0; continue; }
        const float arc = 0.06f + 0.26f * ex * ex;
        const float dd  = fabsf(ey - arc) * ry;
        if (dd > 3.6f) { row[xx] = 0; continue; }
        const float q = ax / 0.66f;
        row[xx] = eyeMix(0, C_ARC,
                         eyeClamp((1.0f - dd / 3.6f) * 1.2f, 0.0f, 1.0f) * (1.0f - q * q * q));
        continue;
      }

      // ---------- 形状边界：超椭圆 ∩ 上睑 ∩ 下睑 ----------
      const float se = seArr[xx];
      if (se <= 0.0f || fabsf(ey) > se) { row[xx] = 0; continue; }

      const float w   = 0.35f + 0.65f * (1.0f - ex * ex);   // 眼睑权重：中间最狠、两端留 35%
      const float upY = -se * (1.0f - lidDrop * w) + openAmt * se;
      const float loY =  se * (1.0f - p.squint * w) - openAmt * se;

      float dEdge = (se - fabsf(ey)) * ry;                  // 到外轮廓的像素距离
      float t2 = (1.0f - ax) * rx;                          // 到左右端点（超椭圆两端接近竖直，近似即可）
      if (t2 < dEdge) dEdge = t2;
      t2 = (ey - upY) * ry;                                 // 到上睑
      if (t2 < dEdge) dEdge = t2;
      t2 = (loY - ey) * ry;                                 // 到下睑
      if (t2 < dEdge) dEdge = t2;
      if (dEdge <= 0.0f) { row[xx] = 0; continue; }         // 眼睑区 / 眼外 → 纯黑

      const float alpha = eyeClamp(dEdge / 1.3f, 0.0f, 1.0f);   // 1.3px 抗锯齿
      uint16_t c = C_SCLERA;
      if (dEdge < 2.4f) c = eyeMix(C_SCLERA, C_OUT, eyeClamp((2.4f - dEdge) / 1.8f, 0.0f, 1.0f));

      // ---------- 虹膜：撑满上下开口，只在左右留白 ----------
      const float halfOpen = (loY - upY) * 0.5f * ry;
      const float rIrisX = rx * 0.82f;
      float rIrisY = halfOpen * 1.02f;
      if (rIrisY > rIrisX * 1.04f) rIrisY = rIrisX * 1.04f;
      const float icx = cx + gx * rx * 0.24f;
      const float icy = cy + (upY + loY) * 0.5f * ry;
      const float dx = px - icx, dy = py - icy;
      const float n2 = (dx * dx) / (rIrisX * rIrisX) + (dy * dy) / (rIrisY * rIrisY);

      // ★★2026-12-04 晚：经典包的"晕"重画 —— 不画虹膜，整颗眼白上打一个深色 X。
      //   原来的做法是"瞳孔散大 1.30"，现场读不出"晕"（用户："第一个表情包的晕感觉画的不好 重新画"）。
      //   ★X 用【深藏青】画在【白眼】上：白画白等于没画（这个坑在眼镜版已经踩过一次）。
      if (p.xEye >= 0.5f)
      {
        if (fabsf(fabsf(dx) - fabsf(dy)) < 4.2f &&
            (dx * dx + dy * dy) < (rIrisX * 0.80f) * (rIrisX * 0.80f))
          c = C_DIZZY_X;
      }
      else if (n2 < 1.0f)
      {
        const float t = sqrtf(n2);
        c = C_BODY;                                                          // 主体
        if (t > 0.90f) c = C_RIM;                                            // 外圈细暗边
        if (dy > rIrisY * 0.28f && t > 0.52f && t < 0.88f) c = C_INNER;       // 下方内反光（月牙，不是环）

        const float pk = 0.40f * p.pupilK;
        const float qx = dx / (rIrisX * pk), qy = dy / (rIrisY * pk);
        if (qx * qx + qy * qy < 1.0f) c = C_PUPIL;                            // 瞳孔

        const float h1x = px - (icx - rIrisX * 0.40f), h1y = py - (icy - rIrisY * 0.44f);
        if (h1x * h1x + h1y * h1y < (rIrisX * 0.29f) * (rIrisX * 0.29f)) c = C_HL;
        const float h2x = px - (icx + rIrisX * 0.34f), h2y = py - (icy + rIrisY * 0.40f);
        if (h2x * h2x + h2y * h2y < (rIrisX * 0.13f) * (rIrisX * 0.13f)) c = C_HL;
      }
      row[xx] = (alpha < 1.0f) ? eyeMix(0, c, alpha) : c;
    }
  }
}

/* ============================ 动画状态 ============================ */
static float eyeGX = 0.0f, eyeGY = 0.0f;         // 注视（平滑后）
static float eyeTX = 0.0f, eyeTY = 0.0f;         // 注视目标
static uint32_t eyeNextGaze = 0;
static float eyePupil = 1.0f;                    // 瞳孔缩放（平滑后）
static uint32_t eyeNextPupil = 0;
static float eyeBlink = 1.0f;                    // 眨眼乘子 1=睁 0=闭
static uint8_t eyeBlinkSt = 0;
static uint32_t eyeBlinkMs = 0, eyeNextBlink = 0;
static EyeParam eyeCur;                          // 当前插值后的表情参数
static bool eyeParamInit = false;
static QFace eyeQCur;                            // Q版（表情包②）当前插值参数
static bool eyeQInit = false;
static GlassFace eyeGCur;                        // 戴眼镜版（表情包③）当前插值参数
static bool eyeGInit = false;
static float eyeDizzyPh = 0.0f;

// 上一帧真正画出去的样子（脏检测用：没变化就不重绘，省 core0 的 CPU 给 WiFi）
static float eyeLastGX = 9.0f, eyeLastGY = 9.0f, eyeLastAp = -1.0f, eyeLastPk = -1.0f;
static float eyeLastLid = -1.0f, eyeLastSq = -1.0f;
// Q版（表情包②）的脏检测量：嘴/腮红/泪滴 + 当前包号（0xFF = 还没画过）
static float eyeLastMO = -1.0f, eyeLastMC = 9.0f, eyeLastBL = -1.0f, eyeLastTE = -1.0f;
static float eyeLastXE = -1.0f;   // 眼镜版 X 眼（晕）
static float eyeLastWV = -1.0f;   // 波浪嘴（Q版/眼镜版共用）
static float eyeLastSP = -1.0f;   // ★Q版瞳内蚊香（晕）
static uint8_t eyeLastPack = 0xFF;

// 三套包的显示名（串口日志 + 网页回显共用一处，免得三处手抄写漏一套）
static inline const char *eyePackName()
{
  switch (eyePack)
  {
    case 1:  return "Q版卡通";
    case 2:  return "方框眼镜";
    default: return "经典大虹膜";
  }
}

// ★★2026-11-05 修：eyeForceMood 之前【只声明、没人读】→ 串口 `emood=` 是个死命令。
//   现在所有取表情的地方统一走这里，emood=0..6 能立刻强制覆盖机器人状态。
static inline uint8_t eyesEffMood()
{
  // ★睡脸优先于一切：睡下就是闭眼，不跟着走路/转向/摔倒变表情。
  //   放在 eyeForceMood 之前 —— 睡下时就算 emood= 还挂着，也只能看到闭眼。
  if (eyeSleepy) return (uint8_t)EYE_OFF;
  if (eyeForceMood >= 0 && eyeForceMood < 7)
  {
    // ★限时表情（语音"笑一个"）：到点自动交还状态机，否则机器人会一直板着脸
    if (eyeForceUntil == 0 || millis() < eyeForceUntil) return (uint8_t)eyeForceMood;
    eyeForceMood = -1;
    eyeForceUntil = 0;
  }
  return (eyeMood < 7) ? (uint8_t)eyeMood : (uint8_t)EYE_CALM;
}

/* ==================== 板载 WS2812：表情 → 灯色 ====================
 * 顺序和 MOODS[] 严格对齐（0..6）：OFF / CALM / FOCUS / HAPPY / EXCITED / SLEEPY / DIZZY
 *   ★配色原则：**色相就是情绪**，别用相近色（生气和难过都发红的话，一扭头就看不出区别了）。
 *   ★为什么 CALM 用青绿不用暖白：青绿是这台机器人的"品牌色"（眼镜版虹膜同色），
 *     日常待机时它就是"活着"的呼吸灯，暖白在电池供电机上又费电又像手电筒。
 *   ★为什么全是暗饱和色（S 高 V 低）：V 一高就在深色桌面上反光、晃眼，且费电。
 */
static const uint8_t EYE_LED_RGB[7][3] = {
    /*OFF    */ {0,   0,   0},     // 停机：灭
    /*CALM   */ {0,   70,  58},    // 开心(日常)：青绿（品牌色）
    /*FOCUS  */ {150, 16,  10},    // 生气：正红
    /*HAPPY  */ {150, 96,  0},     // 庆祝：琥珀金
    /*EXCITED*/ {120, 108, 150},   // 惊喜：冷白偏蓝（闪光的白）
    /*SLEEPY */ {8,   20,  120},   // 难过：深蓝
    /*DIZZY  */ {96,  16,  140},   // 晕：紫
};

static bool   eyeLedOn   = true;    // runtime 开关（串口 led0 / led1，不写 NVS）
static int8_t eyeLedMood = -1;      // 上次点亮的 mood，-1 = 还没点过

// ★★2026-12-04 晚：屏幕总开关（"退下"时黑屏省电）
//   ★硬件事实：这块屏的 BL 直接接 3V3，**没有可调的背光脚**，所以"关屏"只能是
//     画一帧纯黑 + 把灯珠灭掉（观感=黑屏，只剩极细微漏光）。别去追"关背光"了。
//   ★为什么用一个标志在 eyesTask 顶部 continue，而不是让调用方反复刷黑：
//     屏幕一旦黑下去，渲染任务还在按 8fps 画眼睛 → 立刻把黑屏覆盖回来，等于没关。
//   ★与灯珠开关是两个概念：eyeLedOn 是"用户要不要灯"，eyeScreenOff 是"整机睡下了"。
static bool   eyeScreenOff  = false;
static bool   eyeOffPainted = false;   // 黑屏那一帧画过了没（避免每秒重画）
static bool   eyeNeedFullRepaint = false;  // 从黑屏恢复 → 强制重画一次

static inline void eyesScreenOn(bool on)
{
  eyeScreenOff = !on;
  if (on)
  {
    eyeLedOn = true;             // ★黑屏时调过 eyesLedSet(false)，恢复必须一起开回来
    eyeOffPainted = false;
    eyeNeedFullRepaint = true;   // 黑屏期间脏检测全失效了，必须整帧重画
    eyeLedMood = -1;             // 灯珠按当前表情重新点一次
  }
}
static inline bool eyesScreenIsOff() { return eyeScreenOff; }

// 把 (r,g,b) 按 EYE_LED_PCT 压暗后推给灯珠
static void eyesLedWrite(uint8_t r, uint8_t g, uint8_t b)
{
#if EYE_LED_ENABLE
  // ★先按百分比缩放再 clamp：直接 clamp 会让"满档色"失真（红色 255→150 变暗红，不是变红）
  r = (uint8_t)((uint16_t)r * EYE_LED_PCT / 100u);
  g = (uint8_t)((uint16_t)g * EYE_LED_PCT / 100u);
  b = (uint8_t)((uint16_t)b * EYE_LED_PCT / 100u);
  rgbLedWrite(EYE_LED_PIN, r, g, b);
#else
  (void)r; (void)g; (void)b;
#endif
}

// 按 mood 点灯（m 越界一律当 CALM，和眼睛的兜底口径一致）
static void eyesLedApply(uint8_t m)
{
  if (!eyeLedOn) { eyesLedWrite(0, 0, 0); return; }
  const uint8_t k = (m < 7) ? m : (uint8_t)EYE_CALM;
  eyesLedWrite(EYE_LED_RGB[k][0], EYE_LED_RGB[k][1], EYE_LED_RGB[k][2]);
}

// 串口 led0/led1 用；返回新的开关状态
static bool eyesLedSet(bool on)
{
  eyeLedOn = on;
  if (!on) eyesLedWrite(0, 0, 0);
  else     eyeLedMood = -1;      // 强制下一次 tick 重新点成当前表情色
  return eyeLedOn;
}

static void eyesUpdateAnim(float dt)
{
  const uint32_t now = millis();
  const uint8_t m = eyesEffMood();
  const EyeParam &tgt = MOODS[m];

  // ---- 表情参数朝目标插值（τ≈110ms，切换不硬跳）----
  if (!eyeParamInit) { eyeCur = tgt; eyeParamInit = true; }
  const float kp = 1.0f - expf(-dt / 0.11f);
  eyeCur.aperture += (tgt.aperture - eyeCur.aperture) * kp;
  eyeCur.lidDrop  += (tgt.lidDrop  - eyeCur.lidDrop ) * kp;
  eyeCur.squint   += (tgt.squint   - eyeCur.squint  ) * kp;
  eyeCur.pupilK   += (tgt.pupilK   - eyeCur.pupilK  ) * kp;
  eyeCur.gazeK    += (tgt.gazeK    - eyeCur.gazeK   ) * kp;
  eyeCur.jit      += (tgt.jit      - eyeCur.jit     ) * kp;
  eyeCur.xEye     += (tgt.xEye     - eyeCur.xEye    ) * kp;

  // ---- Q版参数（表情包②）同步插值：两套包各自演进，切换时不打架 ----
  {
    const QFace &qt = QMOODS[m];
    if (!eyeQInit) { eyeQCur = qt; eyeQInit = true; }
    eyeQCur.aperture += (qt.aperture - eyeQCur.aperture) * kp;
    eyeQCur.lidDrop  += (qt.lidDrop  - eyeQCur.lidDrop ) * kp;
    eyeQCur.squint   += (qt.squint   - eyeQCur.squint  ) * kp;
    eyeQCur.pupilK   += (qt.pupilK   - eyeQCur.pupilK  ) * kp;
    eyeQCur.gazeK    += (qt.gazeK    - eyeQCur.gazeK   ) * kp;
    eyeQCur.jit      += (qt.jit      - eyeQCur.jit     ) * kp;
    eyeQCur.mOpen    += (qt.mOpen    - eyeQCur.mOpen   ) * kp;
    eyeQCur.mCurve   += (qt.mCurve   - eyeQCur.mCurve  ) * kp;
    eyeQCur.blush    += (qt.blush    - eyeQCur.blush   ) * kp;
    eyeQCur.tear     += (qt.tear     - eyeQCur.tear    ) * kp;
    eyeQCur.mWave    += (qt.mWave    - eyeQCur.mWave   ) * kp;
    eyeQCur.spiral   += (qt.spiral   - eyeQCur.spiral  ) * kp;
  }

  // ---- 戴眼镜版（表情包③）同样各走各的：三套包并行演进，切换时不打架 ----
  {
    const GlassFace &gt = GMOODS[m];
    if (!eyeGInit) { eyeGCur = gt; eyeGInit = true; }
    eyeGCur.aperture += (gt.aperture - eyeGCur.aperture) * kp;
    eyeGCur.lidDrop  += (gt.lidDrop  - eyeGCur.lidDrop ) * kp;
    eyeGCur.squint   += (gt.squint   - eyeGCur.squint  ) * kp;
    eyeGCur.pupilK   += (gt.pupilK   - eyeGCur.pupilK  ) * kp;
    eyeGCur.mOpen    += (gt.mOpen    - eyeGCur.mOpen   ) * kp;
    eyeGCur.mCurve   += (gt.mCurve   - eyeGCur.mCurve  ) * kp;
    eyeGCur.tear     += (gt.tear     - eyeGCur.tear    ) * kp;
    eyeGCur.mWave    += (gt.mWave    - eyeGCur.mWave   ) * kp;
    eyeGCur.xEye     += (gt.xEye     - eyeGCur.xEye    ) * kp;
  }

  // ---- 注视 ----
  if (m == EYE_DIZZY)
  {
    // 摔倒：视线慢慢画圈（"眼冒金星"）
    eyeDizzyPh += dt * 2.2f;
    if (eyeDizzyPh > 6.2831853f) eyeDizzyPh -= 6.2831853f;
    eyeTX = cosf(eyeDizzyPh) * 0.62f;
    eyeTY = sinf(eyeDizzyPh) * 0.45f;
  }
  else if (m == EYE_FOCUS || m == EYE_EXCITED)
  {
    // 在走/在转向：看行进方向（主程序给）
    eyeTX = eyeClamp(eyeLookX, -1.0f, 1.0f);
    eyeTY = eyeClamp(eyeLookY, -1.0f, 1.0f);
  }
  else if (m == EYE_OFF)
  {
    eyeTX = eyeTY = 0.0f;
  }
  else
  {
    // 待机/开心/困：随机游移（20% 直视观众，最有神）
    if (now >= eyeNextGaze)
    {
      const int r = random(100);
      if (r < 20) { eyeTX = 0.0f; eyeTY = 0.0f; }
      else
      {
        const float mag = (r < 45) ? (float)random(55, 100) / 100.0f
                                   : (float)random(8, 40) / 100.0f;
        const float ang = (float)random(6284) / 1000.0f;
        eyeTX = cosf(ang) * mag;
        eyeTY = sinf(ang) * mag * 0.75f;
      }
      eyeNextGaze = now + (uint32_t)random(500, 2600);
    }
  }
  // 生理眼震微颤
  if (eyeCur.jit > 0.001f)
  {
    eyeTX += (float)(random(201) - 100) * 0.00003f * eyeCur.jit;
    eyeTY += (float)(random(201) - 100) * 0.000026f * eyeCur.jit;
  }
  eyeTX = eyeClamp(eyeTX, -1.0f, 1.0f);
  eyeTY = eyeClamp(eyeTY, -1.0f, 1.0f);
  const float kg = 1.0f - expf(-dt / 0.085f);
  eyeGX += (eyeTX - eyeGX) * kg;
  eyeGY += (eyeTY - eyeGY) * kg;

  // ---- 瞳孔随机缓变 ----
  if (now >= eyeNextPupil)
  {
    eyePupil = 0.82f + (float)random(40) / 100.0f;
    eyeNextPupil = now + (uint32_t)random(700, 2800);
  }

  // ---- 眨眼状态机：闭 70ms / 停 15ms / 开 110ms；12% 概率连眨两下 ----
  //   ★只在"睁着眼"的表情下眨：OFF/SLEEPY/DIZZY 不眨
  const bool canBlink = (m != EYE_OFF && m != EYE_SLEEPY && m != EYE_DIZZY);
  switch (eyeBlinkSt)
  {
    case 0:
      eyeBlink = 1.0f;
      if (canBlink && now >= eyeNextBlink) { eyeBlinkSt = 1; eyeBlinkMs = now; }
      break;
    case 1:
    {
      const float t = (float)(now - eyeBlinkMs) / 70.0f;
      eyeBlink = 1.0f - t;
      if (eyeBlink < 0.0f) eyeBlink = 0.0f;
      if (t >= 1.0f) { eyeBlink = 0.0f; eyeBlinkSt = 2; eyeBlinkMs = now; }
      break;
    }
    case 2:
      if (now - eyeBlinkMs >= 15) { eyeBlinkSt = 3; eyeBlinkMs = now; }
      break;
    default:
    {
      const float t = (float)(now - eyeBlinkMs) / 110.0f;
      eyeBlink = t;
      if (t >= 1.0f)
      {
        eyeBlink = 1.0f;
        eyeBlinkSt = 0;
        eyeNextBlink = now + ((random(100) < 12) ? 260 : (uint32_t)random(2200, 6800));
      }
      break;
    }
  }
}

/* ============================ blit / 背景 ============================ */
// 局部 blit：盒可轻微超出屏幕，自动裁剪；窗口只设一次，之后按行连续推
// ★9.54 stride：源缓冲的行距（默认=bw）。要推"整帧缓冲里的一竖条"时传真实行距
//   （如 eyesBlit(268,0,160,SH, fb+268, SW)），否则行地址会算错。
static void eyesBlit(int bx, int by, int bw, int bh, uint16_t *buf, int stride = 0)
{
  if (!buf) return;
  if (stride <= 0) stride = bw;
  int sx = 0, sy = 0, x = bx, y = by, w = bw, h = bh;
  if (x < 0) { sx = -x; w += x; x = 0; }
  if (y < 0) { sy = -y; h += y; y = 0; }
  if (x + w > SW) w = SW - x;
  if (y + h > SH) h = SH - y;
  if (w <= 0 || h <= 0) return;
  // ★2026-12-04 buf 可能住在 PSRAM，而 S3 的 SPI GDMA 访问外部 RAM 受对齐/缓存一致性限制。
  //   不赌 —— 逐行拷进内部 RAM 再发（每行 ≤856B，8.5fps 下可忽略）。
  static uint16_t rowBuf[SW];
  eyeGfx->startWrite();
  eyeGfx->writeAddrWindow((int16_t)x, (int16_t)y, (uint16_t)w, (uint16_t)h);
  for (int r = 0; r < h; r++)
  {
    uint16_t *row = buf + (uint32_t)(sy + r) * (uint32_t)stride + (uint32_t)sx;
    memcpy(rowBuf, row, (size_t)w * 2u);
    eyeBus->writePixels(rowBuf, (uint32_t)w);
  }
  eyeGfx->endWrite();
}

// ★★2026-12-04：电量缓存的"上一帧值"。**必须在 eyesPaintBg 之前声明** —— 整屏刷黑后
//   由 eyesPaintBg 把它置成哨兵值，强制下一帧重画（见那里的注释，这是"电量突然不见了"的正解）。
static int16_t battLastPct = -32768;   // -32768 = 保证下一帧必画

static void eyesPaintBg()
{
  eyeGfx->fillScreen(0);   // ★纯黑：赛璐璐要最大对比（也顺带省电）
  // ★★2026-12-04【"切完表情包电量就不见了"的正解】：fillScreen 把右上角一起刷黑了，
  //   但 eyesDrawBatt() 里的"没变就跳过"缓存还记着旧值 → 它认为不用画 → 那块永远是黑的。
  //   这里是所有整屏重画（切表情包 / 退出字幕页 / 自检结束 / IP 页结束）的**唯一入口**，
  //   在源头把缓存打回哨兵值，比在每个调用点补一句 battLastPct=-32768 靠谱得多。
  battLastPct = -32768;
}

/* ★★2026-12-18（README 9.44）：三连"整屏重画 + 眼睑缓存哨兵"收敛成一个函数。
 *   之前在 eyesTask 里有 7 处逐字重复（改一处漏六处的温床）；电池哨兵由
 *   eyesPaintBg 内部统一打，这里不再重复 —— 调用点需要重置电池显示时什么都不用加。 */
static void eyesRepaintFace()
{
  eyesPaintBg();
  eyeLastAp = -1.0f;
}

/* ---- 开机 splash：MakerBaby logo 居中 3 秒（2026-12-04 替换掉三色闪）----
 * ★为什么逐行 memcpy 再 writePixels，而不是 draw16bitRGBBitmap：
 *   后者在 Arduino_GFX 里对非整屏位图常常退化成"逐像素 writePixel"，
 *   每个像素都要重设一次地址窗口 —— 28k 像素会把开机拖到好几秒。
 *   这里照抄 eyesBlit() 已经验证过的写法：窗口只设一次，之后按行连续推。
 * ★数组在 flash（const），S3 的 SPI GDMA 不能直接读 flash，所以必须先 memcpy 到内部 RAM。
 * ★这笔 splash 发生在 eyesTask 创建【之前】，此刻没有第二个任务碰 SPI，不会和渲染抢总线。
 */
static void eyesSplashLogo()
{
  if (!eyeGfx || !eyeBus) return;
  const int x = (SW - LOGO_MB_W) / 2;
  const int y = (SH - LOGO_MB_H) / 2;
  static uint16_t rowBuf[LOGO_MB_W];
  eyeGfx->fillScreen(0);   // 先铺黑：logo 边角是抗锯齿的半透明过渡，底必须是黑
  eyeGfx->startWrite();
  eyeGfx->writeAddrWindow((int16_t)x, (int16_t)y, (uint16_t)LOGO_MB_W, (uint16_t)LOGO_MB_H);
  for (int r = 0; r < LOGO_MB_H; r++)
  {
    memcpy(rowBuf, LOGO_MB_PIX + (uint32_t)r * LOGO_MB_W, (size_t)LOGO_MB_W * 2u);
    eyeBus->writePixels(rowBuf, (uint32_t)LOGO_MB_W);
  }
  eyeGfx->endWrite();
  delay(3000);             // ★3 秒（用户口径 2026-12-04：先要 2 秒，随后改成"维持3秒钟"）
}

// ★屏幕自检（串口 `scr=0..4`）：全屏刷纯色并保持 4 秒，把"屏通不通"和"眼睛画没画"一刀切开。
//   ★★2026-11-05 改成"只递票、不碰 SPI"：串口命令跑在 core1 的 400Hz 控制环里，
//     眼睛渲染跑在 core0，两个核同时发 SPI 事务会互相踩（CS 接地，库没有互斥）。
//     所以所有刷屏动作一律交给 eyesTask 在 core0 执行，这里只留 volatile 标志。
static volatile uint8_t  eyeTestIdx    = 0xFF;  // 0xFF=无待办；0..4=请求刷红/绿/蓝/白/黑
static volatile uint32_t eyeHoldUntil  = 0;     // 保持纯色的截止时间
static volatile bool     eyeTestActive = false; // 结束后是否要恢复背景
static volatile bool     eyeOnChanged  = false; // `eyes` 命令改了开关，需要重铺背景

/* ---------------- WiFi IP 提示（连上网络后显示 5 秒） ----------------
 *   ★2026-12-03：机器人从 AP 模式改成 STA 上网后，地址由路由器分配、经常变。
 *     所以开机连上网络后，必须把 IP 打在屏幕上，让人能抄下来去浏览器访问。
 *   实现方式：只递票（volatile 文本 + 截止时间），真正画字在 eyesTask(core0) 里做，
 *     和电压显示同一套路 —— 绝不在别的核上碰 SPI。
 *   画法：整屏黑底 + 居中大号 IP + 下面一行小字标签，5 秒后自动恢复眼睛。
 */
static volatile char     eyeIpText[20] = {0};
static volatile uint32_t eyeIpUntil = 0;
static bool              eyeIpDrawn = false;

/* ★固件版本号：开机 IP 页第二行显示 + 串口 banner。
 *   为什么必须有：2026-12-22 用户烧录了中间版本却无法确认——"我肯定烧了啊"和
 *   网关以为固件没烧互相扯皮。有了版本号，开机看一眼屏幕/串口就没有歧义。 */
#ifndef FW_VER
#define FW_VER  "v7.1k 2026-12-25"
#endif

void eyesShowIp(const char* ip, uint32_t ms)
{
  if (!ip) return;
  char tmp[20];
  strncpy(tmp, ip, sizeof(tmp) - 1);
  tmp[sizeof(tmp) - 1] = 0;
  strncpy((char*)eyeIpText, tmp, sizeof(eyeIpText) - 1);
  ((char*)eyeIpText)[sizeof(eyeIpText) - 1] = 0;
  eyeIpUntil = millis() + ms;
}

/* ---------------- 电量显示（右上角小字，2026-12-04 改） ----------------
 *   ★原来是在中间 184..243 竖一条 60px 宽的"7.9V + L7.0 + 83%"三行大字。
 *    用户：「不要这样子了 在右上角显示 100% 小一点的字就可以」。
 *   ★为什么挪到右上角：① 中间那块要留给眼镜的鼻梁（连通画才像眼镜）；
 *     ② 电量是"偶尔瞟一眼"的信息，不该占据视线中心（眼睛才是主体）。
 *   ★为什么放 392..427：经典包右眼盒 244..391，三套包里最宽 —— 392 之后【永远】不会被 blit 覆盖，
 *     所以这块不需要任何互斥，也不会闪（这是它比中间竖条更省事的地方）。
 */
static void eyesDrawBatt()
{
  const int16_t p = (int16_t)eyeBattPct;
  if (p < 0) return;                   // 还没采到电量 → 不画（避免开机闪一个 0%）
  if (p == battLastPct) return;        // 没变就跳过（省 SPI）
  battLastPct = p;

  char pb[8];
  snprintf(pb, sizeof(pb), "%d%%", (int)p);
  const int len = (int)strlen(pb);

  eyeGfx->fillRect(BATT_X, 0, SW - BATT_X, BATT_H, 0x0000);  // ★fillRect 自含 start/endWrite，不能外包（ESP32SPI 非递归锁会死锁）
  eyeGfx->setTextSize(1);              // size1 = 6×8px/字："100%" 占 24px，塞进 36px 绰绰有余
  // 低电量(<20%)红色警戒，中段黄色，正常绿色
  eyeGfx->setTextColor(p <= 20 ? eyeRGB(255, 90, 90)
                     : (p <= 45 ? eyeRGB(255, 200, 80) : eyeRGB(90, 220, 130)));
  eyeGfx->setCursor(SW - 3 - len * 6, 2);
  eyeGfx->print(pb);
}

/* ==================== 整屏模式 ①：尺子（2026-12-05）====================
 * 比例来自用户给的物理事实：428px 屏宽 = 65mm 显示区域 → 1mm = 6.5846px。
 *   ★为什么不按"每 mm 6px"取整：那样 65mm 只走到 390px，右边短 38px，
 *     拿它量东西会偏 6mm。**尺子唯一的硬指标就是比例对**，所以每个刻度都用
 *     mm×428/65 四舍五入反算像素（整数运算，core0 上不引入浮点）。
 *   ★刻度画到 65mm 为止：最右那一格贴着边框，所以像素停在 SW-2，不越界。
 * 图例：1mm 短刻度 / 5mm 中刻度 / 10mm 长刻度 + 数字。
 */
static void eyesDrawRuler()
{
  const uint16_t C_PAPER = eyeRGB(233, 229, 216);   // 象牙白：纯白在 LCD 上刺眼，也不像"尺"
  const uint16_t C_INK   = eyeRGB(26, 28, 36);
  const uint16_t C_MID   = eyeRGB(64, 68, 80);
  const uint16_t C_ACC   = eyeRGB(190, 52, 52);     // 0 点用红：一眼找到起点

  eyeGfx->fillRect(0, 0, SW, SH, C_PAPER);

  const int16_t yBase = 126;                        // 刻度基线：所有刻度从这里往上长
  eyeGfx->fillRect(0, yBase, SW, 3, C_INK);          // 基线 3px，就是"尺子的边缘"

  for (int mm = 0; mm <= 65; mm++)
  {
    // px = round(mm × 428 / 65)：整数四舍五入，别用浮点
    int px = (mm * SW * 2 + 65) / 130;
    // ★65mm 的精确位置是 x=428，也就是**屏幕右边缘之外**。因为"比例 1:1"是尺子的
    //   硬指标（缩短 2px 换留白会让全程偏 0.15mm，量小的东西就废了），
    //   所以这里把它夹到最后一列 427：物体贴到屏幕边缘就是 65mm，物理上正好。
    //   fillRect 自己会裁掉超出 428 的那 1px，不会越界写。
    if (px > SW - 1) px = SW - 1;
    const bool ten  = (mm % 10 == 0);
    const bool five = (mm % 5 == 0);
    // ★刻度做长（10mm 到 88px）：这块屏 142px 高，如果只画 30px 的短刻度，
    //   上半屏会空出一大片，看着像"没画完"。长刻度拉到接近顶部，比例也更像工程尺。
    const int  len  = ten ? 84 : (five ? 38 : 17);
    eyeGfx->fillRect(px, yBase - len, ten ? 2 : 1, len, ten ? C_INK : C_MID);
    if (ten && mm > 0 && mm < 65)
    {
      char b[4]; snprintf(b, sizeof(b), "%d", mm);
      eyeGfx->setTextSize(2);                       // size2 = 12×16px/字
      eyeGfx->setTextColor(C_INK);
      eyeGfx->setCursor((int16_t)(px - 12), 6);     // 数字骑在长刻度顶端上方
      eyeGfx->print(b);
    }
  }
  // 0 点：红色粗竖 + 红方块。数字 0 贴着左边缘会被裁，用图形代替更好认
  eyeGfx->fillRect(0, yBase - 84, 3, 84, C_ACC);
  eyeGfx->fillRect(0, yBase - 95, 8, 9, C_ACC);

  eyeGfx->setTextSize(1);
  eyeGfx->setTextColor(C_INK);
  eyeGfx->setCursor(6, yBase + 4);
  eyeGfx->print("0");
  eyeGfx->setCursor(SW - 20, yBase + 4);
  eyeGfx->print("65");
  eyeGfx->setTextColor(C_MID);
  eyeGfx->setCursor((int16_t)(SW / 2 - 66), yBase + 4);
  eyeGfx->print("1mm scale   428px = 65mm");
}

/* ==================== 整屏模式 ②：水平尺（2026-12-05）====================
 * 画法：屏幕被一条**代表真实水平面**的线分成上下两半、两种颜色；
 *       线越斜 = 被测面越不水平；线穿过左右两个"目标窗"正中 = 完全水平。
 *   ★为什么用"上下两区"而不是"气泡跑来跑去"：这块屏 428×142 太扁，
 *     气泡池只能做得很小，远看根本分辨不出 1°；而一条横贯全屏的分界线，
 *     倾斜 1° 时两端就有 7.5px 的高差 —— 眼睛对这种错位极其敏感。
 *   ★性能：逐列两段填充 ≈ 428 次 writeFastVLine，包在一次 startWrite/endWrite 里。
 *     **这里绝不能调 fillRect** —— 它自带 start/endWrite，外面再包一层会踩
 *     ESP32SPI 的非递归互斥锁，直接死锁（这个坑在电量图标那里已经栽过）。
 *   ★节流：只有角度变化 >0.3° 才重画（见 eyesTask），静止时几乎不占 SPI。
 */
static void eyesDrawLevel()
{
  const bool  ok  = eyeLevelValid;
  const float deg = ok ? eyeLevelDeg : 0.0f;
  const float a   = fabsf(deg);

  uint16_t cUp, cDn, cLine;
  if (!ok)           { cUp = eyeRGB(34, 38, 48);  cDn = eyeRGB(18, 20, 26); cLine = eyeRGB(120, 132, 152); }
  else if (a <= 0.6f){ cUp = eyeRGB(24, 118, 84); cDn = eyeRGB(10, 56, 42); cLine = eyeRGB(96, 240, 166); }
  else if (a <= 3.0f){ cUp = eyeRGB(122,106, 22); cDn = eyeRGB(56, 48, 12); cLine = eyeRGB(242, 216, 92); }
  else if (a <= 8.0f){ cUp = eyeRGB(132, 66, 16); cDn = eyeRGB(60, 30, 10); cLine = eyeRGB(255, 162, 72); }
  else               { cUp = eyeRGB(130, 28, 28); cDn = eyeRGB(58, 14, 14); cLine = eyeRGB(255, 98, 98); }

  /* ★★★2026-12-05 改：分界线**不再绕中心倾斜**，改成液面整体**上下平移**。
   *   旧画法 `y1 = cy + (x-cx)*t` 画的是一条随角度旋转的斜线 —— 那是"看水平线方向"的视角，
   *   而用户原话是「画出上下两个区域，不同颜色」= 一条横线上下走、上方一个色块下方另一个色块。
   *   ★这样改之后画面语义和 levelUpdate() 的公式严格一致：
   *     线沿【短边】方向移动 ↔ 角度用【短边】分量算。旧版这两件事是错开的。
   *   ★量程 ±10.5°：K=300 → tan(10.5°)×300 ≈ 55px = 半屏。
   *     灵敏度 1° ≈ 5.2px，比"±20° 摊开"（1°=2.6px）清楚一倍；10° 以上贴边，靠数字和配色读。
   *     水平尺日常就是看"是不是真的平了"，10° 外贴边无所谓，反而更容易看出"差远了"。
   */
  const float cx = SW * 0.5f, cy = SH * 0.5f;
  const float LEVEL_K = 300.0f;
  float d = deg;
  if (d >  15.0f) d =  15.0f;             // 防 tan 爆（atan2 最多给 ±90）
  if (d < -15.0f) d = -15.0f;
  int yl = (int)(cy + tanf(d * 0.017453293f) * LEVEL_K + 0.5f);
  if (yl < 5)         yl = 5;             // 别贴死屏边，留一点让"已经到底了"看得出来
  if (yl > SH - 5)    yl = SH - 5;

  eyeGfx->fillRect(0, 0, SW, SH, cDn);                 // 下区铺满
  eyeGfx->fillRect(0, 0, SW, (int16_t)yl, cUp);        // 上区
  eyeGfx->fillRect(0, (int16_t)yl - 1, SW, 3, cLine);  // 液面线（3px，够粗才看得见）

  // 屏幕中轴虚线 = "屏幕自己的水平"。和液面一比，差多少一目了然
  for (int16_t x = 0; x < SW; x += 16)
    eyeGfx->fillRect(x, (int16_t)cy - 1, 7, 1, ok ? eyeRGB(12, 14, 18) : eyeRGB(70, 74, 86));

  // 左右两个"水平目标窗"：液面正好穿过中缝 = 完全水平（比看数字快）
  for (int k = 0; k < 2; k++)
  {
    const int16_t x0 = k ? (int16_t)(SW - 30) : (int16_t)6;
    eyeGfx->drawRect(x0, (int16_t)cy - 15, 24, 30, cLine);
    eyeGfx->fillRect((int16_t)(x0 - 3), (int16_t)cy, 30, 2, cLine);
  }

  // 读数：黑底大数字（+ / − 直接告诉你哪边高）。★最后画，压在液面上不被盖
  char b[12];
  if (!ok) snprintf(b, sizeof(b), "--");
  else if (fabsf(deg) < 0.05f) snprintf(b, sizeof(b), "0.0");   // 别显示成 +0.0 / -0.0
  else     snprintf(b, sizeof(b), "%+.1f", deg);
  const int     n  = (int)strlen(b);
  const int16_t bw = (int16_t)(n * 18 + 16);
  eyeGfx->fillRect((int16_t)(SW / 2 - bw / 2), 3, bw, 26, 0x0000);
  eyeGfx->setTextSize(3);                            // size3 = 18×24px/字
  eyeGfx->setTextColor(cLine);
  eyeGfx->setCursor((int16_t)(SW / 2 - n * 9), 4);
  eyeGfx->print(b);
  if (!ok)
  {
    eyeGfx->setTextSize(1);
    eyeGfx->setTextColor(eyeRGB(200, 206, 220));
    eyeGfx->setCursor((int16_t)(SW / 2 - 30), 32);
    eyeGfx->print("PLEASE FLAT");                    // 屏太竖，读数没有物理意义
  }
}

/* ==================== 整屏模式 ③：水缸计时器（2026-12-26 四修：沙→水）====================
 * 用户口径（最新）：「模拟水的那种感觉……水碰到边缘不就会激起水花么；不要那条竖线了，
 *   现在不是沙漏了，没有沙子的概念，就是水；把效果再炫酷，现在真的有点丑陋了」。
 * ★玩法：说「倒计时 X 分钟」→ **立即开算**；水位随时间上涨（eyeHgRemainMs 权威驱动，
 *   装满 = 时间到）；晃动机身 → 液面弹簧-阻尼晃荡 + 双向行波；**水拍到缸壁 → 溅起水珠**
 *   （拍壁检测：壁处液面上升速度超阈值 → 朝缸内喷水珠 + 激发行波 + 液面反弹）；
 *   剧烈晃动时浪尖还会甩出水花、水下冒气泡。倒沙竖线已删（没有沙的概念了）。
 * ★★★消闪：整帧画进 RAM 缓冲（121KB）→ eyesBlit 一次推屏；缸区/文字区**分区推屏**
 *   （9.54）——缸区每帧推，文字区只在秒/状态变化时推底+print（修"整秒才闪现"BUG）。
 * ★9.54 自动退场：到点展示 4 秒后固件自己切回表情页（hgDoneAt，见 .ino）。
 * ★状态：eyeHgState 0=off / 2=running / 3=done；eyeHgRollDeg = 晃动输入
 *   （hgflip 镜像在固件 hourglassUpdate() 里统一翻，这里只管画）。
 */
static uint16_t *hgFB = nullptr;      // 整帧缓冲（惰性分配一次）
static bool      hgFBTried = false;

static void hgFBAlloc()
{
  if (hgFB || hgFBTried) return;
  hgFBTried = true;
  const uint32_t bytes = (uint32_t)SW * SH * 2u;
  hgFB = (uint16_t *)ps_malloc(bytes);                     // ★OPI PSRAM 8MB，优先
  if (!hgFB) hgFB = (uint16_t *)heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

/* 缓冲填充矩形（自动裁剪）—— 只在 hgFB 上画，绝不直接碰 eyeGfx */
static inline void hgFill(uint16_t *fb, int x, int y, int w, int h, uint16_t c)
{
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > SW) w = SW - x;
  if (y + h > SH) h = SH - y;
  for (int r = 0; r < h; r++) {
    uint16_t *row = fb + (uint32_t)(y + r) * SW + x;
    for (int k = 0; k < w; k++) row[k] = c;
  }
}

static void eyesDrawHourglass()
{
  hgFBAlloc();
  const uint16_t C_BG    = eyeRGB(8, 11, 18);
  if (!hgFB) { eyeGfx->fillScreen(C_BG); return; }         // 兜底：分配不到就纯黑（不应发生）
  uint16_t *fb = hgFB;

  const uint8_t st = eyeHgState;
  const uint32_t total = eyeHgTotalMs;
  const uint32_t rem   = eyeHgRemainMs;
  float frac = (total > 0) ? ((float)rem / (float)total) : 1.0f;   // 剩余比例
  if (frac < 0.0f) frac = 0.0f;
  if (frac > 1.0f) frac = 1.0f;
  float fillF = 1.0f - frac;                       // 堆积比例：0=空 1=满（=时间到）
  if (st == 3) fillF = 1.0f;

  const uint16_t C_WALL  = eyeRGB(96, 138, 192);
  const uint16_t C_WAT   = eyeRGB(30, 110, 205);   // 水体主色
  const uint16_t C_WATD  = eyeRGB(12, 52, 130);    // 深水
  const uint16_t C_WHL   = eyeRGB(96, 200, 255);   // 表层高光/玻璃内缘
  const uint16_t C_WAVE  = eyeRGB(160, 235, 255);  // 液面闪光点
  const uint16_t C_FOAM  = eyeRGB(235, 250, 255);  // 浪尖白沫/水珠
  const uint16_t C_BUB   = eyeRGB(140, 215, 255);  // 气泡
  const uint16_t C_TXT   = (st == 3) ? eyeRGB(255, 110, 100)
                         : (st == 2 ? eyeRGB(140, 225, 255) : eyeRGB(150, 220, 255));

  /* --- 容器几何（加大：左 2/3 是缸，右 1/3 只放 mm:ss）--- */
  const int16_t wx0 = 14, wx1 = 256;               // 内壁 x 范围（242 宽）
  const int16_t wy0 = 10, wy1 = 132;               // 内壁 y 范围（122 高）
  const int16_t xc = (int16_t)((wx0 + wx1) / 2);
  const int16_t innerH = (int16_t)(wy1 - wy0);

  /* --- 液面晃动：φ 弹簧-阻尼跟踪 roll（半隐式欧拉，帧率无关）--- */
  static float sPhi = 0.0f, sPhiV = 0.0f;          // 液面倾角(rad)与角速度
  static uint32_t sLastMs = 0;
  const uint32_t now = millis();
  float dt = (sLastMs) ? (float)(now - sLastMs) * 0.001f : 0.05f;
  if (dt > 0.2f) dt = 0.2f;
  if (dt <= 0.0f) dt = 0.001f;
  sLastMs = now;

  const float rollRad = eyeHgRollDeg * 0.01745329f;
  float phiT = rollRad * 1.6f;                     // roll → 目标倾角
  if (phiT > 0.55f) phiT = 0.55f;
  if (phiT < -0.55f) phiT = -0.55f;
  sPhiV += (60.0f * (phiT - sPhi) - 4.5f * sPhiV) * dt;   // ω≈7.7rad/s（≈1.2Hz），欠阻尼
  sPhi  += sPhiV * dt;
  if (sPhi > 0.90f) { sPhi = 0.90f; if (sPhiV > 0) sPhiV = 0; }
  if (sPhi < -0.90f) { sPhi = -0.90f; if (sPhiV < 0) sPhiV = 0; }
  if (sPhiV > 3.0f) sPhiV = 3.0f;
  if (sPhiV < -3.0f) sPhiV = -3.0f;

  /* --- ★9.55 水波：晃动/拍壁激发双向行波（振幅状态：激发-指数衰减）--- */
  static float waveA = 0.0f;                         // 行波振幅(px)
  const float wt = (float)(now % 1000000UL) * 0.001f;// 行波相位（秒）
  waveA += fabsf(sPhiV) * dt * 2.2f;                 // 晃动激发行波
  if (st == 2 && waveA < 0.9f) waveA = 0.9f;         // 常驻微澜：水面永远微微在动
  if (waveA > 7.0f) waveA = 7.0f;
  waveA *= (1.0f - 1.6f * dt);                       // 衰减：~0.6s 衰一半

  /* --- 水位（中心液面 y）与小角倾角 --- */
  const float yLevel = (float)wy1 - fillF * (float)innerH;
  const float slope = sPhi;

  /* ★统一液面函数：倾角 + 双向行波（拍壁检测/水珠落点/绘制共用一份，别处各写必漂移） */
  auto ySurf = [&](float x) -> float {
    float y = yLevel - slope * (x - (float)xc)
            + waveA * sinf(x * 0.11f - wt * 9.0f)            // 主波向右跑
            + waveA * 0.45f * sinf(x * 0.05f + wt * 5.3f);   // 次波反向（晃荡感）
    if (y < (float)wy0) y = (float)wy0;
    if (y > (float)wy1) y = (float)wy1;
    return y;
  };
  auto yWave = [&](float x) -> float {               // 纯波项（不含倾角），判浪尖用
    return waveA * sinf(x * 0.11f - wt * 9.0f)
         + waveA * 0.45f * sinf(x * 0.05f + wt * 5.3f);
  };

  /* --- 飞溅水珠（拍壁/浪尖甩出；纯装饰，计时以 eyeHgRemainMs 为准）--- */
  #define HG_MAXG 36
  static float gxx[HG_MAXG], gyy[HG_MAXG], gvx[HG_MAXG], gvy[HG_MAXG];
  static int   nG = 0;

  /* --- 气泡（水晃得猛时水下冒泡，浮到液面消散）--- */
  #define HG_MAXB 12
  static float bxx[HG_MAXB], byy[HG_MAXB];
  static int   nB = 0;
  static float bAcc = 0.0f;

  /* ★★9.55 拍壁水花：壁处液面上升速度超阈值 = 水拍到了缸壁
   *   → 朝缸内喷水珠 + 激发行波 + 液面反弹（水撞墙回弹的手感） */
  auto splash = [&](float x, float dir, float pw) {
    int n = (int)(pw * 0.05f);
    if (n < 2) n = 2;
    if (n > 7) n = 7;
    if (n > HG_MAXG - nG) n = HG_MAXG - nG;
    for (; n > 0; n--) {
      gxx[nG] = x + dir * (float)random(0, 5);
      gyy[nG] = ySurf(x) - (float)random(0, 4);
      gvx[nG] = dir * (float)random(25, 160);
      gvy[nG] = -(float)random(70, 260);
      nG++;
    }
    waveA += pw * 0.008f;
    if (waveA > 7.0f) waveA = 7.0f;
  };
  static float pyL = 0.0f, pyR = 0.0f;
  static bool  pInit = false;
  static uint32_t cdL = 0, cdR = 0;
  const float yL = ySurf((float)(wx0 + 1));
  const float yR = ySurf((float)(wx1 - 1));
  if (pInit && (st == 2 || st == 3) && ((float)wy1 - yLevel) > 8.0f) {
    const float vL = (yL - pyL) / dt;                // px/s，负 = 壁处液面在往上冲
    const float vR = (yR - pyR) / dt;
    if (vL < -150.0f && now >= cdL) {
      cdL = now + 130;
      splash((float)(wx0 + 2), 1.0f, -vL - 150.0f);
      sPhiV *= -0.35f;                               // 撞墙回弹
    }
    if (vR < -150.0f && now >= cdR) {
      cdR = now + 130;
      splash((float)(wx1 - 2), -1.0f, -vR - 150.0f);
      sPhiV *= -0.35f;
    }
  }
  pyL = yL; pyR = yR; pInit = true;

  /* 浪尖甩水：波足够大时随机从浪尖抛出小水珠 */
  static float sprayAcc = 0.0f;
  if (st == 2 || st == 3) {
    sprayAcc += ((waveA > 3.0f) ? (waveA - 3.0f) * 2.5f : 0.0f) * dt;
    while (sprayAcc >= 1.0f && nG < HG_MAXG) {
      sprayAcc -= 1.0f;
      const float sx = (float)random(wx0 + 4, wx1 - 3);
      if (yWave(sx) < waveA * 0.55f) continue;       // 只从浪尖抛
      gxx[nG] = sx;
      gyy[nG] = ySurf(sx) - 2.0f;
      gvx[nG] = (float)random(-70, 71);
      gvy[nG] = -(float)random(50, 190);
      nG++;
    }
  }

  /* 水珠物理：重力 + 晃动横甩，落回液面就并回去（顺手再激一下涟漪） */
  if (nG > 0) {
    const float gGrav = 1400.0f;
    const float gAx = 900.0f * sinf(rollRad);
    for (int i = 0; i < nG; ) {
      gvx[i] += gAx * dt;
      gvx[i] *= (1.0f - 0.8f * dt);
      gvy[i] += gGrav * dt;
      gxx[i] += gvx[i] * dt;
      gyy[i] += gvy[i] * dt;
      if (gxx[i] < (float)(wx0 + 1)) { gxx[i] = (float)(wx0 + 1); gvx[i] = -gvx[i] * 0.5f; }
      if (gxx[i] > (float)(wx1 - 1)) { gxx[i] = (float)(wx1 - 1); gvx[i] = -gvx[i] * 0.5f; }
      if (gyy[i] < 2.0f) { gyy[i] = 2.0f; gvy[i] = 20.0f; }
      if (gyy[i] >= ySurf(gxx[i]) - 1.0f) {
        waveA += 0.3f;
        if (waveA > 7.0f) waveA = 7.0f;
        gxx[i] = gxx[nG - 1]; gyy[i] = gyy[nG - 1];  // swap-delete：这一步不 i++
        gvx[i] = gvx[nG - 1]; gvy[i] = gvy[nG - 1];
        nG--;
        continue;
      }
      i++;
    }
  }

  /* 气泡：水晃得越厉害冒得越多，浮到液面就破 */
  if (st == 2 || st == 3) {
    bAcc += ((waveA > 1.5f) ? (waveA - 1.5f) * 3.0f : 0.0f) * dt;
    while (bAcc >= 1.0f && nB < HG_MAXB) {
      bAcc -= 1.0f;
      bxx[nB] = (float)random(wx0 + 4, wx1 - 3);
      byy[nB] = yLevel + (float)random(4, 40);
      if (byy[nB] > (float)(wy1 - 2)) byy[nB] = (float)(wy1 - 2);
      nB++;
    }
    for (int i = 0; i < nB; ) {
      byy[i] -= (16.0f + (float)(i & 7) * 4.0f) * dt;          // 各气泡速度略不同
      bxx[i] += sinf(wt * 5.0f + (float)i * 1.7f) * 9.0f * dt; // 左右摆着升
      if (byy[i] <= ySurf(bxx[i]) + 1.0f) {          // 到液面 = 破
        bxx[i] = bxx[nB - 1]; byy[i] = byy[nB - 1];
        nB--;
        continue;
      }
      i++;
    }
  } else if (nB > 0) {
    nB = 0;
  }

  /* --- 画进缓冲（绝不直接碰 eyeGfx；fillRect 有自带事务，见 9.52 的教训）--- */
  for (uint32_t k = 0; k < (uint32_t)SW * SH; k++) fb[k] = C_BG;   // 清帧
  /* 水体：逐 1px 竖条，表层高光 → 亮水 → 深水三段渐变；浪尖点白沫、偶发闪光点 */
  for (int16_t px = wx0; px <= wx1; px++) {
    const int sy = (int)ySurf((float)px);
    const int h = wy1 - sy;
    if (h <= 0) continue;
    hgFill(fb, px, sy, 1, 2, C_WHL);                        // 表层高光 2px
    if (h > 2) {
      int hB = (h - 2) * 30 / 100;
      if (hB < 1) hB = 1;
      if (hB > h - 2) hB = h - 2;
      hgFill(fb, px, sy + 2, 1, hB, C_WAT);
      hgFill(fb, px, sy + 2 + hB, 1, h - 2 - hB, C_WATD);
    }
    if (yWave((float)px) > waveA * 0.62f)                   // 浪尖 = 白沫
      fb[(uint32_t)sy * SW + px] = C_FOAM;
    else if (((px * 7 + (int16_t)((now / 90) % 997)) % 29) == 0)  // 碎金闪光点
      fb[(uint32_t)sy * SW + px] = C_WAVE;
  }
  for (int i = 0; i < nG; i++) {                            // 飞溅水珠：2×2 亮滴
    hgFill(fb, (int)gxx[i], (int)gyy[i], 2, 2, C_FOAM);
  }
  for (int i = 0; i < nB; i++) {                            // 气泡：水下小亮点
    const int by = (int)byy[i];
    if (by > wy0 && by < wy1) fb[(uint32_t)by * SW + (int)bxx[i]] = C_BUB;
  }
  /* 缸壁 + 底座（画在水之上，压住一切越界）；内缘一道亮边 = 玻璃感 */
  hgFill(fb, wx0 - 5, wy0 - 6, 5, (wy1 - wy0) + 12, C_WALL);
  hgFill(fb, wx1 + 1, wy0 - 6, 5, (wy1 - wy0) + 12, C_WALL);
  hgFill(fb, wx0 - 9, wy1 + 1, (wx1 - wx0) + 19, 5, C_WALL);
  hgFill(fb, wx0, wy0 - 6, 1, (wy1 - wy0) + 12, C_WHL);
  hgFill(fb, wx1, wy0 - 6, 1, (wy1 - wy0) + 12, C_WHL);

  /* ★★9.54 分区推屏，修"mm:ss 只在整秒闪现"BUG：
   *   整帧推屏每帧把文字区刷回底色，而 print 只在秒变化时执行 → 平时整段被盖住，
   *   只有整秒那一瞬间看得见。改法：缸区（x<268）每帧推（动画全在这）；文字区
   *   只在 mm:ss / 状态变化时推底 + print —— 平时没人动它，字稳稳停在屏上。 */
  const int16_t HG_TX = 268;                         // 缸区/文字区分界（缸壁底座最右到 x=265）
  eyesBlit(0, 0, HG_TX, SH, fb, SW);                 // 缸区：每帧（颗粒/液面动画）
  static uint32_t sLastSecs = 0xFFFFFFFFUL;
  static uint32_t sLastTotal = 0;
  static uint8_t  sLastSt  = 0xFF;
  const uint32_t secs = (rem + 999UL) / 1000UL;
  if (secs != sLastSecs || st != sLastSt || total != sLastTotal) {
    sLastSecs = secs;
    sLastTotal = total;
    sLastSt = st;
    eyesBlit(HG_TX, 0, SW - HG_TX, SH, fb + HG_TX, SW);   // 文字区：变化时才推底
    char tb[12];
    snprintf(tb, sizeof(tb), "%02lu:%02lu",
             (unsigned long)(secs / 60UL), (unsigned long)(secs % 60UL));
    eyeGfx->setTextSize(5);                          // 30×40px/字：5 字符 = 150px
    eyeGfx->setTextColor(C_TXT, C_BG);
    eyeGfx->setCursor(270, 20);
    eyeGfx->print(tb);
    eyeGfx->setTextSize(2);                          // 状态字：只保留 "TIME UP"（12×16/字）
    eyeGfx->setTextColor((st == 3) ? eyeRGB(255, 150, 140) : C_BG, C_BG);
    eyeGfx->setCursor(272, 96);
    eyeGfx->print("TIME UP");                        // running 时用底色写 = 擦掉旧字
  }
}


/* ★9.58：eyesDrawGame 顶牛对战 UI 已整体移除——顶牛不画 UI，就留在表情页换脸（业主口径：
 *   「在我之前大眼萌的那套表情来改即可…不需要写什么文字，就换表情即可」）。
 */


/* ============================ 任务 / 接口 ============================ */
/* ===================== ★中文字幕页（语音对话文本）=====================
 * 用途：AI 回答 / 用户说的话 同步显示在屏上，一句一行；写满后整体上滚一行。
 * 字库：font_zh16.h（宋体 16px / GB2312 全库），const 放 flash，**不吃 RAM**。
 * RAM：只有一行的绘制缓冲 SW×CAP_LH×2 ≈ 15KB（眼睛那两块 74KB 不动）。
 * ★跨核安全：文字由收包任务递票（volatile + 临界区），SPI 只在 eyesTask 里发。
 * ★输入是 **GB2312 字节**（在 PC 端由 UTF-8 转好，省掉单片机上转码的大表）。
 */
// ★CAP_LINES / CAP_LH / CAP_TOP 已上移到几何常量区（eyeBufAlloc 要用）
#define CAP_LINE_MAX 80
#define CAP_IN_MAX   148
// ★★字幕页的兜底存活时间（2026-12-04 晚）。原来是 8000ms 写死在 TXT 分支里，
//   长回答（音频 9~15s）播到一半就自动回表情页 —— 用户报的就是这个。
//   现在只当兜底：正常收尾由 PC 在音频发完后发 "CAPE" 帧清（见 test_balance2.ino）。
#define CAP_HOLD_MS  120000UL

// ★字幕整行缓冲已挪到上方"渲染缓冲"一节统一分配（eyeCapBuf 是 PSRAM 指针，不是数组）
static char     eyeCapLine[CAP_LINES][CAP_LINE_MAX];
static uint8_t  eyeCapWho[CAP_LINES];      // 0=AI 回答（白）1=用户说的（蓝）
static volatile char     eyeCapIn[CAP_IN_MAX + 1];
static volatile uint8_t  eyeCapInLen = 0;
static volatile uint8_t  eyeCapInWho = 0;
static volatile uint32_t eyeCapSeq = 0, eyeCapDone = 0;
static volatile uint32_t eyeCapUntil = 0;
static bool     eyeCapMode = false, eyeCapDirty = false;
static portMUX_TYPE eyeCapMux = portMUX_INITIALIZER_UNLOCKED;

// 对外：收到一句文本调一次（只递票，不碰 SPI）
void eyesCaption(const char* gb, uint8_t who, uint32_t holdMs)
{
  if (!gb) return;
  const size_t n0 = strlen(gb);
  const size_t n  = (n0 > CAP_IN_MAX) ? CAP_IN_MAX : n0;
  portENTER_CRITICAL(&eyeCapMux);
  memcpy((void*)eyeCapIn, gb, n);
  eyeCapIn[n]   = 0;
  eyeCapInLen   = (uint8_t)n;
  eyeCapInWho   = who ? 1 : 0;
  eyeCapSeq     = eyeCapSeq + 1;
  portEXIT_CRITICAL(&eyeCapMux);
  eyeCapUntil = millis() + (holdMs ? holdMs : 6000);
}

/* ★★2026-12-04 晚：任何"下发给机器人的命令"都立刻把字幕页收掉，直接回表情页。
 *   用户原话：「只要是发送命令的，就不显示文字界面了，直接去到表情界面，
 *              因为说明这是在指挥机器人做动作 而不是问答了」。
 *   ★为什么放在 execCommand 入口：串口 / 网页 /set / 语音 CMD 三条路都汇到那里，
 *     一个点就全覆盖（见 test_balance2.ino 的 execCommand 第一行）。
 *   ★★这里【只清 eyeCapUntil，不要动 eyeCapMode】：eyesTask 是靠
 *     `capOn != eyeCapMode` 这一对触发的 —— 我把 eyeCapMode 也置 false，
 *     capOn 也是 false，两边相等，于是 backgrounds 永远不重铺，屏幕就"卡在最后一个字幕画面"上
 *     （看起来像"命令收到了但界面不动"，比不做还糟）。
 *   只清 until → 下一轮 capOn=false、eyeCapMode 仍 true → 走重铺分支 → 回表情页。
 */
void eyesCaptionClear()
{
  eyeCapUntil = 0;
}

/* ★★2026-12-05：睡脸开关（网关"退下"时发 sleep，唤醒/喊名字/摇动时发 lit）。
 *   ★为什么不用 face=0：face= 是"限时表情"，8 秒后自动交还状态机
 *     （EYE_FACE_HOLD_MS）—— 睡半分钟就自己睁眼了。睡脸必须是**持续状态**，
 *     所以单独一个 flag，只有 lit 能清。
 *   ★为什么在这里顺手清字幕：睡下第一眼如果还挂着"那我先歇会儿…"那行字，
 *     看着像卡住了；清掉之后才是干净的闭眼。
 *   ★只清 eyeCapUntil、不动 eyeCapMode —— 理由见上面 eyesCaptionClear 的注释，
 *     动 mode 会让屏幕卡在最后一屏字幕上（已经栽过一次）。 */
static inline void eyesSleep(bool on)
{
  if (eyeSleepy == on) return;
  eyeSleepy = on;
  if (on)
  {
    eyeScreenOff = false;        // ★睡脸要看得见：若之前是黑屏状态，先恢复屏幕
    eyeOffPainted = false;
    eyeCapUntil   = 0;
    eyeForceMood  = -1;
    eyeForceUntil = 0;
    // ★★退下就该睡 —— 不能还挂着一把尺子。尺子/水平尺是"正在看"的临时状态，
    //   睡下还留着它，用户回来看到一片刻度会以为屏幕卡住了。
    eyeViewV      = EYE_VIEW_EYES;
  }
  eyeLedMood = -1;               // 强制下一帧按新表情重算灯色（EYE_OFF → 灯珠灭）
  eyeNeedFullRepaint = true;
  Serial.printf(">> eyes: %s\n", on ? "SLEEP（闭眼 + 灯珠灭）" : "WAKE（恢复表情）");
}

/* ★★2026-12-05：切换整屏模式（眼睛 / 尺子 / 水平尺）。
 *   ★放在这里（字幕变量之后）是因为要顺手清 eyeCapUntil —— 切进尺子时
 *     屏幕上如果还挂着上一轮的字幕，第一眼看到的是半截文字页，很怪。
 *   ★只清 until、不动 eyeCapMode —— 理由见 eyesCaptionClear 的注释，
 *     动 mode 会让屏幕卡在最后一屏字幕上（已经栽过一次）。 */
/* ===================== ★背单词页（2026-12-05）=====================
 * 用户口径：「屏幕中间就显示一个单词…屏幕只需要显示单词即可，这样可以放的很大，
 *            不用中文字库了」。
 * ★★2026-12-05 20:3x 重做字体：**不再用内置 5x7 点阵放大**
 *   用户原话：「单词显示的太难看了，就好像一个二维码的图了，很难辨认」。
 *   原因很直接：`setTextSize(14)` 是把 1 个像素放大成 14×14 的**方块**，
 *   边缘全是锯齿色块。现在改成 **Arial Bold 96px 原生 1bpp 字模**
 *   （`gen_font_en.py` → `font_en96.h`），1:1 贴上去，边缘就是字体本身的形状。
 *   · 比例字体：i/l 只占窄格（点阵版永远等宽，w 和 i 一样宽，很难看）
 *   · 仍然"按长度自适应"：超出可用宽度时做**最近邻缩放**（不是放大像素块）
 *   · 字高固定 96px（屏高 142），不随长度变 —— 单词换页时视觉不跳
 */
static void eyesDrawWord()
{
  eyeGfx->fillScreen(0x0000);                        // 纯黑底，单词才是唯一焦点
  char tmp[40];
  portENTER_CRITICAL(&eyeWordMux);
  memcpy(tmp, eyeWordText, sizeof(tmp));
  tmp[sizeof(tmp) - 1] = 0;
  portEXIT_CRITICAL(&eyeWordMux);

  const int len = (int)strlen(tmp);
  eyeGfx->setTextSize(2);
  eyeGfx->setTextColor(eyeRGB(236, 246, 255));
  if (len == 0)
  {
    eyeGfx->setCursor(8, (int16_t)(SH / 2 - 8));
    eyeGfx->print("no word");
    return;
  }

  /* ★★★2026-12-22 重做（用户第二次反馈："还是感觉被旋转了重叠"）：
   *   自定义 96px 字模 + 逐字最近邻缩放那套（font_en96.h）撤掉 —— 数据格式查下来
   *   是自洽的，但没有屏幕在旁边没法继续盲调，留着就是反复猜。
   *   改用库自带 print() 文本管线：这是本项目【唯一久经考验】的画字方式
   *   （中文字幕/状态页天天在用，从未旋转或重叠）。
   *   · 内置 5x7 字体自适应放大 size 1~8：块状感比当年被骂的 size14 小得多
   *   · 比例按"每字 6×size 宽、8×size 高"估，超宽自动降档，居中显示
   *   · font_en96.h 不再被背单词页引用（文件留着无害，不删） */
  int size = 1;
  for (int s = 8; s >= 1; s--)
  {
    if (len * 6 * s <= SW - 16 && 8 * s <= SH - 16) { size = s; break; }
  }
  eyeGfx->setTextSize(size);
  const int tw = len * 6 * size;
  const int th = 8 * size;
  eyeGfx->setCursor((int16_t)((SW - tw) / 2), (int16_t)((SH - th) / 2));
  eyeGfx->print(tmp);
}

void eyesViewSet(uint8_t v)
{
  if (v > EYE_VIEW_HOURGLASS) v = EYE_VIEW_EYES;
  if (eyeViewV == v) return;
  eyeViewV = v;
  // ★切到尺子时屏必须是亮的：若之前是"退下（黑屏/睡脸）"状态，
  //   不恢复的话用户会看到一片黑，以为功能没生效。
  eyeScreenOff = false;
  eyeOffPainted = false;
  eyeSleepy    = false;
  eyeCapUntil = 0;
  eyeNeedFullRepaint = true;      // 回表情时保证整屏重画（尺子占过整屏，脏检测不可靠）
  // ★★2026-12-25 切进沙漏时【把字幕彻底清掉】。
  //   沙漏是整屏独占模式，字幕页会盖住它（见 eyesTask 的 capBlock 逻辑）。
  //   这里只清 eyeCapUntil（不动 eyeCapMode）—— 与 eyesCaptionClear 同一条铁律：
  //   动 eyeCapMode 会让"capOn=false && eyeCapMode=false"两边相等 →
  //   永远不触发重铺 → 屏幕卡在最后一屏字幕上（比不做更糟）。
  //   切页时 eyeCapMode 若还是 true，eyesTask 下一轮会走重铺分支回到正常画面。
  Serial.printf(">> eyes: view=%s\n",
                v == EYE_VIEW_RULER ? "RULER 尺子" :
                (v == EYE_VIEW_LEVEL ? "LEVEL 水平尺（加速度计实时）" :
                 (v == EYE_VIEW_WORD ? "WORD 背单词" :
                  (v == EYE_VIEW_HOURGLASS ? "HOURGLASS 沙漏计时器" : "EYES 表情"))));
}

/* ★背单词页：设单词 + 切到该页。★cmd 里调用（execCommand = 收包任务），
 *   SPI 只允许 eyesTask 碰，所以这里**只递票**（复制字符串 + 置脏），不画。 */
void eyesWordSet(const char* w)
{
  portENTER_CRITICAL(&eyeWordMux);
  strncpy(eyeWordText, w ? w : "", sizeof(eyeWordText) - 1);
  eyeWordText[sizeof(eyeWordText) - 1] = 0;
  eyeWordDirty = true;
  portEXIT_CRITICAL(&eyeWordMux);
  eyesViewSet(EYE_VIEW_WORD);
  Serial.printf(">> eyes: word=「%s」\n", eyeWordText);
}

// 推入一行（整体上滚）
static void capPush(const char* s, int n, uint8_t who)
{
  for (int i = 0; i < CAP_LINES - 1; i++) {
    memcpy(eyeCapLine[i], eyeCapLine[i + 1], CAP_LINE_MAX);
    eyeCapWho[i] = eyeCapWho[i + 1];
  }
  const int m = (n > CAP_LINE_MAX - 1) ? CAP_LINE_MAX - 1 : n;
  memcpy(eyeCapLine[CAP_LINES - 1], s, m);
  eyeCapLine[CAP_LINES - 1][m] = 0;
  eyeCapWho[CAP_LINES - 1] = who ? 1 : 0;
}

// 取出待显示文本，按像素宽度折行（半角 8px / 全角 16px）
static void capConsume()
{
  char tmp[CAP_IN_MAX + 1];
  uint8_t who, len;
  portENTER_CRITICAL(&eyeCapMux);
  len = eyeCapInLen;
  who = eyeCapInWho;
  memcpy(tmp, (const void*)eyeCapIn, (size_t)len);
  tmp[len] = 0;
  eyeCapDone = eyeCapSeq;
  portEXIT_CRITICAL(&eyeCapMux);
  if (!len) return;

  const int maxW = SW - 4;                 // 左右各留 2px
  int i = 0;
  while (i < (int)len) {
    const int start = i;
    int w = 0;
    while (i < (int)len) {
      const uint8_t c = (uint8_t)tmp[i];
      const int step  = (c < 0x80) ? 1 : 2;
      if (i + step > (int)len) { i = (int)len; break; }   // 半个汉字（被截断）丢掉
      const int cw = (c < 0x80) ? 8 : 16;
      if (w + cw > maxW) break;
      w += cw; i += step;
    }
    if (i == start) i++;                   // 保险：绝不空转
    capPush(tmp + start, i - start, who);
  }
}

static void capDrawLine(int idx, int y)
{
  const uint16_t col = eyeCapWho[idx] ? eyeRGB(120, 175, 232) : eyeRGB(236, 242, 250);
  for (int i = 0; i < SW * CAP_LH; i++) eyeCapBuf[i] = 0x0000;
  int x = 2;
  const char* s = eyeCapLine[idx];
  for (int i = 0; s[i]; ) {
    const uint8_t c = (uint8_t)s[i];
    if (c < 0x80) {
      if (x + 8 > SW) break;
      const uint8_t* g = fontAsciiGlyph(c);
      if (g) for (int r = 0; r < 16; r++) {
        const uint8_t b = g[r];
        for (int k = 0; k < 8; k++)
          if (b & (0x80 >> k)) eyeCapBuf[r * SW + x + k] = col;
      }
      x += 8; i++;
    } else {
      if (x + 16 > SW) break;
      const uint8_t* g = fontZhGlyph(c, (uint8_t)s[i + 1]);
      if (g) for (int r = 0; r < 16; r++)
        for (int k = 0; k < 16; k++)
          if (g[r * 2 + (k >> 3)] & (0x80 >> (k & 7))) eyeCapBuf[r * SW + x + k] = col;
      x += 16; i += 2;
    }
  }
  eyesBlit(0, y, SW, CAP_LH, eyeCapBuf);
}

static void capDrawAll()
{
  for (int i = 0; i < CAP_LINES; i++) capDrawLine(i, CAP_TOP + i * CAP_LH);
}

static void eyesTask(void *)
{
  uint32_t lastMs = millis();
  static float fps = 0.0f;
  // ★初值是 millis() 不是 0：否则第一轮窗口 = 整个开机时长，会打出 fps=0.2 这种假值。
  uint32_t lastFpsMs = millis();
  uint32_t fCnt = 0;          // 当前统计窗口内的帧数（fps 用计数法，见下方注释）

    for (;;)
    {
      static uint32_t eyeForceMs = 0;   // ★保底重绘计时：避免"脏检测一直 false"导致画面永久定格
      // ★★2026-12-05 整屏模式的状态（尺子/水平尺）。放在循环体开头是因为字幕分支
      //   和 view 分支都要读写它（块内声明就跨不过去）。
      static uint8_t  lastViewId   = 0xFF;
      static float    lastLevelDeg = -999.0f;
      static uint32_t lastViewMs   = 0;
      // ★★所有 SPI 操作都在本任务(core0)里做：串口命令只在 core1 递票，不直接刷屏。

      // ---- ★★2026-12-04 晚：整机睡下 → 黑屏（放在所有分支之前，见 eyeScreenOff 注释）----
      if (eyeScreenOff)
      {
        if (!eyeOffPainted)
        {
          eyeGfx->fillScreen(0x0000);
          eyesLedSet(false);              // 灯珠一起灭，"退下"就该是暗的
          eyeOffPainted = true;
          Serial.println(F(">> eyes: screen OFF (黑屏 + 灯珠灭)"));
        }
        vTaskDelay(pdMS_TO_TICKS(EYE_FRAME_MS * 2));   // 黑着就慢跑，别白烧 SPI
        continue;
      }
      if (eyeNeedFullRepaint)
      {
        eyeNeedFullRepaint = false;
        eyeForceMs = millis();            // 立刻触发一次整帧重画
      }

      // ---- ★灯珠跟表情（2026-12-04 新增）----
      //   ★必须放在循环【最顶上、所有 continue 之前】：下面有 IP 页 / 字幕页 / 纯色自检
      //     三处提前 continue，放后面就会出现"语音换表情时灯不跟着变"（字幕页正是语音场景）。
      //   ★只在 mood 变化时写一次：rgbLedWrite 内部每次都要 rmtInit，8.5fps 全写是纯浪费。
      {
        const uint8_t mNow = eyesEffMood();
        if ((int8_t)mNow != eyeLedMood)
        {
          eyeLedMood = (int8_t)mNow;
          eyesLedApply(mNow);
        }
      }
    if (eyeTestIdx != 0xFF)
    {
      static const uint16_t cols[] = {0xF800, 0x07E0, 0x001F, 0xFFFF, 0x0000};
      const uint8_t i = eyeTestIdx;
      eyeTestIdx = 0xFF;
      const uint16_t c = cols[i];
      eyeGfx->fillScreen(c);  // ★fillScreen 内部自含 start/endWrite；外包触发 ESP32SPI 非递归互斥锁死锁
      eyeHoldUntil  = millis() + 4000;
      eyeTestActive = true;
      lastMs = millis();
      Serial.printf(">> eyes selftest: 全屏 0x%04X 保持 4 秒 (0红 1绿 2蓝 3白 4黑)\n", c);
      Serial.println(F("   ★屏变色 = SPI/接线/init/背光全通，问题只可能在眼睛渲染；没变色 = 硬件/供电问题"));
      vTaskDelay(pdMS_TO_TICKS(EYE_FRAME_MS));
      continue;
    }
    // ★自检优先：这 4 秒内不做任何渲染，让纯色稳定可见（否则眼睛任务会立刻把它盖回去）。
    //   结束后清回黑底、强制重画眼睛与电压 —— 不需要重启、不需要再发命令。
    if (millis() < eyeHoldUntil) { vTaskDelay(pdMS_TO_TICKS(EYE_FRAME_MS)); continue; }
    if (eyeTestActive)
    {
      eyesRepaintFace();
      eyeTestActive = false;
    }
    if (eyeOnChanged)
    {
      eyeOnChanged = false;
      if (eyeOn) { eyesRepaintFace(); }
      else       { eyeGfx->fillScreen(0x0000); }
    }

    // ---- WiFi IP 提示：连上网络后整屏显示 IP，5 秒后自动恢复眼睛 ----
    //   ★同样只在本任务(core0)里画字：外部只递 volatile 文本，绝不跨核碰 SPI。
    if (eyeIpText[0] && millis() < eyeIpUntil)
    {
      if (!eyeIpDrawn)
      {
        eyeGfx->fillScreen(0x0000);
        eyeGfx->setTextSize(2);                       // 12px/字，"192.168.0.117"=13 字 → 156px，428 宽放得下
        eyeGfx->setTextColor(eyeRGB(120, 220, 255));
        const int len = (int)strlen((const char*)eyeIpText);
        eyeGfx->setCursor((SW - len * 12) / 2, SH / 2 - 22);
        eyeGfx->print((const char*)eyeIpText);
        eyeGfx->setTextSize(1);
        eyeGfx->setTextColor(eyeRGB(90, 115, 145));
        eyeGfx->setCursor((SW - 9 * 6) / 2, SH / 2 + 6);
        eyeGfx->print("WHEELBOT IP");
        // ★固件版本：开机 IP 页直接带上，烧没烧对一眼确认（2026-12-22）
        const int vlen = (int)strlen(FW_VER);
        eyeGfx->setCursor((SW - vlen * 6) / 2, SH / 2 + 20);
        eyeGfx->print(FW_VER);
        eyeIpDrawn = true;
      }
      vTaskDelay(pdMS_TO_TICKS(EYE_FRAME_MS));
      continue;
    }
    if (eyeIpDrawn)
    {
      eyeIpDrawn = false;
      ((char*)eyeIpText)[0] = 0;
      eyesRepaintFace();
    }

    // ---- ★★中文字幕页：对话时整屏显示，最后一句之后 6 秒自动回眼睛 ----
    //   ★字幕期间**完全不跑眼睛动画**：既省 core0，也避免和 I2S/UDP 抢时间。
    if (eyeCapSeq != eyeCapDone) { capConsume(); eyeCapDirty = true; lastMs = millis(); }
    if (eyeOn)
    {
      const bool capOn = ((int32_t)(eyeCapUntil - millis()) > 0);
      // ★★2026-12-25【沙漏不画出来的真正原因】：字幕页原本【无条件】盖住整屏模式。
      //   而网关识别完用户说的话就会先发一条字幕帧（显示"你说了什么"），
      //   字幕 TTL = CAP_HOLD_MS = 120 秒 → 沙漏分支（下面的整屏模式里）
      //   永远走不到 —— 用户看到的就是"它说了变成沙漏，但屏幕纹丝不动"。
      //   ★修法：沙漏是【整屏独占】模式（用户要盯着砂子看），
      //     所以字幕不能盖它。字幕照常存在，退出沙漏（eyev）后还能看到。
      //   ★只对沙漏破例，不动尺子/水平尺/背单词 —— 那几个是"临时看一眼"，
      //     提醒字幕盖住反而是坏事（用户要看的是提醒内容）。
      const bool capBlock = capOn && (eyeViewV != EYE_VIEW_HOURGLASS);      if (capBlock != eyeCapMode)
      {
        eyeCapMode  = capBlock;
        eyeCapDirty = true;
        eyesRepaintFace();
        // ★字幕进出都会刷整屏 → 让尺子/水平尺下次重新画一遍。
        //   不置这一行的后果：字幕退场后屏幕停在被清空的背景上，尺子"消失了"。
        lastViewId  = 0xFF;
      }
      if (capBlock)
      {
        if (eyeCapDirty) { eyeCapDirty = false; capDrawAll(); }
        lastMs = millis();
        vTaskDelay(pdMS_TO_TICKS(EYE_FRAME_MS));
        continue;
      }
    }
    else if (eyeCapMode)
    {
      eyeCapMode = false;
      eyesRepaintFace();
      lastViewId = 0xFF;
    }

    // ---- ★★2026-12-05 整屏模式：尺子 / 水平尺 ----
    //   ★为什么排在字幕页【之后】：提醒/对话的字幕优先级更高（要看得见），
    //     字幕退场后这里会把尺子重画回去。
    if (eyeViewV != EYE_VIEW_EYES)
    {
      if (eyeViewV == EYE_VIEW_RULER)
      {
        if (lastViewId != EYE_VIEW_RULER)
        {
          eyesDrawRuler();
          lastViewId = EYE_VIEW_RULER;
          lastViewMs = millis();
          Serial.println(F(">> eyes: 尺子绘制完成（428px = 65mm，1mm 一格）"));
        }
        vTaskDelay(pdMS_TO_TICKS(200));          // 静态画面，慢跑，省 SPI
        continue;
      }
      if (eyeViewV == EYE_VIEW_WORD)
      {
        // ★eyeWordDirty：同一页内换了词也要重画（只比 lastViewId 的话新词永远不显示）
        if (lastViewId != EYE_VIEW_WORD || eyeWordDirty)
        {
          eyesDrawWord();
          lastViewId   = EYE_VIEW_WORD;
          eyeWordDirty = false;
          lastViewMs   = millis();
        }
        vTaskDelay(pdMS_TO_TICKS(200));
        continue;
      }
      if (eyeViewV == EYE_VIEW_HOURGLASS)
      {
        // ★颗粒填充计时器：颗粒下落 + 液面晃动都是动画，15fps（66ms）才顺滑。
        //   done 状态也重画（显示 TIME UP / 读数 00:00）。
        if (lastViewId != EYE_VIEW_HOURGLASS || millis() - lastViewMs >= 66)
        {
          eyesDrawHourglass();
          lastViewId = EYE_VIEW_HOURGLASS;
          lastViewMs = millis();
        }
        vTaskDelay(pdMS_TO_TICKS(50));
        continue;
      }
      // ★2026-12-21：PICK/LINK 两个刷屏分支已随 Sophon 直连整体移除。
      // 水平尺：**只有角度变了才重画** —— 428 条竖线每帧全刷会把 core0 吃满
      const float d    = eyeLevelValid ? eyeLevelDeg : 0.0f;
      const bool  need = (lastViewId != EYE_VIEW_LEVEL)
                      || (fabsf(d - lastLevelDeg) > 0.3f)
                      || (millis() - lastViewMs > 60000);    // 60s 兜底重画（防脏）
      if (need)
      {
        eyesDrawLevel();
        lastViewId   = EYE_VIEW_LEVEL;
        lastLevelDeg = d;
        lastViewMs   = millis();
      }
      vTaskDelay(pdMS_TO_TICKS(120));
      continue;
    }
    if (lastViewId != EYE_VIEW_EYES)
    {
      lastViewId  = EYE_VIEW_EYES;               // 从尺子退回表情 → 整屏重画
      eyesRepaintFace();
    }

    const uint32_t now = millis();
    float dt = (float)(now - lastMs) / 1000.0f;
    lastMs = now;
    // ★2026-12-04 下限原为 0.0005f：启动第一帧 dt=0 被钳成 0.5ms，dt 只用于动画积分，
    //   但当时的 fps 是 1/dt，于是诞生 2000fps 并被 EMA 记了几十秒（现场"fps=885→560→356"）。
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.120f) dt = 0.120f;

    if (eyeOn)
    {
      // ★★2026-12-04 表情包切换：整屏重画一次。
      //   不重画的话，上一套包画的眼睛会一直留在屏上（三套几何完全不同，脏检测也覆盖不到）。
      //   眼镜版盒子比经典包小（120 vs 148）→ 不重画就会留下"经典包的黑边残影"。
      if (eyePack != eyeLastPack)
      {
        eyeLastPack = eyePack;
        eyesRepaintFace();
        Serial.printf(">> eyes: 表情包切换 -> %s\n", eyePackName());
      }
      eyesUpdateAnim(dt);

      // ★停机(EYE_OFF)强制闭眼：MOODS[OFF].aperture 是 1.0，旧版这里直接用它，
      //   导致"停机"其实睁着眼、注释里写的"主程序置 0"根本没这回事。现在按有效表情判。
      // ★三套包：0 经典大虹膜 / 1 Q版卡通 / 2 戴眼镜（eyePack 越界一律回经典）
      const uint8_t packId = (eyePack > 2) ? 0 : eyePack;
      const bool qPack = (packId == 1);
      const bool gPack = (packId == 2);
      const float apNow = (eyesEffMood() == EYE_OFF)
                          ? 0.0f
                          : ((qPack ? eyeQCur.aperture
                                    : (gPack ? eyeGCur.aperture : eyeCur.aperture)) * eyeBlink);
      const float lidNow = qPack ? eyeQCur.lidDrop : (gPack ? eyeGCur.lidDrop : eyeCur.lidDrop);
      const float squNow = qPack ? eyeQCur.squint  : (gPack ? eyeGCur.squint  : eyeCur.squint);
      const float pkNow  = qPack ? eyeQCur.pupilK  : (gPack ? eyeGCur.pupilK  : eyeCur.pupilK);
      // ★脏检测：画面没变就跳过整帧（静止时几乎不占 CPU，WiFi 不受影响）
      //   ★★必须带上 lidDrop/squint：CALM→FOCUS 时 ap 都是 1.0，只有眼睑高度变了，
      //   漏掉它们会导致"表情切换了但画面不动"（上一版的隐藏 bug）。
      //   ★Q版/眼镜版还要盯嘴/腮红/泪/X眼：它们变化时 ap 完全可能不动（CALM→HAPPY 就是这种）。
      bool dirty = (fabsf(eyeGX - eyeLastGX) > 0.006f) ||
                   (fabsf(eyeGY - eyeLastGY) > 0.006f) ||
                   (fabsf(apNow - eyeLastAp) > 0.008f) ||
                   (fabsf(pkNow - eyeLastPk) > 0.02f) ||
                   (fabsf(lidNow - eyeLastLid) > 0.010f) ||
                   (fabsf(squNow - eyeLastSq) > 0.010f);
      if (qPack)
      {
        dirty = dirty ||
                (fabsf(eyeQCur.mOpen  - eyeLastMO) > 0.02f) ||
                (fabsf(eyeQCur.mCurve - eyeLastMC) > 0.02f) ||
                (fabsf(eyeQCur.blush  - eyeLastBL) > 0.02f) ||
                (fabsf(eyeQCur.tear   - eyeLastTE) > 0.015f) ||
                (fabsf(eyeQCur.mWave  - eyeLastWV) > 0.03f) ||
                (fabsf(eyeQCur.spiral - eyeLastSP) > 0.05f);
      }
      else if (gPack)
      {
        dirty = dirty ||
                (fabsf(eyeGCur.mOpen  - eyeLastMO) > 0.02f) ||
                (fabsf(eyeGCur.mCurve - eyeLastMC) > 0.02f) ||
                (fabsf(eyeGCur.tear   - eyeLastTE) > 0.015f) ||
                (fabsf(eyeGCur.xEye   - eyeLastXE) > 0.05f) ||
                (fabsf(eyeGCur.mWave  - eyeLastWV) > 0.03f);
      }
      else
      {
        // ★经典包也有 X 眼（晕）了：它变化时 ap/lid 也可能几乎不动，必须单独盯一眼
        dirty = dirty || (fabsf(eyeCur.xEye - eyeLastXE) > 0.05f);
      }
      // ★保底：每 3 秒强制重绘一次，防止静止时脏检测恒 false 把画面永远定格（曾导致"看着像没显示"）。
      if (now - eyeForceMs >= 3000) { eyeForceMs = now; dirty = true; }
      if (dirty)
      {
        if (gPack)
        {
          // ★顺序：两个眼盒 blit 完再画镜架 —— 眼盒右缘 170 会压掉鼻梁左端（166..170），
          //   反过来画就会被盖出一条缺口，看着像"眼镜断了一截"。
          eyesRenderGlass(eyeBuf[0], GL_BOX0_X, GL_BOX_Y, (float)GL_CX0, (float)GL_CY,
                          eyeGCur, eyeGX, eyeGY, apNow, -1.0f);
          eyesRenderGlass(eyeBuf[1], GL_BOX1_X, GL_BOX_Y, (float)GL_CX1, (float)GL_CY,
                          eyeGCur, eyeGX, eyeGY, apNow, +1.0f);
          eyesBlit(GL_BOX0_X, GL_BOX_Y, GL_BOX_W, GL_BOX_H, eyeBuf[0]);
          eyesBlit(GL_BOX1_X, GL_BOX_Y, GL_BOX_W, GL_BOX_H, eyeBuf[1]);
          eyesDrawGlassFrame();
          if (eyeMBuf)
          {
            eyesRenderMouth(eyeMBuf, eyeGCur.mOpen, eyeGCur.mCurve, eyeGCur.mWave);
            eyesBlit(M_BOX_X, M_BOX_Y, M_BOX_W, M_BOX_H, eyeMBuf);
          }
        }
        else if (qPack)
        {
          const float gxs = eyeGX * eyeQCur.gazeK;
          const float gys = eyeGY * eyeQCur.gazeK;
          eyesRenderOneQ(eyeBuf[0], Q_BOX0_X, Q_BOX_Y, (float)Q_CX0, (float)Q_CY,
                         gxs, gys, apNow, eyeQCur, -1.0f);
          eyesRenderOneQ(eyeBuf[1], Q_BOX1_X, Q_BOX_Y, (float)Q_CX1, (float)Q_CY,
                         gxs, gys, apNow, eyeQCur, +1.0f);
          eyesBlit(Q_BOX0_X, Q_BOX_Y, Q_BOX_W, Q_BOX_H, eyeBuf[0]);
          eyesBlit(Q_BOX1_X, Q_BOX_Y, Q_BOX_W, Q_BOX_H, eyeBuf[1]);
          if (eyeMBuf)
          {
            eyesRenderMouth(eyeMBuf, eyeQCur.mOpen, eyeQCur.mCurve, eyeQCur.mWave);
            eyesBlit(M_BOX_X, M_BOX_Y, M_BOX_W, M_BOX_H, eyeMBuf);
          }
        }
        else
        {
          const float gxs = eyeGX * eyeCur.gazeK;
          const float gys = eyeGY * eyeCur.gazeK;
          eyesRenderOne(eyeBuf[0], BOX0_X, BOX_Y, (float)EYE_CX0, (float)EYE_CY,
                        gxs, gys, apNow, eyeCur);
          eyesRenderOne(eyeBuf[1], BOX1_X, BOX_Y, (float)EYE_CX1, (float)EYE_CY,
                        gxs, gys, apNow, eyeCur);
          eyesBlit(BOX0_X, BOX_Y, BOX_W, BOX_H, eyeBuf[0]);
          eyesBlit(BOX1_X, BOX_Y, BOX_W, BOX_H, eyeBuf[1]);
        }
        eyeLastGX = eyeGX; eyeLastGY = eyeGY;
        eyeLastAp = apNow; eyeLastPk = pkNow;
        eyeLastLid = lidNow; eyeLastSq = squNow;
        // ★三套包共用这几个"上一帧"量（同一时刻只有一套在画），省三倍变量
        eyeLastMO = qPack ? eyeQCur.mOpen  : eyeGCur.mOpen;
        eyeLastMC = qPack ? eyeQCur.mCurve : eyeGCur.mCurve;
        eyeLastBL = qPack ? eyeQCur.blush  : 0.0f;
        eyeLastTE = qPack ? eyeQCur.tear   : eyeGCur.tear;
        eyeLastXE = gPack ? eyeGCur.xEye   : (qPack ? 0.0f : eyeCur.xEye);
        eyeLastWV = qPack ? eyeQCur.mWave  : eyeGCur.mWave;
        eyeLastSP = qPack ? eyeQCur.spiral : 0.0f;
      }

      // ★电压：放在脏检测【外面】—— 眼睛不动的时候电压仍然要更新。
      //   它自己内部比对 0.1V，没变就直接返回，所以这里每帧调也不浪费 SPI。
      eyesDrawBatt();
    }

    // ★2026-12-04 帧率改固定窗口计数（帧数/窗口时长），不再用 1/dt + EMA：
    //   后者对单帧抖动敏感、且会被启动瞬态污染。★静止时帧率只有 1~2 是正常的（脏检测在跳过帧）。
    fCnt++;
    if (now - lastFpsMs >= 2000)
    {
      fps = fCnt * 1000.0f / (float)(now - lastFpsMs);
      fCnt = 0;
      lastFpsMs = now;
      // ★2026-12-18 纳入静音门控：quiet 或 imutest 进行中都不打（README 9.33.1）
      if (!quiet && imuTestStage == 0)
        Serial.printf(">> eyes fps=%.1f mood=%u ap=%.2f gaze=(%+.2f,%+.2f) freeHeap=%u\n",
                      fps, (unsigned)eyeMood, eyeCur.aperture, eyeGX, eyeGY,
                      (unsigned)ESP.getFreeHeap());
    }
    vTaskDelay(pdMS_TO_TICKS(EYE_FRAME_MS));
  }
}

void eyesInit()
{
  if (!eyeOn) return;
  randomSeed(micros() ^ 0x5EEDu);
  // ★先把板载灯点成"待机色"：这一步和屏无关，屏起不来灯也照样亮着。
  //   之后 eyesTask 会按实际表情继续接管（它每帧比对 mood，变了才重写）。
#if EYE_LED_ENABLE
  eyesLedApply((uint8_t)EYE_CALM);
  eyeLedMood = (int8_t)EYE_CALM;
#endif
#if EYE_CS_PIN >= 0
  pinMode(EYE_CS_PIN, OUTPUT);
  digitalWrite(EYE_CS_PIN, LOW);   // ★屏 CS 低有效：开机拉低后一直保持选中
  Serial.printf(">> eyes: CS 由 GPIO%d 主动拉低（硬件不必再接 GND）\n", EYE_CS_PIN);
#else
  Serial.println(F(">> eyes: CS 由硬件接 GND（软件不控制）—— 用户已实测本机 CS→GND 正常；若日后换屏 CS 悬空/接 3V3 则必全黑"));
#endif
#if   EYE_BUS_MODE == 0
  eyeBus = new Arduino_ESP32SPI(TFT_DC, GFX_NOT_DEFINED, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED);
#elif EYE_BUS_MODE == 1
  // 标准 SPIClass：会真正跑 SPI.begin(11,-1,14) + spi_bus_initialize，并检查引脚 attach 结果。
  eyeBus = new Arduino_HWSPI(TFT_DC, GFX_NOT_DEFINED, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED, &SPI, true);
#else
  // 纯 GPIO bit-bang：speed 参数被忽略，但绝无"引脚没接上却报成功"的可能。
  eyeBus = new Arduino_SWSPI(TFT_DC, GFX_NOT_DEFINED, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED);
#endif
  Serial.printf(">> eyes: bus=%s  SCK=%d MOSI=%d DC=%d RST=%d  MISO/CS=GND  SPI_MODE0  MSB\n",
                EYE_BUS_NAME, TFT_SCK, TFT_MOSI, TFT_DC, TFT_RST);
  // rotation=1(MX|MV)：横屏且画面端正；ips=false 正常色
  eyeGfx = new NV3007_Tunable(eyeBus, TFT_RST, 1, false, 142, 428, 0, 0, 0, 0,
                              eye_init_mfg, sizeof(eye_init_mfg));
  if (!eyeGfx || !eyeGfx->begin(TFT_SPEED))
  {
    // ★屏幕起不来不能影响平衡：打印一行就彻底放弃，任务都不创建
    Serial.println(F("!! eyes: TFT begin FAILED (查 SCK=11/MOSI=14/DC=41/RST=42/BL=3V3) —— 已跳过，平衡不受影响"));
    eyeOn = false;
    return;
  }
  // ★★begin() 返回 true 只代表"这一串 SPI 写没报错"，**不代表面板真的应答了**：
  //   我们 MISO 根本没接（CS=GND、三线 SPI），读不回 ID，库没法验证面板在不在。
  //   所以"编译过了 + begin 成功 + 串口一切正常 + 屏还是黑"完全是可能且常见的组合。
  //   判断屏到底通不通，只能靠肉眼：发 `scr=1` 刷全屏红，见 eyesSelftest()。
  Serial.printf(">> eyes: begin OK @%dMHz, %dx%d, freeHeap=%u (MISO未接, 无法读ID验证面板)\n",
                (int)(TFT_SPEED / 1000000), eyeGfx->width(), eyeGfx->height(), (unsigned)ESP.getFreeHeap());
  if (eyeGfx->width() != SW || eyeGfx->height() != SH)
    Serial.printf("!! eyes: 尺寸 %dx%d 不是 %dx%d，检查 rotation/构造参数\n",
                  eyeGfx->width(), eyeGfx->height(), SW, SH);

#if EYE_BOOT_SPLASH
  // ★2026-12-04：原来的"红→绿→蓝 各 350ms"整块删掉，换成 MakerBaby logo 3 秒。
  //   用户原话：开机画面是红绿蓝闪烁一次么 把他去掉 换成我们makerbaby的logo显示2秒。
  //   ★替换后"屏通不通"的判据依然存在，只是改成了肉眼更舒服的形式：
  //       看得见 logo → begin + SPI + 背光 + 面板全通；
  //       黑屏         → 看上面那行 begin 打印，或串口发 `scr=1` 刷全屏红自查。
  eyesSplashLogo();
  Serial.printf(">> eyes: 开机 logo 已显示 3s (%dx%d, 居中 %d,%d)\n",
                LOGO_MB_W, LOGO_MB_H, (SW - LOGO_MB_W) / 2, (SH - LOGO_MB_H) / 2);
#endif

  // ★★2026-12-04：先分配眼睛/字幕缓冲（优先 PSRAM），必须在任何渲染之前。
  //   三色闪放在它前面是故意的 —— 先让用户用肉眼看清楚"屏和 SPI 是通的"，
  //   再报内存问题，免得把"缓冲分配失败"误判成"屏坏了"。
  //   拿不到就不建渲染任务：眼睛是装饰，不值得为它冒整机风险。
  if (!eyeBufAlloc())
  {
    eyeOn = false;
    return;
  }

  eyesPaintBg();
  eyeNextBlink = millis() + 1500;
  eyeNextGaze = 0;
  eyeNextPupil = 0;
  eyeLastAp = -1.0f;   // 强制第一帧画出来

  // 钉 core 0、优先级 1（与 wifi 同级）：400Hz 控制环在 core1，绝不抢它
  // ★★必须检查返回值：WiFi 任务 12288 + eyes 10240 ≈ 90KB 栈，堆不够时
  //   xTaskCreate 会静默失败 → 屏永远停在"黑屏"，而旧版这里无条件打印 "task on core0"（撒谎）。
  const BaseType_t rc = xTaskCreatePinnedToCore(eyesTask, "eyes", 10240, NULL, 1, NULL, 0);
  if (rc != pdPASS)
  {
    Serial.printf("!! eyes: task 创建失败 rc=%d freeHeap=%u —— 屏会一直黑，平衡不受影响\n",
                  (int)rc, (unsigned)ESP.getFreeHeap());
    eyeOn = false;
    return;
  }
  Serial.printf(">> eyes: task on core0 (%.1ffps target), freeHeap=%u\n",
                1000.0f / EYE_FRAME_MS, (unsigned)ESP.getFreeHeap());
}

void eyesSelftest(uint8_t idx)
{
  if (!eyeGfx)
  {
    Serial.println(F("!! eyes: eyeGfx 为空（begin 失败 / 屏已关）—— 看开机那行 begin 或引脚提示"));
    return;
  }
  // ★只递票：真正刷屏由 eyesTask 在 core0 做，避免 core1 控制环与 core0 并发操作 SPI。
  eyeTestIdx = (uint8_t)(idx % 5);
  Serial.printf(">> eyes: 已请求全屏自检 scr=%u（0红 1绿 2蓝 3白 4黑），4 秒后自动恢复\n",
                (unsigned)eyeTestIdx);
}

void eyesSetOn(bool on)
{
  eyeOn = on;
  if (eyeGfx) eyeOnChanged = true;   // ★同样只递票，刷屏交给 eyesTask
  Serial.printf(">> eyes %s\n", on ? "ON" : "OFF");
}

void eyesPrintState()
{
  const char *names[] = {"OFF", "CALM", "FOCUS", "HAPPY", "EXCITED", "SLEEPY", "DIZZY"};
  const uint8_t m = (eyeMood < 7) ? eyeMood : 0;
  Serial.printf(">> eyes: %s mood=%s ap=%.2f lid=%.2f sq=%.2f pk=%.2f gaze=(%+.2f,%+.2f) on=%d\n",
                eyeGfx ? "HW" : "none", names[m], eyeCur.aperture, eyeCur.lidDrop,
                eyeCur.squint, eyeCur.pupilK, eyeGX, eyeGY, eyeOn ? 1 : 0);
}
#endif // EYES_HW
