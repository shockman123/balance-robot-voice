/*
 * test_balance2.ino — 轮足机器人双轮平衡控制器
 * ============================================================================
 * 控制结构（只有两个式子，不做 PID 类/模板/多级继承）：
 *   MPU6050 → 互补滤波 → 俯仰角 θ / 角速度 ω
 *   [速度环 PI ~100Hz] → 倾角偏移 Δθ（±tmax）
 *       θ* = mid + Δθ
 *   [直立环 PD ~400Hz] → 电压 U → 限幅 → motor1/2.move()
 *   ★直立环 400Hz 而非 1kHz：I2C 读 MPU 已占约 50% 时间
 *
 * ---------------------------------------------------------------- 硬件引脚（本机实际接线，零冲突）
 *   M1 三相 4,5,6    EN 7        M2 三相 15,16,17   EN 18
 *   I2C-A SDA8  SCL9   MPU6050(0x68) + MT6701-A(0x06)
 *   I2C-B SDA12 SCL13  MT6701-B(0x06)     ← 地址相同，必须分总线
 *   舵机 GPIO1 / GPIO2（LEDC 50Hz，伸展量按"度"下发，走斜率软启动）
 *   ★MT6701 的 MODE 引脚必须置于 I2C 模式，否则读出来的是 PWM/ABZ
 *   ★电池电压检测 2026-11-19 恢复：GPIO10 分压（33k上臂/10k下臂，中点进 ADC1_CH9）
 *     8.4V满电→中点1.95V，7.4V空电→中点1.72V；电量% =(还原电压-7.4)*100
 *     BV_AUTO 默认 1 = 上电即自动采样；bv= 手填可随时覆盖（并自动关自动采样），adc=1 恢复
 *   ★电机走 MCPWM(SimpleFOC)、舵机走 LEDC，物理隔离
 *     不要用 ESP32Servo 库，它会抢 MCPWM 与 SimpleFOC 冲突
 *
 * ---------------------------------------------------------------- 电源 / 限幅
 *   voltage_power_supply = 8.0V（2S 直连 DRV8313 的 VM，不再升压）
 *   有效限幅 volt_limit = min(vlim_user, bv-0.5)
 *   总线掉到 7.4V 时命令自动缩进总线可给范围内 → 消除"命令电压超出总线
 *   → FOC 非线性 → 发抖"的根因（低于 7.4V 发抖就是这个）
 *
 * ---------------------------------------------------------------- 串口 921600
 *   （115200 下一行 110 字节要占 9.5ms，会打断控制环，所以必须高波特率）
 *   kp= kd= kps= kis= kds= ffg= mid= vlim= bv= sign= s1= s2= psign= bl= br= vmax= vacc= vdec= ymax= tmax= ftilt= skamp= skhz= sext= scon= st1= st2= kyaw= ssg= updir= upleg= upang= upms= uprel= smin= smax= smid= upfull= vb= pack= cyaw= upg= yawk= baud= emood= face= scr=
 *   stop  run  quiet  spin  chk  flip  st  def  here  eq  skate  eyes
 *   zcal  zshow  lite  pms=  dclr  midshow
 *     （清零电角缓存 / 查零电角 / 只留直立PD调kd / 打印间隔ms / 清超时计数 / 看 mid 准不准）
 *   act1 act2 act3 act0   （庆祝1 转圈 / 庆祝2 扭身 / 原地起立 / 卧倒 / 中止）
 *   src  vtest= afmt= asr
 *     （语音：诊断链路 / 台架开麦 / 声道格式 / 查链路）
 *   wifi=SSID,密码         （★换 WiFi：存 NVS 后重启）
 *   svodbg                （舵机诊断：不动时先看它）
 *   ★收到即生效并写入 NVS（namespace "balance"），断电不丢，没有 SAVE 命令
 *   ★★有效平衡方向 = sign × psign（乘积！）
 *      翻 sign 与翻 psign 效果完全等价，两个都翻 = 等于没翻。
 *      默认 sign=-1 psign=+1 → 发 "sign=-1" 什么都不会变；方向反了发 flip（只翻 sign）
 *      psign=-1 会把 θ 整体取反 → mid 自动跟着取反，否则平衡点跑掉、彻底站不住
 *
 * ---------------------------------------------------------------- WiFi（2026-12-03 起是 STA 模式）
 *   ★★为什么从 AP 改成 STA：AI 语音网关需要机器人和电脑在【同一个局域网】里互通，
 *     而且电脑自己还得能上外网（DeepSeek 云端）。连上 AP 之后电脑就没外网了，一定调不通。
 *   现在：开机用 NVS 里的 WiFi 名/密码连路由器（默认 SSID 占位 "your-wifi"）→ 拿到 DHCP 地址
 *        → 【屏幕上显示 5 秒 IP】→ 浏览器开 http://<IP>/ （或 mDNS 名字 wheelbot.local）
 *   连不上路由器 → 自动回退到无密码热点 "WheelBot" (192.168.4.1)，
 *        这样手机还能进去改网络，不用拆线。
 *   改网络三条路：串口 `wifi=SSID,密码` / 网页参数面板的网络表单 / 电脑端 `改网络.py`
 *   /      唯一页面：摇杆 + 功能按钮 + 折叠式参数面板（★2026-11-03 起 /tune 已合并进来）
 *   /ctrl  POST vx/yaw（归一化 [-1,1]）→ 回包里带 96 字节遥测 + 5 个按钮状态位
 *   /set   POST 参数名=值 / cmd=actN：与串口走同一条路 execCommand()
 *   /wifi  GET ssid=..&pass=.. → 存 NVS 后重启（网页表单 / 改网络.py 都走它）
 *   ★WebServer 钉在 core 0，控制环在 core 1 → 网页请求绝不阻塞平衡环
 *   ★★遥控页只依赖 /ctrl 这一个接口：遥测 + 按钮锁状态全在它的回包里，
 *     /params（1.2KB JSON）只在参数面板展开时读一次。少一种请求 = 少抢一次连接槽。
 *
 * ---------------------------------------------------------------- 舵机姿态（高度 / 压弯 / 动作）
 *   对外只用"伸展量(度)"下发，脉宽由 setStretch() 换算 —— 因为两侧镜像安装，
 *   同一个"伸展"动作在两边是 us 一增一减（SVD[2]），直接写脉宽必搞错方向。
 *   1° ≈ 1.5mm 抬升。伸展量 0 = 中位 1500us。
 *   ★伸展量下限卡在 0 是**保守值**：中位之下舵机其实还能再压约 5°，
 *     但那 5° 是留给压弯收腿的余量，所以常态不给用；动作（原地起立收腿）期间不转弯，
 *     那 5° 就全部用掉（见 actUpdate 里的 -5.0f）。
 *   ★★机身高度功能（hgt / hg 增益调度 / kdf 柔性补偿 / kScale）已于 2026-11-02 整条删除。
 *     原理备忘（以后要恢复的话）：抬高 → 质心到轮轴 ℓ 变大 → 平衡权限 A、B 都按 1/ℓ 掉 →
 *     必须按 ℓ 比例同补 kp/kd，85→120mm 是 +41%，不补就是"变软变晃"。
 *     删掉的原因是"不会调"：腿高固定后它恒等于 0，所有乘法都是恒等，留着只增加调参面。
 *   转向压弯（2026-10-29 回退为开环）：只看打舵量，不看姿态。
 *     外侧腿伸 `sext`×|sv|（默认 8°）、内侧腿收 `scon`×|sv|（默认 5°），sv 是摇杆左右量。
 *     ★开环没有反馈回路 → 不可能自激、不可能抖；sv 过零时 sOut/sIn 同时为 0，
 *       方向翻转时幅度也是 0，天然连续（这是闭环版做不到的）。
 *     方向实测与纸面推导相反，代码里已按实测修正；再反了发 ssg=-1，不用重烧。
 *   动作（网页三个按钮）：庆祝1 / 庆祝2 / 原地起立（actUpdate）
 *     ★★动作有【准入锁】(actGate)：
 *       · 庆祝1/2 是"平衡状态下的表演"，必须站稳 0.3s 才允许开始；全程 PD 在线保直立，
 *         中途一旦失稳（fell）立刻中止动作，把控制权还给 PD。动作期间屏蔽摇杆（原地语义）。
 *       · 原地起立只允许在【后仰 + 停住】的姿态触发：A ≈ +28.6（Δ=theta-mid 需 15~65°，
 *         角速度 <60°/s）。站着/前倒/侧翻/还在翻滚都会被拒绝，串口与网页都会给出原因。
 *     庆祝1 原地左右各转一圈 + 舵机上下摆动。偏航角没有传感器，靠左右轮速差积分估
 *       （yawAcc，标定系数 yawk=，转不够一圈调大、转超了调小）。
 *       ★旋转压差 cyaw=（默认 0.70V）+ 每段 350ms 线性斜坡。压差给大了会【转太快直接摔】。
 *     庆祝2 左右扭身 ×3（±5° 反相正弦，2.4s）。
 *     原地起立 三段：① 收腿到最低姿态（−5°，upleg= 默认 70ms）
 *       ② 用【最大电压后退】冲 upms=（默认 110ms，这是【最短】时长，保证冲量）
 *       ③ ★一立起来（|θ−mid|<15°）就立刻在 60ms 内把开环电压让位给 PD —— PD 的 D 项
 *          就是"刹车"。以前是"跑满时长直接撤力"，撤力=零力矩滑行，所以多给 10ms 就必过。
 *          一直立不起来才用兜底硬上限 upms+260ms。
 *
 * ---------------------------------------------------------------- ★不写任何文件
 *   LittleFS 的 flush() 要同步擦 flash，阻塞主循环几十毫秒 → 控制环掉频
 *   → 机器人每 3 秒失去支撑摔倒一次（实测）。所以本程序完全不碰文件系统，
 *   数据只走串口打印 + 手动复制。
 *
 * ---------------------------------------------------------------- 调试顺序
 *   1) kps=0 kis=0 只跑直立环：kp 加到有回正力，kd 压振荡
 *   2) ★kd/kp 目标 0.08~0.12 秒。比值太小 → "轻轻碰没事、手一快就倒"；Kp/Kd 必须一起加
 *   3) mid = 期望站姿的绝对角（读 A 值，或扶好发 here），0.5~1°/次微调
 *   4) 左右配平：架空发 eq → 差异 >10% 时用 bl/br 把【强的一边压下来】（系数 <1，见下）
 *   5) 速度环：kps 从 0.5~1.0 起步治直线漂移；一开就越冲越远 = kps/kis 符号反了
 *
 * ---------------------------------------------------------------- ★两种"漂移"必须分开（看打印行 Spd/L/R）
 *   Spd 大且 L≈R  → 直线漂移（两轮整体朝一边滚）→ 速度环 kps/kis 能治
 *   Spd 小但 L≠R  → 原地偏航（左右力矩不等）→ 速度环治不了，用 eq + bl/br 配平
 *   ★电池/供电不足是【两边一起】变弱，绝不会造成左右差
 *   ★bl/br 是【电压缩放系数】（输出级 vL = ... * balL）→ 强的一边要压下来，系数必须 <1
 */

// ★★★WebServer 等待上限（修"切页面卡 10 秒 / 遥控几秒失灵"）——四点必须一起记：
//   ① 宏【不能写在本文件】：使用点在库的 Parsing.cpp，草图 #define 只对 sketch.cpp 可见，
//      编译通过、无警告、毫无效果。只能写 build_opt.h（platform.txt 给所有单元加 @build.opt）：
//      LINE_WAIT=1200 / HEADER_WAIT=2000（库默认 5000/10000）。
//   ② build_opt.h【不能有任何注释】：它是 GCC 的 @响应文件，每个空格分隔 token 都算一个参数，
//      写块注释符号也会被当成参数，报 "cannot specify '-o' ... with multiple files"。
//   ③ 剩下那个裸 #define 覆盖不了，已直接改库 WebServer.h：DATA_WAIT 5000→300、CLOSE_WAIT 5000→500。
//      WebServer 单连接串行，一条半开连接会死守 5 秒，期间 /ctrl 全堵 → 固件 400ms 判松手。
//      ★300 < CMD_TIMEOUT(400) 是设计出来的顺序；★升级 ESP32 core 会冲掉，症状原样复现。
//   ④ 前端配套：fetch 无默认超时，死连接会让 inflight 永远为真 → 见 JS 的 TX_TO(250)+abort()。

#include <SimpleFOC.h>
#include <Preferences.h>
#include <esp_ota_ops.h>  // ★读当前 app 分区容量（打印 flash 账本用）
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiUdp.h>
#include <ESPmDNS.h>      // ★2026-12-03 STA 模式：wheelbot.local（地址会变，固定名字更好用）
#include <driver/i2s.h>   // ★语音：legacy 全双工 I2S（与独立工程 esp32_send_receive 完全一致）

// ★前向声明（放最顶部，覆盖所有调用点）：Arduino 的自动原型生成器看到手写声明就会跳过，
//   所以这两个原型必须在【第一个调用点之前】。1700 行附近 handParams/def 会调 applyVoltLimit，
//   而它定义在 2254 —— 没有这一行会报 "'applyVoltLimit' was not declared in this scope"。
float calcVoltLimit();
void  applyVoltLimit();
void  asrInit();           // ★语音链路初始化（只建任务，不占 I2S 引脚）
static void asrApplyFmt(); // ★运行时切换声道格式（串口 afmt=0/1）
// ★★2026-12-05：电量查询应答。execCommand 在 2000 行就要发 UDP，而 asrUdpTx
//   定义在 3000 行之后（语音区）—— 没有这条原型就是 'asrUdpTx' was not declared。
void  asrSendStatus();
void  asrSendEvt(const char* tag);   // ★2026-12-22 行程完成事件（EVT:GO/EVT:TURN → 网关）

// ===================== TFT 眼睛（NV3007 2.79" 142×428）=====================
//   ★2026-11-05 重新接入（2026-10-30 曾暂时摘掉去调画法，现在画法定稿了）。
//   模块自带硬件探测：没装 Arduino_GFX 库 / 屏幕没接 / begin 失败 → 只打一行提示，
//   全部退化成空函数，**绝不影响平衡**。所以不用再靠"注释掉 include"来关它。
//   接线：SCK=11 MOSI=14 DC=41 RST=42 CS=GND BL=3V3（和电机/舵机/I2C 都不冲突）
//   串口：`eyes` 开关屏幕，`face=0..6` 语音换表情（8 秒自动交还），`emood=0..6` 调试锁住不过期
//         （都给 -1 交回自动；★想看睁眼用 1，0 是闭眼），`pack=0/1` 切表情包（0经典 1Q版），
//         `scr=0..4` 全屏刷红/绿/蓝/白/黑 4 秒自检，`st` 末尾多打一行眼睛状态。
//   ★开机自动显示 MakerBaby logo 3 秒（EYE_BOOT_SPLASH）；SPI 数据总线由 eyes.h 的 EYE_BUS_MODE 选，默认 0=Arduino_ESP32SPI（与能亮的 TFT_EYES 同款）。
//   ★★关键：必须在 .ino 里显式 include Arduino_GFX 库！Arduino IDE 的依赖扫描器只扫 .ino/.cpp 里的
//     #include，不会深入扫 .h 里被 #if 条件包裹的 include → 不写这行，IDE 就不把 Arduino_GFX 加进编译
//     路径 → eyes.h 里的 __has_include 失败 → EYES_HW=0 → 整段屏幕代码被跳过 → 串口报"库未安装"。
//     加这行之后 IDE 才会发现库，__has_include 成功，屏幕代码编进固件。
#include <Arduino_GFX_Library.h>
#include "eyes.h"


// ===================== WiFi 摇杆遥控 =====================
// ★★2026-12-03 从【AP 模式】改成【STA 上网模式】—— 因为语音网关（PC 端）需要
//   机器人能和电脑在同一个局域网里互通，而且电脑自己还得能上外网（DeepSeek）。
//   AP 模式下电脑连上 WheelBot 就没有外网了，DeepSeek 一定调不通。
//
//   新规则：
//     1) 开机用 NVS 里存的 SSID/密码连路由器（默认 SSID 占位 "your-wifi"），拿到 DHCP 地址；
//     2) **连上后屏幕显示 5 秒 IP**，让人能抄下来 → 浏览器打开 http://<IP>/
//        （地址会变，所以还提供 mDNS：http://wheelbot.local/）；
//     3) 连不上就自动回退到 AP 热点 "WheelBot" (192.168.4.1)，
//        这样手机还能进去用 /wifi 或网页表单改网络，不用拆线；
//     4) 换网络有三条路：串口 `wifi=SSID,密码`、网页参数面板的网络表单、
//        电脑端 `改网络.py` 脚本。
#define WIFI_STA_SSID_DEFAULT "your-wifi"    // ★默认路由器（占位；烧录后用串口 wifi=SSID,密码 或网页面板配网，存 NVS）
#define WIFI_STA_PASS_DEFAULT ""
#define WIFI_STA_TIMEOUT_MS  12000          // 等连接的时限，超时回退 AP
#define WIFI_MDNS_NAME       "wheelbot"      // → http://wheelbot.local/
#define WIFI_AP_SSID   "WheelBot"            // ★回退热点（连不上 STA 时才开）
#define WIFI_AP_IP     IPAddress(192,168,4,1)

WebServer server(80);

// ★WiFi 运行态（放这里是因为 wifiTask 在下面、wifiInit 在更下面都要用；
//   放晚了 Arduino 的自动原型生成器管不到，会报 "not declared in this scope"）
static String wifiSsid, wifiPass;
static bool   wifiStaOk = false;

// ★★2026-11-03 两个页面合并成一页（修"从参数页切回遥控页要等 10 秒"）：
//   每次换页 = 一次新 TCP + 一次全新大 HTML，而 WebServer 是【单连接串行】的，任何一次握手/
//   发送卡住就干等 10 秒。合并后没有导航，参数面板是页内 <details>；/params 的 1.2KB JSON
//   也不再轮询（按钮状态改由 /ctrl 回包携带），遥控页只剩【一个】接口。

// ★摇杆遥控页（首页 /）。拖圆盘精灵 = 无人机摇杆手感；上=前进 下=后退 左右=小幅度转向；
//   松手/离开即归零。pointer 事件统一鼠标与触摸，HTTP POST /ctrl 节流 ~40ms(25Hz)，由速度环平滑。
static const char* PAGE_PAD = R"PADEND(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>WheelBot 遥控</title>
<style>
*{box-sizing:border-box;-webkit-user-select:none;user-select:none;-webkit-tap-highlight-color:transparent}
body{margin:0;background:#0d0f12;color:#e8eaed;font-family:system-ui,sans-serif;display:flex;flex-direction:column;align-items:center;min-height:100vh;padding:3vh 0 2vh}
h1{font-size:16px;font-weight:500;margin:0 0 4px;opacity:.85}
.sub{font-size:12px;opacity:.5;margin:0;text-align:center;padding:0 12px}
.pad{position:relative;width:min(74vw,272px,33vh);height:min(74vw,272px,33vh);margin-top:1.6vh;border-radius:50%;background:radial-gradient(circle at 50% 42%,#1b2a3a,#10151b);border:2px solid #243244;touch-action:none;flex:0 0 auto}
.knob{position:absolute;width:64px;height:64px;border-radius:50%;background:linear-gradient(145deg,#3a7bd5,#2a5fb0);left:50%;top:50%;transform:translate(-50%,-50%);box-shadow:0 4px 14px rgba(0,0,0,.5)}
.cross{position:absolute;background:#23323f}
.hv{left:50%;top:8%;width:1px;height:84%;transform:translateX(-50%)}
.vv{top:50%;left:8%;height:1px;width:84%;transform:translateY(-50%)}
.status{margin-top:8px;font-size:12px;font-family:monospace;opacity:.7;white-space:pre;text-align:center}
/* ★链路中断时标红（看门狗只在真的收不到回包时加这个 class） */
.status.bad{color:#ff5a52;opacity:1}
/* ★参数面板（原 /tune 独立页，2026-11-03 并进来）：默认收起，点开才读 /params */
.tp{width:min(92vw,360px);margin-top:10px;font-size:13px}
.tp summary{list-style:none;text-align:center;padding:9px 0;border-radius:9px;background:#1b2733;color:#8fb4d9;cursor:pointer;letter-spacing:.4px}
.tp summary::-webkit-details-marker{display:none}
.tp[open] summary{background:#243447;color:#cfe4fb}
.row{display:flex;align-items:center;justify-content:space-between;margin:5px 0}
.row label{flex:0 0 96px;opacity:.75}
.row input{flex:1;padding:7px 8px;font-size:15px;background:#1a1f26;color:#e8eaed;border:1px solid #333c47;border-radius:7px}
.hd{margin:12px 0 2px;font-size:13px;opacity:.5;letter-spacing:.5px;text-align:center}
/* ★行程微调按钮（2026-12-04）：点一下改 0.5° 立刻下发，用来"一格格试到机械限位再退半步" */
.jog{display:flex;gap:6px;margin:6px 0 2px}
.jog button{flex:1;padding:9px 0;font-size:13px;border:0;border-radius:8px;background:#242b34;color:#cfd6df;font-family:inherit}
.jog button:active{background:#33404f}
.btns{margin-top:8px}
.btns button{width:100%;padding:11px 0;font-size:15px;border:0;border-radius:9px;background:#2a6df4;color:#fff;font-family:inherit}
/* ★功能按钮区：两行三列（6 个位置，已用 4 个）—— 放在页面最上面，摇杆在下面 */
.acts{display:grid;grid-template-columns:repeat(3,1fr);gap:7px;width:min(92vw,360px);margin:2px 0 2px}
.acts button{padding:10px 0;font-size:13px;white-space:nowrap;border:0;border-radius:10px;background:#26374a;color:#dfe6ee;font-family:inherit;letter-spacing:.3px}
.acts button:active{background:#3a5570}
.acts button:disabled{opacity:.28;background:#1b2733;color:#7d8a99}
.acts button.ph{opacity:.10;background:#141c25}
/* ★滑冰开关：打开时高亮（绿），一眼能看出状态 */
.acts button.on{background:#1f6b4a;color:#d7ffe9;box-shadow:inset 0 0 0 1px #3fbf82}
.acts button.on:active{background:#2a8a60}
.lk{font-size:11.5px;opacity:.85;margin:4px 0 0;text-align:center;min-height:15px;color:#9fb3c8;letter-spacing:.2px}
/* 品牌标题：第一行红色粗体，第二行机构全称 */
.brand{font-size:23px;font-weight:800;color:#ff3b30;letter-spacing:.6px;margin:0 0 5px;line-height:1.1}
.brand2{font-size:13px;font-weight:600;color:#e8eaed;opacity:.92;margin:0 0 6px;text-align:center;padding:0 10px;line-height:1.3}
/* ★★本机 IP 条（STA 模式地址会变，页面上直接写着） */
.ipbox{width:min(92vw,360px);margin:0 0 8px;padding:7px 10px;border-radius:9px;text-align:center;
  font-size:12px;color:#9fb3c8;background:rgba(255,255,255,.05);border:1px solid rgba(255,255,255,.08)}
.ipbox b{color:#7fe3ff;font-weight:700;letter-spacing:.4px}
</style></head><body>
<div class="brand">MakerBaby</div>
<div class="brand2">创客宝贝AI实践基地-轮足机器人</div>
<!-- ★★2026-12-03：地址由路由器分配、经常变 → 页面上直接写当前 IP，屏幕开机也会显示 5 秒 -->
<div class="ipbox">本机 IP：<b id="rip">__ROBOT_IP__</b>　·　也可访问 <b>http://wheelbot.local/</b></div>
<!-- ★功能按钮在最上面：两行三列 = 6 个位置（已用 4 个，第 5/6 格留空） -->
<div class="acts">
  <button id="b1" onclick="cmd('act1')">庆祝1</button>
  <button id="b2" onclick="cmd('act2')">庆祝2</button>
  <button id="b3" onclick="cmd('act3')">原地起立</button>
  <button id="bd" onclick="cmd('lie')">卧倒</button>
  <button id="bs" onclick="cmd('skate')">滑冰</button>
  <!-- ★语音对话开关（2026-12-18 按用户口径定名）：没接电机时
       （服务器 running=0）用它开语音；★点开后会和卧倒一样弹选择页，选定左右才开麦。
       接上电机后服务器 running=1，这个按钮会自动变灰 —— 平衡时绝不会误开麦克风。 -->
  <button id="bt" onclick="cmd(bt.classList.contains('on')?'vtest=0':'vtest=1')">语音对话</button>
  <!-- ★★2026-12-17 新增 启动/停止：原来网页上根本没有 run/stop —— 点"起立"只会得到
       REJECT act3: STOPPED - send run first，用户就卡死在"网页控制不了起立"。
       现在先点【启动平衡】(run) 再点【原地起立】(act3)。FOC 自检失败时 run 会被拒，
       拒绝原因（查编码器接线 / zcal）直接显示在按钮下面。 -->
  <button id="bgo" onclick="cmd('run')">启动平衡</button>
  <button id="bstp" onclick="cmd('stop')">停止</button>
  <!-- ★★2026-12-21 模式切换（用户口径）：语音模式（默认）= 摇杆无效、语音可用；
       遥控模式 = 退出语音（麦克风关）、摇杆恢复。两种模式都和平衡无关 ——
       是为了不让"语音 + 25Hz 遥测/控制 HTTP"同时抢 WiFi 把链路挤卡。 -->
  <button id="bm" onclick="toggleMode()">模式:语音 ✓</button>
</div>
<div class="lk" id="lk">--</div>
<div class="sub">按住圆盘拖动 — 上=前进 下=后退 左右=转向<br>松手即停</div>
<div class="pad" id="pad">
  <div class="cross hv"></div><div class="cross vv"></div>
  <div class="knob" id="knob"></div>
</div>
<div class="status" id="st">--</div>
<div class="status" id="tel">--</div>
<!-- ★★参数面板：原来是独立页面 /tune，换页要等 10 秒。现在收在页面里，点开才读一次 /params。
     字段就是参数名（= 串口命令名），改一个数直接 Apply，不重载页面 —— 摇杆状态不丢。 -->
<details class="tp" id="tp">
<summary>参数调参（点开才读）</summary>
<form id="f" onsubmit="apply(event)">
<div class="row"><label>kp 直立P</label><input name="kp"></div>
<div class="row"><label>kd 直立D</label><input name="kd"></div>
<div class="row"><label>kps 速度P</label><input name="kps"></div>
<div class="row"><label>kis 速度I</label><input name="kis"></div>
<div class="row"><label>kds 速度D(阻尼)</label><input name="kds" step="0.01"></div>
<div class="row"><label>tmax 倾角上限</label><input name="tmax"></div>
<div class="row"><label>vlim 电压限</label><input name="vlim"></div>
<div class="row"><label>bv 总线V</label><input name="bv"></div>
<div class="row"><label>mid 零点</label><input name="mid"></div>
<div class="row"><label>vmax 前进</label><input name="vmax"></div>
<div class="row"><label>ymax 转向V</label><input name="ymax"></div>
<div class="row"><label>ftilt 摔倒角</label><input name="ftilt"></div>
<div class="row"><label>bl 左配平</label><input name="bl"></div>
<div class="row"><label>br 右配平</label><input name="br"></div>
<!-- ★★2026-12-21 轮子方向（用户报"左轮突然反了"）：s1/s2 = 左/右轮电压符号（只认 ±1），
     存 NVS 断电不丢。串口 `chk` 也能看。★改完方向后必须重新确认 mid/eq，反方向 = 平衡点跟着变。 -->
<div class="row"><label>s1 左轮方向</label>
  <select name="s1" onchange="qset(this)" style="flex:1;background:#131a26;color:#cfe3ff;border:1px solid #2a3a52;border-radius:6px;padding:4px 6px">
    <option value="1">1 · 正常</option>
    <option value="-1">-1 · 反转</option>
  </select></div>
<div class="row"><label>s2 右轮方向</label>
  <select name="s2" onchange="qset(this)" style="flex:1;background:#131a26;color:#cfe3ff;border:1px solid #2a3a52;border-radius:6px;padding:4px 6px">
    <option value="1">1 · 正常</option>
    <option value="-1">-1 · 反转</option>
  </select></div>
<div class="row"><label>st1 左腿</label><input name="st1"></div>
<div class="row"><label>st2 右腿</label><input name="st2"></div>
<div class="row"><label>kyaw 方向P</label><input name="kyaw"></div>
<div class="row"><label>yhold 转向延迟ms</label><input name="yhold"></div>
<div class="row"><label>upms 冲ms</label><input name="upms"></div>
<div class="row"><label>upang 收腿角</label><input name="upang"></div>
<!-- ★2026-12-04 舵机行程（度）：不用再改代码重烧，网页直接调。
     ★2026-12-21（README 9.45）：smin/smax/smid 的 7 个点动按钮和 upfull 已按用户口径移除
     （"没啥必要"）—— 行程用输入框 + Apply 就够；upfull 的功能退回串口命令 upfull=。 -->
<div class="hd">舵机行程（度）· 停机/躺倒时调</div>
<div class="row"><label>smin 腿最低</label><input name="smin" step="0.1"></div>
<div class="row"><label>smax 腿最高</label><input name="smax" step="0.1"></div>
<div class="row"><label>smid 中位偏移</label><input name="smid" step="0.1"></div>
<div class="row"><label>cyaw 转圈V</label><input name="cyaw"></div>
<!-- ★★2026-12-04 表情包：0=经典大虹膜（默认） 1=Q版卡通（眼+嘴+腮红，喜怒哀乐更明显） -->
<div class="hd">表情包</div>
<div class="row"><label>pack 表情包</label>
  <!-- ★★2026-12-04 修：这个 select 原来【没有 onchange】—— 选完不点 Apply 就一点反应都没有，
       用户的原话就是"我让他切换表情 没有成功"。现在选完立刻发一条 /set（只发这一个字段，
       不带整表，弱网下不会卡），和下面那个翻转按钮行为一致。 -->
  <select name="pack" onchange="onpack(this)"
          style="flex:1;background:#131a26;color:#cfe3ff;border:1px solid #2a3a52;border-radius:6px;padding:4px 6px">
    <option value="0">0 · 经典大虹膜</option>
    <option value="1">1 · Q版卡通（有嘴有腮红）</option>
    <option value="2">2 · 方框眼镜（银框 + 青绿虹膜）</option>
  </select>
</div>
<div class="jog">
  <button type="button" onclick="packt()">换下一套画风</button>
  <!-- ★表情自测：不下发任何指令，只是让人肉眼确认"这套包长什么样" -->
  <button type="button" onclick="faceb(3)">笑一个</button>
  <button type="button" onclick="faceb(2)">生气</button>
  <button type="button" onclick="faceb(5)">难过</button>
</div>
<div class="btns"><button type="submit">Apply</button></div>
</form>
<div class="status" id="tst">--</div>
</details>
<!-- ★★网络设置（2026-12-03）：机器人改成 STA 上网后，地址由路由器分配、经常变。
     开机时【屏幕上会显示 5 秒 IP】，页面上方也常驻显示，这里可以直接换 WiFi。 -->
<details class="tp" id="nw">
<summary>网络设置（换 WiFi / 看地址）</summary>
<form id="wf" onsubmit="wificon(event)">
<div class="row"><label>WiFi 名称</label><input name="ssid" placeholder="One more"></div>
<div class="row"><label>WiFi 密码</label><input name="pass" placeholder="your-password"></div>
<div class="btns"><button type="submit">保存并重启</button></div>
</form>
<div class="status" id="wst">--</div>
</details>
<script>
const pad=document.getElementById('pad'),knob=document.getElementById('knob'),st=document.getElementById('st'),tel=document.getElementById('tel');
const b1=document.getElementById('b1'),b2=document.getElementById('b2'),b3=document.getElementById('b3'),
      bs=document.getElementById('bs'),bd=document.getElementById('bd'),bt=document.getElementById('bt'),
      bgo=document.getElementById('bgo'),bstp=document.getElementById('bstp'),bm=document.getElementById('bm'),
      lk=document.getElementById('lk'),
      tp=document.getElementById('tp'),tst=document.getElementById('tst'),
      nw=document.getElementById('nw'),wf=document.getElementById('wf'),wst=document.getElementById('wst');
// ★网络设置：把 ssid/pass 发给 /wifi，机器人存进 NVS 后重启（重启后屏幕会显示新 IP）
function wificon(ev){
  ev.preventDefault();
  const ssid=(wf.ssid.value||'').trim(), pass=(wf.pass.value||'').trim();
  if(!ssid){ wst.textContent='★请填写 WiFi 名称'; return; }
  wst.textContent='正在下发…（机器人会重启）';
  fetch('/wifi?ssid='+encodeURIComponent(ssid)+'&pass='+encodeURIComponent(pass),{cache:'no-store'})
    .then(r=>r.text()).then(t=>{ wst.textContent='已保存，机器人即将重启；重启后屏幕上会显示新 IP'; })
    .catch(e=>{ wst.textContent='★下发失败：'+e; });
}
// ★★2026-12-21 语音/遥控模式切换：发 vmode= 后 80ms 内随 /ctrl 回包的状态位自动刷新按钮
function toggleMode(){
  const toVoice = bm.textContent.indexOf('\u9065\u63a7') >= 0;   // 当前是"模式:遥控"→切语音
  fetch('/set',{method:'POST',headers:H,cache:'no-store',body:'vmode='+(toVoice?'1':'0')})
    .catch(()=>{});
}
// ★★遥测挂在 /ctrl 的回包上（2026-11-03）：
//   为什么必须这么做 —— 串口线本身会给机器人一个很小的【外加阻尼/约束】，
//   用户实测"插上线它就纹丝不动，拔了线就 1Hz 慢荡"。也就是说：
//   **一插线就测不到要测的那个现象**。所以排障用的实时数据必须走 WiFi。
//   为什么不是新增一个 /tel 接口：ESP32 的 WebServer 是单连接串行的，多一种请求就是多抢一次连接槽。
//   /ctrl 本来就在 12.5Hz 跑 → 把 70 字节塞进它的回包 = 零额外请求 + 12.5Hz 采样
//   （1Hz 的振荡一个周期能取到 12 个点，够看波形了）。
//   ★和下面那句"别把状态塞进 /ctrl"不矛盾：那条针对的是 1.2KB 的 JSON（25Hz×1.2KB=30KB/s）；
//     这里是 70 字节（12.5Hz×70B=0.9KB/s），差 33 倍。
//   字段：A=俯仰角 S=整车轮速 T=tilt_offset(toff) U=直立环输出
const H={'Content-Type':'application/x-www-form-urlencoded'};
// ★死区/门限三个常量统一下移到下面 dz() 上面，别在这里重复声明（const 重复声明 = 整个脚本不执行）
// ★★摇杆死区三层：DEAD 圆形防手抖 / DZ 轴向重映射下限 / DRIFT 十字门限（绝对值，非比例）。
//   ★门限必须是绝对值：旧写法 `if (ax < ay*0.45) nx=0` 在满杆时要求横向推到 0.45 才不被清零，
//     越过 0.45 又被 dz() 放大成 0.31 → 0 与 0.31 之间没有过渡，现象是"要么不转、要么一下很大"。
//     台阶是门限造的，不是死区造的；只把 0.45 乘 0.8 无效（0.30 仍被清零）→ 判据本身必须换掉。
//   ★DZ 越大，重映射把 (1−DZ) 拉成满量程 → 同样位移指令更大（0.22→1.28×）：加死区 = 变灵敏。
const DEAD=0.10, MIN_MS=80;
const DZ=0.18, YAW_DRIFT=0.30, PITCH_DRIFT=0.30;
function dz(v){const a=Math.abs(v); return a<DZ?0:(v<0?-1:1)*(a-DZ)/(1-DZ);}
let active=false, tgt={vx:0,yaw:0}, inflight=false, lastTx=0, lastOk=0, rttMs=0, gen=0;
function reset(){knob.style.left='50%';knob.style.top='50%';}
// ★单槽发送器：在途时丢弃、只发最新值 —— 旧写法排队会在服务端恢复后回放一堆旧指令。
// ★★fetch 没有默认超时：一条半开 TCP 会让 inflight 恒为 true 达 30~120s，期间每帧都被丢弃
//   → 固件 400ms 判松手 → 车停、推杆没反应，等 TCP 自己超时才突然好。
//   TX_TO 必须 < CMD_TIMEOUT(400ms)；abort() 真关 socket，服务端立刻读到 FIN，不用干等 5 秒。
const TX_TO=250;
function tx(force){
  const now=performance.now();
  // 在途保护：真在途 → 丢这一帧；但 force（按下/松手那一下）只要在途已超 40ms 就放行，
  // 否则"按下立刻动"会被一条卡住的请求整个吃掉（改之前就是这样被吃掉的）。
  if(inflight && now-lastTx<TX_TO && !(force && now-lastTx>=40)) return;
  if(!force && now-lastTx<MIN_MS) return;
  inflight=true; lastTx=now;
  // ★abort 会真的关掉这条 socket；老浏览器没有 AbortController 就退化成"到点强放锁"，
  //   保证无论哪种情况 inflight 都不会被一条死连接永久占住。
  const g=++gen, t0=now;
  let ctl=null, to=0;
  if(typeof AbortController!=='undefined'){
    ctl=new AbortController(); to=setTimeout(()=>ctl.abort(), TX_TO);
  } else {
    to=setTimeout(()=>{ if(g===gen) inflight=false; }, TX_TO);
  }
  st.textContent='vx='+tgt.vx.toFixed(2)+'  yaw='+tgt.yaw.toFixed(2)+'  '+(rttMs?rttMs+'ms':'');
  // ★RTT 自测：屏幕上那个 "xx ms" 就是 /ctrl 的往返时间。**这是判断"卡不卡"的唯一硬指标**：
  //   <60ms 正常 / 60~200 有点慢 / >500 已经能感觉出来 / >1500 就是"卡住"了。
  //   以前只能靠"体感"，现在有数了 —— 出问题先看这个数，别再猜。
  fetch('/ctrl',{method:'POST',headers:H,cache:'no-store',
    body:'vx='+tgt.vx.toFixed(3)+'&yaw='+tgt.yaw.toFixed(3),signal:ctl?ctl.signal:undefined})
    // ★★回包里带着遥测（见上面那段注释）。用 r.text() 读出来直接显示 ——
    //   这是"拔了串口线也能看数"的唯一办法。读 body 不会多一次请求。
    .then(r=>r.text())
    .then(t=>{
      if(g!==gen) return;          // ★迟到的旧响应：不许拿它更新遥测（可能已是 0.5s 前的姿态）
      rttMs=Math.round(performance.now()-t0);
      lastOk=performance.now();
      if(t&&t.length>6){ tel.textContent=t; upd(t); }
    })
    .catch(()=>{}).finally(()=>{ clearTimeout(to); if(g===gen) inflight=false; });
}
// ★从遥测串末尾的 " F<8 位>" 取状态位（b可庆祝 u可起立 s滑冰 r运行 a动作中 v语音中 t台架语音 m语音模式）。
//   2026-11-03：这段原来靠 /params 的 1.2KB JSON 每 1.5s 轮询一次，现在零额外请求。
function upd(t){
  const i=t.indexOf(' F');
  if(i<0) return;
  const f=t.slice(i+2,i+10);
  b1.disabled=b2.disabled=(f[0]!=='1');
  b3.disabled=(f[1]!=='1');
  // ★滑冰：没站稳不能打开（和庆祝同一把锁），但已经打开时随时能关
  bs.disabled=!(f[2]==='1'||f[0]==='1');
  bs.classList.toggle('on',f[2]==='1');
  bs.textContent=f[2]==='1'?'滑冰 \u2713':'滑冰';
  // ★语音：只在卧倒时亮；卧倒中再点"卧倒"没有意义，直接禁掉
  if(bd) bd.disabled=(f[5]==='1');
  // ★台架语音开关（没接电机时用）：服务器 running=1 时按钮禁用，避免误开
  if(bt) bt.disabled=(f[3]==='1');
  if(bt){
    const on=(f[6]==='1');
    bt.classList.toggle('on',on);
    bt.textContent=on?'语音对话 \u2713':'语音对话';
  }
  // ★★2026-12-17 新增：启动/停止按钮跟随 running 位（f[3]）。运行中禁"启动"，停机禁"停止"。
  if(bgo){  bgo.disabled =(f[3]==='1'); bgo.classList.toggle('on',f[3]==='1'); }
  if(bstp) bstp.disabled=(f[3]!=='1');
  // ★★2026-12-21：语音/遥控模式位（f[7]）。语音模式下摇杆灰掉 + 固件忽略 /ctrl 输入（双保险）。
  if(bm){
    const vm=(f[7]==='1');
    bm.textContent=vm?'模式:语音 \u2713':'模式:遥控';
    bm.classList.toggle('on',!vm);
    pad.style.opacity = vm ? 0.45 : 1;
  }
  let s=(f[0]==='1'?'\u2713可庆祝':'\u2717需站稳')+(f[1]==='1'?' \u2713可起立':'\u2717需后仰');
  if(f[4]==='1') s+=' [动作中]';
  if(f[3]!=='1') s+=' [已停机]';
  if(f[5]==='1') s+=' [语音中]';
  if(f[7]==='0') s+=' [遥控模式]';
  lk.textContent=s;
}
// ★★2026-11-03 手感改进：**离开/回到中位的那一下绕过 80ms 节流**。
//   原来 pointerdown 和 pointerup 都可能正好撞上一次心跳（80ms 内）→ 被 MIN_MS 吃掉
//   → 最多白等 80ms 才发出去。这两下恰恰是"人最在意"的两下：按下要立刻动、松手要立刻停。
//   ★旧写法是 `lastTx=0` 绕过节流 —— 那是错的：lastTx 同时是**在途请求的起点**，
//     清零会让"在途多久了"这个判断失效（以为一条卡住的连接是刚发的）。
//     现在改成给 tx() 传 force 标志，只在"中位 ↔ 非中位"翻转时置真。
function setT(vx,yaw){
  const was=(tgt.vx===0&&tgt.yaw===0), now=(vx===0&&yaw===0);
  tgt={vx:vx,yaw:yaw};
  tx(was!==now);
}
function move(x,y){
  const r=pad.getBoundingClientRect();
  const cx=r.left+r.width/2, cy=r.top+r.height/2, R=r.width/2;
  let dx=x-cx, dy=y-cy, mag=Math.hypot(dx,dy);
  if(mag>R){dx=dx/mag*R; dy=dy/mag*R;}
  knob.style.left=(50+dx/R*50)+'%';
  knob.style.top=(50+dy/R*50)+'%';
  let nx=dx/R, ny=dy/R;
  // ★★十字门限（2026-11-03 从"比例"改成"绝对值 + 软淡出"）：
  //   目的：横划时另一轴漂几十像素要压成 0，但刻意推出来的量要保留。两种旧写法都在阈值处留台阶：
  //   · 比例版 `ax < ay*0.45`：分母是另一轴 → 门槛随杆量浮动（满杆 0.45、半杆 0.22），
  //     表现为"有时很灵、有时推到底都不转"；· 硬切版 0→0.146 仍是跳变。
  //   现在：主轴>0.5 且副轴<0.30 时，副轴按 (副轴/阈值)² 淡入 —— 小量压得狠、接近阈值几乎不压，
  //   曲线连续。实测：横向 0.28→yaw 0.078、0.35→0.207、0.50→0.39（旧版 0.28/0.34 全 0，
  //   0.46 突然跳到 0.31，正是"转不动 / 一下很大"的来源）。
  {
    const ax=Math.abs(nx), ay=Math.abs(ny);
    if (ay > 0.5) { const k=Math.min(1, ax/YAW_DRIFT);   nx *= k*k; }  // 在前后：横向淡出
    if (ax > 0.5) { const k=Math.min(1, ay/PITCH_DRIFT); ny *= k*k; }  // 在转向：前后淡出
  }
  if(Math.hypot(nx,ny)<DEAD){nx=0;ny=0;}
  // 上推 dy<0 -> ny<0 -> vx>0 前进；右推 nx>0 右转。★两个轴各自过死区+重映射
  setT(dz(-ny), dz(nx));
}
function end(){active=false;reset();setT(0,0);}
pad.addEventListener('pointerdown',e=>{active=true;pad.setPointerCapture(e.pointerId);move(e.clientX,e.clientY);});
pad.addEventListener('pointermove',e=>{if(active)move(e.clientX,e.clientY);});
pad.addEventListener('pointerup',end);
pad.addEventListener('pointercancel',end);
// ★80ms 心跳（12.5Hz）：按住不动时补发（防固件 400ms 超时停机），也是松手后 0 值的兜底通道。
//   ★2026-11-02 从 50ms 放宽到 80ms：每个 /ctrl 都是一条**全新的 TCP 连接**
//     （库强制 Connection: close，没有 keep-alive），而板子的 WebServer 是单连接串行的。
//     25Hz × 每次握手 = 把唯一的槽占满，任何一个连接出岔子就轮到"卡顿"。
//     12.5Hz 完全够用：固件侧还有 vacc/vdec 斜坡在平滑，摇杆本来就是人手 5Hz 的动作。
const HB=80;
let hbT=setInterval(tx,HB);
// ★★链路看门狗（2026-11-03）：每 250ms 看一次"上一次成功收到回包距今多久"。
//   正常心跳 80ms、RTT 60~200ms，所以 >800ms 一定是出事了（网络断了 / 服务端被占）。
//   以前"卡了"只能靠体感描述，现在**屏幕直接标红并打出中断时长** —— 现场一眼看到
//   "是我的手慢"还是"链路真的断了"，不用再回头猜。
//   ★判据用 lastOk（收到回包的时刻），不是 lastTx（发包的时刻）：发出去但没人应答
//     正是要抓的那种情况，用 lastTx 会永远显示"正常"。
setInterval(()=>{
  const now=performance.now();
  if(!lastOk){ lastOk=now; return; }   // 还没成功过一次 → 从这一拍开始计时（避免刚打开页面就闪红）
  const d=now-lastOk;
  const bad=d>800;
  st.classList.toggle('bad',bad);
  if(bad) st.textContent='!! 链路中断 '+Math.round(d)+'ms';
},250);
// ★★"离开页面就闭嘴"的监听器必须写在【脚本最末尾】（见文件底部）：
//   它要 clearInterval(hbT)，而 hbT 是上面才声明的 let —— 声明前引用会踩 TDZ，
//   事件一旦在初始化之前触发就 ReferenceError，清理逻辑整段失效。这不是理论问题。
// 功能按钮：直接发命令（act1/act2/act3/skate），不落 NVS，点一下即触发一次
// ★按钮的"锁"由遥测串的 F 位驱动（见 upd）：平衡才能庆祝，后仰停住才能起立。
//   被拒绝时固件回文本（REJECT actN: 原因），直接显示在按钮下面。
function cmd(c){
  st.textContent='cmd '+c;
  // ★不再 poll()：状态位 80ms 后就会随下一次 /ctrl 回包自己刷新
  fetch('/set',{method:'POST',headers:H,body:'cmd='+c})
    .then(r=>r.text()).then(t=>{ if(t&&t!=='OK') lk.textContent=t; }).catch(()=>{});
}
// ★★参数面板（原 /tune 页）：点开才读一次 /params，改完 Apply 再读一次。
//   平时**零请求** —— 这是"遥控页只剩一个接口"的另一半。
// ★2026-12-04 把 select 也收进来（表情包 pack 是下拉框）：readp/apply/jog 靠它统一读写
const IN=[...document.querySelectorAll('#tp input[name],#tp select[name]')];
async function readp(){
  try{
    const j=await (await fetch('/params')).json();
    IN.forEach(i=>{ if(j[i.name]!=null) i.value=j[i.name]; });
    tst.textContent='已读取 '+IN.filter(i=>i.value!=='').length+' 项';
  }catch(e){ tst.textContent='ERR '+e; }
}
async function apply(e){
  e.preventDefault();
  const b=IN.filter(i=>i.value!=='').map(i=>i.name+'='+i.value).join('&');
  try{
    await fetch('/set',{method:'POST',headers:H,body:b});
    tst.textContent='已应用'; readp();
  }catch(e){ tst.textContent='ERR '+e; }
}
// ★2026-12-21：jog() 点动函数已随 7 个行程点动按钮一起移除（无调用者）。
// ★表情包：0→1→2→0 三态循环（点一下立刻生效，眼睛任务会整屏重画一次）
//   ★三套名字必须和固件 eyePackName() 一字不差 —— 这里显示错，现场就会以为"切错了"
const PACKNAME=['经典大虹膜','Q版卡通','方框眼镜'];
async function packt(){
  const i=IN.find(x=>x.name==='pack');
  if(!i) return;
  const v=(parseInt(i.value||'0',10)+1)%3;
  i.value=v;
  try{ const r=await fetch('/set',{method:'POST',headers:H,body:'pack='+v});
       const t=(await r.text()).trim();
       tst.textContent = (t && t!=='OK') ? t : ('已切到 '+PACKNAME[v]); }
  catch(e){ tst.textContent='ERR '+e; }
}
// ★★2026-12-04 下拉框选完立刻生效（原来必须再点 Apply，用户以为"没成功"）
async function onpack(sel){
  const v=sel.value;
  try{ const r=await fetch('/set',{method:'POST',headers:H,body:'pack='+v});
       const t=(await r.text()).trim();
       tst.textContent = (t && t!=='OK') ? t : ('已切到 '+PACKNAME[parseInt(v,10)]); }
  catch(e){ tst.textContent='ERR '+e; }
}
// ★★2026-12-21 通用下拉框即时生效（s1/s2 轮方向）：把"自己的 name=value"单独发一条，
//   不整表提交 —— 弱网下和 onpack 同一个道理，只发一个字段不会卡。
async function qset(sel){
  try{ const r=await fetch('/set',{method:'POST',headers:H,body:sel.name+'='+sel.value});
       const t=(await r.text()).trim();
       tst.textContent = (t && t!=='OK') ? t : (sel.name+'='+sel.value+' 已生效'); }
  catch(e){ tst.textContent='ERR '+e; }
}
// ★★表情自测：face=3笑 / 2生气 / 5难过，8 秒后自动回去。
//   ★走 /set 的 face= 参数（不落 NVS），用来现场确认"这套包里的喜怒哀乐到底长什么样"。
//   ★把**板子的回话**显示出来，而不是自己拼一句：
//     看到 "face=3 已生效 8s" = 固件执行了（新固件）；
//     看到 "!! unknown param: face" = 固件旧了，或者命令根本没到。
async function faceb(m){
  try{
    const r=await fetch('/set',{method:'POST',headers:H,body:'face='+m});
    const t=(await r.text()).trim();
    tst.textContent = (t && t!=='OK') ? t : ('face='+m+' 已发（板子回 OK，看不出是否生效）');
  }catch(e){ tst.textContent='ERR '+e; }
}
// ★2026-12-21：jogt()/upfull 切换按钮已移除（用户口径"upfull 参数也不要了"），
//   需要时仍可用串口命令 upfull=0/1。
tp.addEventListener('toggle',()=>{ if(tp.open) readp(); });
// ★★离开页面就闭嘴：
//   只停 hbT（心跳），不再补发 keepalive 的 /ctrl —— 那一条会在切页面那一瞬
//   **新开一条 TCP 连接**，而板子的 WebServer 单连接串行，正是"换页要等 10 秒"的推手之一。
//   松手归零固件自己有 CMD_TIMEOUT(400ms) 兜底，这个 fetch 纯属多余。
addEventListener('pagehide',()=>{ clearInterval(hbT); });
// ★失焦（切 App / 锁屏）：先把指令归零，防止"人走了车还在跑"
addEventListener('blur',()=>{setT(0,0);});
reset();
</script></body></html>
)PADEND";

#define RAD2DEG 57.29578f
#define DEG2RAD 0.017453292f   // ★本文件自己定义（这个核的 Arduino.h 只有 DEG_TO_RAD / RAD_TO_DEG，
                               //   而文件里一直在用 RAD2DEG，所以两个都放在这里，风格统一）

// ===================== 引脚 =====================
// ★以下全部是【本机实际接线】，不是规划书里的假定值。
// ★★2026-12-17 硬件改版（用户确认）：新电路板上两路 FOC 驱动的 EN 都【硬接 3.3V】——
//   GPIO7（原 M1_EN）与 GPIO18（原 M2_EN）都不再接驱动器，GPIO7 整个让给 INMP441 的 SD。
//   由此：① 铁律 3「GPIO7 = M1_EN = MIC_SD」作废，开麦不再影响电机；
//         ② asrStop/asrApplyFmt 里"抢回 GPIO7"的逻辑全部删除（留着反而会把 mic SD 驱成输出）；
//         ③ 驱动器构造不再传使能脚（SimpleFOC en=NOT_SET，缺省即不碰任何 EN 脚）。
#define M1_IN1 4          // 轮子电机1 DRV8313 三相 -> GPIO 4/5/6
#define M1_IN2 5
#define M1_IN3 6
//  （旧 M1_EN=7 已随硬接 3.3V 取消，见上）
#define M2_IN1 15         // 轮子电机2 DRV8313 三相 -> GPIO 15/16/17
#define M2_IN2 16
#define M2_IN3 17
//  （旧 M2_EN=18 已随硬接 3.3V 取消，见上；GPIO18 空置）
#define I2C_A_SDA 8       // 总线A: MPU6050(0x68) + MT6701-A(0x06) —— 8/9 正是 ESP32-S3 默认 I2C
#define I2C_A_SCL 9
#define I2C_B_SDA 12      // 总线B: MT6701-B(0x06)，与总线A分开（地址相同）
#define I2C_B_SCL 13
#define SERVO1_PIN 1      // 舵机1（★2026-12-04 实测：插反了会完全不动，接线务必核对）
#define SERVO2_PIN 2      // 舵机2
#define SERVO_FREQ 50
// ★★★ 分辨率必须是 14，不能是 16 ★★★
//   ESP32-S3 的 LEDC 定时器是 14 位（SOC_LEDC_TIMER_BIT_WIDTH=14；老 ESP32 才是 20 位）。
//   core 3.x 的 ledcAttach() 一开头就判 `resolution > LEDC_MAX_BIT_WIDTH -> return false`，
//   于是**什么都不配置**：编译不报错、运行不报错、引脚上一个波形都没有 ——
//   这就是"舵机自始至终没动过"的真凶（旧版固定中位那版写的也是 16，从第一天就是坏的）。
//   14bit @ 50Hz → 1 个计数 ≈ 1.22us ≈ 0.11°，对舵机精度完全够用。
#define SERVO_RES  14
#define SERVO_MID_US 1500      // 中位（低姿态 = 滑块 0）
#define SERVO_US_PER_DEG 11.11f // 标准舵机 500~2500us 走 180° → 11.11us/度

// ★每边独立软限幅（左右不对称 = 镜像安装 + 机械虚位，实测值）
//   1号(左) 1280~1580 / 2号(右) 1420~1720；按 11.11us/度、中位 1500 换算，
//   两侧其实完全对称：伸展 +19.8° / 收缩 −7.2°。
//   ★2026-12-04 起这四个只是【机械参考极限】，实际行程由 svo_ext_min/max（可网页调）决定；
//     SERVO_US_HARD_* 是最后一道硬兜底 —— 参数怎么调，脉宽都不出这个区间。
#define SVO1_US_MIN 1280
#define SVO1_US_MAX 1580
#define SVO2_US_MIN 1420
#define SVO2_US_MAX 1720
#define SERVO_US_HARD_MIN 1000   // ★硬限幅下限：防参数误设把舵机顶死在机械限位（堵转烧舵机）
#define SERVO_US_HARD_MAX 2000   // ★硬限幅上限
// ★★行程的【机械极限】换算成度 —— 由上面四个 us 宏推导，不许手抄数字（改 us 宏这里自动跟）。
//   smin/smax 的合法范围就是这两条：用户只能【收窄】行程，不能调宽到机械限位以外。
//   调宽 = 顶死机械限位 = 堵转烧舵机，所以这里必须挡，光靠 SERVO_US_HARD_* 挡不住。
#define SVO_EXT_MAX_DEG ((SERVO_MID_US - (float)SVO1_US_MIN) / SERVO_US_PER_DEG)   // +19.80
#define SVO_EXT_MIN_DEG (-((SERVO_MID_US - (float)SVO2_US_MIN) / SERVO_US_PER_DEG)) // −7.20
#define SERVO_SLEW_US_S 800.0f   // 常态摆动速度 us/s（72°/s；全行程 2000us 约 2.5s）
#define SERVO_DEAD_US   1.5f     // 舵机输出死区 (us)：小于它不动，吃掉 LEDC 计数级抖动
#define SERVO_SLEW_STEER 1800.0f // 压弯时用的快斜率 us/s（162°/s，5° 只要 31ms）
                                 //   ★按 |sv| 在慢档 ↔ 快档之间连续混合：不打舵走慢档（调高度柔和），
                                 //     满舵走快档（压弯跟随得上）。见 loop 里 svo_slew 那一行。

// ===================== ★语音对话（AI 网关）2026-11-26 =====================
//   ★★2026-12-21 起语音只有 PC 网关一条路（Sophon 直连已整体移除）。
//   门控只有一处：asrWant = voiceMode && ((fell && actId != ACT_STANDUP) || asrBench || (running && vb));
//     fell=1 = 姿态超阈值 80ms 已切电机；ACT_STANDUP 虽在 fell 下但电机在出力，必须排除；
//     asrBench 是 vtest=1 的通道（网页按钮"语音对话"，下发时自动先 stop）。
//   卧倒(fell=1)直接开麦，不再弹任何选择页。
//   扶正(fell=0) 后 core0 的 asrTaskCtl 在 5ms 内关 I2S、停任务、通知 PC 关会话。
//   ★2026-12-21 新增平衡中语音：running 且 vb=1 也开麦（见 voiceWhileRun 声明处）。
//   链路：ESP32→PC:4444 645B(4B序号+1B能量+640B PCM)；PC→ESP32:4445 644B(4B序号+640B PCM)。
//     PC 发 "HELLO" → ESP32 回 "ACK" 并记住 PC 的 IP；开麦发 VOICE_ON、关麦发 VOICE_OFF。
//   ★引脚（2026-12-03 以"能出声的独立测试"为准）：21=BCLK、40=LRC、39=DIN、7=MIC。
//     旧代码照抄成 BCLK40/WS21 与接线相反 → 功放必哑；别被旧注释"BCLK21接GPIO40"带偏。
//   ★2026-12-17 硬件改版：GPIO7 只属于 MIC_SD（旧"M1_EN 共用"已随 EN 硬接 3.3V 取消，
//     开麦/关麦对电机零影响 —— 历史"只有一边轮子有力"事故的根源不复存在）。
#define ASR_BCLK_PIN     21      // MAX98357A BCLK / INMP441 SCK
#define ASR_WS_PIN       40      // MAX98357A LRC  / INMP441 WS
#define ASR_MIC_PIN       7      // INMP441 SD（2026-12-17 起独占，不再与 M1_EN 共用）
#define ASR_SPK_PIN      39      // MAX98357A DIN
#define ASR_SR           16000
#define ASR_PKT_SAMPLES  320
#define ASR_PCM_BYTES    (ASR_PKT_SAMPLES * 2)   // 640
#define ASR_UP_PKT       (5 + ASR_PCM_BYTES)     // 645
#define ASR_DOWN_PKT     (4 + ASR_PCM_BYTES)     // 644
#define ASR_PC_PORT      4444
#define ASR_ESP_PORT     4445
#define ASR_HI_PORT      4446   // ★"HI <IP>" 发现的专用端口：避开 4444（那是音频上行，电脑端语音网关占着）
// ★★2026-12-03：100 → 32。队列元素 = 1B cmd + 640B PCM（对齐 644B），
//   100 个就是 **64KB**，几乎把整块堆吃干：
//     播放队列 64KB + 四个任务栈 26KB + I2S DMA 10KB ≈ 100KB
//   → 开麦后 freeHeap 从 142KB 掉到 5.6KB → lwIP 分配不出 pbuf →
//     UDP 静默发不出去（计数照样 +1），PC 端 audio=0/s。
//   32 包 = 640ms 播放缓存，配合下行 PREBUF(4 包) 与丢包补静音完全够用。
//   ★2026-12-04 32→12：32 深占 20.6KB，把 176KB 堆压到只剩 3.8KB，下行 pbuf 分不到就丢包。
//     12 包=240ms 仍远大于 20ms 发包周期。★别再往上加：卡顿不是缓冲不够，是缓冲把堆吃干了。
//   ★★2026-12-11 12→24：那条结论**只对局域网 UDP 成立**。直连模式走公网 TLS，
//     到达抖动从"±2ms"变成"±几十~几百ms"，240ms 一抖就抽干 → 现场"播放有点卡"。
//     24 包 = 480ms，正好盖住公网常见抖动；代价 15.5KB（比 12 深多 7.7KB），
//     现在开麦后堆约 140KB，付得起。★网关模式也跟着变成 480ms，无害（只是多一点延迟余量）。
//   ★★★2026-12-11 24→40（用户第二轮反馈：「声音播放 0.5s 左右会卡一下，没那么连贯」）。
//     关键线索：**卡顿周期 ≈ 缓冲深度（0.5s ≈ 24 包）**。这是"被抽干"的典型签名 ——
//     公网 hiccup 或服务端突发推送超过 480ms，缓冲见底 → 补 20ms 静音 → 听出"卡一下"。
//     40 包 = 800ms，代价 25.8KB（比 24 深多 10.3KB）。
//     ★为什么不干脆 80 包：延迟会到 1.6 秒，对话就"接不上话"了。800ms 是听感与延迟的折中。
//     ★怎么确认到底该多深：`src` 命令会打 `播放队列 N/40 高水位 N 丢包 N`。
//       高水位长期贴着 40 或丢包在涨 → 还得再深/得治推送速率；
//       高水位只有 8~15 却仍然卡 → 不是缓冲问题，去查 TLS 读块与 I2S 写超时。
#define ASR_QUEUE_DEPTH  40
#define ASR_PREBUF_PKTS  4
#define ASR_PREBUF_MS    150
// ★2026-12-04 NEW_GAP 25→60 / MAX_FILL 10→25：旧值下连丢 500ms 就误判"新语句"，
//   会清 DMA 再预缓冲 80ms → 听感"咔一下断"。成片丢包时形成正反馈 = "一秒卡一次"。
//   ★补静音远好于清 DMA：最坏多一小段无声，而不是听出"断"。
#define ASR_NEW_GAP      60
#define ASR_MAX_FILL     25
#define ASR_REC_GAIN     4
#define ASR_RMS_TH       300.0f
// ★声道格式（2026-12-03）：0=MONO(ONLY_LEFT, 每帧2字节) / 1=STEREO(RIGHT_LEFT, 每帧4字节)
//   独立测试（能出声）用的是 STEREO；全双工那版用的是 MONO —— 两者的唯一差别。
//   串口 `afmt=0/1` 可运行时切换并重新安装 I2S，不用重烧固件就能 A/B。
//   ★线格式不变：上行仍是 645B 单声道 PCM，PC 端脚本不用改。
#define ASR_FMT_MONO   0
#define ASR_FMT_STEREO 1
volatile int asrFmt = ASR_FMT_MONO;
// ===================== 原地起立（功能3）2026-10-30 回退版 =====================
//   ★★用户口径（2026-10-30 第二次修正）：【机身从 0° 下压到 −5°，再向后退 110ms】。
//     原来是 −8°，实测"蹲得太多了，蹭到轮子"→ 收到 −5°（最多就 −5）。
//     A 压腿：舵机从伸展 0 压到 upang(−5°)，电机【完全不出力】，等到位（upleg 兜底）
//     B 冲刺：满压【向后】(updir=+1)，腿继续压着当支点 → 反扭矩把车身甩正
//     C 抬腿：默认【关闭】（uprel=0 = 腿一直压到交班）。想试"撤支点"再改成 50ms
//     D 交班：开环电压在 UP_MIX_MS 内线性让位给 PD（★不是"撤力"，撤力=零力矩滑行，见 13 号铁律）
//   ★复盘（为什么"冲量差 10ms 就成败"）：旧代码 `U=(inDrive&&!alreadyUp)?开环:0`，
//     冲刺结束到交还 PD 之间有一段【U=0 的零力矩滑行】—— 车带着角动量继续转、没人刹车。
//     所以 110ms 刚好、120ms 就必过。现在靠 UP_MIX_MS 让位 + PD 的 D 项当刹车。
#define UP_LEG_MIN_MS 35            // 压腿段绝对下限 (ms)：给舵机启动延迟留量，不能 0
#define UP_LEG_TOL_US 8.0f          // "到位"容差 (us)：约 0.7°，svoCur 与 svoTgt 差值小于它算到位
#define UP_EXT_MS     260           // 冲刺跑完还没立起来时，继续硬冲的兜底时长 (ms)
#define UP_MIX_MS     60.0f         // 交班混合时长 (ms)：开环电压线性让位给 PD，避免力矩台阶
#define UP_SLEW_US_S  6000.0f       // 起立段舵机斜率 us/s：5° 约 9ms，要"直接压到底"的快
//   ★2026-12-04 起立专用【深】限幅已删除：现在行程由 svo_ext_min/max（可网页调）统一管，
//     −5°、−7.2° 都落在同一个软限幅里。想压更深就改 smin，不再有第二套隐藏边界。
const float DEF_UPANG = -5.0f;      // 压腿角 (度) —— 用户：最多 −5°，再多就蹭到轮子
const float DEF_UPMS  = 110.0f;     // 冲刺时长 (ms) —— 用户：向后退 110ms
const float DEF_UPLEG = 280.0f;     // 压腿【最长等待】(ms)：正常到 −5° 就走，这里只兜底
const float DEF_UPREL = 0.0f;       // 抬腿时长 (ms)：0 = 不抬腿（回退版默认关闭）

// ★us 增大时是"伸展(+1)"还是"收缩(-1)"：实测 1号 1600 是收回 → -1；2号 1600 是伸展 → +1
//   （镜像安装，所以两侧符号相反。搞反了"左转"会变成"右转"×2，务必先确认）
const int8_t SVD[2] = {-1, +1};

// ★★★2026-11-02 删除"机身高度 hgt"整条链（用户口径：不会调，精简掉）
//   删掉的是：hgt/hgtf 命令、hg（增益调度比例）、kdf（柔性补偿）、kScale、updateKScale、
//   ELL_MID_MM/MM_PER_DEG/HGT_MAX_*、网页高度滑块、PD 里的 kScale 乘法。
//   ★为什么可以整条删干净：hgt 的作用只有两条 ——
//     ① 把腿的基准角度从 0 挪开（setStretch(i, hgt + s)）→ 现在是 setStretch(i, s)；
//     ② 抬高后按 ℓ 比例放大 kp/kd（kScale）→ 高度固定了，kScale 恒等于 1，乘法是恒等。
//   所以删掉之后**行为与"hgt 永远等于 0"完全等价**，一个数字都没变。
//   腿仍然归零位，转向压弯（sL/sR）和 st1/st2 腿中位微调都照旧。

// ★编译期防线：位宽超过芯片上限时直接编译失败，而不是运行时空转。
//   （这次就是踩了"运行时静默 return false"的坑，浪费了一天）
static_assert(SERVO_RES <= SOC_LEDC_TIMER_BIT_WIDTH, "SERVO_RES exceeds LEDC timer bit width (ESP32-S3 = 14)");

// ===================== 常量 =====================
#define POLE_PAIRS 7
#define SUPPLY_V 8.0f
#define ALPHA 0.98f          // 互补滤波 α（陀螺积分权重）
// ★★★2026-11-01 速度环从"每 N 帧"改成"每 N 微秒"（修"锁不住 / 3~5 秒猛退一下"的根因）。
//   旧写法 `每 10 帧跑一次` 是按 1000Hz 主循环设计的注释口径（10 帧 = 10ms = 100Hz），
//   但主循环实际只有 330Hz → 10 帧 = 30ms = 33Hz。外环掉到 33Hz 之后：
//     ① 和位置环（updateWheelSpeed 固定 10ms = 100Hz 积分）的【时间基准互相矛盾】；
//     ② 外环相位裕度被吃掉，和 330Hz 内环形成慢速极限环 —— 物理表现就是
//        "不碰它勉强站着，碰一下晃、晃完漂一点，隔几秒猛退一下"。
//     ③ 积分项用 `dt × 10` 近似 10 帧周期：单帧 dt 一抖（比如被串口打印拖到 3ms）
//        积分就多积 65%，等于给速度环灌噪声。
//   现在：固定 10ms 一次，积分用【实测间隔】，跟主循环频率彻底解耦。
//   ★10ms 刻意和 updateWheelSpeed() 的 10ms 对齐 —— 每次速度环都能吃到一份新鲜的轮速。
#define SPD_PER_US 10000UL   // 速度环周期 10ms = 100Hz（不随主循环频率漂移）
// ★★★速度环积分的"松手冻结窗口"(ms)：**从摇杆回中那一刻起**冻结这么久。
//   ★★2026-11-03 二次修正 —— 上一版判据是"|轮速| > 0.6rad/s 就算在滑行→冻结"，
//     自己复核时发现它**在坡上是失效的**：坡上后溜本来就是 0.3~0.5m/s（11~18 rad/s），
//     远大于 0.6 → 判成"在滑行" → I 还是冻着 → 坡上一辈子建立不起常驻倾角。
//     也就是说那个判据把"要治的病"排除在治疗范围之外了。
//   ⇒ 改成【时间窗】：松手后固定冻结 SPD_FREEZE_MS，与轮速无关。
//     需要冻结的其实只有"减速斜坡那一段"（vdec 从满速收到 0 = (13.5−0.3)/31.2 ≈ 0.42s），
//     那段时间 verr 很大，不冻必灌 windup。窗口一过就放行，坡上/慢溜立刻由 I 接管。
//   ★为什么不是"永不冻结、只靠 iLim"：iLim 只把权限钳在 2°，不阻止它在那 0.42s 里
//     一路冲到 2° 再慢慢退，那是"刹车时多一股后仰"。时间窗更干净。
#define SPD_FREEZE_MS 500
// ★★摔倒阈值（2026-11-01 改成运行时参数；2026-11-03 从 20 再放宽到 35）
//   旧值是硬编码 15°，问题是：**碰一下就跨过去 → 电机瞬间归零 → 必倒**，
//   而 15~20° 恰恰是"还有救"的区间（P 项早就贴满电压，是全扭矩救车的最好时机）。
//   一碰就倒 ≠ 增益不够，很多时候是"刚想救就被判死刑"。
//   代价：超过阈值的判据松了，斜靠墙/被卡住时电机可能一直使劲 → 用 stop 或扶起来。
//   运行时 `ftilt=30/40` 微调，不用重烧。
#define DEF_FTILT 35.0f      // 摔倒阈值默认值 (度)：|θ - mid| 超过它【并持续 FALL_CONFIRM_MS】→ 电机归零
// ★★2026-11-03 20° → 35°（用户口径："碰它的时候会超过 20°，一超就不再平衡了"）。理由：
//   ① 输出从 vlim/kp = 7/0.70 ≈ **10°** 起就已经顶到满压。也就是说 10° 和 20° 时电机的
//      输出**完全一样**（都是满压）—— 在 20° 切电，等于把 10°~20° 这段"满压救车"白扔了。
//   ② 20° 对一个 0.15m 重心高的倒立摆远没到"必倒"：真摔的动作特征是【角速度大】，
//      而 20° 只是"姿态偏了"，恰恰是最该给力的时刻。
//   ③ 阈值也不是越大越好：超过 ~45° 就算勉强救回来，车也已经飘出去很远了。
//   ★运行时 `ftilt=30/40` 可试，不用重烧。
#define FALL_CONFIRM_MS 80   // 超限要【持续】这么久才算真倒（瞬时尖峰 = 被碰了一下，不算）

// ★打印间隔 (ms)：默认 200 = 5Hz。★诊断"晃"的时候必须降到 40~50ms（20~25Hz），
//   否则 3~5Hz 的振荡在 5Hz 采样下直接混叠，看到的波形是假的 —— 等于闭眼调参。
//   运行时用 `pms=` 改，不用重烧。代价：921600 下一行约 1.1ms，20Hz 占带宽 2.2%，可接受。
//   ★它不进 NVS（纯诊断量），重启回 200。
uint32_t printMs = 200;
#define SERIAL_BAUD 921600   // ★115200 下一行 110 字节要占 9.5ms，会打断控制环

/* ==================== 双串口镜像（USB-CDC + UART0）====================
 * 现场现象（2026-12-11 15:0x）：「看不到任何串口打印信息」**并且**
 *   「发命令也没反应」—— 两件事同时发生，最可能的原因不是程序，
 *   而是**接的口和 Serial 映射的口不是同一个**：
 *   ESP32-S3 板子通常有两个 USB 口（原生 USB-OTG / 板载 USB-UART 芯片），
 *   ARDUINO_USB_CDC_ON_BOOT=1 时 `Serial` 只走原生 USB，UART0 那一路
 *   **一个字都不输出**；用户插在 CH343 那个口上，于是既看不到、发命令也进不来。
 *   （这和"程序崩了"长得一模一样，靠猜是猜不出来的，只能两路都打。）
 *
 * 做法：输出镜像到两路，输入也从两路读。
 *   · 只镜像**诊断/操作**相关的行（开机横幅、心跳、[AX]、命令回复），
 *     不做全局替换 —— 逐条改成 dbgOut() 反而容易漏、还看不清哪条走哪路。
 *   · GPIO43/44 在本工程没有被占用（已核对引脚表），所以 Serial0 可以安全启用。
 *   · CDC_ON_BOOT=0 时 Serial 本身就是 UART0，镜像会变成重复打印 → 直接关掉。
 */
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  #define DBG_MIRROR 1
#else
  #define DBG_MIRROR 0
#endif

#include <stdarg.h>
static bool dbg0Ok = false;        // ★UART0 那一路是否已经 begin 过（没 begin 时绝不写它）
static void dbgInit()
{
#if DBG_MIRROR
  if (dbg0Ok) {
    // ★setup 的双波特率提示已经把 UART0 起在 115200 → 这里只切波特率，别重复 begin
    Serial0.updateBaudRate(SERIAL_BAUD);
  } else {
    Serial0.begin(SERIAL_BAUD);    // UART0（板载 USB-UART 芯片那一路）
  }
  dbg0Ok = true;
#endif
}

// 两路都打（变参）。★buf 256 足够：调用点的行都很短，超长会被截断而不是崩。
static void dbgOut(const char* fmt, ...)
{
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.print(buf);
#if DBG_MIRROR
  if (dbg0Ok) Serial0.print(buf);
#endif
}
#define DEF_TMAX 5.0f        // 速度环输出限幅默认值 (度) = 最大加速权限
// ★★★加速度 ↔ 倾角换算（前馈用）：a = g·tanθ，所以【倾角权限】与【加速度权限】是一回事：
//     a_max = g·tan(tmax)（与轮径无关）；轮角加速度上限 = a_max / r。
//   ★★2026-11-03 实测：轮【直径 55mm】→ 半径 27.5mm（旧值 40mm 是把直径当半径了）。
//     改对后连锁三处：ACC_AUTH 21.5→31.2 rad/s²、0→满速 0.63s→0.43s、前馈倾角小 45%，
//     以及所有 rad×r 的毫米换算（位置环死区/限幅/显示）。★换轮子必须改这一行。
#define WHEEL_R_M   0.0275f  // 轮半径 (m)，27.5mm（直径 55mm）。★换轮子必须改它
#define WHEEL_BASE_M 0.180f  // 轮距 (m)，180mm —— 只用于偏航角估计（差速运动学），见 YAW_GEO_K
#define G_MPS2      9.81f
// ★"倾角权限 → 加速度权限"的唯一换算口（轮角加速度 rad/s²）
#define ACC_AUTH()  (G_MPS2 * tanf(max_tilt * DEG2RAD) / WHEEL_R_M)

float max_tilt = DEF_TMAX;   // ★运行时可调 (tmax=)：调大加速更猛，但更容易过冲
float fall_tilt = DEF_FTILT; // ★运行时可调 (ftilt=)：摔倒阈值，见上面 DEF_FTILT 的说明

// ===================== 遥控通道 =====================
// ★vmax / ymax 是【运行时可调】参数：串口 `vmax=8` 或网页参数面板里改，存 NVS，不用重新烧录。
float v_max   = 13.5f;   // 摇杆前后最大目标轮速 (rad/s) —— ★直接决定前进速度上限
                         //   ★2026-11-03 按真实半径重算：13.5 rad/s × 27.5mm ≈ **0.37 m/s（1.3 km/h）**。
                         //     （旧注释写 0.54m/s 是按 40mm 半径算的，偏大 45%。）
                         //   现场觉得慢就 `vmax=18`（→ 0.50 m/s，上限已放到 20 = 0.55 m/s）。★注意：真正的天花板是
                         //   `vlim`/总线电压——如果 `Spd` 顶不到目标值、车身越压越前，就是电压不够，
                         //   该动的是 `vlim`（或换更高压电池），继续加 vmax 只会让车一直前倾。
float yaw_max = 0.7f;    // 摇杆左右最大轮间压差 (V) —— 决定转弯幅度
#define VX_SIGN     1.0f     // 前后方向：若"上推反而后退"，改成 -1.0f
#define YAW_SIGN   -1.0f     // ★转弯方向：实测左右相反 → 取 -1（若又反了改回 +1）
// ★★遥测超时：心跳是 50ms，所以 250ms = 连丢 5 帧才判"断连"。
//   ★★为什么从 400 降到 250：现在松手/断连不再瞬断，而是【斜坡减速】，
//     所以超时窗口里机器人还在按原速跑 —— 这个窗口越短越安全（250ms × 0.37m/s ≈ 9cm）。
//   ★★★2026-11-01 又改回 400：实测连续转圈时"1 秒卡 0~3 次、舵机回中位又转回去"，
//     这是 250ms 被 WiFi 抖动误触发造成的（真断连少，误触发多）。
//     误触发的代价是【手感坏 + 舵机反复回中】，比多滑 6cm 更难受。
//     400ms × 0.37m/s ≈ 15cm；真要急停有 stop 命令，不必靠超时兜底。
//   ★如果 400 还卡，用 `st` 看 cmdDrop 计数确认，再考虑改网页端心跳/轮询频率。
#define CMD_TIMEOUT 400      // 遥控指令超时(ms)：松手/断连 >400ms 开始斜坡归零
// ★★遥控指令的非对称积分（用户口径：起步柔和、收油也柔和）：
//   目标不是阶跃而是一阶斜坡；旧写法"目标变小就立刻赋值"正是"松手急刹车"的根源。
//   ★ACC/DEC 必须按倾角权限重算：tmax=5° → a_max=0.86m/s² → 轮角加速度上限 21.5rad/s²，
//     前馈最多占 2/3 → vacc≈14、vdec≈18（0→13.5 用 0.96s，13.5→0 用 0.75s）。
//     旧值 40/80 要求 9.3°/18.1°，是权限的 1.9/3.6 倍 —— 从来没被跟上过，只是把速度环顶在
//     ±tmax 上做 bang-bang；那不是"更快"，是"更快地来回撞"。
//   ★想更快：先 tmax=6（a_max→1.03）再 vacc=20 vdec=22；★ACC 不要低于 8（再低发闷、跟不上手）。
float cmd_acc_vx = 40.0f;   // 起：rad/s²（运行时 vacc=，5~200）
float cmd_dec_vx = 80.0f;   // 停：rad/s²（运行时 vdec=，5~400）
#define DEF_VACC 40.0f
#define DEF_VDEC 80.0f
// ★后退限速（2026-11-02 用户口径："后退不需要，慢一些退就可以"；2026-12-21 改：
//   "后退速度现在稍微有点慢，调整到 2/3"）。前进满量程用手感调；后退给 2/3。
#define VX_REV_SCALE 0.67f

// ===================== ★语音行程指令（go= / turn= / jump，2026-12-21）=====================
//   网关把"往前走50厘米""左转90度"这类话解析成 go=50 / turn=90 发过来。
//   ★odo 符号自学习：wheel_speed 的物理方向没人敢纸面推（3 环符号链，见速度环注释），
//     所以起步 0.4s 后实测一次：若累计位移与指令方向相反 → goDirCal 翻号并纠正已累计值，
//     本次行程只多走 ~0.4s，下一次直接正确。turn 用 |Δhdg|（绝对值）根本不需要符号。
//   ★行程进行中：每帧刷新 cmd_ms（防 400ms 超时归零）、压住语音门控（见 asrWant 处），
//     且 actGate 拒绝新动作 —— 用户口径"动作过程中不要接收语音，到动作结束才可以"。
bool    autoDrv   = false;
float   autoDrvDir  = 1.0f;      // +1 前进 / -1 后退
float   autoDrvTgtRad = 0.0f;   // 目标 (rad) = cm×10/27.5
float   autoDrvAcc  = 0.0f;     // 轮速里程（调试参考，不参与完成判断）
float   autoDrvAccCmd = 0.0f;   // ★指令里程（v4 完成判据）：∫下发速度目标·dt，确定性
bool    odoCalDone  = false;    // （v3 遗留）轮速里程符号是否已判
bool    odoFlip     = false;    // （v3 遗留）轮速里程符号
uint32_t autoDrvT0  = 0;
bool    autoTurn   = false;
float   autoTurnTgt  = 0.0f;    // 目标转角 (度，恒为正)
float   autoTurnHdg0 = 0.0f;
float   autoTurnYaw  = 0.0f;    // 本行程实际下发的 cmd_yaw（含 turnCmdSign）
float   turnCmdSign  = 1.0f;    // "左转"→cmd_yaw 的符号：反了发 tdir=-1
float   turnEstScale = 2.0f;    // ★hdg 估计值偏小一倍的实测校正（2026-12-21）：转多发 tsc 小些
uint32_t autoTurnT0 = 0;
#define CMD_ACC_YAW  6.0f    // 打舵：V/s（0→0.7V 约 117ms）
#define CMD_DEC_YAW 12.0f    // 回中：V/s（0.7→0V 约 58ms），同样"进慢出快"
// ★舵机余量（任何腿动作都要守住，★数字按 SVO1/SVO2 软限幅实算，2026-11-02 核对）：
//     伸展余量 220us ≈ **19.8°** ／ 收缩余量 80us ≈ **7.2°**，**左右两侧相同**。
//   所以"收"永远比"伸"金贵 —— 比例 1:2.75，不是两侧不对称，是两个方向不对称。
//   ★历史备注：旧注释写过"左 4.5° / 右 9°"，对应的是当年 1550/1400 的限幅，
//     现在限幅是 1580/1420，两侧都是 7.2°。**改限幅就要回来重算这一行。**
// ★2026-10-29 回退：压弯幅度回到 steer_ext / steer_con 两个常量，直接写舵机
//   （不再绕 roll 目标角）。定义见下面「★转向压弯」小节，串口 sext= / scon=。

// ===================== 全局状态 =====================
float kp_bal = 0.5f, kd_bal = 0.02f;   // 直立环
float kp_spd = 0.0f, ki_spd = 0.0f;    // 速度环（★起步全 0 = 只跑直立环）
// ★★2026-12-21 速度环 D 项（用户提议，治"原地前后 ±3cm 摆动"）：
//   PI 相位滞后 90° —— 轮速偏了它才出力，刹过头→反向漂→再刹，形成低频极限环。
//   D 项对速度误差求导（≈轮加速度反馈）提前一拍出力 = 加阻尼。
//   经典自平衡车速度环用的就是 PD 而不是 PI。kds=0 = 关闭（默认，行为与旧版一致）。
//   调法见速度环实现处的注释（从 0.02 起步）。注意 kp_spd/kds 存 NVS 键不同，别混。
float kds_spd = 0.0f;                  // 速度环 D 增益（deg per rad/s²），0 = 关闭
float mid_angle = 0.0f;                // 中位角
float vlim_user = 4.0f;                // 用户设定的电压限幅意图（vlim= 写入，存 NVS）
float bus_volt  = 8.4f;                // 总线电压：ADC 自动采样（默认）或 bv= 手填。用于限幅，万用表测 VM 对 GND
float volt_limit = 4.0f;               // ★有效限幅 = min(vlim_user, bus_volt-0.5)，控制环/FOC 都用它
                                      //   ★8.4V 直连 → 电机端约 7.4V；bus 掉到 7.4V 时自动封顶到 6.9V，避免命令超出总线可给范围导致发抖

float loopHz = 500.0f;                 // 控制环频率（网页 /params 实时回读）
// ★★ 老固件实测结论：sign=+1 时平衡方向是【反的】，-1 才正确 → 这里默认就设 -1，
//    烧进去即是对的。万一这台机子的极性不同，现场发 sign=-1 或 sign=1 现场翻，不用重刷。
float sign_all = -1.0f, sign1 = 1.0f, sign2 = 1.0f;
// 俯仰角/角速度符号：若 MPU6050 装反了（A 值与实际倾斜相反），发 psign=-1
float psign = 1.0f;

// ------- 电池电压 ADC 采样 + 电量百分比（2026-11-19 恢复，33k/10k 分压）-------
//   分压：电池正 →33k→ GPIO10(ADC1_CH9) →10k→ GND。分压比 = 10/43 ≈ 0.2326
//   还原：Vbat = adc_mV/1000 × (43/10) = adc_mV × 4.3
//   电量：2S 锂 7.4V(空) ~ 8.4V(满)，线性映射 pct=(V-7.4)*100
#define VBAT_DIV_K    4.3f     // (33+10)/10，分压还原系数
#define VBAT_EMPTY    7.4f     // 0% 电压
#define VBAT_FULL     8.4f     // 100% 电压
#define VBAT_PIN      10       // GPIO10 = ADC1_CH9（WiFi 安全，不受 WiFi 干扰）
#define VBAT_SAMPLE_MS 200     // 采样周期（200ms，慢速，电池电压不需快）
int   batt_pct = -1;            // 电量百分比 0~100（-1=还没采到有效值）
bool  bv_auto  = true;          // true=ADC 自动采样覆盖 bus_volt；bv= 手填时自动置 false

// ===================== ★零电角缓存（2026-11-01，修"开机偶尔两个电机反向"）=====================
//   根因：initFOC→alignSensor 会通 3V 电把转子拖到电角度 270° 再读角度，这要求【轮子能自由转】。
//     放地上/腿撑住时转子转不动 → 读到假角度 → 零电角偏 → 两轮力矩方向随机 = "这次反、下次不反"。
//   对策：一旦 zero_electric_angle ≠ NOT_SET，库里的对齐整段被跳过（FOCMotor.cpp:908），开机不动电机。
//   代价：第一次必须【架空】标定。缓存错了（换电机/磁铁）→ 架空后发 `zcal` 清缓存重新标。
float zeroE1 = NAN, zeroE2 = NAN;   // NAN = 从未标定过（只判 isfinite，与库里的 NOT_SET 无关）

// ★原地起立的冲刺方向（功能3 专用）。U 的这一项直接决定轮子往哪滚，但它的符号要经过
//   sign_all / sign1 / sign2 / 电机 direction 四层，纸面推不准 —— 2026-10-29 实测：
//   U 取 + 才是【后退】（U 取 - 时轮子往前跑）。
//   ★★2026-10-30 回退：起立要【向后退 110ms】→ 默认回到 +1。
//     上一版（向前）存过 −1 的板子，NVS 迁移块会自动改回 +1（见 loadPrefs 末尾）。
//   ★以后再反了，发 updir=-1 / updir=1 即可，不用重烧（存 NVS）。
float up_dir = 1.0f;


// ★起身冲刺【最长】时长 (ms)。现在只是兜底上限：一旦立起来（!fell）就提前交班给 PD，
//   所以给大一点没坏处（旧版"0.5s 冲过头"的问题已被条件交班解决）。
float up_ms = DEF_UPMS;

// ★A 段压腿等待 (ms)：舵机压到 up_angle 之后等这么久再开冲（用户：间隔 0.1s）。
//   ★实际开冲 = 等满 up_leg_ms 且舵机已到位；没到位就再等一个 up_leg_ms 兜底（见 loop）。
float up_leg_ms = DEF_UPLEG;

// ★C 段抬腿时长 (ms)：冲刺跑完后，在这么长时间内把腿从 up_angle 抬回 0°（用户：0.05s）。
//   ★这一段电机仍在满压 —— 抬腿只是撤掉支点，让身体能转过去，不是撤力。
float up_rel_ms = DEF_UPREL;

// ★★★收腿目标角度 (度，负 = 收缩)。2026-10-29 用户实测：
//   "舵机必须是收回之后再向后冲，容易起来；你现在是同时的，可以收回到 −4 度再冲电机"。
//   → ① 目标由 −5° 改 −4°（当年限幅只到 1550us≈4.5°，−5° 会被静默夹成 −4.5°、两边还不对称）。
//        ★2026-11-02：限幅已放到 1580/1420 = 两侧都能压 7.2°，所以 −5°（DEF_UPANG）
//          现在**完全落在常态范围内**，不再需要深限幅兜底。这条历史因果要留着，
//          否则下次看到"−5 也能起来"会以为限幅没生效。
//     ② 冲刺的启动条件不再是"等够 upleg 毫秒"，而是【舵机真的到位】（见 loop 里 legDone）。
// ★2026-12-04 起 up_angle 只是"upfull=0 时的压腿深度"；upfull=1 则直接压到 smin（行程最下）。
//   实际生效值统一由 standupDepth() 出，页面「舵机行程」那一块改 smin/smax/smid/upfull 即可。
float up_angle = DEF_UPANG;

// ★交班起始时刻（0 = 还没开始交班）。起身动作专用，actStart 里清零。
uint32_t upHandAt = 0;
// ★冲刺开始时刻（0 = 腿还没压到底）。B 段时长 upms 从这里起算，而不是从按键起算。
uint32_t upDrvT0 = 0;
// ★抬腿段开始时刻（0 = 还没开始抬腿）。只用于打一行日志确认"抬腿 + 仍满压"。
uint32_t upRelT0 = 0;

// ★左右轮力矩配平系数（1.0 = 不补偿）。电压型 FOC 的对称性陷阱：
//   I = V/R —— 两轮相电阻/磁链不同 → 同样电压 ≠ 同样力矩 → 机器人会慢慢偏航（看着像"漂移"）。
//   ★注意：电池/供电不足是【两边一起】变弱，绝不会造成左右差。
//   所以左右差 = 电机/机械个体差异 → 用 eq 测出来，把【强的一边压下来】（例：左轮强 10% → bl 0.90）。
float balL = 1.0f, balR = 1.0f;

float theta = 0.0f;        // 俯仰角 (度，互补滤波后)
float gyro_dps = 0.0f;     // 俯仰角速度 (度/秒，已扣零偏)
// ★2026-12-17 IMU 全轴诊断：陀螺另外两根轴（readMpu 的 14 字节 burst 里本来就有，
//   以前只取了 gy）。平衡环不用它们，`imutest` 硬件自检用 —— 换模块/换安装后
//   一眼看出三根陀螺轴的健康度和漂移。
float gx = 0.0f, gz = 0.0f;
// ★D 项直接吃陀螺、不做软件滤波（2026-11-01 复盘：D 项的敌人是【延迟】不是【噪声】，
//   25Hz 低通会自激已删；DLPF 94Hz 总延迟 ~3.8ms）。
//     要降噪就动 MPU 内部的 DLPF（不额外加延迟的那一档），别在回路里挂软件滤波。
float gBiasY = 0.0f;       // 陀螺零偏
float wheel_speed = 0.0f;  // 整车轮速 (rad/s，正 = 沿 motorV 正方向)

// ===================== ★位置环已于 2026-12-21 整体删除（用户决策）=====================
//   为什么删：kpos 是"守在原地点"的保持环，但它的三道安全闸（被推即解除武装、
//   停稳 0.6s 才接管、修正上限仅 12mm/s）让它实际不可见 —— 用户实测"kpos=0 和 0.5
//   没有任何区别"。而"往后推它会往前收"的行为来自速度环 PI（把轮速拉回 0），天生就有。
//   历史记录：9.35 曾用它 + 接管冻结治"隔 1 秒大抖"，根治后它就只剩摆设价值。
//   若哪天要"展台守点"，从 git 历史（或本文件备份）整段恢复。

// ===================== ★方向保持环（heading hold）2026-10-29 新增 =====================
//   用户反馈："原地不控制还是会转圈漂移" —— 根因是**没有偏航角反馈**。
//   左右轮力矩只要差一点点（电池、轮胎、地面、bl/br 残留），车头就会慢慢偏，
//   偏了之后机器人在 pitch 上还是平衡的，所以不会有任何东西把它拉回来 → 越走越绕圈。
//   ★这就是缺了一个 yaw 环，和"速度环管速度"互补：速度有人管了，方向没人管 → 必须补一个。
//   ★角度从哪来：没有磁力计/编码器测偏航，只能用【左右轮速差积分】（差速驱动运动学）：
//       dψ = (vL − vR) / L · dt      L = 轮距
//     换成"度"并合并系数：  dψ(度) = (spdL − spdR) · YAW_GEO_K · dt
//     YAW_GEO_K = (r/L)·(180/π)，r=27.5mm、L=180mm → 0.1528·57.3 ≈ **8.75**（由宏算，别手填）
//   ★这个估计会【打滑就漂】，所以：① 只在轮子真的在转时积分（静止冻结，不积噪声）
//     ② 偏差超过 YAW_GIVEUP_DEG 判为打滑/被搬动 → 重设目标，不硬扛
//   ★P 就够了（用户口径也对）：偏多少补多少压差，没有积分就没有 windup，
//     和位置环/速度环都不抢同一根轴（它只动左右【差】，不动共同的 U）。
float hdg      = 0.0f;   // 偏航角估计（度；正 = 车头向右转，推导见 updateWheelSpeed）
float hdg_tgt  = 0.0f;   // 目标朝向（用户转向时跟随，松手后锁定）
float kyaw     = 0.02f;  // 方向保持 P 增益 (V/度)，0 = 关闭
float yaw_corr = 0.0f;   // 本帧方向环输出（V，叠加在左右压差上）
const float DEF_KYAW = 0.02f;

// ★★2026-11-19 松手回正手感：延迟锁定目标朝向。
//   问题：松手瞬间 cmd_yaw_lp 一跌破 YAW_FREE_V 就锁 hdg_tgt，但车身惯性还在转，
//        方向环把"多转的那几度"往回拽 → 手感像"松手后往回走一点"。
//   对策：松手后先等 yaw_hold_ms（默认 300ms）让惯性转完，再锁定【延迟结束时刻的朝向】。
//        期间 hdg_tgt 继续跟随 hdg（方向环不介入）；窗口一过就冻结为新目标并保持。
//   ★=0 退回旧行为（松手立即锁定）；调大=惯性转更久才锁定。参数 yhold=，存 NVS。
float yaw_hold_ms = 300.0f;
const float DEF_YHOLD = 300.0f;
uint32_t yawReleaseT0 = 0;   // 松手下降沿时间戳（0=尚未松手/未计时）
#define YAW_GEO_K      ((WHEEL_R_M / WHEEL_BASE_M) * RAD2DEG)  // = (0.0275/0.18)·57.3 ≈ **8.75** 度 per (rad/s·s)
//   ★2026-11-03 从硬编码 12.7 改成由 WHEEL_R_M / WHEEL_BASE_M 算出来 ——
//     原来那个 12.7 是 r=40mm 时代的，换成真实 27.5mm 后偏大 45%；
//     而且它和庆祝1 用的 `yaw_k`(12.0) 本来是同一个物理量、却写了两个值。
#define YAW_P_DEAD     3.0f   // 死区（度）：±3° 以内不较劲（轮速差估计本身有几个度的噪声）
#define YAW_P_MAX      0.35f  // 修正压差上限 (V)：ymax 默认 0.7，最多用一半
#define YAW_FREE_V     0.10f  // |cmd_yaw_lp| 超过它 = 用户在主动转向 → 松开方向盘（目标跟随）
#define YAW_RUN_VS     0.12f  // 轮速低于它 = 车没动 → 冻结积分（不积噪声）
#define YAW_GIVEUP_DEG 120.0f // 偏差超过它 → 判打滑/被搬动，重设目标，不硬扛

// ===================== ★转向压弯（左右腿伸缩）2026-10-29 回退版 =====================
//   ★★"看 roll 调舵机"那套闭环已整段删除：几何增益≈1:1，加上滤波 45ms + 舵机 30ms + PWM 20ms
//     贴着稳定边界，叠上层门控/淡入淡出怎么调都在"抖"和"不回中位"之间；而且它与松手回正天然
//     冲突（纯 P 环要维持补偿角就必须留稳态误差）。回到【开环】：只看打舵量不看姿态 ——
//     没有反馈就不可能自激。满舵时外侧腿伸 sOut=|sv|×sext、内侧收 sIn=|sv|×scon，把车身往弯里压。
//   ★收缩余量只有 7.2°，所以"收"最多给 5~6°；★哪边伸由 ssg 决定；★sv 已是斜坡，这里不再限速。
// ★★2026-11-02 用户口径"摆动幅度减小 20%" → 8/5 → 6.4/4.0。只改默认值没用（NVS 会覆盖），
//   必须发一次 `sext=6.4 scon=4.0` 才生效。
float steer_ext = 6.4f;    // 外侧伸展（度）  串口 sext=，0~12
float steer_con = 4.0f;    // 内侧收缩（度）  串口 scon=，0~6（收缩余量 7.2°，别超 6 留余量）
const float DEF_SEXT = 6.4f, DEF_SCON = 4.0f;
float sv_dbg    = 0.0f;    // 本帧归一化打舵量（-1..1），仅供 st 观察
float spdL = 0.0f, spdR = 0.0f;
float spd_int = 0.0f;      // 速度环积分
float tilt_offset = 0.0f;  // 速度环输出
// ★★★前馈倾角（2026-11-02 新增，"角度和速度要配合"）。
//   反馈是"错了才改"，前馈是"想做就先把姿态摆好"。斜坡一开始就给出 θ=atan(a/g)，
//   速度环的 P/I 只需要修残差 → 不再需要把误差顶到 tmax 才动 → 消灭 bang-bang 波浪。
//   串口 `ffg=` 调增益：1.0 = 完全按物理量补，0 = 关掉（= 回到旧行为，用来 A/B 对比）。
float tilt_ff  = 0.0f;     // 已低通的前馈倾角（度）
float ff_gain  = 0.0f;     // ★默认 0 = 关闭（先让基线能站，再单独验前馈）
const float DEF_FFG = 0.0f;
float vdesPrev = 0.0f;     // 上一拍的速度目标（用来求 a_des = dv/dt）
float verrPrevSpd = 0.0f, dErrFSpd = 0.0f;   // ★速度环 D 项历史（原函数内 static，挪出来便于清零）

// ===================== ★★原地保持模式（pose hold，2026-12-25）=====================
//   用户口径：「机器人被推开之后还会尝试往回走…我没有位置环啊？…我需要的效果是，
//     即使他被推走了、或者被人转动了，就保持到当前位置或者角度…不要管脚上的编码器，
//     我觉得是这里的影响…尤其语音模式下，我可能让他站在我旁边，给他推到我旁边去保持平衡。」
//   ★真凶（两份，都是轮编码器算出来的，跟位置环无关）：
//     ① 速度环 PI(kp_spd/ki_spd/kds_spd)：vdes=0 时 verr=-wheel_speed → 积分累积成
//        "把轮子转回停止点"的力 → 被推后先刹车再倒回去（手感像位置环）；
//     ② 偏航保持 kyaw：hdg 由左右轮速差积分 → 被拧走一个角度后 yaw_corr 把车头拧回去。
//   ★做法：待机/语音模式（没有摇杆/自动行程/动作）时【整套旁路】速度环与偏航环：
//        tilt_offset = 0、yaw_corr = 0，只剩直立环 PD → 推走就停在新位置、拧到哪就朝哪。
//     进入/退出时 speedReset() 清积分与前馈历史，过渡不踹脚。
//   ★语音"往前走 20cm / 左转 90°"（autoDrv/autoTurn）与摇杆操作期间会自动退出本模式，
//     那些功能仍用原来的速度环/偏航环，不受影响。
//   ★串口/网页：hold=1 开（默认）、hold=0 关。存 NVS。
//   ★★9.59d 语义收窄（业主定案"速度 PID 就是为了锁位，旁路全删，回到 12-25 之前"）：
//     poseHold 现在【只管偏航】——待机被拧到哪就朝哪；前后永远由速度环锁位
//     （旁路分支、poseHoldPrev 进入沿复位、锚点弹簧 hpk/hkd 全部删除）。
bool  poseHold = true;
const bool DEF_POSEHOLD = true;

// ===================== ★★颗粒填充计时器（2026-12-26，原沙漏重做）=====================
//   用户口径：「别侧了算了，直接开始计时…不要沙漏了。从上面落下来更多的块，
//     满了时间就到；没满时我晃动，它会像液体一样流动的感觉。颗粒即可，希望炫酷」。
//   ★流程：网关发 CMDhg=<秒> → hgState=2 **立即开算**（不等侧倾）→ 按毫秒真实倒计时
//     → 到点 hgState=3 + core0 响两遍提示音 + EVT:HG 回网关播报「时间到啦」。
//     屏幕渲染（颗粒下落/液面晃动）全在 eyes.h 的 eyesDrawHourglass()，晃动输入 = 横向重力角。
//   ★hgFlip：横向角的符号镜像（屏幕左右和实际反了就发 hgflip 切一次，不落 NVS）。
//   ★★跨核：hg= 在 core0 置状态，hourglassUpdate() 在 core1 的平衡环里读改写
//     → 这些量必须 volatile。uint32_t 在 ESP32 上是 32 位、读写本身原子，不需要加锁。
static volatile uint8_t  hgState = 0;        // 0=off 2=running 3=done（1 已废弃）
static volatile uint32_t hgTotalMs = 0;
static volatile uint32_t hgStartMs = 0;
static volatile uint32_t hgRemainMs = 0;
static volatile bool hgDoneReq = false;   // 到点请求（core0 的 hgTask 负责响铃+EVT，别在平衡环里 i2s_write）
static volatile uint32_t hgDoneAt = 0;    // ★9.54 到点时刻：state3 满 4 秒由 core1 自动退回表情页（0=未到点）
static volatile bool hgFlip  = false;     // ★2026-12-26 二调：业主实测"往左躺沙往右走"= 当前映射反的；仍不对就发 hgflip 切回

// ===================== ★★顶牛游戏（2026-12-26，9.56 建 / 9.58 重做）=====================
//   玩法（业主二调口径）：「切换表情，说'放马过来吧'；只要推一下它，它检测到就开始
//   往前搡我 + 嗯嗯使劲声；松手了立即检测到并保持平衡」。
//   ★9.58 三态机：HOLD(原点保持+等推) → CHARGE(全力往前搡) → 松手泄力回 HOLD。
//     · CHARGE = 【速度目标接管】：vdes=gmPushV 喂给原版速度环 PI/前馈/D（不旁路！）
//       —— 手掌顶住轮子 → verr 恒大 → PI 顶到钳位 = 全力对抗（9.57 的 3° 偏置太弱，
//       业主实测"推我的力气也很小"，根因就是旁路后没有 I 积分蓄力）。
//     · 搡的瞬间 speedReset + 预填积分（0.5·iLim）= 力量立刻就在，不用等积分爬升。
//     · 泄力 = 检测到空转前窜（vel>0.06m/s）→ gmVdes=0 + speedReset（I/前馈/D 瞬清）
//       → 轮速正大 → P 项强刹，站住回原点。表情同步交还（eyeForceMood=-1）。
//   ★计分：轮速里程计 gmOdo(rad) 积分，物理米 = ×WHEEL_R_M。符号坑 → gmsign 现场翻。
//   ★★跨核：gm= 在 core0 置状态，gmStep/gmUpdate 在 core1 读改写 → volatile。
static volatile uint8_t  gmState = 0;         // 0=off 2=playing 3=done（结算展示）
static volatile uint32_t gmEndMs = 0;         // 开局时刻 + 时长
static volatile uint32_t gmDoneAt = 0;        // state3 起：4 秒后自动回表情页
float gmPushV = 3.0f;     // 搡的速度目标 (rad/s)：手掌顶住时 PI 靠它蓄出全力
float gmKp    = 3.5f;     // 回位弹簧 (rad/s)/m：被顶退 0.1m → 0.35 rad/s 往回
float gmKd    = 0.35f;    // 回位阻尼：抵消接近原点的速度，防过头
float gmWin  = 30.0f;     // 判负线（cm）：被顶退超过它 = 玩家赢
float gmSign = 1.0f;      // 轮速→物理前进 的符号（现场不对就发 gmsign=-1）
static volatile float gmOdo = 0.0f;           // 里程计（rad，gmSign 后，+=wheel_speed·dt）
static volatile float gmMinPos = 0.0f;        // 本局被顶退最远（m，正值）
static volatile uint8_t gmSub = 0;            // 子状态 0=HOLD保持等推 1=CHARGE往前搡
static volatile float   gmVdes = 0.0f;        // gmStep 产出的速度目标（速度环里接管 vdes）
static volatile uint8_t gmEvtReq = 0;         // 事件票：1=顶上 2=松手 3=快输了 4=结束
static volatile float   gmEvtCm = 0.0f;       // 事件携带：被顶退 cm
static volatile uint8_t gmEvtRes = 0;         // 结算：0=它赢 1=玩家赢 2=KO摔了 3=平局

// ===================== ★★裁判转盘「真心话大冒险」（2026-12-30，9.60 建）=====================
//   玩法：小派卧倒桌子中央当转盘，轮子着地原地差速自转，最后【精确停在某个玩家的座位方向】
//   （2 人 180° / 3 人 120° 分区；业主口径："最后转到的位置就刚好是人的座位"）。
//   不需要平衡（卧倒时 fell=1，平衡本来就不出力）、不做拍击检测（业主已否）。
//   · 座位标定：1 号 = 进入转盘（js=<人数>）那一刻机身的正前方；2/3 号按均分角。
//   · 航向来源 jssrc=0（默认）：陀螺重力投影 ω_v=(gx,gy,gz)·(ax,ay,az)/|a| —— 卧倒后
//     竖直轴不与任何机身轴对齐，投影法对任意倾角都精确，且【不受轮子打滑影响】
//     （编码器差速积分会被桌面打滑吃掉一大截角度，指人就不准了）。起转前抓一帧
//     重力方向当投影轴（静止时最干净），待命期慢速在线跟踪陀螺零偏。
//   · jssrc=1：编码器差速兜底档（打滑误差用 jsk 现场补：少转了调小/转过头调大）。
//   · 符号不猜（本项目铁律）：巡航阶段实测"压差方向→航向变化方向"（jsGainSign），
//     锁定环直接用实测符号，不存在"写反了一头冲出去"的可能。
//   ★★跨核：js=/jsp= 在 core0 置状态，jsUpdate/积分/输出级在 core1 读改写 → volatile。
static volatile uint8_t  jsState   = 0;   // 0=off 2=当裁判（卧倒待命）
static volatile uint8_t  jsPlayers = 0;   // 玩家数 2/3
static volatile uint8_t  jsSpinReq = 0;   // jsp=1 → 转一次（票）
static volatile uint8_t  jsEvtReq  = 0;   // 事件票：1=停稳指人 2=转盘失败（超时）
static volatile uint8_t  jsEvtWho  = 0;   // 指到的玩家号 1..3（失败时发 0）
static volatile uint8_t  jsRefSeat = 1;   // ★9.60o 当前机身正对着的座位号（每次开转
                                          //   以它为锚重排座位图；停稳后更新为本局指中的人）
static volatile uint8_t  jsPhase   = 0;   // 0=待命 1=巡航 2=锁定 3=停稳/收场
static volatile float    jsHdg     = 0.0f; // 自转航向（度，累计不回绕）
static volatile float    jsBias    = 0.0f; // 陀螺竖直轴零偏（度/秒，待命期在线跟踪）
static volatile float    jsAxisX = 0.0f, jsAxisY = 0.0f, jsAxisZ = 1.0f; // 起转时抓的重力方向（机身系）
float    jsK       = 1.0f;   // 编码器档打滑补偿（少转了调小/转过头调大；陀螺档不用）
float    jsCruiseV = 1.7f;   // 巡航差速电压（★9.60l 2.3→1.7：业主"再慢一点，之前不是电压问题"；
                           //   真卡住有 jsBoost 自动加压兜底，不用怕低速起不了步）
uint8_t  jsSrc     = 0;      // 航向来源 0=陀螺投影 1=编码器
float    jsGs      = 1.0f;   // 陀螺档符号（总指到镜像方向就发 jsgs=-1）
// --- core1 内部相位机（不跨核，无需 volatile）---
static float    jsTarget   = 0.0f;  // 本次目标航向（度）
static float    jsDir      = 0.0f;  // 巡航方向 ±1
static uint8_t  jsWho      = 0;     // 本次目标玩家号
static int8_t   jsGainSign = 0;     // 实测：压差 +1 → 航向 +/−（0=还没测出）
static float    jsGainSum  = 0.0f;  // 巡航期符号累计
static float    jsNudge    = 0.0f;  // 锁定期抗堵转顶劲（V）
static float    jsBoost    = 0.0f;  // 巡航期抗堵转加压（V）：1.8V 顶不开静摩擦时逐级加
static float    jsDH       = 0.0f;  // 最近一个 10ms 拍的航向增量（度）
static volatile float jsWdbg = 0.0f; // 诊断：最近一拍的陀螺竖直轴角速度（度/秒）
static volatile float jsWenc = 0.0f; // 诊断：最近一拍的编码器差速角速度（度/秒）
static float    jsGpk      = 0.0f;  // 诊断：本次自转 |陀螺| 峰值（°/s，接近250=量程削顶）
static uint32_t jsSpinT0 = 0, jsLockT0 = 0, jsSettleT0 = 0, jsStallT0 = 0, jsUpT0 = 0;
static uint32_t jsNudgeT0 = 0, jsDbgT0 = 0;
static uint32_t jsBudgetMs = 9000;  // ★9.60h 动态看门狗：按本次要转的角度给时（2.3V 慢速
                                    //   转不完 2~3 圈就撞 9s 上限被放弃 = "有修正但轮不到它"）
static uint8_t  jsPulseOn  = 0;     // ★9.60i 脉冲爬步：1=脉冲输出中 0=滑行观测中
static uint32_t jsPulseT0  = 0, jsPulseMs = 0;
static float    jsPulseH0  = 0.0f;  // 本脉冲起点的航向（诊断：每步实际走了多少度）
static uint32_t jsWordAt   = 0;     // 选中大字（WORD 视图）显示时刻，3.5s 自动回表情页
static volatile uint8_t jswShow = 0; // ★9.60k jsw=1 手动大字显示自转航向（业主没法看串口，
                                     //   要在屏幕上直接看 yaw 角验证陀螺；自转中也常显）
#define JS_VMAX       3.0f    // 锁定期电压钳位（最终仍受 volt_limit 钳）
#define JS_LOCK_ENTER 80.0f   // 巡航→锁定切换的剩余角（度；提前切，留出刹车距离）
#define JS_TOL        3.0f    // 判"已对准座位"的角度容差（度；指着人 ±3° 足够）
// ★★9.60i 锁定改【脉冲爬步】（业主口径："脉冲式的那样转，力量不能减，少了转不动"）：
//   卧姿轮子静摩擦大，比例降压的最后一段必然顶不开摩擦 → 干等/超时。改成：每一步都
//   用固定全力度 JS_PULSE_V 短脉冲（时长∝剩余角），脉冲间滑行、用陀螺重新量剩余角
//   —— 不依赖电压-转速的标度，每步都重新修正，误差不累积；停在 ±3° 内。
#define JS_PULSE_V      2.6f  // 脉冲电压（全力度，不许减——减了破不了静摩擦）
#define JS_PULSE_MS_DEG 5.0f  // 每度脉冲时长 (ms/deg)：40°→200ms
#define JS_PULSE_MIN_MS 15UL  // 最近距离的最小脉冲（15ms≈2~3°，配合 ±3° 容差能收敛）
#define JS_PULSE_MAX_MS 400UL
#define JS_PULSE_GAP_MS 180UL // 脉冲间滑行观测窗（ms）
#define JS_SETTLE_MS  200UL   // 进入容差后保持多久才算停稳

// ===================== ★★原地保持"位置锁定"（2026-12-26，9.59/9.59b）=====================
//   业主铁律："不再检测推搡，就要保持站立锁定位置"。进入保持 = 锚定当前位置，
//   之后弹簧+阻尼死锁在锚点上；被推 = 弹簧拉回（钳 ±2.5° 不硬顶、不摔）。
//   ★9.59d：锚点弹簧 holdOdo/hpk/hkd 已随旁路一并删除（速度环 PI 本身就是锁位环）。

// ★速度环整体清零（stop / run / zcal / lite / def / 动作 共用）。
//   ★★★tilt_ff 和 vdesPrev 必须一起清：只清 spd_int 的话，恢复那一拍
//     aDes = (0 − 旧 vdes)/0.01 会被夹到 ±aAuth → 前馈瞬间给满 ±tmax 倾角，
//     等于"一启动就被踹一脚"。这是前馈类功能最常见的副作用，必须在清零处成对出现。
static inline void speedReset() {
  spd_int = 0.0f;  tilt_offset = 0.0f;
  tilt_ff = 0.0f;  vdesPrev = 0.0f;
  verrPrevSpd = 0.0f; dErrFSpd = 0.0f;
}
// ★积分是否顶到抗饱和钳位（诊断用，"波浪式前进"时看它贴不贴住）。
//   贴住 = 积分已经在单独顶目标角 → 速度环此刻等于 bang-bang，不是线性调节。
bool  iSat = false;
float U = 0.0f;            // 直立环输出电压
bool  running = true;      // 停机/启动开关
bool  quiet = false;       // 关闭串口打印（调参卡顿时用）
bool  fell = false;        // 摔倒标志
// ★2026-11-03：超限计时起点（0 = 当前没超限）。配合 FALL_CONFIRM_MS 做"持续超限才算倒"。
uint32_t fallT0 = 0;

// ===================== ★★2026-12-03 卧倒检测的第二个轴（横向/侧躺）=====================
//   【为什么必须加】theta 只由 ax 算出（atan2(-ax, sqrt(ay²+az²))）—— 它只测【前后俯仰】。
//   轮腿机器人侧躺（绕前后轴滚 90°）时 ax≈0，theta 会慢慢衰减回 0，日志表现为
//     A:+5.05 → +3.05 一路往下掉，永远够不到 ftilt=35 → fell 永远是 0 → 麦克风永不开。
//   【怎么测】绕前后轴的滚转角用 (ay, az) 算，直立基准是【绝对 0 度】：
//     rollDeg = atan2(横向分量, |竖直分量|)，站立 → 0°，侧躺 → ±90°。
//   ★★【2026-12-03 二次修正 —— 这就是"每次都得手发 vtest=1"的病根】
//     旧写法在 setup 里记 "rollRef = 开机那一刻的姿态"。躺着开机 → 基准就是"躺倒"，
//     之后放倒 dRoll 恒等于 0 → fell 永不置位 → 麦克风永不自动开。日志 Rl:-0.0 是铁证。
//     ★教训：**判定"是否直立"不能用相对量，必须用绝对量**；开机姿态不可信。
//   ★upIsZ 只是"哪根轴朝上"的硬件事实（本机标准装法 = Z 朝上），串口 upz=0/1 可改；
//     竖直分量取 |绝对值| → IMU 装反（Z 朝下）也不会把 180° 当成直立。
float rollDeg = 0.0f;      // 当前滚转角（度，绕前后轴；站立=0，侧躺=±90）
float rollRef = 0.0f;      // 直立基准：恒为 0（绝对量，不再取开机姿态）
bool  upIsZ   = true;      // true=站立时重力落 Z 轴(标准装法)；false=落 Y 轴(侧装)
float rollLp  = 0.0f;      // 低通后的滚转角（抑制线性加速度带来的抖动）

/* ============ IMU 三轴直读（2026-12-18，README 9.33~9.33.7）============
 * `imutest` 开 / `imutest0` 关。每 0.5s 一行：俯仰A/滚转R + 加速度三轴 g + 陀螺三轴 dps，
 * 用于换 IMU 后肉眼核对轴映射（竖直 A≈0 R≈0；后仰 |A|→90；侧躺 |R|→90；
 * 扛 ±1.0 的轴 = 竖直轴）。只读不写，对平衡零影响；期间 eyes 心跳静默（eyes.h 门控）。
 * ★execCommand（imutest/imutest0）要写这两个量 → 必须声明在它之前（铁律 1）。 */
uint8_t imuTestStage = 0;            // 0=关 1=直读开
static uint32_t itPrintT0 = 0;       // 打印节流起点（0=未起表）

// 角度差归一到 (-180,180]，避免 ±180 附近跳变造成"假倒地"
static inline float angDiff(float a, float b) {
  float d = a - b;
  while (d >  180.0f) d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}

// ★2026-11-03：摇杆"回中"起点（0 = 摇杆当前在推）。配合 SPD_FREEZE_MS 做速度环积分冻结窗口。
uint32_t relT0  = 0;
float spinV = 0.0f;        // 空转测试电压（架空时验证方向用）
uint32_t spinUntil = 0;    // 空转测试结束时刻
/* ★★2026-12-17 补齐 `eq` 同向性检查（一把手接好编码器+电机后第一步要做的验证）。
 *   为什么现在才加：SELF-CHECK 和 zcal 的提示语一直写着"发 eq 看两轮是否同向"，
 *   但 execCommand 里**从来没有 eq 这条命令** —— 发了只会回 unknown cmd。
 *   现象就是"提示让我发 eq，结果它说不认识"，调试流程直接断在这里。
 *   做法：复用 spin 那 500ms 脉冲窗口（架空、未武装），前后各读一次 shaft_angle 求增量，
 *   比较两只编码器增量的**符号** —— 同号 = 同向，异号 = 那一侧的相序/方向配置要改。 */
bool     eqPending = false;
uint32_t eqUntil   = 0;
float    eqAng1    = 0.0f;
float    eqAng2    = 0.0f;
// ★卧倒（lie）：向前脉冲把车身向后掀倒（后侧有结构支撑，故意向后倒），随后零力矩滑行，
//   等 |θ-mid| > ftilt 的跌倒检测接管（FALL_CONFIRM_MS=80ms 后锁 fell，电机归零）。
#define LIE_PULSE_MS 50     // 向前脉冲时长 (ms)：把车身向后掀倒的瞬间
#define LIE_WAIT_MS  500    // 脉冲后零力矩等待 (ms)：足够让跌倒检测锁定
float lieSpinV = -4.0f;    // 卧倒脉冲电压 (V)：负=轮子向后转→车身向后倒（后侧有支撑）；
                             //   正=向前倒。实测正电压会"向前趴"，故默认向后。运行时 liev= 可正负调

// ★舵机通道：svoTgt = 目标脉宽(us)，svoCur = 斜率限制后实际输出的脉宽
//   [0]=舵机1(左) / [1]=舵机2(右)。最终 svoTgt 由"伸展量"换算而来（见 setStretch）。
float svoTgt[2] = {(float)SERVO_MID_US, (float)SERVO_MID_US};
float svoCur[2] = {(float)SERVO_MID_US, (float)SERVO_MID_US};
float svoStretch[2] = {0.0f, 0.0f};   // 当前期望伸展量（度，正=伸腿抬高）
// ★2026-12-22 语音高度调节："高一点/低一点" 的常态伸展偏移（度，正=抬高）。
//   叠加在常态 sL/sR 上（压弯/滑冰照常在其上叠加），动作期间不受影响。
//   范围 0~10°（15mm）：下限 0 = 中位姿态（"最低"）；上限 10 + 压弯 6.4 = 16.4，
//   还在 19.8° 伸展余量内。瞬时状态不落 NVS（重启回 0），sgo= 步进 / sgt= 绝对。
float svoHgtOff = 0.0f;

// ★★2026-12-04 舵机行程改成【可调角度】，替代原来写死的 5 个脉宽宏（网页可改、存 NVS）：
//     svo_ext_min  收缩极限（腿压到最低）  默认 −7.2°  → 1号 1580us / 2号 1420us
//     svo_ext_max  伸展极限（腿伸到最高）  默认 +19.8° → 1号 1280us / 2号 1720us
//     svo_ext_mid  中位偏移（整机高度微调）默认 0
//   为什么用"角度"不用"脉宽"：两路镜像安装，同一个角度自动换算成"一增一减"的脉宽；
//   换成脉宽就得写两套不对称的数（旧版 1280~1580 / 1420~1720 就是这么来的），
//   而且用户调行程时要同时改两个方向相反的数，很容易改反。
//   ★默认值 = 机械极限（由 SVO_EXT_MIN/MAX_DEG 推导），只能往【里】收，不收就是现在的行为。
float svo_ext_min = SVO_EXT_MIN_DEG;
float svo_ext_max = SVO_EXT_MAX_DEG;
float svo_ext_mid =  0.0f;
bool  up_full     = false;   // 起立时压到 svo_ext_min（true）还是压到 up_angle（false）

// ★★左右腿【高度微调】(度，2026-10-30 新增)：机械安装不可能完全对称 ——
//   同一个脉宽，左边舵机可能比右边多伸一点点，车放在地上就"左轮高 / 右轮高"。
//   正 = 这条腿再抬高一些，负 = 压低一些。只加到 svoTgt 上，**不污染 svoStretch**，
//   因为 svoStretch 还要被压弯判据用（svoStretch[0] - 腿基准角，基准角现在是 0）。
//   ★1° ≈ 1.5mm。左轮明显偏高就发 st1=-0.5 试（0.75mm），不够再 -1。
//   ★默认 0 = 不动，别一上来就乱补，先确认是"腿长差"还是"机身本来就该歪"。
float svo_trim[2] = {0.0f, 0.0f};

// ★当前生效的舵机斜率（动作会临时放开）
float svo_slew = SERVO_SLEW_US_S;
// ★压弯方向（作用在"哪条腿伸"的判断上，见 loop：sv>0 左伸右收 / sv<0 左收右伸）。
//   理论推出来的默认值是 +1（往左转 → 左收右伸），但舵机装向/轮子镜像一旦和推导不符，
//   现场发 ssg=-1 就翻过来，不用重烧。表现是"往弯里压"还是"往弯外倒"。
float ssg_sign = 1.0f;

// ===================== ★滑冰模式（2026-10-30 新增）=====================
//   用户口径：只在【前进】时左右腿交替蹬（反相伸缩），后退不触发；只为节奏感，不参与速度/位置环，
//   只在输出级叠一对等幅反相正弦（sL=+sk, sR=-sk，平均高度不变）。
//   ★必须写成"叠加"而不是另一套写舵机：一个执行器只能有一个作者。它与压弯在同一处相加之后
//     才 setStretch —— 转向优先（乘 1-|sv| 让位），不会出现"两套逻辑各拉一半"的回中抖动。
//   ★★★2026-10-30 改版：幅度【分方向】而非分左右。旧版两侧同幅，而内侧收缩余量只有 7.2°，
//     A 顶多 7°，再大就被逐边限幅静默夹住 → 两腿不等幅 = "一条腿在抽"。现在往外走满 skamp、
//     往里乘 inK 压到 SKATE_IN_MAX。★★skamp 与 sext 共用同一份伸展余量（19.8°）：
//     A=12 + sext=6.4 = 18.4° 已贴边，想把 skamp 顶到 16 就得把 sext 降到 3 以内。
//   ★skate_env 包络：开关瞬间从 0 跳到满幅 = 舵机阶跃，车会"抽一下"；进出各留 SKATE_ENV_MS。
bool  skate_on  = false;     // 开关（不落 NVS：开机默认关，安全）
float skate_amp = 12.0f;     // 摆动幅度（度，**外侧伸展**峰值）串口 skamp=，0~16
float skate_hz  = 0.5f;      // 摆动频率（Hz，一个完整左右周期）串口 skhz=，0.2~4
const float DEF_SKAMP = 12.0f, DEF_SKHZ = 0.5f;
// ★收缩侧硬上限（度）：收缩余量 7.2°，留 3° 给压弯 scon(4.0) → 取 4.2°。
//   ★为什么不是 7.2：滑冰与压弯【共用】同一份收缩余量，压弯已经吃掉 4.0° 了。
#define SKATE_IN_MAX   4.2f
float skate_ph  = 0.0f;      // 相位（rad），一直在推进
float skate_env = 0.0f;      // 包络 0..1（开关/前进/打舵 都过它）
float skate_out = 0.0f;      // 本帧"外侧"期望量（度，仅供 st 观察；内侧还要乘 inK）
float skate_now = 0.0f;      // 本帧正弦值（-1..1，仅供 st 观察）
#define SKATE_VX_MIN   0.05f // 前进指令超过它才算"在往前走"（rad/s，约杆量 6%）
#define SKATE_ENV_MS   250.0f// 包络进出时长 (ms)：0→1 或 1→0，避免舵机阶跃

// ★动作状态机（功能 1/2/3）
enum ActId : uint8_t { ACT_NONE = 0, ACT_CELEB1 = 1, ACT_CELEB2 = 2, ACT_STANDUP = 3, ACT_LIE = 4, ACT_JUMP = 5, ACT_SOB = 6 };
uint8_t  actId    = ACT_NONE;
uint8_t  actPhase = 0;      // 庆祝1 的段：0=向一侧转一圈，1=转回来
uint32_t actT0    = 0;
// ★★2026-12-04 待做动作：语音说"做个庆祝动作"时如果正躺着，就先起立，
//   站稳后再把这个动作补上（语音只在卧倒时开麦，所以这条才是常用路径）。
uint8_t  actNext   = ACT_NONE;
uint32_t actNextT0 = 0;
// ★★2026-12-22 卧倒中收到的行程指令挂起（go= / turn=）：先起立，站稳后自动接棒执行。
//   为什么要挂起：语音对话的主姿态就是【卧倒】（fell=1），而行程需要平衡出力
//   （fell 时电机不出力）—— 直接启动 autoDrv 只会干等到超时、机器人纹丝不动
//   （实测"前进50cm 说好的但不动"）。跳舞能动是因为 celeb 有"先起立再补做"，
//   行程指令也补上同一套逻辑。停机(!running)时不挂起，保持原拒绝文案。
float    pendGoCm      = 0.0f;
float    pendTurnDeg   = 0.0f;
uint32_t pendT0        = 0;

// ★语音门控/状态：asrWant 由 core1 的 loop 写，asrActive 由 core0 的 asrCtl 写 —— 都必须 volatile。
volatile bool asrWant   = false;   // 唯一门控：卧倒 / 台架 / 平衡中语音(vb)
volatile bool asrActive = false;   // I2S + 三个音频任务真的在跑
// ★台架测试开关（2026-12-03）：**没有电机时**（running=false）用它强制开麦，
//   好在台架上验证"麦克风→PC→ASR→LLM→TTS→喇叭"整条链路。
//   ★安全约束：只有 running==false（电机已停用）时才生效 ——
//     接上电机后 running=true，这个开关就完全不起作用，绝不会在平衡时误开。
//   不落 NVS：开机默认关。
bool  asrBench = false;
// ★★2026-12-21 平衡中语音（用户口径："希望在平衡控制过程中仍然可以语音对话，更有趣"）：
//   true = 站立平衡时也保持开麦（仍需 PC 端唤醒词"小派小派"才开始对话）。
//   ★安全性论证（为什么可以放开）：
//     · 2026-12-17 硬件改版后两路驱动 EN 硬接 3.3V，麦克风(GPIO7)与电机【无引脚冲突】，
//       旧"开麦废掉 M1 使能"的根源已不存在；
//     · 语音三个任务全部钉在 core0，平衡环 400Hz 在 core1 —— CPU 上互不抢核；
//     · 麦克风收电机噪声 → 最多影响识别质量，不影响平衡安全。
//   ★观察点：如果平衡时出现规律性"咯噔"/抖动加重，先 vb=0 复测排除语音负载，
//     再查别的（那多半是 D 项或 kps 的问题，不是语音本身）。
//   ★存 NVS("vbrun")，串口 vb=0/1 切换；台架互锁（asrBench 与 running 互斥）不受影响。
bool  voiceWhileRun = true;
// ★★2026-12-21 页面模式开关（用户口径）：语音模式（默认，摇杆无效、语音可用）↔
//   遥控模式（麦克风关、摇杆恢复）。目的：不让"语音 50 包/s + TTS 下行 + 25Hz /ctrl"
//   三路同时抢 WiFi 把链路挤卡。两种模式都与平衡无关 —— 平衡逻辑完全不看这个位。
bool  voiceMode = true;

/* ★★★播放侧记账量 spUnderSaved（2026-12-11 引入，2026-12-21 随 Sophon 移除收敛为一个）：
 *   · spUnderSaved ：播放队列空、但靠 I2S DMA 80ms 余量救回来的次数 → 抖动真实存在且被吃掉。
 *   ★为什么放在这里（文件上部）：`src` 诊断命令要打它，而命令在 2500 行左右 ——
 *     定义在播放任务旁边（4000 行）会报 'spUnderSaved' was not declared in this scope。
 *     _test_wiring.py 的"定义在使用之前"那一条抓的就是这个。 */
volatile uint32_t spUnderSaved = 0;

/* ★★2026-12-17 编译错误修复：`asrPlayQ` 原来声明在 3785 行（asio 区），
 *   而 `src` 诊断命令（2500 行左右）要读队列水位 → 报
 *   "'asrPlayQ' was not declared in this scope"。
 *   治法不变：**凡是 execCommand 要读的运行态量，声明都必须放在命令之前**。
 *   这里只搬声明，创建仍在 asrInit() 里。 */
static QueueHandle_t asrPlayQ = NULL;

// ★★FOC 是否成功（2026-12-03）：setup 里 initFOC 的结果。
//   FOC 失败 → running 锁停（不许出力），而且【run 命令也会被拒绝】——
//   零电角不可信时一出力就可能两轮乱转。
//   ★但这【不影响】语音和卧倒：它们不依赖零电角，所以"还没焊电机"照样能测 AI 对话。
bool focReady = false;
IPAddress     asrPcIp(192, 168, 4, 2);  // PC 连 WheelBot 后的默认地址；收到 HELLO 会自动改成真实地址
static bool     asrI2sReady = false;    // 放这里（早于 execCommand），否则 `asr` 命令看不到它
/* ★★2026-12-21（README 9.46）I2S 竞态修复的三个新量 —— 崩溃实锤：
 *   asrTaskPlay(core1) 在 i2s_write 里时，asrTaskCtl(core0) 的 asrStop()/asrApplyFmt()
 *   只等 60ms 就 i2s_driver_uninstall → 播放任务拿着已释放的驱动对象继续写 →
 *   PANIC 复位（现场 backtrace 实锤：i2s_write ← asrI2sWriteAll ← asrTaskPlay）。
 *   修法：①关麦【永不卸载驱动】（asrI2sInstalled 记录"装没装过"）；②唯一的卸载点
 *   （afmt 切声道格式）必须先拿到 asrI2sMux 互斥锁 —— 播放任务整个写期间持锁。 */
static bool     asrI2sInstalled = false;   // I2S 驱动当前是否已安装（与 asrI2sReady 分开：关麦不卸载）
static SemaphoreHandle_t asrI2sMux = nullptr; // i2s_write 期间必须持有；唯一的卸载点要先拿它
static uint32_t asrTxPkts = 0, asrRxPkts = 0;
// ★★2026-12-03：从 I2S 实际读到的字节数。和 asrTxPkts 一起看，能一刀切开两类故障：
//   i2s_read 不涨 → 麦克风/引脚/DMA 没数据（压根没录到）
//   i2s_read 在涨、tx 不涨 → 卡在锁或 UDP 发不出去
//   tx 在涨但 PC 收不到 → 纯网络/防火墙问题
static volatile uint32_t asrI2sBytes = 0;
// ★★2026-12-03：endPacket() 返回 0 的次数 —— 也就是"计数涨了但包没出去"的真实数量。
//   堆不够时 lwIP 拿不到 pbuf，UDP 发送失败但不报错，这是最会骗人的一类故障。
static volatile uint32_t asrTxFail = 0;
// ★★2026-12-04【"说一会儿就不说话了"的现场判读量】：最后一包下行音频的时刻。
//   为什么要单独记它：故障时"后台正常、能听见、就是没声音"，
//   这一条能把两种完全不同的原因一刀切开 ——
//     audioIdle 很小（还在收包）→ 包到了但没播 → 播放路径（I2S/DMA/音乐帧）
//     audioIdle 很大（早就不收包了）→ 压根没收到 → 电脑侧（busy 卡死 / 网卡 / 防火墙）
//   ★只在 `asr` 命令里读，不参与任何控制逻辑，零副作用。
static volatile uint32_t asrLastAudioMs = 0;
// ★★2026-12-03：播放侧两个丢样本计数（判断"卡"到底卡在哪一段）
//   asrPlayDrop：i2s_write 补写 500ms 还没写进去的样本数 → 喇叭真的是瓶颈
//   asrQDrop   ：下行包到了但播放队列满（32）→ 播放跟不上网络，说明是 I2S 侧慢，不是网络
//   两个都恒 0 而听起来还卡 → 问题不在固件这一段，去查 PC 端重采样/TTS 采样率。
static volatile uint32_t asrPlayDrop = 0;
static volatile uint32_t asrQDrop = 0;
static volatile uint32_t asrRxOld = 0;    // ★v7.1i 旧包/重复包被丢弃计数（只有当网络乱序/重发时才会涨）
static SemaphoreHandle_t asrTxMux = NULL;  // 录音帧 + VOICE_ON/OFF 控制帧共用 UDP，必须串行化

// ===================== ★动作准入锁（2026-10-29 用户口径）=====================
//   庆祝1 / 庆祝2 是【在平衡状态下表演】：全程 PD 必须在线，所以必须先站稳才允许开始；
//   一旦中途失稳（fell）→ 动作立刻中止，把控制权干干净净还给 PD。
//   原地起立（act3）是【专门救后仰倒地】用的：只允许在"后仰 + 停住"的姿态下触发。
//     实测姿态 A ≈ +28.63 → 判据用 Δ = theta - mid_angle 的符号（后仰 = Δ 为正）。
#define ACT_SETTLE_MS  250.0f   // 站稳多久才算"平衡状态"（防手抖/刚扶正就点）
#define UP_GATE_MIN    15.0f    // 后仰判定下界：|Δ| 至少这么大才算真倒了
#define UP_GATE_MAX    65.0f    // 上界：超过这个角基本是侧翻/完全躺平，起不来
#define UP_GATE_RATE   60.0f    // "静止"判据：|角速度| 小于它才算停住（deg/s）
// ★★2026-12-04 晚：滚转超过这个角 = 侧倒，**起立物理上不可能**，要单独报错。
//   起立 = 舵机压腿当支点 + 轮子反扭矩，两者都只在【俯仰平面】出力；
//   侧躺时轮子再猛也只是把车原地搓一下。旧版没这条，侧倒会被 reason 4
//   "NOT LEANING BACK" 盖住 → 用户以为是"角度不够"，把车摆得更斜也没用（实战踩过）。
//   ★取 25° 和跌倒门的滚转阈值（fall_tilt+10）对齐，两处判"侧"的标准必须一致。
#define UP_GATE_ROLL   25.0f
float    up_gate_sign = 1.0f;   // +1 = 后仰对应 Δ>0（实测 A≈+28.6）。反了发 upg=-1
uint32_t actOkT0 = 0;           // 连续处于平衡带内的起始时刻（0 = 当前不在带内）

// ★庆祝1 用的"原地转一圈"判定：靠左右轮速差积分估偏航角（没有陀螺偏航轴可用，MPU6050 只读了俯仰）。
//   ω_yaw = (vR - vL) / 轮距，v = 轴角速度 × 轮半径  →  积分即偏航角。
//   轮半径/轮距这两个几何量没实测，合并成一个标定系数 yaw_k：
//     yawAcc(度) += (spdR - spdL) × yaw_k × dt
//   默认 12.0（按 r≈40mm / 轮距≈180mm 估的）。转不够一圈就调大，转超了调小，一次标定长期有效。
float    yawAcc  = 0.0f;
float    yaw_k   = YAW_GEO_K;   // ★默认值直接由几何算（≈8.75），不再手填 12.0
const float DEF_YAWK = YAW_GEO_K;

// ★庆祝1 的原地旋转压差 (V)。2026-10-29 实测：原来用 yaw_max*2 ≈ 1.4V，
//   【转太快，直接摔】—— 两轮反向大力矩 + 车体绕竖轴猛转，把倒立摆甩翻。
//   现在默认 0.70V（= 摇杆 yaw_max 的一个"满舵"量，已被证明转得动），
//   并且每段起步加 CYAW_RAMP_MS 的线性斜坡（瞬间满压差 = 冲击）。
//   ★想转快就调大 cyaw=，但一次别超过 0.9；转不动就调大、转飞了就调小。
float    cel_yaw = 0.70f;
const float DEF_CYAW = 0.70f;
#define CYAW_RAMP_MS 350.0f     // 每段（正转/反转）起步的斜坡时长
uint32_t actPh0  = 0;           // 当前 phase 的起始时刻（斜坡计时用）

bool     svoOk[2]   = {false, false};   // ★LEDC 是否真的挂上了（ledcAttach 返回值），开机自检用

// ★WiFi 摇杆遥控通道（网页摇杆下发，控制环消费）
//   ★★★2026-11-01 三个都加 volatile：它们由 core0 的 WebServer(handleCtrl) 写、
//     由 core1 的 loop() 读，是真正的跨核共享。没有 volatile 时，编译器可以合法地把
//     `millis() - cmd_ms < CMD_TIMEOUT` 这一句里的 cmd_ms 缓存进寄存器，
//     于是 core0 更新的新值 core1 永远看不到 → 表现就是"舵机自己回中位、又转回去"。
//     单核下没这问题，双核下这是必须付的成本。
volatile float cmd_vx  = 0.0f;     // 前后目标速度 (rad/s)，由 /ctrl 下发，超时自动归零
volatile float cmd_yaw = 0.0f;     // 左右转向压差 (V)，由 /ctrl 下发
volatile uint32_t cmd_ms = 0;      // 最后一次收到遥控指令的时刻
// ★遥控超时计数（诊断用）：每次"活着→超时"翻转 +1。
//   判据：原地转圈 10 秒，如果这个数 >10，说明 /ctrl 真的在被饿（WiFi RTT 或 core0 忙），
//   而不是机械问题。`st` 命令会打出来。
uint32_t cmdDropCnt    = 0;
bool     ctrlWasAlive  = false;
// ★两次遥控包之间的【最大间隔】(ms)，每个打印周期结算一次。
//   为什么要"最大"而不是瞬时值：5Hz 采样看瞬时值会漏掉尖峰，而遥控卡顿恰恰是尖峰造成的。
//   判据（手机连着、摇杆在推）：
//     gmx ≤ 80ms   → 20Hz 心跳正常，网络不是瓶颈，去查 PID
//     gmx 100~300  → WiFi 抖动，能感觉到一点但还能用
//     gmx > 350    → 已经接近 CMD_TIMEOUT(400)，车会被判"松手"→ 这才是真卡
uint32_t gapMax        = 0;
float cmd_vx_lp  = 0.0f;  // 斜率限制后的目标速度（输出级直接用）
float cmd_yaw_lp = 0.0f;  // 斜率限制后的转向压差（输出级直接用）

// MPU6050 原始量
float ax, ay, az, gy;
uint8_t MPU_ADDR = 0x68;

/* ★★2026-12-26 横向重力角（原"沙漏侧倾角"）：重力在【横向轴】上的占比 → asin 得角度。
 *   直立/仰躺：横向分量≈0 → 0°；侧放：横向轴对准重力 → ±90°。现在是计时器的"晃动输入"
 *   （eyes.h 液面弹簧用），也用于 hg= 时的诊断打印。
 *   ★为什么不用 rollDeg(atan2(ay,|az|))：仰躺时 az≈0、ay≈0，分母近零 → 读数会乱跳到 ±90°；
 *     这里分母用 |a|（全模长），仰躺时 ay/|a|≈0 → 稳稳的 0°，只有真侧翻才会到 ±90°。
 *   ★★★为什么必须放在【ax/ay/az 声明之后】（而不是计时器变量区）：
 *     Arduino 的 .ino 预处理器只自动生成【函数原型】，不提升【变量定义】——
 *     变量用在使用点之前声明才编译得过。放前面就是 'ax' was not declared in this scope。 */
static inline float hgSideDeg() {
  const float mag = sqrtf(ax * ax + ay * ay + az * az);
  if (mag < 0.30f) return 0.0f;
  const float lat = upIsZ ? ay : az;               // 横向轴（upIsZ=false 时 IMU 侧装，竖直轴是 Y）
  return asinf(constrain(lat / mag, -1.0f, 1.0f)) * RAD2DEG;
}

/* ★★2026-12-26 颗粒填充计时器主逻辑（挂 loop，readMpu→rollLp 更新之后调用）。
 *   ★计时按 millis() 真实流逝（不靠帧数）；命令即开算，不再等侧倾（状态 1 废弃）。
 *   ★不碰任何电机/控制量，只写屏幕状态；到点只置 hgDoneReq（响铃/EVT 交给 core0 任务）。
 *   ★eyeHgRollDeg = 横向重力角（hgflip 镜像后）——eyes.h 的液面弹簧拿它当晃动输入。 */
void hourglassUpdate() {
  if (eyeViewV != EYE_VIEW_HOURGLASS) {
    if (hgState != 0) {
      hgState = 0; hgTotalMs = 0; hgRemainMs = 0; hgStartMs = 0; hgDoneAt = 0;
      eyeHgState = 0; eyeHgTotalMs = 0; eyeHgRemainMs = 0;
    }
    return;
  }
  const float rdev = hgFlip ? -hgSideDeg() : hgSideDeg();
  eyeHgRollDeg = rdev;
  if (hgState == 2) {
    const uint32_t ms = millis();
    const uint32_t el = ms - hgStartMs;
    if (el >= hgTotalMs) {
      hgState = 3; hgRemainMs = 0;
      hgDoneAt = ms;                                // ★9.54 起点：state3 满 4 秒自动退场
      hgDoneReq = true;
      Serial.println(F(">> [HG] TIME UP! 计时结束（4 秒后自动回表情页）"));
    }
    else {
      hgRemainMs = hgTotalMs - el;
    }
  }
  else if (hgState == 3 && hgDoneAt != 0 && millis() - hgDoneAt >= 4000UL) {
    // ★★9.54 用户口径："结束之后显示几秒钟就可以返回表情了，必须要我说才能回去不行"
    //   → 到点展示 4 秒后由 core1 直接切回表情页（eyesViewSet 幂等，可跨核调）。
    Serial.println(F(">> [HG] 展示结束 → 自动回表情页"));
    eyesViewSet(EYE_VIEW_EYES);
    hgState = 0; hgTotalMs = 0; hgRemainMs = 0; hgStartMs = 0; hgDoneAt = 0;
    eyeHgState = 0; eyeHgTotalMs = 0; eyeHgRemainMs = 0;
    return;
  }
  eyeHgState = hgState;
  eyeHgTotalMs = hgTotalMs;
  eyeHgRemainMs = hgRemainMs;
}

/* ==================== ★★顶牛游戏（2026-12-26，9.56 建 / 9.58 重做）====================
 * 玩法（业主二调）：「切换表情 + 说'放马过来吧'；推它一下它就往前搡我 + 嗯嗯使劲声；
 *   松手立即检测到并保持平衡」。★不画任何 UI（9.57 的山羊脸页被否），全用大眼萌
 *   表情系统换脸：CHARGE=face2（凶），HOLD/泄力=交还状态机，KO 自有晕脸。
 * ★gmStep（100Hz，速度环 10ms 层内调用）：只做 里程计 + 三态转换 + 产出 gmVdes；
 *   控制环照常跑（PI/前馈/D 不旁路），速度环里 vdes = gmVdes 接管。
 * ★泄力（业主点名的核心）：CHARGE 中检测到空转前窜（vel>0.06m/s = 手松了）→
 *   gmVdes=0 + speedReset()（I/前馈/D 瞬清）→ 轮速正大 → P 项强刹站住，表情交还。 */
static bool  gmHotSent = false;               // "快输了"预警只发一次

void gmStep(float sdt) {
  gmOdo += wheel_speed * gmSign * sdt;                 // 里程计（rad，gmSign 后）
  const float posM = gmOdo * WHEEL_R_M;                // + = 相对起点在往前
  const float velM = wheel_speed * gmSign * WHEEL_R_M; // m/s
  if (-posM > gmMinPos) gmMinPos = -posM;              // 被顶退最远记录（m，正值）

  if (gmSub == 1) {
    /* --- CHARGE：全力往前搡（vdes 喂原版 PI，手掌顶住 = 蓄出全力）--- */
    gmVdes = gmPushV;
    if (velM > 0.06f) {                                // 手松了：空转往前窜 → 泄力
      gmSub = 0;
      gmVdes = 0.0f;
      speedReset();                                    // ★泄力 = I/前馈/D 瞬清 → P 强刹
      if (gmEvtReq == 0) gmEvtReq = 2;                 // EVT:GMREL（呼——+台词）
      eyeForceMood = -1; eyeForceUntil = 0;            // 凶脸交还状态机
    }
  } else {
    /* --- HOLD：原点保持（弹簧+阻尼），等玩家来推 --- */
    const float errM = -posM;                          // >0 = 需要往前回原点
    gmVdes = constrain(gmKp * errM - gmKd * (wheel_speed * gmSign), -1.0f, 1.0f);
    static uint32_t gmBumpT0 = 0;
    if (velM < -0.25f) { if (gmBumpT0 == 0) gmBumpT0 = millis(); }
    else gmBumpT0 = 0;
    if ((gmBumpT0 != 0 && millis() - gmBumpT0 >= 60UL) || posM < -0.03f) {
      gmBumpT0 = 0;                                      // 被推一下 → 立刻搡回去
      gmSub = 1;
      speedReset();
      spd_int = (ki_spd > 1e-4f) ? (0.5f * 0.40f * max_tilt / ki_spd) : 0.0f;
      // ↑★预填一半积分：搡的力【立刻就在】，不用等 I 从零爬 1~2 秒
      gmVdes = gmPushV;
      if (gmEvtReq == 0) gmEvtReq = 1;                 // EVT:GMPUSH（嗯嗯声+taunt）
      eyeForceMood = 2; eyeForceUntil = 0;             // 凶脸（不过期，泄力时交还）
    }
  }
}

/* ★★gmAbort（9.58b 修复）：任何入口的中止都走这里——状态/表情/事件票一次清干净。
 *   ★教训：gm=0 原来只切页面不动状态，而 9.58 起游戏页就是表情页（view 复位门
 *   永远不触发）→ gmState 卡在 2 = HOLD 弹簧一直往原点拽 + holdFree 被禁
 *   = 遥控时"朝一个方向永远走、被推也不固定"。中止必须显式清状态，不能指望 view 门。 */
static void gmAbort(const char* why) {
  if (gmState == 0) return;
  gmState = 0; gmSub = 0; gmVdes = 0.0f;
  gmEvtReq = 0; gmDoneAt = 0; gmHotSent = false;
  eyeForceMood = -1; eyeForceUntil = 0;
  Serial.printf(">> [GM] 游戏中止复位（%s）\n", why);
}

/* ★gmEndGame：置 state3 + 事件票。res：0=它赢 1=玩家赢 2=KO摔了 3=平局 */
static void gmEndGame(uint8_t res) {
  gmState = 3;
  gmDoneAt = millis();
  gmSub = 0;
  gmVdes = 0.0f;
  eyeForceMood = -1; eyeForceUntil = 0;                // 表情交还（KO 时晕脸由状态机接管）
  const float cm = gmMinPos * 100.0f;
  gmEvtCm = cm;
  gmEvtRes = res;
  if (gmEvtReq == 0) gmEvtReq = 4;
  Serial.printf(">> [GM] 结束 res=%u 顶退=%.1fcm\n", res, cm);
}

/* ★gmUpdate（挂 loop，同 hourglassUpdate 的姿势）：结束判定 + 自动退场 */
void gmUpdate() {
  if (eyeViewV != EYE_VIEW_EYES) {                     // ★9.58 不再占独立页面：只在表情页玩
    gmAbort("离开表情页");
    return;
  }
  if (gmState == 2) {
    // ★★9.58b 玩家开始遥控/行程 = 游戏立刻让位（否则 HOLD 弹簧和摇杆打架，
    //   表现为"遥控时朝一个方向永远走、被推也不固定"——原地保持被游戏禁掉了）。
    if (fabsf(cmd_vx) > 0.05f || fabsf(cmd_yaw) > 0.05f || autoDrv || autoTurn) {
      gmAbort("玩家开始遥控/行程");
      return;
    }
    const uint32_t nowMs = millis();
    if (!gmHotSent && gmMinPos * 100.0f > gmWin * 0.72f) {
      gmHotSent = true;                                // 快被顶出去了：一次性预警
      if (gmEvtReq == 0) gmEvtReq = 3;
    }
    if (!running || fell)                       gmEndGame(2);   // 摔了 = KO
    else if (nowMs >= gmEndMs)                  gmEndGame(      // 时间到按距离判
                  (gmMinPos * 100.0f >= gmWin) ? 1 :
                 ((gmMinPos * 100.0f < 10.0f) ? 0 : 3));
    else if (gmMinPos * 100.0f >= gmWin)        gmEndGame(1);   // 提前顶够 = 玩家赢
  } else if (gmState == 3) {
    if (gmDoneAt == 0 || millis() - gmDoneAt >= 4000UL) {
      // ★同 9.54 沙漏：结算展示 4 秒自动收摊（gmDoneAt==0 的异常也兜底，绝不卡死）
      Serial.println(F(">> [GM] 展示结束 → 游戏收摊"));
      gmState = 0; gmDoneAt = 0;
    }
  }
}

/* ==================== ★★裁判转盘（2026-12-30，9.60 建）====================
 * jsUpdate（挂 loop，同 gmUpdate 的姿势）：相位机 + 让位判定。相位：
 *   0 待命：jsp=1 且已卧倒 → 随机选人/随机方向/2~3 整圈，算出【精确落在座位方向】的
 *          目标航向；陀螺档顺便抓一帧重力方向当投影轴。
 *   1 巡航：固定差速电压快转；≥250ms 后用实测的"压差→航向"符号喂锁定环；
 *          剩余角 ≤ JS_LOCK_ENTER 就切锁定。
 *   2 锁定：P 环按剩余角收尾 + 抗堵转顶劲；进入 ±JS_TOL 保持 JS_SETTLE_MS = 停稳，
 *          发 EVT:GMSPIN,<号>。4s 还锁不住也放行（指个大概总比卡死强）。
 *   让位：被扶正/起身持续 3s = 玩家不玩了 → jsAbort。转盘只属于卧倒姿态。 */
static void jsAbort(const char* why) {
  if (jsState == 0) return;
  jsState = 0; jsPhase = 0; jsSpinReq = 0; jsEvtReq = 0;
  Serial.printf(">> [JS] 裁判转盘复位（%s）\n", why);
}

// ★9.60g 前置声明：actGate/actStart 定义在 2700~2900 行（jsUpdate 之后）——
//   "局内被立起 → 自动重新卧倒"需要在这里调用它们，不前置声明直接编译失败。
uint8_t actGate(uint8_t id);
void actStart(uint8_t id);

/* ★9.60k 屏幕大字显示自转航向（业主没有串口，要在屏幕上看 yaw 验证陀螺链路）：
 *   每 200ms 把 jsHdg 归一化到 0~359 推到 WORD 视图。两个入口：
 *   ① 转盘自转全程（phase 1/2）常显；② jsw=1 手动模式——不开转也显示，
 *   【用手拨动机身，数字应该连续跟着变】= 陀螺投影链路好坏一眼定。 */
static uint32_t jsShowT0 = 0;
static void jsYawShowTick() {
  const uint32_t now = millis();
  if (now - jsShowT0 < 200) return;
  jsShowT0 = now;
  float a = jsHdg - 360.0f * floorf(jsHdg / 360.0f);   // 归一 0~360
  if (a >= 360.0f) a -= 360.0f;
  char b[8];
  snprintf(b, sizeof(b), "%d", (int)(a + 0.5f));
  eyesWordSet(b);
}

void jsUpdate() {
  if (jsState == 0) return;
  const uint32_t nowMs = millis();
  // ★9.60k 手动大字角度显示（jsw=1 开 / jsw=0 关）
  if (jswShow) jsYawShowTick();
  // ★让位：转盘只属于卧倒。被立起（旋转甩起来的/主人扶的）→ 【自动重新卧倒】继续当
  //   裁判（业主四测口径："过程中有一次没转好比如立起来，就不能再继续了"—— 站着
  //   麦克风是关的，语音根本叫不动，不自动躺回去这局就死了）。连续 3 次躺不回去
  //   （被人一直拿着）才真收摊。
  static uint8_t jsUpTries = 0;
  if (running && !fell) {
    if (jsUpT0 == 0) jsUpT0 = nowMs;
    else if (nowMs - jsUpT0 >= 2500UL) {
      jsUpT0 = nowMs;
      if (jsUpTries < 3) {
        jsUpTries++;
        Serial.printf(">> [JS] 局内被立起 → 自动重新卧倒（第 %u 次）\n", jsUpTries);
        if (actGate(ACT_LIE) == 0) actStart(ACT_LIE);
      } else {
        jsUpTries = 0;
        jsAbort("立起多次躺不回去，收摊");
        return;
      }
    }
  } else {
    jsUpT0 = 0; jsUpTries = 0;
  }
  // ★9.60i/9.60m 选中大字的自动退场：WORD 视图显示 P1/P2/P3 满 6s → 回表情页
  //   （★3.5s 太短，字幕一上来就没了；★jsw 手动模式开着时不抢，屏幕留给角度显示）
  if (jsWordAt != 0 && !jswShow && nowMs - jsWordAt >= 6000UL && eyeViewV == EYE_VIEW_WORD) {
    eyesViewSet(EYE_VIEW_EYES);
    jsWordAt = 0;
  }
  // ★★9.60c 关键修复（"只有第一次会转"的根因）：停稳态（phase3）没有任何代码把它送回
  //   待命态（phase0），而只有 phase0 消费 jsp 请求票 → 第二次 jsp=1 挂在票上永远没人理。
  //   玩家再喊转 → 立刻回待命，下一拍就开转。
  if (jsPhase == 3 && jsSpinReq) jsPhase = 0;
  if (jsPhase == 0) {
    if (jsSpinReq && fell && jsPlayers >= 2) {
      jsSpinReq = 0;
      // ★★9.60o 每次开转把【当前朝向】重新定义为 yaw 零点（jsHdg=0），座位图以
      //   "当前正对的座位 jsRefSeat"为锚重排 —— 上一局的漂移/打滑误差不跨局累积；
      //   玩家中途把机身掰正 = 下一局自动以新朝向为基准（业主口径："以开始转之前的
      //   角度为当前 yaw 角，就算转错了也可以被玩家修正"）。
      jsHdg = 0.0f;
      // 随机选人 + 随机转向 + 1~2 整圈：落点恒等于某座位方向（不是"大概指一下"）
      const uint8_t n = (jsPlayers >= 3) ? 3 : 2;
      jsWho = 1 + (uint8_t)random(n);
      jsDir = (random(2) == 0) ? 1.0f : -1.0f;
      const float seat = (float)((int)jsWho - (int)jsRefSeat) * (360.0f / n); // 相对当前正对座位的夹角
      const float err0 = angDiff(seat, jsHdg);            // 离该座位的最近有符号差
      const int   k    = 1 + (int)random(2);              // ★9.60h 额外整圈 2~3 → 1~2：
                                                          //   2.3V 慢速下 3 圈太久，赶不上修正
      float delta;
      if (jsDir > 0.0f) delta = ((err0 > 0.0f) ? err0 : err0 + 360.0f) + 360.0f * k;
      else              delta = ((err0 < 0.0f) ? err0 : err0 - 360.0f) - 360.0f * k;
      jsTarget = jsHdg + delta;
      // ★9.60h 动态时间预算：按角度给时（按 40°/s 保守估 + 5s 起步/锁定/停稳余量），
      //   慢速大角度不再被固定 9s 看门狗半路枪毙。
      jsBudgetMs = (uint32_t)(fabsf(delta) / 40.0f * 1000.0f) + 5000UL;
      if (jsSrc == 0) {                                   // 抓重力方向（此刻静止，最干净）
        const float am = sqrtf(ax * ax + ay * ay + az * az);
        if (am > 0.05f) { jsAxisX = ax / am; jsAxisY = ay / am; jsAxisZ = az / am; }
      }
      jsGainSum = 0.0f; jsGainSign = 0; jsNudge = 0.0f; jsBoost = 0.0f;
      jsGpk = 0.0f; jsDbgT0 = 0; jsNudgeT0 = 0;
      jsSettleT0 = 0; jsStallT0 = 0; jsLockT0 = 0;
      jsSpinT0 = nowMs; jsPhase = 1;
      Serial.printf(">> [JS] 开转：指 %u 号（座位 %.0f°）方向 %+.0f → 目标 %.1f° src=%u\n",
                    jsWho, (double)seat, (double)jsDir, (double)jsTarget, jsSrc);
    }
  } else if (jsPhase == 1) {
    // ★9.60n 撤掉自转中的角度常显（业主确认转盘已能准确到位；jsw=1 手动模式仍可随时看）
    jsGainSum += jsDH * jsDir;                            // 累计"压差方向→航向变化"符号
    if (jsGainSign == 0 && nowMs - jsSpinT0 >= 250UL)
      jsGainSign = (jsGainSum >= 0.0f) ? 1 : -1;          // ★实测符号，锁定环直接用
    // ★9.60f 巡航 1s 数值诊断（一次）：陀螺投影 vs 编码器差速 vs 陀螺峰值。
    //   陀螺≈0 = 投影轴错；陀螺只有编码器一半 = 轴不对正；峰值≈250 = ±250°/s 量程削顶。
    if (jsDbgT0 == 0) jsDbgT0 = nowMs;
    else if (nowMs - jsDbgT0 >= 1000UL && jsDbgT0 < 0xFFFFFFFF) {
      jsDbgT0 = 0xFFFFFFFF;                               // 只打一次
      Serial.printf(">> [JS] 巡航1s：陀螺ω=%+.0f°/s 编码ω=%+.0f°/s |陀螺|峰值=%.0f"
                    "（≈250=削顶，偏低=投影轴不对）\n",
                    (double)jsWdbg, (double)jsWenc, (double)jsGpk);
    }
    // ★9.60f 巡航抗堵转：给了压差却 600ms 纹丝不动 = 静摩擦没破 → 每 400ms 加 0.3V
    if (fabsf(jsDH) < 0.05f && nowMs - jsSpinT0 > 600UL) {
      if (jsStallT0 == 0) jsStallT0 = nowMs;
      else if (nowMs - jsStallT0 >= 400UL) {
        jsStallT0 = nowMs;
        if (jsBoost < 1.2f) { jsBoost += 0.3f;
          Serial.printf(">> [JS] 巡航堵转 → 加压到 %.1fV\n", (double)(jsCruiseV + jsBoost)); }
      }
    } else { jsStallT0 = 0; if (jsBoost > 0.0f) jsBoost *= 0.8f; }
    const float rem = jsTarget - jsHdg;
    if ((jsDir > 0.0f) ? (rem <= JS_LOCK_ENTER) : (rem >= -JS_LOCK_ENTER)) {
      // ★9.60i 进入脉冲爬步：先滑行一个观测窗，随后第一脚脉冲立即发出
      jsPulseOn = 0; jsPulseT0 = nowMs - JS_PULSE_GAP_MS;
      jsLockT0 = nowMs; jsPhase = 2;
    }
  } else if (jsPhase == 2) {
    // ★★9.60i 脉冲爬步锁定（替代比例降压）：脉冲中全力度走一步 → 滑行 180ms →
    //   陀螺重新量剩余角 → 再走一步。每步都修正，不受电压-转速标度/静摩擦影响。
    const float rem = jsTarget - jsHdg;
    if (fabsf(rem) <= JS_TOL) {                           // 已对准：保持一小会儿才算停稳
      jsPulseOn = 0;
      if (jsSettleT0 == 0) jsSettleT0 = nowMs;
      else if (nowMs - jsSettleT0 >= JS_SETTLE_MS) {
        jsPhase = 3; jsSettleT0 = 0;
        jsEvtWho = jsWho;
        jsRefSeat = jsWho;                              // ★9.60o 新锚点：当前正对 = 本局指中的人
        if (jsEvtReq == 0) jsEvtReq = 1;
        {
          char wb[8]; snprintf(wb, sizeof(wb), "P%u", jsEvtWho);
          eyesWordSet(wb); jsWordAt = nowMs;              // ★9.60i 屏幕大字：选到了几号
        }
        Serial.printf(">> [JS] 停稳：指 %u 号（残差 %.1f°，%lu ms）\n",
                      jsWho, (double)rem, (unsigned long)(nowMs - jsSpinT0));
      }
    } else {
      jsSettleT0 = 0;
      if (jsPulseOn) {
        if (nowMs - jsPulseT0 >= jsPulseMs) {           // 脉冲结束 → 滑行观测
          jsPulseOn = 0; jsPulseT0 = nowMs;
          Serial.printf(">> [JS] 脉冲步进：走了 %.1f°（剩 %.1f°）\n",
                        (double)(jsHdg - jsPulseH0), (double)rem);
        }
      } else if (nowMs - jsPulseT0 >= JS_PULSE_GAP_MS) {
        // 重新量距离开下一个脉冲（时长∝剩余角，最近时 15ms 小碎步）
        jsPulseMs = constrain((uint32_t)(fabsf(rem) * JS_PULSE_MS_DEG),
                              JS_PULSE_MIN_MS, JS_PULSE_MAX_MS);
        jsPulseOn = 1; jsPulseT0 = nowMs; jsPulseH0 = jsHdg;
      }
      // 锁定超时放行：6s 还没进容差就按当前朝向交差（提示音照发，流程别吊死）
      if (jsLockT0 != 0 && nowMs - jsLockT0 >= 6000UL) {
        jsPhase = 3;
        jsEvtWho = jsWho;
        if (jsEvtReq == 0) jsEvtReq = 1;
        {
          char wb[8]; snprintf(wb, sizeof(wb), "P%u", jsEvtWho);
          eyesWordSet(wb); jsWordAt = nowMs;
        }
        Serial.printf(">> [JS] 锁定超时放行：指 %u 号（残差 %.1f° est=%.1f 目标=%.1f"
                      " 陀螺ω=%+.0f 编码ω=%+.0f 峰值=%.0f）★残差大=陀螺链路问题，把本行发回来\n",
                      jsWho, (double)rem, (double)jsHdg, (double)jsTarget,
                      (double)jsWdbg, (double)jsWenc, (double)jsGpk);
      }
    }
  }
  // 巡航/锁定共用看门狗：★9.60h 改动态预算 jsBudgetMs（按角度给时），超时才放弃本次
  if ((jsPhase == 1 || jsPhase == 2) && nowMs - jsSpinT0 >= jsBudgetMs) {
    jsPhase = 3;
    if (jsEvtReq == 0) jsEvtReq = 2;
    Serial.println(F(">> [JS] 自转超时（卡住/太慢？）→ 放弃本次，可 jsv= 调大巡航电压"));
  }
}

// ★★2026-12-05 水平尺的轴向（屏幕长边/短边/法线分别是哪个 IMU 轴）。
//   ★为什么声明在这儿（而不是水平尺那一段）：loadParams() 在 1400 行附近就要读 NVS
//     填它们，声明必须早于第一个使用点 —— 否则 'lvAxLong' was not declared in this scope。
//   ★取值 0=X 1=Y 2=Z，默认按本机装配取 Y=左右（428px 方向）/ Z=上下 / X=前后。
//     猜错了**不用改代码**：串口 `lvlax<长>,<短>,<法线>` 现场调，符号反了用 `lvlflip`。
//   ★★2026-12-05 第二修后：**只有 lvAxShort（被测轴）参与计算**，长边/法线只用于日志。
//     理由见"水平尺"那段 —— 只测一根轴，分母用模长，法线是哪根都无所谓。
//   ★★★2026-12-05 第三修（lvRot）：IMU 贴片方向与屏幕不一定对齐 —— 现场实测
//     **把它转 90° 只读到 27.5°**（另一个方向 -24.3°），也就是测到的分量被
//     cos(φ) 压掉了，φ≈64°。所以先做一次**屏面内旋转补偿**再算角度：
//         gs' = gs·cosφ + gl·sinφ   （gl = 屏面内另一根轴 = 长边轴）
//     φ 用 `lvlcal` 自动求（把屏面立起来、屏幕上下方向竖直，发一次命令），存 NVS。
int   lvAxLong = 1;       // 屏幕长边（428px 方向）—— 第三修后它是旋转补偿的"另一根轴"
int   lvAxShort= 2;       // ★被测轴（屏幕短边 142px 方向 —— 液面就是沿它上下移动）
int   lvAxNorm = 0;       // 屏幕法线（仅用于 lvlmon 显示，不参与计算）
bool  lvFlip   = false;   // 读数符号翻转（IMU 装反 / 想按另一面读数时用）
float lvZero   = 0.0f;    // ★零点标定：把"头部平面贴桌面"那个姿态记成 0°（lvzero / lvlclr）
float lvRot    = 0.0f;    // ★屏面内旋转补偿（度，NVS lvrot）：IMU 短边轴 vs 屏幕短边的夹角
bool  lvRotSet = false;   // ★NVS 里已有 lvrot → 不再自动标定（值在 loadParams 里读）

// ===================== 摇动/敲击检测（2026-12-04 晚：摇一摇唤醒）=====================
// ★用户口径（2026-12-04 19:46）："加速度计是为了收集一个摇动动作，我会使用摇动动作来唤醒"。
//   ★摇动与敲击是两种完全不同的信号，但可以用**同一套特征**描述：
//     摇动 = aAc 在 ± 之间**交替**的峰序列（+ − + −），典型 1~4Hz、持续 0.5~2s；
//     敲击 = 同号（或先正后负）的尖峰，间隔 100~300ms。
//   所以检测器只输出"带符号的峰序列"，至于它是"摇三下"还是"敲三下"，
//   由 PC 侧用 (次数, 间隔, 符号模式) 去认 —— 以后想改回敲桌子不用再改固件。
// ★为什么用 aAc（交流分量 = |a| 减去慢速均值）而不是 |a| 本身：
//   机器人倾斜、加减速都会让 |a| 有稳态偏移，那是"姿势"不是"摇动"。
//   减掉 125ms 的慢速均值后，只剩"手在晃"这部分，阈值才好定。
// ★为什么不新开一路 I2C 读：这段就挂在 core1 已有的 400Hz 平衡环里，
//   直接用 readMpu() 刚填好的 ax/ay/az —— 零额外开销，绝不能再加总线事务。
// ★DLPF 现在是 94Hz：摇动只有 1~4Hz，完全不受影响（**这比敲击好测得多**，
//   当初担心"94Hz 把冲击削平"的问题在摇动方案里不存在）。
float    peakThr     = 0.30f;    // 峰阈值（g）：aAc 超过它才认为"动了一下"
// ★★2026-12-05：两条峰之间的最小间隔。人的摇/敲最快 ~8Hz（半周 60ms），
//   比这更密的一定是壳体振动（尤其是喇叭播放自己声音时），不是动作。
//   没有这一条时，振动会一秒生成几百个峰 → 上行 PEAK 把 UDP 发送锁占满 → 音频被饿死。
#define PEAK_MIN_GAP_MS 60
bool     shkMon      = false;    // 串口监视开关（shkmon 切换）
float    shkPeak     = 0.0f;     // 监视用：本轮最大 |aAc|
// ★2026-12-18 清理（README 9.44）：shkPeakMs 已删 —— 定义后从未被读写的死变量，
//   摇动检测实际用的是 loop 内 static 的 pkMs。

// core1(检测) → core0(上行发送) 的单生产者/单消费者环形队列
// ★16 个位置：摇两秒能出 8~10 个峰，留足余量。满了丢新的，绝不阻塞控制环。
#define SHK_QN 16
static volatile uint32_t shkQMs[SHK_QN];
static volatile float    shkQAmp[SHK_QN];   // 带符号：正负号就是摇动的方向
static volatile uint8_t  shkQHead = 0, shkQTail = 0;

static inline void shkPush(uint32_t ms, float amp)
{
  const uint8_t nx = (uint8_t)((shkQHead + 1) % SHK_QN);
  if (nx == shkQTail) return;
  shkQMs[shkQHead] = ms;
  shkQAmp[shkQHead] = amp;
  shkQHead = nx;
}
static inline bool shkPop(uint32_t *ms, float *amp)
{
  if (shkQTail == shkQHead) return false;
  *ms = shkQMs[shkQTail];
  *amp = shkQAmp[shkQTail];
  shkQTail = (uint8_t)((shkQTail + 1) % SHK_QN);
  return true;
}

// ★★为什么没有 mid 自动标定（`midauto` 已删，别往回加）：
//   mid 是【重心位置 + IMU 安装角 + 腿实际压缩量】的合量；腿由舵机顶着弹簧，同一指令下
//   压缩量随电池电压/静摩擦/上次动作位置变化 → θ_b 本身不是常数，"自由站立 2s 取均值"
//   每次结果都不同。更要命的是它会悄悄写进一个错 mid，之后所有调参都建立在这个错上 ——
//   用户被迫在"是 kd 不对还是 mid 不对"之间反复猜。
//   ★mid 只能人调（手感：哪里最松最不费劲），程序只留只读指标 toff 供判断。
//   ★通用规则：能测的量可以测，【会写进状态量】的绝不能自动写。
// 轮速差分用的历史量
float prevAngL = 0.0f, prevAngR = 0.0f;
uint32_t lastSpdMs = 0;

// ===================== 传感器/执行器对象 =====================
MagneticSensorI2C sensorA(MT6701_I2C);   // 库内置 MT6701 预设：0x06 / 14bit / 寄存器0x03
MagneticSensorI2C sensorB(MT6701_I2C);
// ★★2026-12-17 硬件改版：两路驱动 EN 硬接 3.3V → 构造不再传使能脚（en=NOT_SET）。
//   SimpleFOC 不会去配任何 EN 引脚；电机"永远使能"，安全由 volt_limit / fell 切电兜底。
BLDCDriver3PWM driver1(M1_IN1, M1_IN2, M1_IN3);
BLDCDriver3PWM driver2(M2_IN1, M2_IN2, M2_IN3);
BLDCMotor motor1(POLE_PAIRS);
BLDCMotor motor2(POLE_PAIRS);

// ===================== 参数持久化（NVS）=====================
// ★saveParams() 会被两个核同时调用：core1 走串口命令、core0 走网页 /set。
//   Preferences 对象不是线程安全的 → 必须用互斥锁（NVS 本身有锁，但 handle 状态会打架）。
//
// ★★新增 / 删除一个可调参数时，必须同步这 4 处（少一处就是"改了没效果"或"存了读不回"）：
//     ① 全局变量的声明（带代码默认值，写在各自的功能分节里）
//     ② loadParams() 的 getFloat（键名）      ③ saveParams() 的 putFloat（键名要一模一样）
//     ④ `def` 命令分支里恢复成默认值          ⑤ 串口命令解析里的 `key == "…"` 分支
//   2026-11-01 全量核对：load 41 键 / saveParams 39 键 / def 覆盖全部会被读回的可调变量。
//   ★刻意不对称的两个键：ze1 / ze2（零电角缓存）。它们【只读不随参数保存】——
//     由 setup 在标定成功后单独写一次，`def` 也不清它们（那是硬件标定，不是可调参数）。
//     所以要清零电角只有 `zcal` 一条路。改参数时看到这两个键别以为是漏了。
//   核对方法（改完参数后重跑一次，别靠肉眼）：
//     python -c "import re,io;s=io.open('test_balance2.ino',encoding='utf-8').read();..." 见 README 附录
SemaphoreHandle_t nvsMux = NULL;
Preferences prefs;

// ★代码里的默认值（def 命令用它们恢复出厂设置）
// ★Kd/Kp 比值才是"稳不稳"的关键：默认 0.08/1.0 = 0.08 秒。
//   （老固件实测可用 0.15 秒；比值太小 → 阻尼不足 → "轻轻碰没事、快推就倒"）
const float DEF_KP = 1.0f,  DEF_KD = 0.08f;
const float DEF_KPS = 0.0f, DEF_KIS = 0.0f, DEF_KDS = 0.0f;
const float DEF_MID = 0.0f, DEF_VLIM = 4.0f, DEF_BV = 8.4f;
const float DEF_VMAX = 13.5f, DEF_YMAX = 0.7f;  // 遥控幅度默认值（vmax 6→9→13.5：用户两次反馈"慢"）
const float DEF_SIGN = -1.0f, DEF_S1 = 1.0f, DEF_S2 = 1.0f, DEF_PSIGN = 1.0f;
const float DEF_BL = 1.0f, DEF_BR = 1.0f;
const float DEF_SSG = 1.0f, DEF_UPDIR = 1.0f;

void loadParams() {
  prefs.begin("balance", true);
  kp_bal    = prefs.getFloat("kp_bal",    kp_bal);
  kd_bal    = prefs.getFloat("kd_bal",    kd_bal);
  kp_spd    = prefs.getFloat("kp_spd",    kp_spd);
  ki_spd    = prefs.getFloat("ki_spd",    ki_spd);
  kds_spd   = prefs.getFloat("kds",       kds_spd);
  ff_gain   = prefs.getFloat("ffg",       ff_gain);
  mid_angle = prefs.getFloat("mid_angle", mid_angle);
  vlim_user = prefs.getFloat("vlim",      vlim_user);
  bus_volt  = prefs.getFloat("bv",        bus_volt);
  volt_limit= calcVoltLimit();                                  // ★读出即算有效限幅
  sign_all  = prefs.getFloat("sign",      sign_all);
  // ★★2026-12-05 水平尺的轴向（由 lvlax / lvlflip 命令写入，存在同一份 NVS 里）
  lvAxLong  = prefs.getInt("lvL",  lvAxLong);
  lvAxShort = prefs.getInt("lvS",  lvAxShort);
  lvAxNorm  = prefs.getInt("lvN",  lvAxNorm);
  lvFlip    = prefs.getBool("lvflip", lvFlip);
  voiceWhileRun = prefs.getBool("vbrun", voiceWhileRun);  // ★平衡中语音开关（默认开）
  voiceMode = prefs.getBool("vmode", voiceMode);          // ★页面模式：语音/遥控（默认语音）
  poseHold = prefs.getBool("posehold", poseHold);          // ★2026-12-25 原地保持模式（默认开）
  turnEstScale = prefs.getFloat("tsc", turnEstScale);     // ★转角估计校准系数（实测默认 2.0）
  lvZero    = prefs.getFloat("lvzero", lvZero);
  lvRot     = prefs.getFloat("lvrot", lvRot);
  lvRotSet  = prefs.isKey("lvrot");        // ★已标定过就不要再自动覆盖（存过一次就是用户认过的）
  // ★2026-12-21：语音方案选择（vsrc/pickflip）已随 Sophon 移除。NVS 里的旧键残留无害。
  sign1     = prefs.getFloat("s1",        sign1);
  sign2     = prefs.getFloat("s2",        sign2);
  psign     = prefs.getFloat("psign",     psign);
  balL      = prefs.getFloat("bl",        balL);
  balR      = prefs.getFloat("br",        balR);
  v_max     = prefs.getFloat("vmax",      v_max);
  cmd_acc_vx= prefs.getFloat("vacc",      cmd_acc_vx);
  cmd_dec_vx= prefs.getFloat("vdec",      cmd_dec_vx);
  // ★★默认值迁移（2026-10-29）：vmax 的默认值从 9.0 提到 13.5，但老固件早就把 9.0
  //   写进 NVS 了，改默认值对已烧过的板子完全无效（这就是"改了代码速度没变"的经典坑）。
  //   这里做一次性判断：读回来正好是旧默认 9.0 → 认为用户没手动调过 → 升到新默认。
  //   ★如果 9.0 是你特意定的，改完发一次 `vmax=9` 就会被当成"手动值"保留下来。
  if (fabsf(v_max - 9.0f) < 0.01f) {
    v_max = 13.5f;
    prefs.putFloat("vmax", v_max);
    Serial.println(F(">> vmax migrated 9.0 -> 13.5 (old default was stored in NVS)"));
  }
  yaw_max   = prefs.getFloat("ymax",      yaw_max);
  max_tilt  = prefs.getFloat("tmax",      max_tilt);
  // ★ftilt 是 2026-11-01 新加的键（旧板子 NVS 里没有）→ 走默认值
  fall_tilt = constrain(prefs.getFloat("ftilt", fall_tilt), 6.0f, 45.0f);
  // ★★2026-11-03 迁移：默认 20 → 35。已烧过的板子 NVS 里存着 20（每次改参数都会全量回写），
  //   不改就会"改了默认值但没效果"（铁律：NVS 覆盖代码默认值）。
  //   判据同 vmax：读回来正好是旧默认 20.0 → 认为用户没手动调过 → 升到新默认。
  //   如果你就是想要 20，改完发一次 `ftilt=20` 就会被当成"手动值"保留。
  if (fabsf(fall_tilt - 20.0f) < 0.01f) {
    fall_tilt = DEF_FTILT;
    prefs.putFloat("ftilt", fall_tilt);
    Serial.printf(">> ftilt migrated 20 -> %.0f (old default was stored in NVS)\n", fall_tilt);
  }
  // ★hgt / hg / kdf 三个键已随"机身高度"功能一起删除（2026-11-02）。
  //   NVS 里残留的旧值不再被读，也不会影响行为 —— 下次 saveParams 时自然被忽略。
  skate_amp = prefs.getFloat("skamp",     skate_amp);
  skate_hz  = prefs.getFloat("skhz",      skate_hz);
  steer_ext = prefs.getFloat("sext",      steer_ext);
  steer_con = prefs.getFloat("scon",      steer_con);
  // ★左右腿高度微调（度）：机械中位差补偿，见 svo_trim 声明处的说明
  svo_trim[0] = prefs.getFloat("st1",     svo_trim[0]);
  svo_trim[1] = prefs.getFloat("st2",     svo_trim[1]);
  // ★2026-12-04 舵机行程（度）：smin/smax 是软限幅，smid 是中位偏移，upfull 是起立压到底开关
  svo_ext_min = prefs.getFloat("smin",  svo_ext_min);
  svo_ext_max = prefs.getFloat("smax",  svo_ext_max);
  svo_ext_mid = prefs.getFloat("smid",  svo_ext_mid);
  up_full     = prefs.getBool ("upfull", up_full);
  // ★2026-12-04 表情包：0=经典大虹膜 1=Q版卡通 2=戴眼镜。读到越界值一律回落经典。
  eyePack     = prefs.getUChar("pack",   eyePack);
  if (eyePack > 2) eyePack = 0;
  // ★读回来的值也可能是坏的（手改 NVS / 旧固件写过）：夹一次，防开机就顶死舵机
  //   ★范围就是机械极限 SVO_EXT_MIN/MAX_DEG —— 允许收窄，不许调宽（调宽 = 顶死限位）
  svo_ext_min = constrain(svo_ext_min, SVO_EXT_MIN_DEG, 0.0f);
  svo_ext_max = constrain(svo_ext_max, 0.0f, SVO_EXT_MAX_DEG);
  svo_ext_mid = constrain(svo_ext_mid,  -5.0f,  5.0f);
  if (svo_ext_min > svo_ext_max) { float t = svo_ext_min; svo_ext_min = svo_ext_max; svo_ext_max = t; }
  // ★零电角缓存（弧度，0..2π）。超出范围说明存的是一坨坏数据 → 当作没标定，强制重新对齐。
  zeroE1 = prefs.getFloat("ze1", NAN);
  zeroE2 = prefs.getFloat("ze2", NAN);
  if (isfinite(zeroE1) && (zeroE1 < 0.0f || zeroE1 > 6.2832f)) {
    Serial.printf(">> !! cached ze1=%.3f out of range -> will re-align\n", zeroE1);
    zeroE1 = NAN;
  }
  if (isfinite(zeroE2) && (zeroE2 < 0.0f || zeroE2 > 6.2832f)) {
    Serial.printf(">> !! cached ze2=%.3f out of range -> will re-align\n", zeroE2);
    zeroE2 = NAN;
  }
  // ★2026-12-21 位置环已删：kpos/psg 的 NVS 加载与保存一并移除（旧键残留无害）。
  kyaw      = prefs.getFloat("kyaw",      kyaw);
  yaw_hold_ms = prefs.getFloat("yhold",   yaw_hold_ms);
  ssg_sign  = prefs.getFloat("ssg",       ssg_sign);
  up_dir    = prefs.getFloat("updir",     up_dir);
  yaw_k     = prefs.getFloat("yawk",      yaw_k);
  // ★★2026-11-03 迁移：轮半径 40→27.5mm 后，这个几何系数从 12.0 应该变成 ≈8.75。
  //   已烧过的板子 NVS 里存着 12.0（老默认）→ 不改的话庆祝1 只转 3/4 圈。
  //   判据同 ftilt：读回正好是 12.0 → 认为没人工标定过 → 换成几何值。
  //   要保留 12.0 就改完发一次 `yawk=12`。
  if (fabsf(yaw_k - 12.0f) < 0.01f) {
    yaw_k = DEF_YAWK;
    prefs.putFloat("yawk", yaw_k);
    Serial.printf(">> yawk migrated 12.0 -> %.2f (wheel r 40->27.5mm)\n", yaw_k);
  }
  cel_yaw   = prefs.getFloat("cyaw",      cel_yaw);
  up_gate_sign = prefs.getFloat("upg",    up_gate_sign);
  up_ms     = prefs.getFloat("upms",      up_ms);
  up_leg_ms = prefs.getFloat("upleg",     up_leg_ms);
  up_rel_ms = prefs.getFloat("uprel",     up_rel_ms);
  up_angle  = prefs.getFloat("upang",     up_angle);
  // ★★2026-10-30 起立方案迁移（现在是：0° → 压 −5° → 向后退 110ms），一次性迁移。
  //   只在 NVS 里存的**正好是某代旧默认值**时才升级 —— 用户现场调过的不动。
  //   （铁律 8：改了代码默认值，老板子读回来的还是 NVS 里的旧值，不迁移就等于没改。）
  //   要迁的旧值有三代：
  //     第 1 代：updir=+1 upang=−6 upms=120 upleg=280（原始版；updir/upleg 正好等于新默认，不用迁）
  //     第 2 代：updir=−1 upang=−10/−20 upms=100 upleg=100 uprel=50（"向前冲"那版）
  //     第 3 代：upang=−8（"压太深蹭轮子"那版）→ 现在 −5
  //   ★注意：如果你就是想要 −8，发一次 `upang=-8` 会被当成"手动值"保留（但每次开机都会
  //     被这条迁移当成旧默认升到 −5，所以真要 −8 请直接把 DEF_UPANG 改成 −8，别靠命令）。
  {
    bool mig = false;
    if (fabsf(up_dir + 1.0f) < 0.01f)    { up_dir = DEF_UPDIR;   mig = true; }  // −1(向前) → +1(后退)
    if (fabsf(up_angle + 6.0f) < 0.05f ||
        fabsf(up_angle + 8.0f) < 0.05f ||
        fabsf(up_angle + 10.0f) < 0.05f ||
        fabsf(up_angle + 20.0f) < 0.05f) { up_angle = DEF_UPANG; mig = true; }  // −6/−8/−10/−20 → −5
    if (fabsf(up_ms - 120.0f) < 0.5f ||
        fabsf(up_ms - 100.0f) < 0.5f)    { up_ms = DEF_UPMS;     mig = true; }  // 120/100 → 110
    if (fabsf(up_leg_ms - 100.0f) < 0.5f){ up_leg_ms = DEF_UPLEG; mig = true; } // 100 → 280
    if (fabsf(up_rel_ms - 50.0f) < 0.5f) { up_rel_ms = DEF_UPREL; mig = true; } // 50 → 0（关闭抬腿）
    if (mig) {
      Serial.printf(">> **standup migrated (0->-5deg, back 110ms)**: updir=%+.0f upang=%.0f upleg=%.0fms upms=%.0fms uprel=%.0fms\n",
                    up_dir, up_angle, up_leg_ms, up_ms, up_rel_ms);
      prefs.putFloat("updir", up_dir);
      prefs.putFloat("upang", up_angle);
      prefs.putFloat("upleg", up_leg_ms);
      prefs.putFloat("upms",  up_ms);
      prefs.putFloat("uprel", up_rel_ms);
    }
  }
  // ★★2026-10-30 滑冰参数换代（频率 1.6→0.5Hz、幅度 4→6°、改不对称摆动）。
  //   铁律 8/36：改了默认值，NVS 里存的旧默认不迁移 = 老板子一点效果都没有。
  //   只迁"正好等于上一代默认"的值，用户自己调过的不动。
  {
    bool mig = false;
    if (fabsf(skate_hz - 1.6f) < 0.02f)  { skate_hz  = DEF_SKHZ;  mig = true; }  // 1.6 → 0.5Hz
    if (fabsf(skate_amp - 4.0f) < 0.02f ||
        fabsf(skate_amp - 6.0f) < 0.02f) { skate_amp = DEF_SKAMP; mig = true; }  // 4/6 → 12°
    if (mig) {
      Serial.printf(">> **skate migrated**: amp=%.1fdeg hz=%.2fHz (asym swing, slow x3, ext x2)\n",
                    skate_amp, skate_hz);
      prefs.putFloat("skamp", skate_amp);
      prefs.putFloat("skhz",  skate_hz);
    }
  }
  prefs.end();
}
void saveParams() {
  if (nvsMux && xSemaphoreTake(nvsMux, pdMS_TO_TICKS(100)) != pdTRUE) return;  // 拿不到锁就跳过（下次命令再存）
  prefs.begin("balance", false);
  prefs.putFloat("kp_bal", kp_bal);
  prefs.putFloat("kd_bal", kd_bal);
  prefs.putFloat("kp_spd", kp_spd);
  prefs.putFloat("ki_spd", ki_spd);
  prefs.putFloat("kds",    kds_spd);
  prefs.putFloat("ffg",    ff_gain);
  prefs.putFloat("mid_angle", mid_angle);
  prefs.putFloat("vlim", vlim_user);
  prefs.putFloat("bv",   bus_volt);
  prefs.putFloat("sign", sign_all);
  prefs.putFloat("s1", sign1);
  prefs.putFloat("s2", sign2);
  prefs.putFloat("psign", psign);
  prefs.putFloat("bl", balL);
  prefs.putFloat("br", balR);
  prefs.putFloat("vmax", v_max);
  prefs.putFloat("vacc", cmd_acc_vx);
  prefs.putFloat("vdec", cmd_dec_vx);
  prefs.putFloat("ymax", yaw_max);
  prefs.putFloat("tmax", max_tilt);
  prefs.putFloat("ftilt", fall_tilt);
  prefs.putFloat("skamp", skate_amp);
  prefs.putFloat("skhz", skate_hz);
  prefs.putFloat("sext", steer_ext);
  prefs.putFloat("scon", steer_con);
  prefs.putFloat("st1",  svo_trim[0]);
  prefs.putFloat("st2",  svo_trim[1]);
  prefs.putFloat("smin", svo_ext_min);
  prefs.putFloat("smax", svo_ext_max);
  prefs.putFloat("smid", svo_ext_mid);
  prefs.putBool ("upfull", up_full);
  prefs.putBool ("vbrun",  voiceWhileRun);  // ★平衡中语音开关
  prefs.putBool ("vmode",  voiceMode);      // ★页面模式：语音/遥控
  prefs.putBool ("posehold", poseHold);     // ★2026-12-25 原地保持模式
  prefs.putFloat("tsc",    turnEstScale);   // ★转角估计校准系数
  prefs.putUChar("pack",   eyePack);
  // ★2026-12-21 位置环已删：kpos/psg 不再保存（NVS 旧键残留无害）。
  prefs.putFloat("kyaw", kyaw);
  prefs.putFloat("yhold", yaw_hold_ms);
  prefs.putFloat("ssg", ssg_sign);
  prefs.putFloat("updir", up_dir);
  prefs.putFloat("yawk", yaw_k);
  prefs.putFloat("upms", up_ms);
  prefs.putFloat("upleg", up_leg_ms);
  prefs.putFloat("uprel", up_rel_ms);
  prefs.putFloat("upang", up_angle);
  prefs.putFloat("cyaw", cel_yaw);
  prefs.putFloat("upg", up_gate_sign);
  prefs.end();
  if (nvsMux) xSemaphoreGive(nvsMux);
}

/* ==================== ★★2026-12-04：参数落盘必须搬出实时环 ====================
 * 事故现场：用户说"切换表情包之后，默认表情变成晕了"。
 *   查下来不是表情的错 —— 是 `pack=` 走到了 execCommand 末尾的 `saveParams()`，
 *   而这条路径跑在 **core1 的 400Hz 平衡环里**。一次 saveParams 要写 44 个键，
 *   NVS 提交时擦一页（几十毫秒、赶上擦除甚至上百毫秒），这期间**直立环完全停摆**，
 *   机器人当场被放倒 → fell=1 → 屏幕上就是"晕"。
 *   ★这正好是铁律 7 说的那件事（"实时环里别碰 flash → 每 3 秒摔一次"），
 *     只是当年那条经验用在 flush/NVS 上，参数落盘这条路一直没人管。
 *
 * 改法：命令只【递票】，真正写 flash 由 core0 上一个低优先级任务去做。
 *   · 只在**第一次**请求时记时刻，之后 120ms 内的连续命令合并成一次写（调参时狂发很常见）。
 *   · 代价：改完参数后 120ms 内断电会丢这一次修改 —— 比"摔机器"划算得多。
 *   ★别再在命令处理里直接调 saveParams()，否则这个坑立刻回来。
 */
static volatile bool     savePending = false;
static volatile uint32_t saveAskMs   = 0;

static void requestSave()
{
  if (!savePending) { saveAskMs = millis(); savePending = true; }
}

static void saveTask(void *)
{
  while (1)
  {
    if (savePending && (uint32_t)(millis() - saveAskMs) >= 120u)
    {
      savePending = false;
      saveParams();                       // ★这里是唯一允许碰 NVS 的地方（core0，不影响平衡）
      Serial.println(F(">> NVS saved (deferred, control loop untouched)"));
    }
    vTaskDelay(pdMS_TO_TICKS(40));
  }
}

// ===================== MPU6050 底层（裸 I2C，无外部库）=====================
bool i2cProbe(TwoWire& w, uint8_t addr) {
  w.beginTransmission(addr);
  return w.endTransmission() == 0;
}
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}
void mpuRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, n);
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
}
// 一次 burst 读 14 字节（0x3B..0x48）：比分两次读加速度/陀螺少一次 I2C 事务
void readMpu() {
  uint8_t b[14];
  mpuRead(0x3B, b, 14);
  ax = ((int16_t)(b[0] << 8 | b[1])) / 16384.0f;   // ±2g    → 16384 LSB/g
  ay = ((int16_t)(b[2] << 8 | b[3])) / 16384.0f;
  az = ((int16_t)(b[4] << 8 | b[5])) / 16384.0f;
  gx = ((int16_t)(b[8] << 8 | b[9])) / 131.0f;     // ★2026-12-17 诊断用（imutest）
  gy = ((int16_t)(b[10] << 8 | b[11])) / 131.0f;   // ±250°/s → 131 LSB/(°/s)
  gz = ((int16_t)(b[12] << 8 | b[13])) / 131.0f;   // ★2026-12-17 诊断用（imutest）
}

// ===================== 水平尺：屏面倾角（2026-12-05）=====================
// 用户口径：「变成水平尺，利用陀螺仪读取的值画出上下两个区域，不同颜色，
//           就知道现在的水平角度了」。
//
// ★★用**加速度计**算，不用陀螺仪积分：陀螺只给角速度，积分会漂（30 秒能漂 10°），
//   而水平尺要的是**绝对角度**，必须看重力的方向。陀螺在这里只适合判断"在不在动"。
// ★★★2026-12-05 第二修：用户现场报「一直显示 62°，把它转 90° 就对了，而且我是让它
//   头朝下放着（头部是个平面）」。**这句"平放却恒定读 62°"就是判据：
//   分母不是真法线时，atan2 的分母变成一个稳定比值，读数就会永远停在同一个数。**
//   所以改成**只测一根轴**（用户要求原话：「它应该只检测其中一个轴就好了」）：
//
//       deg = asin( 被测轴分量 / |a| )
//
//   · 分子分母都来自同一根轴 + 模长，**根本不需要知道哪根轴是法线** → 不会再有
//     "选错一根轴就恒定偏 62°"这种病。
//   · 屏面水平且被测轴在屏面内 → 分量 0 → deg=0；被测轴那头抬高 θ → deg=θ。
//   · |a|≈1g 只在静止时成立，所以 mag < 0.3 直接判无效（摔一下/掉数据）。
//   · 有效性用"垂直于被测轴的余量" gn = sqrt(|a|²-分量²) 判 —— 它不需要法线是哪根：
//     被测轴在屏面内且屏面近水平 → gn≈|a|（有效）；被测轴就是法线 → gn≈0（自动报
//     PLEASE FLAT，等于**顺手把"轴选错了"直接暴露给用户**，不用再猜）。
//
// ★**零点标定 `lvzero`（新增，很关键）**：用户是拿"头部那个平面"当基准的，
//   而 IMU/屏幕所在的平面和头部平面**不一定平行**（现场 62° 就是这么来的 ——
//   放平了但被测轴在机身里本来就斜 62°）。所以：头朝下放好 → 串口 `lvlzero`
//   → 把这个姿态记成 0°（存 NVS）。`lvlclr` 清掉。
//
// ★画面：分界线**横贯长边**（428px），沿**短边**上下移动 → 所以被测轴必须是**短边**。
//   （上一版拿长边算，而长边正是那次倾斜的旋转轴、分量恒 0，读数自然不动。）
//   画面已从"斜线绕中心转"改成"液面整体平移"，与公式一致（见 eyes.h eyesDrawLevel）。
// ★换装配：`lvlax<长>,<短>,<法线>`（0=X 1=Y 2=Z）存 NVS；`lvlflip` 翻读数符号；
//   `lvlmon` 0.5s 打一行三轴。★**判据：头朝下放平时，有一根轴 |值|≈1.000** ——
//   那根就是法线，**绝不能选它当被测轴**（选了就会读到 ±90 并一直 PLEASE FLAT）。
//   ★这四个变量声明在【文件上部】IMU 变量旁边 —— loadParams() 就要读它们。
static inline float lvAxis(int k) { return (k == 0) ? ax : (k == 1 ? ay : az); }
static bool  lvlMon    = false;  // lvlmon：0.5s 打一行三轴（现场定轴用）
static float lvlRawDeg = 0.0f;   // 减零点之前的原始角（lvlzero 存的就是它）

/* 屏面内旋转补偿：把 IMU 的 (短边轴, 长边轴) 两个分量转成"屏幕真短边方向"上的分量。
 * ★为什么需要：IMU 贴在 PCB 上，它的短边轴和屏幕的短边方向差了一个固定角 φ。
 *   实测证据（现场 2026-12-05 19:0x）：把它从"读数 0 的姿态"转 90°，只读到
 *   27.5° / -24.3° —— asin 得到的是 sinψ，ψ=90-φ≈26°，φ≈64°。
 *   也就是**测到的分量被 cosφ 压掉了**，所以先在屏面内转回来再算角。
 * ★为什么旋转只在屏面内做：法线分量不参与，φ 也只描述屏面内的错位 ——
 *   少一个自由度，标定就只需要一个姿态。
 * ★lvRot=0 时 gs' 恒等于 gs —— 老机器的行为一个字节都不变。*/
static inline float lvComp(float gs, float gl, float rotDeg)
{
  if (rotDeg == 0.0f) return gs;
  const float r = rotDeg * 0.01745329f;
  return gs * cosf(r) + gl * sinf(r);
}
static inline float lvShortComp() { return lvComp(lvAxis(lvAxShort), lvAxis(lvAxLong), lvRot); }

/* 每帧调用（挂在 loop 的 readMpu() 之后）。★不显示水平尺时立刻返回 —— 不白烧 core1。
 * ★lvlmon 打开时即使不在水平尺页也算（现场校准要能边看表情页边读三轴）。 */
void levelUpdate()
{
  // ★2026-12-21：选择页（EYE_VIEW_PICK）已随 Sophon 移除。
  if (eyeViewV != EYE_VIEW_LEVEL && !lvlMon) return;
  static float    lp     = 0.0f;      // 一阶低通，α=0.12 ≈ 15Hz @400Hz（抑振动噪声）
  static bool     okLatch= false;
  static uint32_t lastMs = 0, lastMon = 0;
  const uint32_t  ms     = millis();
  if (ms - lastMs < 5) return;        // 200Hz 采样足够，别和平衡环抢时间
  lastMs = ms;

  // ★★只测一根轴：被测轴相对水平面的夹角 = asin(该轴分量 / |a|)
  //   ★分母用**模长**，不用"法线分量"。法线是哪根轴根本不必知道 →
  //     不会再出现"法线选错 → 读数恒停在 62°"这种病。
  // ★★★2026-12-05 第三修：先把屏面内的两个分量转到"屏幕真短边方向"，再算角。
  //   不转的话，转 90° 只能读到 27.5°（分量被 cosφ 压掉，φ≈64°），
  //   而且"读数 0 的姿态"会漂到侧着放才出现中间线。
  const float gsRaw = lvAxis(lvAxShort);
  const float glRaw = lvAxis(lvAxLong);
  const float mag   = sqrtf(ax * ax + ay * ay + az * az);
  if (mag < 0.30f) {                       // 摔一下 / 掉数据 / 自由落体：没有可信的重力方向
    eyeLevelValid = false;
    okLatch       = false;
    return;
  }

  // ★★★2026-12-05 20:3x【自动轴向标定】—— 用户不用记命令
  //   用户口径：「水平尺还是不行…现在水平尺测量还是不对，跟以前一样」。
  //   上一轮给了 `lvlcal` 命令，但**现场根本不会去发**——他要的是"摆好就对"。
  //   做法：屏面竖直时，重力几乎全部落在屏面内（|gs,gl| ≈ |a|），此时
  //     φ = atan2(长边分量, 短边分量) 就是真短边方向与 IMU 短边轴的夹角。
  //   触发条件（三条同时满足，缺一不可）：
  //     ① 从未标定过（NVS 没有 lvrot）—— 标过就不再自动覆盖；
  //     ② 连续静止 1.5s（三轴变化 < 0.03g，手还在动就不算）；
  //     ③ 屏面内投影 > 0.95|a| —— **只有屏面接近竖直才可能**，
  //        平放/侧放时投影≈0，所以不会误标。
  //   ★为什么要"等静止"：摇一摇唤醒的峰检测会带来振动，动的时候 φ 算出来是抖的。
  if (!lvRotSet) {
    static float    a0 = 0, b0 = 0, c0 = 0;
    static uint32_t stillT = 0;
    static bool     hasRef = false;
    const float delta = fabsf(ax - a0) + fabsf(ay - b0) + fabsf(az - c0);
    if (!hasRef || delta > 0.03f) {
      a0 = ax; b0 = ay; c0 = az; stillT = ms; hasRef = true;
    } else if (ms - stillT > 1500) {
      const float proj = sqrtf(gsRaw * gsRaw + glRaw * glRaw);
      if (proj > 0.95f * mag) {
        float phi = atan2f(glRaw, gsRaw) * 57.29578f;
        if (phi >   90.0f) phi -= 180.0f;
        if (phi <  -90.0f) phi += 180.0f;
        lvRot    = phi;
        lvRotSet = true;
        prefs.begin("balance", false); prefs.putFloat("lvrot", lvRot); prefs.end();
        Serial.printf(">> [LVL] 自动轴向标定：lvrot=%+.1f°（竖直静止 1.5s 触发，已存 NVS）\n",
                      lvRot);
        stillT = ms + 60000;               // 这次已经标完了，别再进这个分支
      }
    }
  }

  // ★补偿必须在自动标定**之后**算：标定当帧就该生效，不能让用户看着旧值再等一帧
  const float gs = lvComp(gsRaw, glRaw, lvRot);

  // 垂直于被测轴的余量（屏面内另一根 + 法线，分不清也不需要分清）
  // ★它接近 |a| = 被测轴确实躺在屏面内；它接近 0 = 被测轴其实就是法线（轴选错了）
  const float gn = sqrtf(fmaxf(0.0f, mag * mag - gs * gs));

  // ★滞回：余量太小（被测轴≈法线，或屏面接近竖直）时"水平"没有物理意义。
  //   0.34 开 / 0.26 关 —— 单门限会在临界角反复闪"PLEASE FLAT"。
  okLatch = gn > (okLatch ? 0.26f : 0.34f) * mag;

  float deg = asinf(constrain(gs / mag, -1.0f, 1.0f)) * 57.29578f;
  lvlRawDeg = deg;                          // 给 lvlzero 用（未减零点、未翻转）
  deg -= lvZero;                            // ★零点：头部平面与 IMU 面不平行的那份系统角
  if (lvFlip) deg = -deg;

  // 不在"要角度的页面"时不做低通：否则刚从别的页面切进来，lp 还停在上次的旧值上慢慢爬
  if (eyeViewV == EYE_VIEW_LEVEL) lp += 0.12f * (deg - lp);
  else                                                         lp = deg;

  eyeLevelDeg   = lp;
  eyeLevelValid = okLatch;

  if (lvlMon && ms - lastMon >= 500) {
    lastMon = ms;
    Serial.printf(">> [LVL] ax=%+.3f ay=%+.3f az=%+.3f |a|=%.3f | 被测轴(%d)=%+.3f"
                  " →补偿后=%+.3f(rot=%+.1f°) 余量=%.3f\n",
                  ax, ay, az, mag, lvAxShort, gsRaw, gs, lvRot, gn);
    Serial.printf("        → 原始 %+.1f° 零点 %+.1f° 输出 %+.1f°  valid=%d\n",
                  lvlRawDeg, lvZero, deg, (int)okLatch);
    Serial.printf("        长边(%d)=%+.3f 法线设定(%d)=%+.3f\n",
                  lvAxLong, lvAxis(lvAxLong), lvAxNorm, lvAxis(lvAxNorm));
    if (gn < 0.34f * mag)
      Serial.println(F("       ★余量太小：被测轴几乎就是竖直轴 → 换一根轴（lvlax）"));
  }
}
/* ==================== 三轴定轴向导（axm）====================
 * 用户原话：「我们之前的平衡水平尺子也不对，所以你可以打印一下三轴的信息，
 *            我来帮你确定如何使用三轴数据」。
 * ★为什么不复用 lvlmon：
 *   ① levelUpdate() 只在"水平尺/选择页/lvlmon"时才跑，而它打的是**已经按当前映射
 *      算出来的角** —— 轴选错时那行数字本身就是错的（用户看到的是"62°"这种结论，
 *      不是原始证据，没法据此反推轴）；这里只打**原始三轴**，一行到底。
 *   ② lvlmon 一次三行，现场读数容易串行；这里 5Hz、任意页面都打、不做任何映射。
 * ★怎么用（写给现场）：
 *   摆一个姿态 → 抄一行 [AX] → 换姿态再抄一行。四个姿态就够定死轴：
 *   屏朝上平放 / 屏朝下平放 / 屏竖直长边水平 / 屏竖直短边水平。
 *   判据：屏朝上平放时**法线那根轴的 |值|≈1.000**，另两根≈0。 */
static bool axMon = false;
void axMonUpdate()
{
  if (!axMon) return;
  static uint32_t last = 0;
  const uint32_t ms = millis();
  if (ms - last < 200) return;      // 5Hz：比 lvlmon 快，摇一摇也抓得到
  last = ms;

  const float mag = sqrtf(ax * ax + ay * ay + az * az);
  // 当前"朝上"的那根轴 = 绝对值最接近 1g 的轴（屏面法线候选）
  int   kBig = 0; float vBig = fabsf(ax);
  if (fabsf(ay) > vBig) { kBig = 1; vBig = fabsf(ay); }
  if (fabsf(az) > vBig) { kBig = 2; vBig = fabsf(az); }
  static const char NM[4] = {'X', 'Y', 'Z', '?'};

  dbgOut("[AX] ax=%+.3f ay=%+.3f az=%+.3f |a|=%.3f | 最大轴=%c(%d)=%+.3f"
         " | 映射 长=%d 短=%d 法=%d\n",
         ax, ay, az, mag, NM[kBig], kBig, lvAxis(kBig),
         lvAxLong, lvAxShort, lvAxNorm);

  /* ★这里**自己算角**，不读 eyeLevelDeg。
   *   原因：levelUpdate() 只在水平尺/选择页/lvlmon 时才跑，在表情页发 axm 会打出
   *   上一次的旧值 —— 现场定轴时"数字不动"最容易被误判成"IMU 死了"。
   *   公式与 levelUpdate 完全一致（asin(补偿后短边/|a|) − 零点），只是不吃低通。 */
  const float gsRaw  = lvAxis(lvAxShort);
  const float glRaw  = lvAxis(lvAxLong);
  const float gs     = lvShortComp();
  const float degRaw = (mag > 0.30f)
                     ? asinf(constrain(gs / mag, -1.0f, 1.0f)) * 57.29578f : 0.0f;
  // 屏面内投影占比：≈100% = 屏面竖直（重力全落在屏面内，这时才适合 lvlcal / 当水平尺）
  //                  ≈0%  = 屏面朝上/朝下平放（重力全落在法线上，屏面内没有信号）
  const float inPlane = sqrtf(gsRaw * gsRaw + glRaw * glRaw);
  dbgOut("     短边(补偿后)=%+.3f  角=%+.1f°  零点=%+.1f  输出=%+.1f  屏面内投影=%.0f%%\n",
         gs, degRaw, lvZero, degRaw - lvZero,
         (mag > 0.05f) ? (inPlane / mag * 100.0f) : 0.0f);

  // ★最大轴 == 被测轴（短边）→ 这一轴正对着重力，读数必然卡在 ±90 附近
  if (kBig == lvAxShort)
    dbgOut("     ★最大轴就是当前【被测轴】→ 它其实正对重力，"
           "读数会一直 ±90；短边要换成屏面内那根（lvlax<长>,<短>,<法>）\n");
  else if (inPlane < 0.30f * mag)
    dbgOut("     屏面平放（投影≈0）：屏面内没有重力分量，水平尺此刻无意义 —— "
           "立起来看才有数\n");
}

/* ==================== 串口心跳（hb）====================
 * 现场"串口一个字都不打"时，靠它区分三件事：
 *   ① 有心跳但没别的内容 = 程序在跑、串口通，问题在命令/逻辑；
 *   ② 连心跳都没有 = 没烧进去 / 串口口选错 / 崩在 setup 之前；
 *   ③ 有 BOOT 横幅没心跳 = 卡在 setup 里某个初始化（看横幅后面最后一行）。
 * ★开机默认开 60 秒后自动关：正常使用时不该被它刷屏，出问题再发 `hb` 打开。 */
bool     hbOn     = true;
uint32_t hbStopAt = 0;             // 0 = 不自动停
void hbUpdate()
{
  if (!hbOn) return;
  static uint32_t last = 0;
  const uint32_t ms = millis();
  if (hbStopAt && (int32_t)(ms - hbStopAt) >= 0) {
    hbOn = false;
    dbgOut(">> [HB] 开机 60 秒心跳结束（要再看就发 hb）\n");
    return;
  }
  if (ms - last < 5000) return;
  last = ms;
  // ★★2026-12-22 修参数错位：原来格式串有 10 个占位符但实参只有 9 个（act 想打
  //   动作号却没传 actId），double 对齐一挤，vm/vb/want 三个全读错栈 —— 实测
  //   vb=-741728723，看着像内存踩踏，其实是 printf 读到栈外垃圾，虚惊一场。
  dbgOut("[HB] %5.1fs heap=%6u fell=%d asr=%d act=%d view=%d %.0fHz vm=%d vb=%d want=%d\n",
         ms / 1000.0f, (unsigned)ESP.getFreeHeap(),
         (int)fell, (int)asrActive, (int)actId, (int)eyeViewV, (double)loopHz,
         (int)voiceMode, (int)voiceWhileRun, (int)asrWant);
}

bool mpuInit() {
  for (uint8_t a : {0x68, 0x69}) {          // AD0 拉高就是 0x69
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { MPU_ADDR = a; break; }
  }
  mpuWrite(0x6B, 0x00);   // 唤醒
  mpuWrite(0x1B, 0x00);   // 陀螺 ±250°/s
  mpuWrite(0x1C, 0x00);   // 加速度 ±2g
  // ★★★2026-11-01 DLPF（数字低通）—— 这是"kd 一加大就高频抖、声音变大"的根因。
  //   原来 0x1A 从来没配过 → 默认 DLPF_CFG=0 → 陀螺【不用内部滤波，8kHz 采样、260Hz 带宽】，
  //   噪声密度全落在控制环里。而 D 项就是对 gyro 做线性放大：
  //     kd=0.03 噪声电压 ≈ 0.03 × 噪声(几十 °/s)  → 几十 mV，听不见
  //     kd=0.06 直接翻倍 → 每帧电压跳变 → 电机绕组发出高频啸叫 = 用户听到的"声音大"
  //   ★这不是机械问题、也不是 kd 不该加，是【D 项的信噪比太差】。先净化，再补阻尼。
  //   档位（陀螺带宽 / 群延迟）：0=260Hz/0ms 1=184/2.0 2=94/3.0 3=44/4.9 4=21/8.5 5=10/13.8
  //   取 3（44Hz/4.9ms）：倒立摆带宽只有几 Hz，44Hz 绰绰有余；4.9ms 延迟 ≈ 1.8 帧，可接受。
  //   ★如果换上之后 kd 还是加不上去，再试 2（94Hz，延迟 3ms，噪声大一些但相位更好）。
  //   ★★2026-11-01 从 44Hz 改到 94Hz：44Hz 的群延迟是 4.9ms，加上 I2C 0.48ms + 计算 0.3ms，
  //     总延迟 5.7ms → D 项在 44Hz 就翻成正反馈，这是"kd>0.03 就高频抖"的主因。
  //     94Hz 只延迟 3.0ms，总延迟回到 3.8ms → 90° 点推到 42Hz，kd 才有余量。
  //   ★取舍：94Hz 比 44Hz 噪声大一些，但 D 项怕的是延迟不是噪声（见 theta 声明处的复盘）。
  //   ★如果换成 94Hz 后 kd 上去了、但静止时能听到轻微"沙沙"声，那是正常的传感器噪声，
  //     用 kd 的增益换来的相位余量值得；真嫌吵再回 0x03，但要接受 kd 上不去。
  mpuWrite(0x1A, 0x02);   // DLPF 94Hz（延迟 3.0ms）
  delay(50);
  uint8_t who = 0;
  mpuRead(0x75, &who, 1);
  // ★2026-12-18（README 9.33.6）：6500 系检出警告——国产兼容板实测 WHO=0x70、加速度计
  //   读数违反物理（|a| 随姿势 0.7~1.9）、温标也不同。固件按 6050 调，不适配就大声说。
  if (who == 0x70 || who == 0x71 || who == 0x73) {
    Serial.println(F("!! MPU WHO=0x70/0x71/0x73 → 这是 MPU6500/9250 系芯片，不是 MPU6050！"));
    Serial.println(F("!! 实测 6500 系加速度计读数违反物理（|a| 随姿势 0.7~1.9），姿态不可信；"));
    Serial.println(F("!! 强烈建议换回真 MPU6050（WHO=0x68/0x69）。跑 `mpudump` 可复查。"));
  }
  return (who == 0x68 || who == 0x69);
}

/* ===================== IMU 三轴直读（2026-12-18，README 9.33.2）=====================
 * loop 每帧调用；imuTestStage==0 时直接返回，零开销。设计说明见声明处。 */
static void imuTestUpdate()
{
  if (imuTestStage != 1) return;
  uint32_t now = millis();
  if (itPrintT0 == 0) { itPrintT0 = now; return; }   // 首帧只起表：别拿开机以来的累计值当 dt
  if (now - itPrintT0 < 500) return;
  itPrintT0 = now;
  const float mag    = sqrtf(ax * ax + ay * ay + az * az);
  const float pitchA = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.2958f;  // 与固件 theta 同口径
  const float rollR  = atan2f(ay, fabsf(az)) * 57.2958f;
  // ★竖轴 = 绝对值最大的加速度轴；★|a| 偏离 1g = 混入振动/运动或轴坏，该行不可信（9.33.4）
  const float c[3]  = { fabsf(ax), fabsf(ay), fabsf(az) };
  int   bigA = 0;
  if (c[1] > c[bigA]) bigA = 1;
  if (c[2] > c[bigA]) bigA = 2;
  const char AXN[3] = { 'X', 'Y', 'Z' };
  const float sgn[3] = { ax, ay, az };
  const char *trust = (mag > 0.85f && mag < 1.15f)
      ? "" : "  !!|a|偏离1g:有运动/振动或坏轴，此行不可信，先 stop 再测";
  Serial.printf(">> [IMU] A俯仰=%+7.1f° R滚转=%+7.1f° |a|=%.2f 竖轴=%c(%+.2f) | ax=%+.2f ay=%+.2f az=%+.2f | gx=%+.1f gy=%+.1f gz=%+.1f%s\n",
                (double)pitchA, (double)rollR, (double)mag,
                AXN[bigA], (double)sgn[bigA],
                (double)ax, (double)ay, (double)az, (double)gx, (double)gy, (double)gz, trust);
}

// ===================== 轮速（定周期差分 + 一阶低通）=====================
// ★规划书写的是 getVelocity()，但库的实现是"角度变化才更新"的阶梯值
//   (Sensor.cpp 里 min_elapsed_time 门槛)，低速时会长时间返回旧值甚至 0 →
//   速度环以为"没在动"→ 不纠偏 → 原地保持失败。
//   这里改用 motor.shaft_angle 的定周期差分（shaft_angle 每帧 loopFOC 都更新），
//   采样 10ms、低通 alpha=0.35（τ≈29ms，够 100Hz 外环用）。接口与调参口径不变。
//
// ★★2026-12-18（README 9.36）轮速尖峰过滤 —— "站立中忽然猛退/猛进一下"的根因防线。
//   实锤数据（st 行）：站立 A≈+4.7 平稳时，单采样内 R 轮速跳到 -69 rad/s（≈1.9m/s，
//   物理上不可能），速度环立刻 toff=kps×34.5≈-12 → 车被猛拽 → G 甩到 ±70 → 恢复。
//   来源 = MT6701 I2C 偶发读坏（SimpleFOC MagneticSensorI2C 对 I2C 失败无任何防护，
//   读到半截/错数据角度就跳）。电机相线换过的一侧尖峰最多 → EMI 嫌疑最大（查走线/连接器）。
#define VS_GLITCH_VS 15.0f  // 单个 10ms 采样内轮速跳变上限 (rad/s) ≈ 1500rad/s²：真电机全力
                            // 也接近不了，编码器毛刺通常 4 倍以上 —— 超过即判毛刺、保持上一拍
uint32_t encGlitchL = 0, encGlitchR = 0;   // 毛刺计数（chk 打印；持续暴涨 = 硬件接触问题）
void updateWheelSpeed() {
  uint32_t now = millis();
  if (lastSpdMs == 0) {          // ★第一次只记基准：否则 dt 巨大 → 算出上百万 rad/s 的假速度
    lastSpdMs = now;
    prevAngL = motor1.shaft_angle;
    prevAngR = motor2.shaft_angle;
    return;
  }
  if (now - lastSpdMs < 10) return;
  float dt = (now - lastSpdMs) * 1e-3f;
  lastSpdMs = now;
  float rL = (motor1.shaft_angle - prevAngL) / dt;
  float rR = (motor2.shaft_angle - prevAngR) / dt;
  prevAngL = motor1.shaft_angle;
  prevAngR = motor2.shaft_angle;
  // ★尖峰过滤（README 9.36）：与上一拍滤波值比，跳变超 VS_GLITCH_VS = I2C 读坏，
  //   保持上一拍数值（毛刺连续两拍也能兜住：第二拍与"被保持的值"比同样超限）。
  //   prevAng 照常更新 → 毛刺退去后与真实角度自然重新同步，不需要特殊处理。
  // ★★2026-12-18（README 9.37）补"冻结失灵"出路：连续 5 拍（50ms）都被拒 = 不是偶发
  //   毛刺，是角度流真坏了（撞击震松编码器连接 → I2C 持续读不到 / 角度冻死）。
  //   必须采纳新读数重新同步 —— 否则该轮速度被永久冻在旧值，航向环拿假差速把车
  //   逼成"永远往一边转、断电才好"（现场 st 实锤：spdL 恒 -38.49 十几秒不变）。
  static uint16_t glitchRunL = 0, glitchRunR = 0;
  static uint32_t glitchWarnT0 = 0;
  if (fabsf(rL - spdL) > VS_GLITCH_VS) {
    if (++glitchRunL >= 5) {
      spdL = rL; glitchRunL = 0; encGlitchL++;
      if (millis() - glitchWarnT0 > 2000) {           // 重新同步事件提示（2s 节流）
        glitchWarnT0 = millis();
        Serial.printf("!! 编码器L读数连续异常，已重新同步 (累计:%lu) —— 反复出现查接线/磁铁\n",
                      (unsigned long)encGlitchL);
      }
    } else rL = spdL;
  } else glitchRunL = 0;
  if (fabsf(rR - spdR) > VS_GLITCH_VS) {
    if (++glitchRunR >= 5) {
      spdR = rR; glitchRunR = 0; encGlitchR++;
      if (millis() - glitchWarnT0 > 2000) {
        glitchWarnT0 = millis();
        Serial.printf("!! 编码器R读数连续异常，已重新同步 (累计:%lu) —— 反复出现查接线/磁铁\n",
                      (unsigned long)encGlitchR);
      }
    } else rR = spdR;
  } else glitchRunR = 0;
  spdL += 0.35f * (rL - spdL);
  spdR += 0.35f * (rR - spdR);
  wheel_speed = 0.5f * (spdL + spdR);

  // ★★2026-12-25 被推/被拧检测（语音互动游戏用）：原地保持待机时轮子转 = 有人推/拧我。
  //   · 前后推：两轮同向转 → |wheel_speed| 持续 > 4.0 rad/s(≈11cm/s) 40ms → EVT:PUSH:+1/-1
  //   · 原地拧：两轮反向转 → |spdL - spdR| 持续 > 4.0 rad/s 40ms → EVT:TWIST:+1/-1
  //   阈值留得比平衡微摆/慢漂高，避免站着没事就报"被推"；行程/摇杆/动作/摔倒期间不检测；
  //   两次事件最小间隔 1.5s，避免一推刷屏。
  {
    static uint32_t pushT0 = 0, twistT0 = 0, lastEvtMs = 0;
    const bool ctrlOn = (millis() - cmd_ms) < CMD_TIMEOUT;
    const bool idle = poseHold && running && !fell && (actId == ACT_NONE)
                   && !autoDrv && !autoTurn
                   && (gmState == 0)                  // ★9.56 顶牛中不报 PUSH（游戏有自己的事件）
                   && (!ctrlOn || (fabsf(cmd_vx) < 0.05f && fabsf(cmd_yaw) < 0.05f))
                   && fabsf(cmd_vx_lp) < 0.05f && fabsf(cmd_yaw_lp) < 0.05f;
    if (!idle) {
      pushT0 = 0; twistT0 = 0;
    } else {
      if (fabsf(wheel_speed) > 4.0f) { if (pushT0 == 0) pushT0 = now; } else pushT0 = 0;
      if (fabsf(spdL - spdR) > 4.0f) { if (twistT0 == 0) twistT0 = now; } else twistT0 = 0;
      if (lastEvtMs == 0 || now - lastEvtMs >= 1500UL) {
        if (pushT0 && now - pushT0 >= 40UL) {
          lastEvtMs = now; pushT0 = 0;
          char tag[16];
          snprintf(tag, sizeof(tag), "PUSH:%+d", (wheel_speed >= 0.0f) ? 1 : -1);
          asrSendEvt(tag);
          Serial.printf(">> [PUSH] 被推 vs=%+.2f rad/s → EVT:%s\n", wheel_speed, tag);
        } else if (twistT0 && now - twistT0 >= 40UL) {
          lastEvtMs = now; twistT0 = 0;
          char tag[16];
          snprintf(tag, sizeof(tag), "TWIST:%+d", (spdL - spdR >= 0.0f) ? 1 : -1);
          asrSendEvt(tag);
          Serial.printf(">> [PUSH] 被拧 dvs=%+.2f rad/s → EVT:%s\n", spdL - spdR, tag);
        }
      }
    }
  }

  // ★2026-12-21：位置环的积分已随位置环整体删除（见文件上部说明）。
  //   历史教训保留：位置环当初写在 2.5ms 控制环里，wheel_speed 10ms 才更新一次，
  //   同一值累加 ~4 次 → 位移高估 4 倍 →"加上位置环反而更停不住"。
  //   后来任何按 wheel_speed 积分的环（如下面的方向保持环）都必须放在这 10ms 层。
  // ★★★方向保持环的积分也必须放在这里（10ms，dt 准确）。
  //   BUG 前科：位置环当初写在 2.5ms 控制环里，spd 10ms 才更新 → 同一个值累加 4 次
  //   → 角度高估 4 倍。（庆祝1 的 yawAcc 目前仍是老写法，见那边注释。）
  //   ★只在轮子真的在转时积分：静止时 spd 的噪声会被积成"车头慢慢转"，然后方向环去追它，
  //     车就自己往一边扭 —— 这是这类估计器最容易踩的坑。
  if (running && !fell && actId == ACT_NONE && fabsf(wheel_speed) > YAW_RUN_VS) {
    // ★★★必须乘 sign_all：spdL/spdR 是【硬件】方向的轴角速度，而输出级
    //   vL=(...+yaw)*sign_all → "括号内为正"对应【物理前进】。两者差一个 sign_all。
    //   不乘的话，sign_all=-1（默认值）时整条方向环会变成【正反馈】——
    //   车头一偏，它反而往偏的方向补，越补越歪、直接画圈。这是必须一次做对的地方。
    hdg += (spdL - spdR) * YAW_GEO_K * sign_all * dt;   // 正 = 右轮更慢 = 车头右转
  }

  // ★★9.60 裁判转盘的自转航向积分 —— 同样必须在这 10ms 层（理由同上：spd 10ms 才更新）。
  //   jssrc=0（默认）陀螺重力投影：ω_竖直 = (gx,gy,gz)·(ax,ay,az)/|a|。卧倒后机身斜靠、
  //   世界竖直轴不与任何机身轴对齐，投影法对任意倾角都精确，且不受轮子打滑影响
  //   （转盘要"刚好停在座位上"，编码器差速会被打滑吃掉一大截）。投影轴在起转瞬间抓
  //   一帧重力方向（jsUpdate，静止时最干净），自转中姿态不变一直用它；
  //   待命期慢速跟踪零偏 jsBias，5 秒自转不至于漂出几度。
  //   jssrc=1 编码器差速兜底：打滑让机身转角 < 轮速积分 → jsk<1 补偿。
  //   ★符号不硬猜：jsGs 可现场翻（jsgs=-1）；锁定环用的"压差→航向"符号是巡航实测的。
  if (jsState == 2 && (jsPhase == 1 || jsPhase == 2)) {
    float dH = 0.0f;
    const float encW = (spdL - spdR) * YAW_GEO_K * sign_all;   // 编码器差速角速度（对照用）
    jsWenc = encW;
    if (jsSrc == 0) {
      const float w = jsGs * (gx * jsAxisX + gy * jsAxisY + gz * jsAxisZ);  // 度/秒，绕竖直轴
      jsWdbg = w;
      jsGpk = fmaxf(jsGpk, fmaxf(fabsf(gx), fmaxf(fabsf(gy), fabsf(gz))));
      dH = (w - jsBias) * dt;
    } else {
      jsWdbg = encW;
      dH = encW * jsK * dt;
    }
    jsHdg += dH;
    jsDH = dH;
  } else if (jsState == 2 && jsPhase == 0) {
    const float w = jsGs * (gx * jsAxisX + gy * jsAxisY + gz * jsAxisZ);
    jsBias += 0.01f * (w - jsBias);                     // 静止时慢速吸收零偏（同 gBiasY 思路）
  }
}

// ===================== 舵机（LEDC，与电机 MCPWM 物理隔离）=====================
// ★core 3.x 的 LEDC API：ledcAttach(pin, freq, res) —— pin 本身当句柄，没有通道号。
// ★不能用 ESP32Servo 库：它抢 MCPWM，与 SimpleFOC 冲突直接 abort。
// ★bit-bang 软件 PWM 已终局否定（主循环一重脉冲就抖 → 舵机乱走），只用硬件 LEDC。
//
// 数据流：伸展量(度) ──setStretch()──▶ 目标脉宽 svoTgt ──斜率──▶ svoCur ──▶ ledcWrite
//   ★对外统一用"伸展量(度)"，不直接写脉宽：两侧 SVD 符号相反，写脉宽很容易搞错方向。
//   ★中位 1500us = 腿归零 = 常态姿态；正伸展量 = 抬高机身。

// 给"伸展量(度)" → 换算脉宽 → 钳住
// ★2026-12-04 起【不再有"起立专用深限幅"】：全程只认 svo_ext_min/max 这一道软限幅，
//   起立要压多深由 standupDepth()（即 smin 或 upang）决定，调深调浅用户在网页上改。
void setStretch(uint8_t i, float deg) {
  svoStretch[i] = deg;                                   // 记录"请求值"，语义是"腿想伸多少度"
  // ① 先叠加中位偏移(smid)和该边微调(trim)，再软限幅到 smin~smax。
  //   ★顺序很重要：先限幅再加偏移的话，smid/trim 能把腿推出行程而绕过 smin/smax，
  //     只剩 1000~2000us 那道硬兜底在管 —— 那就等于"机械极限失效"。这里必须后限幅。
  float d = constrain(deg + svo_ext_mid + svo_trim[i], svo_ext_min, svo_ext_max);
  // ② 角度 → 脉宽：两路镜像（SVD={-1,+1}）
  float us = SERVO_MID_US + d * SERVO_US_PER_DEG * SVD[i];
  // ③ 硬限幅：无论参数怎么调，脉宽都不许出 1000~2000us（防堵转烧舵机）。
  svoTgt[i] = constrain(us, SERVO_US_HARD_MIN, SERVO_US_HARD_MAX);
}

// 把脉宽(us)换算成 LEDC 占空比：满量程 2^RES / 一个周期的微秒数
void servoWriteUs(uint8_t i, float us) {
  uint32_t duty = (uint32_t)((uint64_t)us * (1UL << SERVO_RES) / (1000000UL / SERVO_FREQ));
  ledcWrite(i ? SERVO2_PIN : SERVO1_PIN, duty);
}

// ★2026-12-04 起立时腿压多深 —— 只有这一个出口，别处不许再写三元表达式。
//   upfull=1 → 压到行程最下（smin，用户说的"走到最下位置再往后退撑起来"）
//   upfull=0 → 压到 upang（老行为，默认 −5°）
//   ★A 段判"腿到位没"要跟它是同一个值，否则会拿 upang 去比 smin 的实际位置，永远判不到位。
float standupDepth() {
  return up_full ? svo_ext_min : up_angle;
}

// ★（原 updateKScale：腿长 → PD 增益调度，2026-11-02 随 hgt 一起删除）
//   保留这段推导，因为它是"为什么 kp/kd 只跟比值有关"的依据：
//   θ̈ + (B·Kd)θ̇ + (B·Kp − A)θ = 0，A、B 都 ∝ 1/ℓ
//   → 保持 ω_n / ζ 不变的条件是 Kp ∝ ℓ、Kd ∝ ℓ（比值不变）。
//   ★高度现在固定，ℓ 不变，所以不需要调度。**哪天把腿做成可调高度，这段要复活。**

void servoInit() {
  // ★ledcAttach 会返回 false（引脚/频率/分辨率非法、或通道已被占），
  //   失败时后面所有 ledcWrite 都是空操作 —— 引脚上一点波形都没有，但程序"看起来正常"。
  //   ESP32-S3 有 8 个 LEDC 通道，我们只用 2 个；SimpleFOC 走的是 MCPWM，不占 LEDC。
  bool ok1 = ledcAttach(SERVO1_PIN, SERVO_FREQ, SERVO_RES);
  bool ok2 = ledcAttach(SERVO2_PIN, SERVO_FREQ, SERVO_RES);
  svoOk[0] = ok1; svoOk[1] = ok2;   // ★留给开机自检汇总用
  // ★上电先摆中位再慢慢走到目标（软启动），不要一步跳过去
  for (uint8_t i = 0; i < 2; i++) { svoCur[i] = SERVO_MID_US; servoWriteUs(i, svoCur[i]); }
  Serial.printf(">> servo LEDC: pin%d %s f=%luHz duty=%lu | pin%d %s f=%luHz duty=%lu\n",
                SERVO1_PIN, ok1 ? "OK" : "FAIL",
                (unsigned long)ledcReadFreq(SERVO1_PIN), (unsigned long)ledcRead(SERVO1_PIN),
                SERVO2_PIN, ok2 ? "OK" : "FAIL",
                (unsigned long)ledcReadFreq(SERVO2_PIN), (unsigned long)ledcRead(SERVO2_PIN));
  if (!ok1 || !ok2)
    Serial.println(F("!! servo attach FAILED -> those pins have NO output at all (check pin conflict / frequency)"));
  // ★2026-12-04 开机把行程打一次：网页调完之后靠这一行确认值真的存进去了（重启后还在）。
  Serial.printf(">> servo travel: smin=%+.2f smax=%+.2f smid=%+.2f deg (mech limit %+.2f..%+.2f) | upfull=%d\n",
                svo_ext_min, svo_ext_max, svo_ext_mid, SVO_EXT_MIN_DEG, SVO_EXT_MAX_DEG, up_full ? 1 : 0);
}

// 每帧调用：按 svo_slew 逼近目标，只在真正移动时才写 LEDC
void servoUpdate(float dt) {
  float step = svo_slew * dt;
  for (uint8_t i = 0; i < 2; i++) {
    float d = svoTgt[i] - svoCur[i];
    // ★输出死区 1.5us（≈0.13°）：LEDC 一个计数就是 1.22us（20000us / 2^14），
    //   原来的 0.5us 门槛比一个计数还小 → 目标上的 1us 级噪声会每帧都推动一次 LEDC，
    //   舵机就一直"嗡"。1.5us 死区把这种计数级抖动全吃掉，而真实动作（≥1° = 11us）不受影响。
    if (fabsf(d) < SERVO_DEAD_US) continue;
    svoCur[i] += constrain(d, -step, step);
    servoWriteUs(i, svoCur[i]);
  }
}

// ===================== 动作状态机（功能 1/2/3）=====================
// ★所有动作期间由 actUpdate() 直接写 svoStretch，常态的"高度+转向"计算被跳过。
// ★动作结束（actId 回到 NONE）后自动接回常态，不需要复位。
void actStart(uint8_t id) {
  actId = id;
  actT0 = millis();
  actPh0 = actT0;
  actPhase = 0;
  yawAcc = 0.0f;        // ★庆祝1 靠它判"转满一圈"，每次开始必须清零
  upHandAt = 0;         // ★起身交班计时，每次开始必须清零
  upDrvT0  = 0;         // ★起身冲刺计时，每次开始必须清零
  upRelT0  = 0;         // ★起身抬腿计时，每次开始必须清零
  Serial.printf(">> ACT %u start\n", id);
  // ★起身动作一按下就把"两轮实际会拿到的电压"打出来 —— 两轮反向时一眼能看出是哪一层符号的问题：
  //   vL 和 vR 同号 → 电压没问题，反向来自电机接线 / sensor_direction / 绕组相序
  //   vL 和 vR 异号 → 是 s1 / s2 / bl / br 被设成了异号
  if (id == ACT_STANDUP) {
    float Uv = up_dir * volt_limit;
    Serial.printf(">> standup: U=%+.2f -> vL=%+.2f vR=%+.2f | sign=%.0f s1=%.0f s2=%.0f bl=%.3f br=%.3f\n",
                  Uv, Uv * sign_all * sign1 * balL, Uv * sign_all * sign2 * balR,
                  sign_all, sign1, sign2, balL, balR);
    Serial.printf(">> standup plan: A press %.0fdeg (%s, %.0fms cap) -> B drive %s %.0fms -> C %s -> D mix %.0fms\n",
                  standupDepth(), (up_full ? "smin/upfull" : "upang"), up_leg_ms,
                  (up_dir > 0 ? "BACK " : "FWD "), up_ms,
                  (up_rel_ms > 0.5f ? "release leg" : "no release"), UP_MIX_MS);
  }
}

void actUpdate() {
  uint32_t t = millis() - actT0;

  if (actId == ACT_CELEB1) {
    // ★庆祝1：原地左右各转一圈 + 舵机【同时上下起伏】
    //   ★2026-10-29 用户口径："改成同时上下转圈" —— 即两侧同相（一起伸、一起收），
    //     像蹲起一样上下起伏，而不是庆祝2 那种一伸一收的"扭身"。
    //     幅度 ±4°、周期 0.8s：取 4° 是为了给压弯 scon(4.0) 留余量（收缩总余量 7.2°，
    //     摆到 −5° 会被限幅夹住，两侧就不对称了）。
    //   ★"转一圈"没有偏航角传感器，用左右轮速差积分估（见 yawAcc / yaw_k 的注释）。
    //     段0 = 往一侧转到 |yawAcc| ≥ 360°，段1 = 反方向转回到 0 附近。
    //     转向的压差不在 actUpdate 里给，而是在 loop 输出段注入 ±actYaw（要叠加在 U 上）。
    float s = sinf(2.0f * PI * (t * 0.001f) / 0.8f) * 4.0f;
    setStretch(0, s);
    setStretch(1, s);        // ★同相：两条腿一起上、一起下
    svo_slew = 2500.0f;

    if (actPhase == 0 && fabsf(yawAcc) >= 360.0f) {
      actPhase = 1;                                    // 第一圈转满了 → 反向转回来
      actPh0 = millis();                               // ★斜坡重新计时（反方向起步也要缓）
      Serial.printf(">> celeb1: 1st turn done, yawAcc=%.0f deg @%lums\n", yawAcc, (unsigned long)t);
    } else if (actPhase == 1 && fabsf(yawAcc) <= 20.0f) {
      Serial.printf(">> celeb1: done, residual yawAcc=%.0f deg @%lums\n", yawAcc, (unsigned long)t);
      actId = ACT_NONE;                                // 转回来了
    }
    if (t > 14000) {                                   // ★兜底：转不动/打滑时别死转（压低转速后要给足时间）
      Serial.printf(">> celeb1: TIMEOUT @14s, yawAcc=%.0f deg (yawk too small?)\n", yawAcc);
      actId = ACT_NONE;
    }

  } else if (actId == ACT_CELEB2) {
    // 庆祝2（原功能2，用户反馈很好，行为一字未改）：
    //   左右拧身体，两侧反向伸缩做正弦，±5°，3 个完整周期（800ms/周期）
    float s = sinf(2.0f * PI * (t * 0.001f) / 0.8f) * 5.0f;
    setStretch(0, s);
    setStretch(1, -s);
    svo_slew = 2500.0f;
    if (t > 2400) actId = ACT_NONE;

  } else if (actId == ACT_JUMP) {
    // ★"跳起来" v2（2026-12-22 用户点题：先收腿 → 发力顶到最高 → 立即收腿）。
    //   物理上真跳不了（轮式底盘没有离地自由度），但"蓄力-爆发-收势"的三段节奏
    //   比原来的"伸-收"更像跳：压得越低弹得越高，顶起来那一瞬车身确实会被弹起一点。
    //   ★发力段 svo_slew 拉到 9000（斜坡极限内最快），蓄力/收势 6000。
    if (actPhase == 0) {                              // ① 蓄力：压到最低（重心下沉）
      setStretch(0, 0.0f);
      setStretch(1, 0.0f);
      svo_slew = 6000.0f;
      if (t > 250) actPhase = 1;
    } else if (actPhase == 1) {                       // ② 发力：全力顶到最高
      setStretch(0, svo_ext_max);
      setStretch(1, svo_ext_max);
      svo_slew = 9000.0f;
      if (t > 550) actPhase = 2;
    } else {                                          // ③ 收势：立即收回
      setStretch(0, 0.0f);
      setStretch(1, 0.0f);
      svo_slew = 6000.0f;
      if (t > 900) actId = ACT_NONE;
    }

  } else if (actId == ACT_SOB) {
    // ★"难过/撒娇"表演的抽泣动作：趴着交替抬左腿/右腿各一次。
    //   整场表演由网关编排（act0 卧倒 → sob 抽泣 → act3 起立），本动作只管腿。
    //   ★2026-12-23 改抬腿 + 幅度加大（用户：原来压腿 −5°≈7.5mm 根本看不出来）。
    //   抬腿用正伸展量（转向压弯 sext=8° 同一方向，机械验证过安全）；趴着时
    //   电机不出力（fell=1），只有舵机动，抬腿把腿甩起来，远处也看得见。
    //   觉得幅度还小就调 SOB_LIFT_DEG（每 1° ≈ 1.5mm）。
    #define SOB_LIFT_DEG 10.0f
    svo_slew = 2500.0f;                          // 柔快，像小声抽泣打腿
    if (actPhase == 0) {                         // ① 抬左腿
      setStretch(0, SOB_LIFT_DEG);
      setStretch(1, 0.0f);
      if (t > 700) actPhase = 1;
    } else if (actPhase == 1) {                  // ② 放左腿
      setStretch(0, 0.0f);
      setStretch(1, 0.0f);
      if (t > 1200) actPhase = 2;
    } else if (actPhase == 2) {                  // ③ 抬右腿
      setStretch(0, 0.0f);
      setStretch(1, SOB_LIFT_DEG);
      if (t > 1900) actPhase = 3;
    } else {                                     // ④ 放右腿 → 完（EVT:ACT 由 actPrevEvt 统一发）
      setStretch(0, 0.0f);
      setStretch(1, 0.0f);
      if (t > 2400) actId = ACT_NONE;
    }
    if (t > 5000) actId = ACT_NONE;              // 兜底

  } else if (actId == ACT_STANDUP) {    // ★★2026-10-30 新方案：压腿当支点 + 轮子反扭矩翻起身。本函数只管【腿】，【电机】在 loop 里。
    //   A 压腿：腿从伸展 0 压到 standupDepth()（默认 upang −5°，upfull=1 则压到 smin），电机不出力
    //   B 冲刺（~ +upms）  ：腿【保持压着】—— 舵机轴顶着轮子当支点，轮子满压反扭矩把车身翻起来
    //   C 抬腿（~ +uprel） ：腿抬回 0°，★电机仍在满压，抬腿只是撤支点，不是撤力
    //   ★"冲刺跑完了"用 upDrvT0 判定（它由 loop 在开冲那一刻写入），不是从按键起算。
    // ★uprel=0（默认）= 不抬腿：腿一直压到交班，回到"压腿当支点"的本意。
    //   uprel>0 才在冲刺跑完后把腿抬回 0°（撤支点）。两种都留，现场可以试。
    uint32_t dAt = upDrvT0 ? (millis() - upDrvT0) : 0;
    bool legRelease = (up_rel_ms > 0.5f) && upDrvT0 && (dAt >= (uint32_t)up_ms);
    // ★2026-12-04 压腿深度由 standupDepth() 统一出：upfull=1 → smin（行程最下）。
    const float legDepth = standupDepth();
    setStretch(0, legRelease ? 0.0f : legDepth);
    setStretch(1, legRelease ? 0.0f : legDepth);
    svo_slew = UP_SLEW_US_S;                       // 压到底 / 抬起来都要快，别拖
    // ★交班时机由 loop 判定（走完 upms + uprel，或兜底超时），并做 UP_MIX_MS 混合。
    if (!running) actId = ACT_NONE;
  }
}

// ★"当前是否处于平衡状态"的统一判据：没摔倒 + 真正站稳 ACT_SETTLE_MS + **没在做动作**。
//   庆祝1/2 的准入锁、滑冰开关、st/遥测//params 的 bal 位都用它。
//   ★★2026-12-18（README 9.44）：补上 actId == ACT_NONE —— 之前 st 里的内联版没有这条，
//   而 telemetry/handleParams 有，同一个"能不能做动作"的锁在串口和网页上口径不一致
//   （动作中 st 显示 bal=1、网页是 bal=0）。动作中本来就不该再触发动作，统一是收紧。
bool balancedNow() {
  return (!fell && actId == ACT_NONE && actOkT0
          && (millis() - actOkT0) >= (uint32_t)ACT_SETTLE_MS);
}

// ===================== 动作准入锁 =====================
//   ★返回值 0 = 允许；非 0 = 拒绝原因（文案见 actGateMsg）
//     1 停机 / 2 已有动作在跑 / 3 没站稳 / 4 不是后仰 / 5 角度过大 / 6 还在翻动 / 7 未知
//     8 侧倒（滚转超限，起立机构在侧向无解）
//   ★"平衡状态"= 连续 ACT_SETTLE_MS 在平衡带内（!fell），不是"这一帧恰好没倒"。
//     刚扶正就点按钮、被人推着还没稳住就点，都会被挡掉 —— 这就是"加锁"。
uint8_t actGate(uint8_t id) {
  // ★★2026-12-03：**卧倒(ACT_LIE)不再要求 running**。
  //   原因：卧倒只是给轮子一个 50ms 脉冲 + 500ms 零力矩等待，
  //   它【不依赖正确的零电角】，所以"电机没接 / FOC 检测失败(running=false)"时它照样有意义。
  //   更重要的是：卧倒是"让机器人躺下 → 触发 fell=1 → 语音开启"的入口，
  //   台架上没电机时如果连它都被拒，就永远进不了语音模式。
  //   ★FOC 失败时锁停 running 的本意是【不许带错零电角出力】，这条保留（见下面 loop 里的出力约束）。
  //   ★ACT_SOB 与卧倒同款：在趴着（fell=1 / 停机）的状态做，不要求 running。
  if (!running && id != ACT_LIE && id != ACT_SOB) return 1;
  if (actId != ACT_NONE) return 2;
  if (autoDrv || autoTurn) return 9;   // ★语音行程进行中（go=/turn=），别往里叠动作
  float d = theta - mid_angle;
  if (id == ACT_CELEB1 || id == ACT_CELEB2 || id == ACT_JUMP) {
    if (!balancedNow()) return 3;
    return 0;
  }
  if (id == ACT_STANDUP) {
    float sd = d * up_gate_sign;                 // 正 = 后仰（实测方向）
    // ★★先分"侧倒"和"后倒"：侧躺时 sd 也会很小（俯仰几乎没变，变的是滚转），
    //   不先判滚转就会被 reason 4"不是后仰"盖住，用户永远不知道真正原因是"方向不对"。
    float rollAbs = fabsf(angDiff(rollLp, rollRef));
    if (rollAbs > UP_GATE_ROLL) return 8;        // 侧倒 → 起立物理上做不到
    if (sd < UP_GATE_MIN) return 4;              // 还站着 / 前倒 → 不需要起身
    if (sd > UP_GATE_MAX) return 5;              // 侧翻 / 完全躺平 → 起不来
    if (fabsf(gyro_dps) > UP_GATE_RATE) return 6;// 还在翻滚 → 等停住（"静止状态"）
    return 0;
  }
  if (id == ACT_LIE) return 0;   // ★卧倒：不需要 running（2026-12-03 起），只要求不与其它动作并存
  if (id == ACT_SOB) return 0;   // ★抽泣：卧倒后的表演动作，姿态要求同卧倒（趴着压腿才像）
  return 7;
}
const char* actGateMsg(uint8_t why) {
  switch (why) {
    case 1:  return "STOPPED - send run first";
    case 2:  return "busy - an action is already running";
    case 3:  return "NOT BALANCED - stand it still for 0.3s first";
    case 4:  return "NOT LEANING BACK - standup only works from a rear fall";
    case 5:  return "TILT TOO LARGE - side fallen / lying flat";
    case 6:  return "STILL MOVING - wait until it stops";
    case 8:  return "SIDE FALLEN - cannot stand up sideways; lay it rear-fallen (act0) or upright it by hand";
    case 9:  return "BUSY - a voice go/turn routine is running";
    default: return "rejected";
  }
}
// ★网页 /set 的返回文本：把拒绝原因带回浏览器（串口打印用户不一定在看）
String lastCmdMsg = "";


// ===================== 串口命令 =====================
// ★必须非阻塞读取：Serial.readStringUntil('\n') 在命令没带换行时会一直等到 1 秒超时，
//   整个控制环被冻住 1 秒 → 机器人必倒。所以自己用 read() 逐字节攒行。
String cmdBuf;
/* ★★2026-12-11：输入也从两路读。
 *   现场「发命令切不回去」和「一个字都不打」是同一个病：
 *   用户插的那个 USB 口不是 Serial 映射的口 —— 输出看不到、输入也进不来。
 *   两路都读之后，随便插哪个口发命令都生效（同一份 cmdBuf，不会串）。 */
static void serialFeed(Stream& s)
{
  while (s.available()) {
    char c = (char)s.read();
    if (c == '\n' || c == '\r') {
      if (cmdBuf.length()) { execCommand(cmdBuf); cmdBuf = ""; }
    } else if (cmdBuf.length() < 96) {
      cmdBuf += c;
    }
  }
}
void handleSerial() {
  serialFeed(Serial);
#if DBG_MIRROR
  serialFeed(Serial0);
#endif
}

// ★把遥控通道整个清零（stop / run / zcal 三处共用）。
//   写成函数是因为原来这三处各有两行链式赋值 `cmd_vx = cmd_yaw = 0` ——
//   对 volatile 左值做链式赋值在 GCC 里是 deprecated warning，拆开写才干净。
static inline void remoteReset() {
  cmd_vx = 0.0f;   cmd_yaw = 0.0f;
  cmd_vx_lp = 0.0f; cmd_yaw_lp = 0.0f;
}

void execCommand(String s) {
  s.trim();
  if (!s.length()) return;

  // ★★2026-12-04 晚：任何命令一到，先把字幕页收掉，直接回表情页。
  //   用户原话：「只要是发送命令的，就不显示文字界面了，直接去到表情界面，
  //              因为说明这是在指挥机器人做动作 而不是问答了」。
  //   ★为什么放在这里（函数第一行）：串口 / 网页 /set / 语音 CMD 三条路【都】汇到 execCommand，
  //     放一个点就全覆盖。★放别处必然漏掉其中一条（比如只改 CMD 帧，语音切换好了、网页按钮没切）。
  //   ★为什么连只读命令（chk/batt/pstat）也收：人发命令这个动作本身就说明"不在对话状态"，
  //     留着上一句字幕反而让人以为"它没收到我的命令"。
  eyesCaptionClear();

  // key=value 形式：等号左边是键，右边是数值
  int eq = s.indexOf('=');
  if (eq < 0) {
    // ★★2026-12-04 晚新增：CMDcap<GB2312 文本> —— "只显示文字"的离线提醒
    //   为什么专门开一条命令，而不复用 TXT 字幕帧：
    //     TXT 帧在 asrTaskRx 里被 asrActive 门控（只有卧倒开麦才认）。机器人**站着**时
    //     语音通道是关的，字幕帧直接被丢 —— 用户看到的就是"提醒来了，屏幕还是眼睛"。
    //     而 CMD 通道在那道门控【之前】，站着也一定到得了。
    //   ★文本是 GB2312（PC 侧转好，和 TXT 帧同一套解码），别按 UTF-8 送，否则是乱码。
    //   ★只画字幕，绝不碰 I2S：开麦属于卧倒模式，站立平衡时保持静默
    //     （产品口径，2026-12-17 起与 GPIO7 无关 —— EN 已硬接，无引脚冲突）。
    //     这条命令的价值就在"不出声也能让人看见"。
    //   ★放在 eq<0 分支最前面：上面的 eyesCaptionClear() 已经先清过，这里再画，顺序才对。
    if (s.startsWith("cap")) {
      const char *p = s.c_str() + 3;
      if (*p) {
        eyesCaption(p, 0, CAP_HOLD_MS);
        Serial.printf(">> CAP from PC: %s\n", p);
      }
      return;
    }
    // ★★2026-12-04 晚：屏幕总开关。网关在"退下"时发 off，唤醒（喊名字/摇动）时发 lit。
    //   ★off 只做到"画一帧黑 + 灯珠灭 + 停渲染"，**关不了背光**（BL 硬接 3V3，没有可调脚）。
    //   ★★为什么"站着时不发 off"这条保护写在网关侧：站着时麦克风是关的
    //     （语音只属于卧倒模式的产品口径），此时若把屏关了，喊名字和摇动都收不到 ——
    //     屏幕上没画面、又没有任何唤醒通道，只能手动扶倒才能救回来。固件不知道
    //     谁会来唤醒它，所以这个判断只能由掌握语音状态的网关来做。
    if (s == "off") {
      eyesSleep(false);          // ★先清睡脸标志，否则下次 lit 恢复时状态打架
      eyesScreenOn(false);
      lastCmdMsg = "SCREEN OFF";
      Serial.println(F(">> SCREEN OFF: 黑屏 + 灯珠灭（背光关不了，BL 硬接 3V3）"));
    }
    // ★★2026-12-05（用户："退下之后…不如就直接切换到闭眼的画面吧"）
    //   睡脸 = 闭眼 + 灯珠灭，**屏幕仍然亮着**。和 off 的区别就是"睡着了"vs"断电了"。
    //   ★只在卧倒（语音通道开着 = 麦克风开着）时才由网关下发，站着不发：
    //     站着没有唤醒通道，画面一收就再也叫不醒（见网关 enter_sleep 的注释）。
    else if (s == "sleep") {
      eyesScreenOn(true);
      eyesSleep(true);
      lastCmdMsg = "SLEEP";
      Serial.println(F(">> SLEEP: 闭眼 + 灯珠灭（屏还亮，字幕/电量照样能显示）"));
    }
    else if (s == "lit") {
      eyesScreenOn(true);
      eyesSleep(false);          // ★唤醒：从闭眼恢复到正常表情
      lastCmdMsg = "SCREEN ON";
      Serial.println(F(">> SCREEN ON / WAKE"));
    }
    // ★★2026-12-05：电量查询（网关每 3 分钟问一次，用户问"还有多少电"也是这条）
    //   ★为什么用 UDP 单发而不是 asrSendCtl：那条会重发 3 遍，电量包重复没有意义，
    //     还会让网关把同一秒的电量记 3 次。
    //   ★为什么走 CMD 通道下发：CMD 帧在 asrActive 门控【之前】处理，
    //     **站着也能问**。站着时语音播不出来，但 STAT 回包走的是网络，不受影响。
    else if (s == "battq") {
      asrSendStatus();
    }
    // ★★2026-12-26 液面晃动方向镜像：屏幕上"往哪边荡"和实际反了就发一次 hgflip 切换。
    //   影响一处：hourglassUpdate 的 eyeHgRollDeg 符号（绘制与诊断打印共用）。
    else if (s == "hgflip") {
      hgFlip = !hgFlip;
      lastCmdMsg = String("HGFLIP ") + (hgFlip ? "REV" : "NORM");
      Serial.printf(">> [HG] roll 镜像 = %d（沙漏朝向和实际反了就发 hgflip 再切回来）\n",
                    (int)hgFlip);
    }
    // ★★2026-12-22：动作确认提示音"叮-咚"本地合成（用户提议：「这个声音是固定的，写在 ino 里嘛」）。
    //   原来 PC 发 ~700ms 音频包（13 音 + 25 垫），存在竞态：确认音发完立刻下发动作命令
    //   → 固件启动动作 → asrStop 关麦（只停喂数据、播放任务连静音都不再写）→ 若垫还没播完，
    //   DMA 环形缓冲无限循环语音尾巴（"尾音重复卡住"，随机出现）。
    //   现在：一条 CMDbeep，本地合成 880Hz→1175Hz 两音（260ms）+ 200ms 静音垫，
    //   直接持 asrI2sMux 锁写 I2S，不经播放队列（站着关麦时也能响）、无网络竞态。
    else if (s == "beep") {
      asrBeep();
    }
    // ★★2026-12-05 整屏模式：尺子 / 水平尺（语音由网关转成这几条命令）
    //   ★`eyev` 而不是复用 `eyes`：后者是"整块屏开关"的切换命令，语义完全不同，
    //     混用会让"退出尺子"顺手把屏关掉。
    else if (s == "ruler") {
      eyesViewSet(EYE_VIEW_RULER);
      lastCmdMsg = "RULER";
      Serial.println(F(">> 尺子：428px = 65mm，1mm 一格（1:1 物理比例，可以直接量东西）"));
      Serial.println(F("   退出：eyev / 说「回表情」"));
    } else if (s == "level") {
      eyesViewSet(EYE_VIEW_LEVEL);
      lastCmdMsg = "LEVEL";
      Serial.printf(">> 水平尺：短边轴=%d 长边轴=%d 旋转补偿=%+.1f°\n",
                    lvAxShort, lvAxLong, lvRot);
      Serial.println(F("   ① 读数幅度不对（转90°只读到三十几度）→ 把屏面立起来、静止 1.5 秒，"));
      Serial.println(F("      会自动标定轴向（也可手动发 lvlcal）；标定结果存 NVS，只做一次"));
      Serial.println(F("   ② 中间线不在正中 → 摆到你要当水平基准的姿态发 lvlzero（可重复）"));
      Serial.println(F("   ③ 卡住/读数怪 → lvlmon 边看三轴边定轴；反了就 lvlflip"));
    } else if (s == "eyev") {
      eyesViewSet(EYE_VIEW_EYES);
      lastCmdMsg = "EYES";
      Serial.println(F(">> back to eyes (ruler/level/word pages all closed)"));
    }
    // ★★2026-12-21 语音只剩 PC 网关一条路：src 只当诊断命令保留，
    //   pick/pickboot/pickflip/src0/src1/spst/spgain/sphalf/spkey 全部随 Sophon 移除。
    else if (s == "src") {
      dbgOut(">> voice path: PC gateway (UDP 4444/4445)\n");
      dbgOut("   play queue %u/%d  jitter-saved %u  drops(tx-side) %u\n",
             (unsigned)(asrPlayQ ? uxQueueMessagesWaiting(asrPlayQ) : 0),
             ASR_QUEUE_DEPTH, (unsigned)spUnderSaved, (unsigned)asrQDrop);
      dbgOut("   bench=%d want=%d active=%d\n",
             (int)asrBench, (int)asrWant, (int)asrActive);
    }
    // ★★2026-12-05 背单词页：`CMDword<英文单词>`（无分隔符，如 wordapple）。
    //   ★必须用 startsWith 而不是 ==：单词是变长的，要整串带走。
    //   ★在这一层（execCommand）就切屏，不经过字幕 —— 用户口径是"屏幕只显示单词"，
    //     带字幕会把单词盖成文字页（和尺子/水平尺同一条口径）。
    else if (s.startsWith("word")) {
      String w = s.substring(4);
      w.trim();
      if (w.length() > 0 && w.length() < 32) {
        eyesWordSet(w.c_str());
        lastCmdMsg = "WORD";
      } else {
        Serial.println(F(">> 用法：word<英文单词>，例 CMDwordapple"));
      }
    }
    // ★轴向现场校准（不必改代码重编）：lvlax<长>,<短>,<法线>，0=X 1=Y 2=Z
    else if (s.startsWith("lvlax")) {
      String a = s.substring(5);
      int c1 = a.indexOf(','), c2 = a.lastIndexOf(',');
      if (c1 > 0 && c2 > c1) {
        int l  = a.substring(0, c1).toInt();
        int sh = a.substring(c1 + 1, c2).toInt();
        int nm = a.substring(c2 + 1).toInt();
        if (l >= 0 && l < 3 && sh >= 0 && sh < 3 && nm >= 0 && nm < 3 && sh != nm && l != nm) {
          lvAxLong = l; lvAxShort = sh; lvAxNorm = nm;
          prefs.begin("balance", false);
          prefs.putInt("lvL", l); prefs.putInt("lvS", sh); prefs.putInt("lvN", nm);
          prefs.end();
          Serial.printf(">> 水平尺轴向：长边=%d 短边=%d 法线=%d（已存 NVS）\n", l, sh, nm);
          Serial.println(F("   ★屏朝上放平时，法线轴读数应≈1.000；短边轴就是液面移动的方向"));
        } else {
          Serial.println(F(">> 用法：lvlax<长>,<短>,<法线>，取值 0=X 1=Y 2=Z，且短≠法线、长≠法线"));
        }
      } else {
        Serial.println(F(">> 用法：lvlax1,2,0"));
      }
    } else if (s == "lvlflip") {
      lvFlip = !lvFlip;
      prefs.begin("balance", false); prefs.putBool("lvflip", lvFlip); prefs.end();
      Serial.printf(">> 水平尺读数符号翻转：flip=%d（已存 NVS）\n", lvFlip ? 1 : 0);
    }
    // ★★2026-12-05 加：水平尺取轴现场自检。0.5s 打一行三轴 + 归一后的短边/法线读数。
    //   用法：lvlmon 打开 → 把机器人放平屏朝上 → 逐个方向抬高一侧，看哪根轴跟着变。
    //   判据：屏朝上时**法线轴的绝对值应≈1.000**，另两根≈0；不满足就是轴选错了。
    else if (s == "lvlmon") {
      lvlMon = !lvlMon;
      Serial.printf(">> 水平尺三轴监视：%s（0.5s 一行；再发一次关）\n", lvlMon ? "开" : "关");
      if (lvlMon) Serial.printf("   被测轴=%d（0=X 1=Y 2=Z）长边=%d 法线=%d upIsZ=%d\n",
                                lvAxShort, lvAxLong, lvAxNorm, (int)upIsZ);
    }
    /* ★★2026-12-11 新增 `axm`：**原始三轴**定轴向导（5Hz，任意页面都打）。
     *   ★和 lvlmon 的区别：lvlmon 打的是"按当前映射算出来的角"（轴选错时那数字
     *     本身就是错的），axm 只打 ax/ay/az 和"哪根轴最接近 1g"，是**原始证据**。
     *   现场用法：摆 4 个姿态各抄一行 → 就能定死 长/短/法 三根轴。 */
    else if (s == "axm" || s == "axm0" || s == "axm1") {
      axMon = (s == "axm") ? !axMon : (s == "axm1");
      dbgOut(">> 三轴定轴向导：%s（5Hz 一行；axm0 关 / axm1 开）\n", axMon ? "开" : "关");
      if (axMon) {
        dbgOut("   摆 4 个姿态各抄一行 [AX]：①屏朝上平放 ②屏朝下平放\n");
        dbgOut("                              ③屏竖直、长边水平 ④屏竖直、短边水平\n");
        dbgOut("   判据：屏朝上平放时【法线那根轴】的 |值|≈1.000，另两根≈0\n");
        dbgOut("   定完发：lvlax<长>,<短>,<法线>（0=X 1=Y 2=Z），例 lvlax0,2,1\n");
      }
    }
    // ★★2026-12-11 新增 `hb`：串口心跳开关（默认开机 60 秒，之后自动关）
    //   用途：现场"串口一个字都不打"时先发它 —— 有心跳 = 串口和程序都活着。
    else if (s == "hb") {
      hbOn     = !hbOn;
      hbStopAt = 0;                 // ★手动开的就一直开，别再被 60 秒定时关掉
      dbgOut(">> 串口心跳：%s（5 秒一行；再发一次关）\n", hbOn ? "开" : "关");
    }
    // ★★★2026-12-05 第三修：**屏面内旋转标定**（一次性，解决"转90°只读到27.5°"）。
    //   用法：把屏面立起来、**屏幕上下方向竖直朝上**（就是本该读到 ±90° 的那个姿态），
    //        发一次 lvlcal → 自动解出 φ = atan2(长边分量, 短边分量)，存 NVS。
    //   ★原理：真短边竖直时，重力应全部落在短边轴上；实际读数被转到了长边轴上，
    //     转过去多少就是 φ。一次标定消掉它，之后转 90° 就是 90°。
    //   ★为什么不用"两点标定"：φ 只有 1 个自由度，一个姿态就够；两点反而多一次操作。
    else if (s == "lvlcal") {
      const float mag = sqrtf(ax * ax + ay * ay + az * az);
      const float gs  = lvAxis(lvAxShort);
      const float gl  = lvAxis(lvAxLong);
      if (mag < 0.30f) {
        Serial.println(F(">> 轴向标定失败：加速度太小（|a|<0.3g），检查 IMU 接线"));
      } else {
        float phi = atan2f(gl, gs) * 57.29578f;      // 归一前，可能是 ±180 附近
        if (phi >   90.0f) phi -= 180.0f;            // ★取小角：+179° 其实是 -1°
        if (phi <  -90.0f) phi += 180.0f;            //   否则会把半个圈补反
        const float gsC = lvComp(gs, gl, phi);
        const float cov = fabsf(gsC) / mag;          // 补偿后短边轴吃到的比例，应≈1.000
        lvRot = phi;
        prefs.begin("balance", false); prefs.putFloat("lvrot", lvRot); prefs.end();
        Serial.printf(">> 水平尺轴向已标定：lvrot=%+.1f°（已存 NVS）\n", lvRot);
        Serial.printf("   补偿后短边分量 = %+.3f / |a|=%.3f → 覆盖率 %.0f%%\n",
                      gsC, mag, cov * 100.0f);
        if (cov < 0.90f)
          Serial.println(F("   ★覆盖率偏低：这个姿态没放到 90°，或者屏面本身有第二方向倾斜 → 摆正再来一次"));
        else
          Serial.println(F("   OK：现在再把机器人转 90°，读数应该就是 ±90° 了"));
      }
    }
    // 手动设/清 旋转补偿（标定不准时微调）：lvlrot<度> / lvlrot0
    else if (s.startsWith("lvlrot")) {
      String a = s.substring(6);
      if (a.length() == 0 || a == "0") {
        lvRot = 0.0f;
        prefs.begin("balance", false); prefs.putFloat("lvrot", 0.0f); prefs.end();
        Serial.println(F(">> 水平尺轴向旋转补偿已清除（lvrot=0°）"));
      } else {
        float v = a.toFloat();
        if (v > -180.0f && v < 180.0f) {
          lvRot = v;
          prefs.begin("balance", false); prefs.putFloat("lvrot", v); prefs.end();
          Serial.printf(">> 水平尺轴向旋转补偿 = %+.1f°（已存 NVS）\n", v);
        } else {
          Serial.println(F(">> 用法：lvlrot<度>，例 lvlrot64；清零用 lvlrot0"));
        }
      }
    }
    // ★★2026-12-05 加：**零点标定**。用户拿"头部那个平面"当基准，而 IMU 所在平面和它
    //   不一定平行（现场"平放却恒读 62°"就是这么来的）→ 头朝下放好、发一次 lvlzero，
    //   把这个姿态记成 0°。之后所有读数都减掉它。`lvlclr` 清零。
    else if (s == "lvlzero") {
      const float mag = sqrtf(ax * ax + ay * ay + az * az);
      if (mag < 0.30f) {
        Serial.println(F(">> 零点标定失败：加速度太小（|a|<0.3g），检查 IMU 接线"));
      } else {
        lvZero = asinf(constrain(lvShortComp() / mag, -1.0f, 1.0f)) * 57.29578f;
        prefs.begin("balance", false); prefs.putFloat("lvzero", lvZero); prefs.end();
        Serial.printf(">> 水平尺零点已标定：lvzero=%+.1f°（当前姿态记作 0°，已存 NVS）\n", lvZero);
        Serial.println(F("   现在头朝下放平，屏幕液面应在正中、数字 0.0"));
      }
    } else if (s == "lvlclr") {
      lvZero = 0.0f;
      prefs.begin("balance", false); prefs.putFloat("lvzero", 0.0f); prefs.end();
      Serial.println(F(">> 水平尺零点已清除（回到 IMU 原始角度）"));
    }
    // ★★2026-12-04 晚：摇动检测调试（现场校准阈值用，不写 NVS）
    //   shkmon  = 开关监视：每 0.5s 打一次 |aAc| 峰值，摇一摇看数值
    //   shkt300 = 阈值设成 0.300g（★不带 '='：带了会被当成参数通道的 key=value）
    else if (s == "shkmon") {
      shkMon = !shkMon; shkPeak = 0.0f;
      Serial.printf(">> shk monitor: %s\n",
                    shkMon ? "ON —— 摇一摇看 peak，再发 shkt<毫g> 定阈值" : "OFF");
    } else if (s.startsWith("shkt")) {
      int v = s.substring(4).toInt();
      if (v > 20 && v < 3000) {
        peakThr = v / 1000.0f;
        Serial.printf(">> shk threshold = %.3fg\n", peakThr);
      } else {
        Serial.printf(">> REJECT shkt%u：有效范围 21~2999（毫 g），例 shkt300 = 0.3g\n", (unsigned)v);
      }
    } else if (s == "stop") {
      // ★急停 = 彻底卸力：电机输出 0，机器人会直接倒地，不再平衡。
      //   同时清掉遥控通道，防止"摇杆还按着"时一按启动就冲出去。
      running = false;
      remoteReset();
      speedReset();
      Serial.println(F(">> STOPPED: motors 0 (limp, will fall). send run to re-arm"));
    } else if (s == "run") {
      // ★重新武装：只恢复出力。若此刻是倒地姿态（|A-mid|>15°），仍不会动，
      //   扶正后自动接管 —— 这就是"二次启动"。
      // ★★2026-12-03：FOC 没成功时【不许 run】—— 零电角不可信，一出力就可能两轮乱转。
      //   这不影响语音/卧倒（它们不依赖零电角），所以"没接电机"照样能测 AI 对话。
      if (!focReady) {
        lastCmdMsg = "REJECT run: FOC init failed (zero-angle untrusted)";
        Serial.println(F(">> REJECT run: FOC 初始化失败，零电角不可信 → 不许出力。先查编码器接线，发 zcal 重标"));
        Serial.println(F("   （★语音和卧倒不受影响：手动放倒就能开麦，或发 vtest=1 台架测试）"));
        return;
      }
      running = true;
      speedReset();
      remoteReset();
      // ★★台架语音开着时发 run → 语音会立刻关闭（台架模式要求 running=0）。
      //   这里提前说一声，否则用户会看到"莫名其妙语音关了"。
      if (asrBench) Serial.println(F(">> ★注意：台架语音要求 running=0，你刚发了 run → 语音会被安全互锁自动关闭（语音属于卧倒/台架模式，不与平衡并存）"));
      Serial.printf(">> ARMED (running=true). %s\n",
                    fell ? "currently FELL: stand it upright to resume" : "balancing now");
    } else if (s == "eq") {
      // ★★2026-12-17：补齐 eq（SELF-CHECK / zcal 都提示发它，之前根本没实现）。
      //   架空 + 未武装（running=0）才允许；给两轮同样的 1.5V/0.5s，比编码器增量符号。
      if (running) {
        Serial.println(F(">> REJECT eq: 先发 stop，并把机器人【架空】（运行中不做同向测试）"));
      } else {
        eqAng1 = motor1.shaft_angle; eqAng2 = motor2.shaft_angle;
        spinV = 1.5f; spinUntil = millis() + 500; eqUntil = spinUntil; eqPending = true;
        Serial.println(F(">> EQ: 两轮各给 1.5V / 0.5s（必须架空）→ 比对两只编码器的转向…"));
      }
    } else if (s == "spin") {
      spinV = 2.0f; spinUntil = millis() + 700;
      Serial.println(F(">> SPIN both wheels 2.0V for 0.7s. RAISE the robot!"));
      // ★提示语曾写错过：镜像安装的两个轮子，从【各自外侧分别】看转向【必然相反】，
      //   这是几何必然，不是故障。判据只有一个：落地后是【开走】还是【原地打转】。
      Serial.println(F(">> NOTE: mirrored wheels look OPPOSITE from their own side - that is NORMAL"));
      Serial.println(F(">> judge by: on the floor it must DRIVE AWAY, not spin in place"));
    } else if (s == "chk") {
      // ★符号自检：把三层符号一次性打出来，并给出判定方法
      Serial.printf(">> sign=%+.0f s1=%+.0f s2=%+.0f psign=%+.0f  EFFECTIVE=%+.0f\n",
                    sign_all, sign1, sign2, psign, sign_all * psign);
      Serial.printf(">> A=%+.2f G=%+.2f mid=%+.2f  (theta=%+.2f)\n", theta, gyro_dps, mid_angle, theta);
      Serial.println(F(">> TEST: push the robot NOSE DOWN by hand. A: must become MORE POSITIVE."));
      Serial.println(F(">>   A: more positive  -> MPU is OK   -> use 'flip' to fix motor direction"));
      Serial.println(F(">>   A: more negative  -> MPU IS FLIPPED -> use psign=-1 (sign alone will NOT help)"));
      Serial.println(F(">> TEST2: robot tilted forward, does it push BACK or FALL FORWARD?"));
      Serial.println(F(">>   pushes back      -> correct"));
      Serial.println(F(">>   falls forward    -> send 'flip'"));
      // ★2026-12-03：顺手把侧倾也打出来 —— 侧躺时 A 是 0，只有 Rl 能看出来
      Serial.printf(">> roll: now=%+.1f ref=%+.1f dRoll=%+.1f  (ftilt=%.0f, up-axis=%s)\n",
                    rollDeg, rollRef, angDiff(rollLp, rollRef), fall_tilt, upIsZ ? "Z" : "Y");
      // ★2026-12-04 补舵机状态：SELF-CHECK 只在开机打一次，事后没法复查。
      //   f=0 就是 ledcAttach 没成功（引脚上一点波形都没有）。
      Serial.printf(">> servo: pin%d f=%luHz duty=%lu | pin%d f=%luHz duty=%lu\n",
                    SERVO1_PIN, (unsigned long)ledcReadFreq(SERVO1_PIN), (unsigned long)ledcRead(SERVO1_PIN),
                    SERVO2_PIN, (unsigned long)ledcReadFreq(SERVO2_PIN), (unsigned long)ledcRead(SERVO2_PIN));
      Serial.printf(">> servo: stretch L=%+.1f R=%+.1f deg -> tgt %.0f/%.0f cur %.0f/%.0f us | act=%u\n",
                    svoStretch[0], svoStretch[1], svoTgt[0], svoTgt[1], svoCur[0], svoCur[1], actId);
      // ★2026-12-04 行程参数（网页可改）：smin/smax 是软限幅、smid 是中位偏移、upfull 是起立压到 smin
      Serial.printf(">> servo: travel smin=%+.2f smax=%+.2f smid=%+.2f deg | upfull=%d -> standup press %+.1fdeg\n",
                    svo_ext_min, svo_ext_max, svo_ext_mid, up_full ? 1 : 0, standupDepth());
      if (!svoOk[0] || !svoOk[1])
        Serial.println(F(">>   !! servo LEDC attach FAILED at boot -> 该引脚没有任何波形，查引脚冲突/频率"));
    } else if (s == "imu") {
      // ★★2026-12-03 新增：姿态原始值直读（卧倒检测排障专用）。
      //   用法：站直发一次、放倒再发一次，对比 dPitch / dRoll 哪个到 90。
      //   如果两个都到不了 → 卧倒检测的方向就不对，把这两行发我。
      // ★★2026-12-17 追加原始计数 + 温度（排障"某轴钉死在满量程"）：
      //   温度正常 + 某轴原始值恒 32767/-32768 = I2C 通信是好的、芯片该轴损坏（换模块）；
      //   连温度都乱 → 查总线/供电/焊接。判定口诀：满量程钉死=芯片坏轴，别在软件里找。
      uint8_t rb[14];
      mpuRead(0x3B, rb, 14);
      const int16_t rawAx = (int16_t)(rb[0] << 8 | rb[1]);
      const int16_t rawAy = (int16_t)(rb[2] << 8 | rb[3]);
      const int16_t rawAz = (int16_t)(rb[4] << 8 | rb[5]);
      const int16_t rawT  = (int16_t)(rb[6] << 8 | rb[7]);
      Serial.printf(">> IMU raw16: ax=%d ay=%d az=%d temp=%d (%.1fC)  |  FS rails: ay==32767?\n",
                    (int)rawAx, (int)rawAy, (int)rawAz, (int)rawT,
                    (double)(rawT / 340.0f + 36.53f));
      Serial.printf(">> IMU raw: ax=%+.3f ay=%+.3f az=%+.3f |g|=%.3f\n",
                    ax, ay, az, sqrtf(ax * ax + ay * ay + az * az));
      Serial.printf(">> theta(A)=%+.2f mid=%+.2f -> dPitch=%+.2f (ftilt=%.0f)\n",
                    theta, mid_angle, fabsf(theta - mid_angle), fall_tilt);
      Serial.printf(">> roll: now=%+.1f ref=%+.1f -> dRoll=%+.1f (lp=%+.1f) up-axis=%s\n",
                    rollDeg, rollRef, angDiff(rollLp, rollRef), rollLp, upIsZ ? "Z" : "Y");
      Serial.printf(">> gate: fell=%d asrWant=%d bench=%d running=%d\n",
                    fell ? 1 : 0, asrWant ? 1 : 0, asrBench ? 1 : 0, running ? 1 : 0);
      Serial.println(F(">> 站直时 dPitch/dRoll 都该≈0；放倒后对应那个要到 90 上下，fell 才会置 1"));
      Serial.println(F(">> 若站直时 dRoll 就是 ±90 → 竖直轴选错，发 upz=0 再 imu 一次"));
    } else if (s == "mpudump") {
      // ★MPU 配置寄存器 + 总线占用直读（README 9.33.5）：换 IMU 排障第一入口 ——
      //   查型号（WHO）、量程（±2g?）、以及旧模块没摘干净挂总线（0x68/0x69 双应答=读数变垃圾）。
      uint8_t r[8];
      mpuRead(0x75, r, 1);
      Serial.printf(">> WHO_AM_I(0x75)=0x%02X  (6050=0x68, AD0高=0x69; 6500/9250 常见 0x70/0x71/0x73)\n", (unsigned)r[0]);
      mpuRead(0x6B, r, 1);
      Serial.printf(">> PWR_MGMT_1(0x6B)=0x%02X  (0x00=正常唤醒; bit6=1 是睡眠)\n", (unsigned)r[0]);
      mpuRead(0x1A, r, 4);
      Serial.printf(">> CONFIG(0x1A)=0x%02X (期望0x02=DLPF94Hz)\n", (unsigned)r[0]);
      Serial.printf(">> GYRO_CONFIG(0x1B)=0x%02X (期望0x00=±250dps)\n", (unsigned)r[1]);
      Serial.printf(">> ACCEL_CONFIG(0x1C)=0x%02X (期望0x00=±2g；不是0x00=量程不对，数值全错)\n", (unsigned)r[2]);
      Serial.printf(">> ACCEL_CONFIG2(0x1D)=0x%02X (6500/9250 系才有这寄存器)\n", (unsigned)r[3]);
      for (uint8_t a = 0x68; a <= 0x69; a++) {
        Wire.beginTransmission(a);
        const bool ack = (Wire.endTransmission() == 0);
        Serial.printf(">> 总线扫描 0x%02X: %s\n", (unsigned)a, ack ? "有应答" : "无");
      }
      Serial.println(F(">> 判读：0x68 和 0x69 都有应答 = 总线上挂着两个模块，先把旧模块彻底断开再测；"));
      Serial.println(F(">>        WHO_AM_I 不是 0x68/0x69 = 不是真 6050；ACCEL_CONFIG 非 0x00 = 量程被改过。"));
    } else if (s == "zcal") {
      // ★★重新标定零电角（2026-11-01）。什么时候用：
      //     · 某个轮子【始终】反向（不是偶尔）→ 说明 NVS 里存的就是错值
      //     · 换过电机 / 编码器磁铁 / 拆装过轮子
      //   ★★必须【架空】：这一步会通 3V 电把转子拖到电角度 270°，轮子被地面/腿顶住就标不出来，
      //     标出来的是个随机值，而且会被存进 NVS —— 那就是"左轮始终反着"的成因。
      //   ★立即执行，不用断电：setup 已经做完全部外设初始化，直接重跑 initFOC 即可。
      //     代价：阻塞约 1.9 秒（每轮 _delay(700)+20+200），期间电机不出力，所以先停机。
      Serial.println(F(">> zcal: re-aligning NOW -- the robot MUST be RAISED, both wheels free to spin"));
      running   = false;                       // ★先停机：接下来 2 秒控制环被阻塞，绝不能让轮子出力
      remoteReset();
      speedReset();

      motor1.zero_electric_angle = NOT_SET;    // ★清掉内存里的值 → 强制走对齐分支
      motor2.zero_electric_angle = NOT_SET;
      int rf1 = motor1.initFOC();
      int rf2 = motor2.initFOC();

      if (rf1 != 0 && rf2 != 0) {              // ★1 = 成功、0 = 失败（库的语义，别再看反）
        zeroE1 = motor1.zero_electric_angle;
        zeroE2 = motor2.zero_electric_angle;
        // NVS 跨核共享（core0 网页 /set 也会写），写之前拿锁
        bool zeLock = (!nvsMux) || (xSemaphoreTake(nvsMux, pdMS_TO_TICKS(100)) == pdTRUE);
        prefs.begin("balance", false);
        prefs.putFloat("ze1", zeroE1);
        prefs.putFloat("ze2", zeroE2);
        prefs.end();
        if (zeLock && nvsMux) xSemaphoreGive(nvsMux);
        Serial.printf(">> re-align OK  ze1=%.4f rad (%.1f deg)   ze2=%.4f rad (%.1f deg)   -> saved\n",
                      zeroE1, zeroE1 * RAD2DEG, zeroE2, zeroE2 * RAD2DEG);
        Serial.println(F(">> NEXT: still raised, send 'eq' -> both wheels must turn the SAME way"));
        Serial.println(F(">>       if 'eq' says OPPOSITE signs, it is NOT a zero-angle problem:"));
        Serial.println(F(">>       check that motor's phase wires, or swap CW/CCW for it in configMotor"));
        Serial.println(F(">>       then put it on the floor and send 'run' to arm balancing"));
      } else {
        Serial.printf("!! re-align FAILED (m1=%d m2=%d) -- keep it raised and send zcal again\n", rf1, rf2);
        Serial.println(F("!! nothing saved: the wheels MUST be able to spin freely while aligning"));
      }
    } else if (s == "zshow") {
      Serial.printf(">> zero_electric_angle: motor1=%s %.4f rad (%.1f deg) | motor2=%s %.4f rad (%.1f deg)\n",
                    isfinite(zeroE1) ? "cached" : "NOT SET", zeroE1, zeroE1 * RAD2DEG,
                    isfinite(zeroE2) ? "cached" : "NOT SET", zeroE2, zeroE2 * RAD2DEG);
      Serial.println(F(">> send zcal to clear + re-align on next boot (raise the robot first!)"));
    } else if (s == "lite") {
      // ★★2026-11-01 调试用"轻装模式"：只留直立环 PD，其余三个环全关。
      //   为什么需要：速度环的输出直接进 tilt_offset → theta_target 一直在动，
      //   此时调 kd 等于在移动的靶子上打靶，分不清"kd 不够"还是"目标在晃"。
      //   关掉之后 U = kp·(θ−mid) + kd·ω，就是标准倒立摆，kd/kp 直接等于阻尼比。
      //   ★顺序：lite → 调 kd → 再 kps=0.2 → 0.3 → 最后 kyaw。
      //   ★关速度环后车会慢慢漂（没有速度反馈），在小空间测或用手护着。
      Serial.printf(">> LITE ON. values that were active (write these down): kps=%.2f kis=%.3f kyaw=%.3f\n",
                    kp_spd, ki_spd, kyaw);
      kp_spd = 0.0f; ki_spd = 0.0f;
      kyaw   = 0.0f; kds_spd = 0.0f;   // ★D 项也关：lite 要的是纯直立 PD，D 会往环里注入倾斜
      speedReset();
      yaw_corr = 0.0f; hdg_tgt = hdg;
      requestSave();   // ★递票：真正落盘在 core0 的 saveTask，绝不在这里写 flash
      Serial.println(F(">> now PURE UPRIGHT PD: U = kp*(theta-mid) + kd*gyro. only kp/kd are active."));
      Serial.println(F(">> tune kd here first (bump it, count how many swings until it settles; want 1-2)."));
      Serial.println(F(">> then re-enable ONE at a time: kps=0.2 -> 0.3 -> kyaw=0.02"));
    } else if (s == "dclr") {
      // ★清零遥控超时计数（诊断用）：在原地转圈前发一次，转 10 秒后再发 `st` 看增量。
      //   之所以要能清零：绝对值从开机累计，分不清"刚才是网络抖"还是"一路都在抖"。
      uint32_t prev = cmdDropCnt;
      cmdDropCnt = 0;
      ctrlWasAlive = (millis() - cmd_ms) < CMD_TIMEOUT;
      Serial.printf(">> cmdDrop cleared (was %lu). now spin in place for 10s, then send 'st'.\n",
                    (unsigned long)prev);
      Serial.printf(">>   expect ~0. >10 means /ctrl is really starving (wifi RTT or core0 busy).\n");
    } else if (s == "def") {
      // ★恢复出厂设置：把 NVS 里的旧值全部清掉，参数回到代码默认值。
      //   用途：NVS 会覆盖代码默认值（"改了默认值行为没变"的根因），
      //   发 def 可一次性回到干净状态重新调。
      kp_bal = DEF_KP;  kd_bal = DEF_KD;
      kp_spd = DEF_KPS; ki_spd = DEF_KIS; kds_spd = DEF_KDS; ff_gain = DEF_FFG;
      mid_angle = DEF_MID;
      vlim_user = DEF_VLIM; bus_volt = DEF_BV;
      eyeForceMood = -1;   // ★屏幕表情交回自动（emood=/face= 都是临时覆盖，def 应该清掉）
      eyeForceUntil = 0;   //   ★限时票一起清，否则 face= 的到期时间会残留到下一轮
      sign_all = DEF_SIGN; sign1 = DEF_S1; sign2 = DEF_S2; psign = DEF_PSIGN;
      balL = DEF_BL; balR = DEF_BR;
      v_max = DEF_VMAX; yaw_max = DEF_YMAX; max_tilt = DEF_TMAX; fall_tilt = DEF_FTILT;
      cmd_acc_vx = DEF_VACC; cmd_dec_vx = DEF_VDEC; cmd_vx_lp = 0.0f; cmd_yaw_lp = 0.0f;
      ssg_sign = DEF_SSG;
      poseHold = DEF_POSEHOLD;                           // ★原地保持回默认开
      skate_on = false; skate_amp = DEF_SKAMP; skate_hz = DEF_SKHZ;   // 滑冰：开机默认关
      steer_ext = DEF_SEXT; steer_con = DEF_SCON;
      svo_trim[0] = 0.0f; svo_trim[1] = 0.0f;   // 左右腿高度微调归零
      kyaw = DEF_KYAW; hdg = 0.0f; hdg_tgt = 0.0f; yaw_corr = 0.0f; yaw_hold_ms = DEF_YHOLD; yawReleaseT0 = 0;
      up_dir = DEF_UPDIR;
      yaw_k = DEF_YAWK;
      cel_yaw = DEF_CYAW;
      up_gate_sign = 1.0f;
      up_ms = DEF_UPMS;
      up_leg_ms = DEF_UPLEG;
      up_rel_ms = DEF_UPREL;
      up_angle = DEF_UPANG;
      // ★2026-12-04 舵机行程回机械极限（= 代码默认，等价于"行程恢复到出厂最大"）
      svo_ext_min = SVO_EXT_MIN_DEG;
      svo_ext_max = SVO_EXT_MAX_DEG;
      svo_ext_mid = 0.0f;
      up_full     = false;
      eyePack     = 0;          // 表情包回经典大虹膜
      applyVoltLimit();
      requestSave();   // ★递票：真正落盘在 core0 的 saveTask，绝不在这里写 flash
      speedReset();
      Serial.printf(">> DEFAULTS RESTORED: kp=%.2f kd=%.3f kps=%.2f kis=%.3f mid=%.2f vlim=%.1f vmax=%.1f ymax=%.2f\n",
                    kp_bal, kd_bal, kp_spd, ki_spd, mid_angle, volt_limit, v_max, yaw_max);
      Serial.printf(">> sign=%+.0f s1=%+.0f s2=%+.0f psign=%+.0f  EFFECTIVE=%+.0f\n",
                    sign_all, sign1, sign2, psign, sign_all * psign);
      Serial.println(F(">> mid is back to 0: put the robot at its desired pose, read A:, then send mid=<that value>"));
    } else if (s == "midshow") {
      // ★mid 只读体检（不写任何东西）。为什么不做"自动标定"见变量声明处的说明：
      //   mid 是重心位置 + IMU 安装角 + 腿实际压缩量的合量，**不是常数**，
      //   任何一次采样都不足以代表它；用户靠手感判断比任何算法都准。
      //   这里只把"手感准不准"翻译成两个数，人自己看。
      Serial.printf(">> mid=%+.2f  A=%+.2f  toff=%+.2f  Spd=%+.2f  U=%+.2f\n",
                    mid_angle, theta, tilt_offset, wheel_speed, U);
      Serial.println(F(">> 判据：静止时 toff 应≈0。稳定停在非零值 = mid 就差了那么多（mid += toff）。"));
      Serial.println(F(">> 手调：一直往后跑 → mid 调小；一直往前跑 → mid 调大。每次 0.5~1°。"));
      Serial.println(F(">> mid 会随腿中位(st1/st2)和舵机负载变，所以它不是常数，改完腿要重调。"));
    } else if (s == "here") {
      // ★把【当前姿态】直接设为目标角：mid = 当前 A 值。
      //   用法：把机器人扶到想要的站立姿态 → 发 here → 它就把这个姿态当成平衡点。
      //   （等价于老固件"读 pitch 再发 t"，但一步到位，不用手抄数字）
      float old = mid_angle;
      mid_angle = theta;
      requestSave();   // ★递票：真正落盘在 core0 的 saveTask，绝不在这里写 flash
      Serial.printf(">> mid %+.2f -> %+.2f (current pose is now the balance pose)\n", old, mid_angle);
    } else if (s == "hdg0") {
      // ★把"当前朝向"设为方向保持的目标（等价于松一次手）
      hdg_tgt = hdg;
      Serial.printf(">> heading target reset to HERE (hdg=%+.1f deg)\n", hdg);
    } else if (s == "batt") {
      // ★电池电量只读体检：看 ADC 中点电压、还原电压、百分比、采样来源
      uint32_t acc = 0;
      for (int i = 0; i < 8; i++) { acc += analogReadMilliVolts(VBAT_PIN); delayMicroseconds(100); }
      float adc_v = (float)acc / 8 / 1000.0f;
      Serial.printf(">> BATT: ADCmid=%.3fV x%.1f = %.2fV | pct=%d%% | bus_volt=%.2f src=%s\n",
                    adc_v, VBAT_DIV_K, adc_v * VBAT_DIV_K, batt_pct, bus_volt,
                    bv_auto ? "ADC-auto" : "bv-manual");
      Serial.println(F(">> 满8.4V 空7.4V；若读数偏差大改 VBAT_DIV_K；分压33k上/10k下接错会超量程"));
    } else if (s == "asr") {
      // ★语音只读体检：把"为什么没开"一次说清楚
      //   fell / 姿态角 / 阈值 / actId / running / asrBench —— 门控的每个条件都在这行里。
      Serial.printf(">> ASR: want=%d active=%d i2s=%d fmt=%s bench=%d | PC=%s tx=%u rx=%u\n",
                    asrWant ? 1 : 0, asrActive ? 1 : 0, asrI2sReady ? 1 : 0,
                    (asrFmt == ASR_FMT_STEREO) ? "STEREO" : "MONO", asrBench ? 1 : 0,
                    asrPcIp.toString().c_str(), (unsigned)asrTxPkts, (unsigned)asrRxPkts);
      Serial.printf(">> GATE: fell=%d  A=%+.2f  ftilt=%.0f  act=%u  running=%d  → %s\n",
                    fell ? 1 : 0, theta, fall_tilt, actId, running ? 1 : 0,
                    asrWant ? "语音应当开启" : "语音不会开（姿态没超阈值 → 没\"倒下\"）");
      // ★★2026-12-04【静默故障判读】：机器人"没声音"时先看这一行，能直接分类：
      //     audioIdle 小（≤2s）   → 包还在进来，问题在【播放】（喇叭/I2S/DMA）
      //     audioIdle 大（>5s）   → 包根本没来，问题在【电脑侧或网络】
      //        · 电脑日志有 [BUSY] ★★本轮回复已卡 → 网关某处卡死（已自愈，30s 后恢复）
      //        · 电脑日志有 [TX ] ★★已连续 N 包发不出去 → 电脑网卡/路由变了
      //        · 电脑日志连 [RX] 都在正常刷新、却没发音频 → busy 卡住（同上）
      if (asrActive) {
        const uint32_t idle = asrLastAudioMs ? (millis() - asrLastAudioMs) : 0xFFFFFFFFu;
        if (asrLastAudioMs == 0)
          Serial.println(F(">> AUDIO: 本次开麦后【一包下行音频都没收到过】→ 看电脑端是否发出（[TX] 日志）"));
        else if (idle > 5000)
          Serial.printf(">> AUDIO: 最后一包音频在 %lus 前 —— 包根本没来，问题在电脑侧/网络（不是播放）\n",
                        (unsigned long)(idle / 1000));
        else
          Serial.printf(">> AUDIO: %lums 前还在收包 —— 包是到的，没声音就查播放（ASR PLAY DROP / 喇叭供电）\n",
                        (unsigned long)idle);
      }
      if (!asrWant) Serial.println(F(">> 要在台架上测语音：发 vtest=1（仅在电机停用 running=0 时生效）"));
    } else if (s == "net") {
      // ★网络体检：地址、连的哪个 WiFi、信号强度、语音链路的电脑 IP
      Serial.printf(">> NET: mode=%s sta=%d ip=%s ssid=%s rssi=%d mDNS=%s.local\n",
                    wifiStaOk ? "STA" : "AP(回退)", wifiStaOk ? 1 : 0,
                    WiFi.localIP().toString().c_str(), wifiSsid.c_str(),
                    (int)WiFi.RSSI(), WIFI_MDNS_NAME);
      Serial.printf(">> ASR PC=%s  (电脑端脚本要先跑起来，才会发 HELLO 过来)\n", asrPcIp.toString().c_str());
    } else if (s == "st") {
      // ★状态总览：一次看清所有参数 + 当前姿态 + 是否处于跌倒锁定
      Serial.printf(">> kp=%.2f kd=%.3f kps=%.2f kis=%.3f kds=%.3f ffg=%.2f mid=%+.2f vlim=%.1f\n",
                    kp_bal, kd_bal, kp_spd, ki_spd, kds_spd, ff_gain, mid_angle, volt_limit);
      // ★前馈体检：ff 是"想要加速度对应的倾角"，toff 是"三者之和被夹完"。
      //   aAuth = 当前 tmax 允许的轮角加速度上限；斜坡/前馈一旦超过它，就变成 bang-bang。
      Serial.printf(">> 前馈 ffg=%.2f | 斜坡 vacc=%.0f vdec=%.0f | 速度环符号: 原式(已实测确认)\n",
                ff_gain, cmd_acc_vx, cmd_dec_vx);
  Serial.printf(">> ff: tilt_ff=%+.2f deg | aAuth=%.1f rad/s^2 (tmax=%.1f deg -> a=%.2f m/s^2) | acc=%.0f dec=%.0f\n",
                    tilt_ff, ACC_AUTH(), max_tilt,
                    G_MPS2 * tanf(max_tilt * DEG2RAD), cmd_acc_vx, cmd_dec_vx);
      Serial.printf(">> sign=%+.0f s1=%+.0f s2=%+.0f psign=%+.0f EFFECTIVE=%+.0f\n",
                    sign_all, sign1, sign2, psign, sign_all * psign);
      Serial.printf(">> trim bl=%.3f br=%.3f | L=%+.2f R=%+.2f rad/s | enc-glitch L:%lu R:%lu\n", balL, balR, spdL, spdR,
                    (unsigned long)encGlitchL, (unsigned long)encGlitchR);
      // ★方向保持环：err 是"目标 − 当前"，corr 是它换算出来的压差
      //   判据：车在原地不动时 err 不该缓慢增长（增长 = 轮速差估计在漂，或者真的在转）
      Serial.printf(">> yaw: hdg=%+.1f tgt=%+.1f err=%+.1f corr=%+.3fV | kyaw=%.3f dead=%.1f max=%.2f | yhold=%.0fms %s %s\n",
                    hdg, hdg_tgt, hdg_tgt - hdg, yaw_corr, kyaw,
                    YAW_P_DEAD, YAW_P_MAX, yaw_hold_ms,
                    (yawReleaseT0 && (millis() - yawReleaseT0) < yaw_hold_ms) ? "HOLD-WINDOW" : "LOCKED",
                    (kyaw > 0.001f) ? "ON" : (kyaw < -0.001f ? "ON(reversed)" : "OFF (kyaw=0)"));
      // ★trim L/R 就是"左右腿高度微调"的当前值（st1 / st2）。腿不一样长时它会不为 0。
      Serial.printf(">> servo stretch L=%+.1f R=%+.1f deg (trim %+.1f/%+.1f) -> tgt L=%.0f R=%.0f us  cur=%.0f/%.0f\n",
                    svoStretch[0], svoStretch[1], svo_trim[0], svo_trim[1],
                    svoTgt[0], svoTgt[1], svoCur[0], svoCur[1]);
      // ★转向压弯（开环）：sv 是唯一输入，sOut/sIn 是唯一输出，没有任何反馈环节。
      //   看 `sv` 与 `L/R`：sv≈0 时 L 和 R 必须都等于 0，这是"回中"的判据。
      Serial.printf(">> steer: sv=%+.2f L=%+.1f R=%+.1f deg | sext=%.1f scon=%.1f ssg=%+.0f | slew=%.0fus/s\n",
                    sv_dbg, svoStretch[0], svoStretch[1],
                    steer_ext, steer_con, ssg_sign, svo_slew);
      // ★滑冰：env=包络（0=完全没摆）、sin=当前正弦值、out=本帧【外侧伸展】期望量（度）
      //   判据：松手（cmd_vx_lp→0）后 env 应在 250ms 内降到 0.00，out 归零；
      //         后退时 env 必须是 0.00（只在 vx>0 触发）
      //   ★收缩侧还会被 inK 压到 ≤4.2°：L 与 R 的绝对值不相等是【设计如此】，不是限幅夹歪了。
      Serial.printf(">> skate: %s env=%.2f sin=%+.2f out=%+.2f deg | amp=%.1f hz=%.2f | vx=%+.2f\n",
                    skate_on ? "ON " : "OFF", skate_env, skate_now, skate_out,
                    skate_amp, skate_hz, cmd_vx_lp);
      // ★遥控通道：tgt = 摇杆直接给的目标，lp = 非对称积分后的实际目标。
      //   松手时应该看到 lp 按 vdec 斜坡降下去（而不是一帧跳到 0）。
      Serial.printf(">> cmd: vx tgt=%+.2f lp=%+.2f | yaw tgt=%+.3f lp=%+.3f | vacc=%.0f vdec=%.0f alive=%d vmax=%.1f\n",
                    cmd_vx, cmd_vx_lp, cmd_yaw, cmd_yaw_lp,
                    cmd_acc_vx, cmd_dec_vx,
                    ((millis() - cmd_ms) < CMD_TIMEOUT) ? 1 : 0, v_max);
      // ★超时误触发计数（诊断 WiFi 卡顿）：看"转圈 10 秒的增量"，不看绝对值。
      //   >10 → 包真在被饿；==0 → 舵机回中位另有原因，别往网络侧查了。
      Serial.printf(">> cmdDrop=%lu (alive->timeout flips since boot)  timeout=%dms  silent=%lums\n",
                    (unsigned long)cmdDropCnt, CMD_TIMEOUT,
                    (unsigned long)(millis() - cmd_ms));
      Serial.printf(">> servo limits L=%d..%d  R=%d..%d us | act=%u\n",
                    SVO1_US_MIN, SVO1_US_MAX, SVO2_US_MIN, SVO2_US_MAX, actId);
      Serial.printf(">> actions: ssg=%+.0f (steer dir)  updir=%+.0f (+1=backward)  upang=%.0f upleg=%.0fms upms=%.0fms uprel=%.0fms | cyaw=%.2f yawk=%.1f yaw_max=%.2f\n",
                    ssg_sign, up_dir, up_angle, up_leg_ms, up_ms, up_rel_ms, cel_yaw, yaw_k, yaw_max);
      // ★动作准入锁状态：一眼看出"为什么按了没反应"
      {
        float d = theta - mid_angle, sd = d * up_gate_sign;
        const bool balOk = balancedNow();   // ★2026-12-18（README 9.44）判据统一，不再各写一份
        Serial.printf(">> lock: d=%+.1f sd=%+.1f (upg=%+.0f) settled=%lums bal=%d upok=%d | celeb needs bal, standup needs %+.0f<=sd<=%+.0f & rate<%.0f\n",
                      d, sd, up_gate_sign,
                      (unsigned long)(actOkT0 ? millis() - actOkT0 : 0),
                      balOk ? 1 : 0,
                      (sd >= UP_GATE_MIN && sd <= UP_GATE_MAX && fabsf(gyro_dps) <= UP_GATE_RATE) ? 1 : 0,
                      UP_GATE_MIN, UP_GATE_MAX, UP_GATE_RATE);
      }
      Serial.printf(">> bv=%.2f  vlim_user=%.2f  vlim_eff=%.2f  (eff=min(user,bv-0.5); bus低时自动封顶防抖)\n",
                    bus_volt, vlim_user, volt_limit);
      Serial.printf(">> A=%+.2f G=%+.2f  err=%+.2f  U=%+.3f  %s\n",
                    theta, gyro_dps, theta - mid_angle, U,
                    fell ? "FELL (motors off - UPRIGHT the robot, auto-resumes)" : "ACTIVE");
      if (fabsf(theta - mid_angle) > fall_tilt)
        Serial.printf(">> |A-mid|=%.1f deg > ftilt=%.0f  -> to test direction you MUST upright it first!\n",
                      fabsf(theta - mid_angle), fall_tilt);
      eyesPrintState();   // ★屏幕：mood / 开度 / 视线 / 是否真的在跑（没装库时是空函数）
    } else if (s == "flip") {
      // ★一键翻转"有效平衡方向"= sign_all × psign。
      //   两者对平衡方向的效果完全等价，所以这里只翻 sign_all，保持 psign 固定 → 一次到位。
      sign_all = -sign_all;
      requestSave();   // ★递票：真正落盘在 core0 的 saveTask，绝不在这里写 flash
      Serial.printf(">> effective direction FLIPPED. sign=%+.0f psign=%+.0f -> effective=%+.0f\n",
                    sign_all, psign, sign_all * psign);
      Serial.println(F(">> now TILT THE ROBOT FORWARD: it must push BACK. if it falls forward, send 'flip' again."));
    } else if (s.startsWith("bl ") || s.startsWith("br ")) {
      // ★空格分隔写法："bl 0.894"。强的那边调小（<1）。
      bool isL = s.startsWith("bl ");
      float k = constrain(atof(s.substring(3).c_str()), 0.2f, 3.0f);
      if (isL) balL = k; else balR = k;
      requestSave();   // ★递票：真正落盘在 core0 的 saveTask，绝不在这里写 flash
      Serial.printf(">> %s trim = %.3f | bl=%.3f br=%.3f\n",
                    isL ? "bl(L)" : "br(R)", isL ? balL : balR, balL, balR);
    } else if (s == "svodbg") {
      // ★舵机只留这一条只读自检（2026-11-02 删掉 svosweep/svohi/svolo/svopwm 四条台架命令）：
      //   freq=0 就是没有 attach 成功（引脚上没有任何波形），这是唯一需要一眼看出的信息。
      Serial.printf(">> pin%d f=%luHz duty=%lu | pin%d f=%luHz duty=%lu\n",
                    SERVO1_PIN, (unsigned long)ledcReadFreq(SERVO1_PIN), (unsigned long)ledcRead(SERVO1_PIN),
                    SERVO2_PIN, (unsigned long)ledcReadFreq(SERVO2_PIN), (unsigned long)ledcRead(SERVO2_PIN));
      Serial.printf(">> stretch L=%+.1f R=%+.1f deg -> tgt %.0f/%.0f cur %.0f/%.0f us | act=%u\n",
                    svoStretch[0], svoStretch[1], svoTgt[0], svoTgt[1], svoCur[0], svoCur[1], actId);
      Serial.printf(">> travel smin=%+.2f smax=%+.2f smid=%+.2f deg | upfull=%d -> standup press %+.1fdeg\n",
                    svo_ext_min, svo_ext_max, svo_ext_mid, up_full ? 1 : 0, standupDepth());
    } else if (s == "celeb" || s == "celebrate") {
      // ★★2026-12-04 随机庆祝（语音"做个庆祝动作"走这里，串口也能直接发）：
      //   站得稳 → 立刻随机挑庆祝1/庆祝2；
      //   躺着   → 先起立，站稳后自动补做（★这是常用路径：语音门控只在 fell 时开麦）。
      //   ★判断全在固件做，因为只有固件知道 fell / running / 站稳了多久。
      uint8_t pick = (random(2) == 0) ? ACT_CELEB1 : ACT_CELEB2;
      if (!fell) {
        uint8_t why = actGate(pick);
        if (why) {
          lastCmdMsg = String("REJECT celeb: ") + actGateMsg(why);
          Serial.printf(">> %s  (A=%+.1f d=%+.1f fell=%d okT=%lums)\n",
                        lastCmdMsg.c_str(), theta, theta - mid_angle, fell ? 1 : 0,
                        (unsigned long)(actOkT0 ? millis() - actOkT0 : 0));
        } else {
          lastCmdMsg = String("celeb") + (pick == ACT_CELEB1 ? "1" : "2") + " started";
          actStart(pick);
        }
      } else {
        uint8_t why = actGate(ACT_STANDUP);
        if (why) {
          lastCmdMsg = String("REJECT celeb: ") + actGateMsg(why);
          Serial.printf(">> %s  (fell=1 A=%+.1f d=%+.1f rate=%.0f)\n",
                        lastCmdMsg.c_str(), theta, theta - mid_angle, gyro_dps);
        } else {
          actNext   = pick;
          actNextT0 = millis();
          lastCmdMsg = String("celeb") + (pick == ACT_CELEB1 ? "1" : "2") + " after standup";
          Serial.printf(">> CELEB: 躺着 → 先起立，站稳后做庆祝%u\n", pick);
          actStart(ACT_STANDUP);
        }
      }
    } else if (s == "act1" || s == "act2" || s == "act3") {
      // 1=庆祝1 原地转圈 / 2=庆祝2 扭身 / 3=原地起立
      // ★★必须过准入锁：庆祝只能在"平衡状态"做（全程 PD 在线），
      //   起立只能在"后仰 + 停住"的姿态做。
      uint8_t id = (uint8_t)(s.charAt(3) - '0');
      uint8_t why = actGate(id);
      if (why) {
        lastCmdMsg = String("REJECT act") + s.charAt(3) + ": " + actGateMsg(why);
        Serial.printf(">> %s  (A=%+.1f d=%+.1f rate=%.0f fell=%d okT=%lums)\n",
                      lastCmdMsg.c_str(), theta, theta - mid_angle, gyro_dps,
                      fell ? 1 : 0, (unsigned long)(actOkT0 ? millis() - actOkT0 : 0));
      } else {
        lastCmdMsg = String("act") + s.charAt(3) + " started";
        actStart(id);
        Serial.printf(">> ACT %c started (L:%+.0f R:%+.0f us)\n", s.charAt(3), (float)svoTgt[0], (float)svoTgt[1]);
      }
    } else if (s == "jump") {
      // ★"跳起来"（2026-12-21）：ACT_JUMP —— 腿急伸急收扑腾一下，台词由网关说
      uint8_t why = actGate(ACT_JUMP);
      if (why == 0) {
        actStart(ACT_JUMP);
        lastCmdMsg = "JUMP!";
      } else {
        lastCmdMsg = String("REJECT jump: ") + actGateMsg(why);
        Serial.printf(">> jump rejected: %s\n", actGateMsg(why));
      }
    } else if (s == "sob") {
      // ★"难过"表演的抽泣动作（2026-12-22）：趴着交替压/放左右腿一次，2.4s。
      //   整场表演（卧倒→抽泣→起立）由网关编排，这里只响应 sob 单步。
      uint8_t why = actGate(ACT_SOB);
      if (why == 0) {
        actStart(ACT_SOB);
        lastCmdMsg = "SOB";
      } else {
        lastCmdMsg = String("REJECT sob: ") + actGateMsg(why);
        Serial.printf(">> sob rejected: %s\n", actGateMsg(why));
      }
    } else if (s == "lie") {      // ★卧倒：向前脉冲 50ms 把车身向后掀倒（后侧有支撑），随后 500ms 零力矩滑行等跌倒检测接管。
      uint8_t why = actGate(ACT_LIE);
      if (why) {
        lastCmdMsg = String("REJECT lie: ") + actGateMsg(why);
        Serial.printf(">> %s  (running=%d fell=%d A=%+.1f)\n",
                      lastCmdMsg.c_str(), running ? 1 : 0, fell ? 1 : 0, theta);
      } else if (fell) {
        // ★★★2026-12-22 已躺下时说"坐下"：语音对话的主姿态就是卧倒（fell=1），
        //   这时再执行掀倒脉冲只会抖一下，用户看到的就是"说好的但不坐下"。
        //   直接跳过动作，补一个 EVT:ACT 让网关的 busy 立刻解锁（否则白等 6s 超时）。
        lastCmdMsg = "lie skipped (already down)";
        Serial.println(F(">> LIE skipped: 已经躺着了，不重复掀倒"));
        asrSendEvt("ACT");
      } else {
        lastCmdMsg = "lie started";
        actStart(ACT_LIE);
        Serial.printf(">> LIE started: forward %.1fV for %ums, then %ums free-fall (fall backward)\n",
                      lieSpinV, LIE_PULSE_MS, LIE_WAIT_MS);
      }
    } else if (s.startsWith("wifi=")) {
      // ★改网络（串口版）：wifi=SSID,密码 → 存 NVS 后重启生效。
      //   网页版是 /wifi?ssid=..&pass=.. ，电脑端是 改网络.py —— 三条路同一份逻辑。
      String v = s.substring(5);
      int c = v.indexOf(',');
      String ss = (c > 0) ? v.substring(0, c) : v;
      String pw = (c > 0) ? v.substring(c + 1) : String("");
      ss.trim(); pw.trim();
      if (ss.length() == 0) {
        Serial.println(F(">> usage: wifi=SSID,password"));
      } else {
        prefs.begin("balance", false);
        prefs.putString("wssid", ss);
        prefs.putString("wpass", pw);
        prefs.end();
        Serial.printf(">> WiFi saved: '%s' / '%s'  -> rebooting in 1s\n", ss.c_str(), pw.c_str());
        delay(1000);
        ESP.restart();
      }
    } else if (s == "eyes") {
      // ★屏幕总开关：关掉会清屏并停渲染（CPU/SPI 全部让出来）。
      //   ★关屏后 eyeVolt 等赋值照旧跑（几个字节，无所谓），再开就立刻恢复。
      eyesSetOn(!eyeOn);
      lastCmdMsg = eyeOn ? "eyes ON" : "eyes OFF";
      Serial.println(lastCmdMsg);
    } else if (s == "packt") {
      // ★★2026-12-04 语音换表情包：说"换个表情包/换个样子"直接翻转，不用用户自己算当前是哪个。
      //   ★为什么放固件里而不是网关：网关不知道机器人现在是哪一套，翻错就是"说了两次没变"。
      //     固件是唯一知道自己 eyePack 的地方，让它在原地翻最可靠。
      //   ★要 saveParams()：换表情包属于"用户偏好"，重启应该还在。
      //     （和 face= 不同，face= 是瞬时情绪，走了就还回去）
      eyePack = (uint8_t)((eyePack + 1) % 3);
      // ★必须走 saveParams()，不能在这里直接 prefs.putUChar：
      //   NVS 同一分区的写事务不能两个核同时开（core1 的串口命令也在写），
      //   saveParams() 里有 nvsMux，直接 put 就绕过了锁 → 有概率把参数区写坏。
      requestSave();   // ★递票：真正落盘在 core0 的 saveTask，绝不在这里写 flash
      lastCmdMsg = String("pack -> ") + eyePackName();
      Serial.printf(">> PACK: 切成 %s\n", eyePackName());
    } else if (s == "led0" || s == "led1") {
      // ★板载 WS2812 开关（2026-12-04）：不写 NVS，重启回到"开"。
      //   ★为什么不做成 `led=` 参数：参数层 load/save/def 三处手抄 + 网页表单都要跟着改，
      //     而它只是个调试/省电开关，用完就走 —— 走命令通道最省事。
      const bool on = (s == "led1");
      eyesLedSet(on);
      lastCmdMsg = on ? "LED on" : "LED off";
      Serial.printf(">> LED: %s（灯珠在 GPIO%d，跟表情换色）\n", on ? "on" : "off", EYE_LED_PIN);
    } else if (s == "skate") {
      // ★滑冰开关：点一下开、再点一下关。
      //   ★打开必须"正在平衡"（和庆祝1/2 同一把锁）—— 还在晃/刚扶正就点会被拒绝，
      //     因为腿一开始摆就会给车身一个侧向扰动，没站稳时等于帮着它倒。
      if (!skate_on) {
        if (!running)            lastCmdMsg = "REJECT skate: STOPPED - send run first";
        else if (!balancedNow()) lastCmdMsg = "REJECT skate: NOT BALANCED - stand it still 0.3s";
        else { skate_on = true; skate_ph = 0.0f; skate_env = 0.0f; lastCmdMsg = "skate ON"; }
      } else {
        skate_on = false;
        lastCmdMsg = "skate OFF";
      }
      Serial.printf(">> %s (bal=%d fell=%d amp=%.1f hz=%.1f)\n",
                    lastCmdMsg.c_str(), balancedNow() ? 1 : 0, fell ? 1 : 0, skate_amp, skate_hz);
    } else if (s == "act0") {
      actId = ACT_NONE;
      skate_env = 0.0f;
      Serial.println(F(">> ACT aborted"));
    } else if (s == "imutest") {
      // ★IMU 直读开关（README 9.33.2）：每 0.5s 一行，摆姿势肉眼核对轴映射。
      imuTestStage = 1;
      itPrintT0 = 0;
      Serial.println(F(">> IMU 直读开：每 0.5s 一行。竖直时 A俯仰≈0 且 R滚转≈0；后仰 |A|→90；侧躺 |R|→90"));
      Serial.println(F(">> 更直接看 ax/ay/az：竖直时扛着 ±1.0 的那根就是竖直轴；后仰/侧躺换姿势再看哪根变 ±1"));
      Serial.println(F(">> 看完发 imutest0 关；建议先 quiet 免得 st 刷屏"));
      lastCmdMsg = "IMUTEST";
    } else if (s == "imutest0") {
      imuTestStage = 0;
      Serial.println(F(">> IMU 直读关"));
      lastCmdMsg = "IMUTEST0";
    } else if (s == "quiet") {
      quiet = !quiet;
      Serial.printf(">> serial print %s\n", quiet ? "OFF" : "ON");
    } else {
      Serial.println(F("!! unknown cmd. use: kp= kd= kps= kis= kds= ffg= mid= vlim= bv= adc= sign= s1= s2= psign= bl= br= vmax= vacc= vdec= ymax= tmax= ftilt= skamp= skhz= sext= scon= st1= st2= kyaw= yhold= ssg= updir= upleg= upang= upms= uprel= smin= smax= smid= upfull= pack= cyaw= upg= yawk= baud= emood= face= scr= led= | stop run quiet spin chk flip st def here midshow batt hdg0 eq act1 act2 act3 act0 lie skate eyes packt svodbg lite pms= dclr zcal zshow asr src celeb led0 led1 vtest= vb= afmt= net wifi= imutest imutest0 mpudump lvlax= lvlflip lvlrot= lvlzero lvlcal lvlclr lvlmon axm hb shkmon shkt hold= hg="));
    }
    return;
  }

  String key = s.substring(0, eq); key.trim();
  float v = atof(s.substring(eq + 1).c_str());
  bool transient = false;    // ★只改运行值，不写 NVS（如 pms 这类纯诊断量）
  if (key == "kp")        kp_bal = v;
  else if (key == "kd")   kd_bal = v;
  else if (key == "kps")  kp_spd = v;
  else if (key == "kis")  ki_spd = v;
  // ★速度环 D（2026-12-21）：0.02 起步，摆幅变小继续加；高频细抖 = 加过头，退回一档
  else if (key == "kds")  kds_spd = constrain(v, -0.5f, 0.5f);
  // ★前馈增益 ffg：1.0 = 完全按 a=g·tanθ 补；0 = 关掉（回到旧行为，A/B 对比用）
  else if (key == "ffg")  ff_gain = constrain(v, 0.0f, 1.5f);
  else if (key == "mid")  mid_angle = v;
  else if (key == "vlim") vlim_user = v;
  // ★bv= 手填总线电压：自动关掉 ADC 覆盖（避免刚填完就被采样冲掉）；adc=1 恢复自动采样
  else if (key == "bv")  { bus_volt = v; bv_auto = false; }
  else if (key == "adc") { bv_auto = (v > 0.5f); }
  else if (key == "sign") sign_all = (v < 0) ? -1.0f : 1.0f;
  else if (key == "s1")   sign1 = (v < 0) ? -1.0f : 1.0f;
  else if (key == "s2")   sign2 = (v < 0) ? -1.0f : 1.0f;
  else if (key == "quiet") quiet = (v > 0.5f);
  // ★打印间隔 (ms)：诊断"晃"时必须降到 40~50（20~25Hz），否则振荡在 5Hz 采样下混叠。
  //   纯内存量，不进 NVS（重启回 200），所以走 transient 分支不写 flash。
  else if (key == "pms") {
    printMs = (uint32_t)constrain(v, 20.0f, 2000.0f);
    Serial.printf(">> print interval = %lums (%.0fHz) -- runtime only, not saved\n",
                  (unsigned long)printMs, 1000.0f / (float)printMs);
    transient = true;
  }
  else if (key == "bl")  balL = constrain(v, 0.2f, 3.0f);
  else if (key == "br")  balR = constrain(v, 0.2f, 3.0f);
  else if (key == "vmax") v_max   = constrain(v, 0.5f, 20.0f);   // 前进速度上限 (rad/s)（上限 15→20）
  // ★起步/刹车手感：vacc 起（小 = 柔）、vdec 停（大 = 收得快）
  else if (key == "vacc") cmd_acc_vx = constrain(v, 5.0f, 200.0f);
  else if (key == "vdec") cmd_dec_vx = constrain(v, 5.0f, 400.0f);
  else if (key == "ymax") yaw_max = constrain(v, 0.0f, 2.5f);    // 转弯压差上限 (V)
  else if (key == "tmax") max_tilt= constrain(v, 1.0f, 15.0f);   // 最大倾角 (度) = 加速权限
  // ★摔倒阈值：调大 = 允许更大倾角才放弃救车（"一碰就倒"先加这个）；调小 = 更早保护电机。
  else if (key == "ftilt") fall_tilt = constrain(v, 6.0f, 45.0f);
  // ★★upz= 竖直轴（站立时哪根轴朝上）：1=Z轴(默认/标准装法) / 0=Y轴(IMU 侧装)。
  //   判据：站直后发 imu，dRoll 却到 ±90 → 这根轴选错了，发 upz=0 再 imu 一次。
  else if (key == "upz") {
    upIsZ = (v > 0.5f);
    // 立即用新轴重算，免得低通从旧值爬过去那 25ms 里闪一次假超限
    rollDeg = (upIsZ ? atan2f(ay, fabsf(az)) : atan2f(az, fabsf(ay))) * RAD2DEG;
    rollLp  = rollDeg;
    Serial.printf(">> 竖直轴 = %s 轴，当前 roll=%+.1f deg（站直该≈0，侧躺≈±90）\n",
                  upIsZ ? "Z" : "Y", rollLp);
  }
  // ★滑冰幅度（度，**外侧伸展**峰值）：2026-10-30 起两侧不再等幅 —— 伸展走满它，
  //   收缩自动压到 SKATE_IN_MAX(4.2°) 以内，所以能开到 12~16 而不越 7.2° 的收缩余量。
  //   ★上限 16 是算出来的：伸展极限 19.8°，扣掉压弯 sext(6.4) 后 ≈ 13.4，所以 16 已经偏大，
  //     **skamp 超过 13 就必须同步把 sext 压小**，否则伸展段被静默夹。
  else if (key == "skamp") { skate_amp = constrain(v, 0.0f, 16.0f); }
  // ★滑冰频率（Hz，一个完整左右周期）：0.4~0.6 最像"慢慢蹬冰"（用户口径：比 1.6Hz 慢 3 倍以上）。
  //   再快就像抖腿，再慢（<0.3）车身会跟着做明显的左右倾倒。
  else if (key == "skhz") { skate_hz = constrain(v, 0.2f, 4.0f); }
  // ★转向压弯幅度（开环，两腿都按 |sv| 线性插值）：外侧伸得比内侧收多，因为
  //   收缩余量只有 7.2°。scon 别超 6，否则转弯时会顶机械限位（现在默认 4.0，留 3° 给滑冰）。
  else if (key == "sext") { steer_ext = constrain(v, 0.0f, 12.0f); }   // 外侧伸腿（度）
  else if (key == "scon") { steer_con = constrain(v, 0.0f, 6.0f);  }   // 内侧收腿（度，别超 5）
  // ★★左右腿高度微调（度，2026-11-02 从 ±3 放宽到 ±6）：车放地上"左轮高/右轮高"时补机械中位差。
  //   st1 = 1号舵机(左)，st2 = 2号舵机(右)。正 = 那条腿再抬高，负 = 压低。1° ≈ 1.5mm。
  //   ★它只改这条腿的输出脉宽，不进压弯判据。
  //   ★★两个方向不是等权的（机械事实，必须知道）：
  //      正（抬高）：伸展余量 19.8° → 开到 +6 完全没问题
  //      负（压低）：**收缩余量两侧都是 7.2°** → st1 给到 −6 时（含压弯 4.0 就是 10°）会被 setStretch 的
  //                  每边限幅【静默夹住】，实际只压到 −4.5，而且压弯时左轮的收腿余量就没了。
  //      所以：st1/st2 的负值**不要超过 −3**（压弯 scon=4.0 会再吃掉 4°，两者相加才是真实占用）；
  //      单独摆着不转弯时可以到 −6。要压低超过 7.2° 只能改机械（重新装舵机臂）。
  //   左轮偏高 → st1 先试 −0.5（0.75mm），还高就 −1。别一次给太大，两个轮子会互相追。
  else if (key == "st1") { svo_trim[0] = constrain(v, -8.0f, 8.0f); }  // ★2026-12-21 用户口径：可调范围 -8..8
  else if (key == "st2") { svo_trim[1] = constrain(v, -8.0f, 8.0f); }
  // ★位置保持增益（原地不漂）：0 = 关闭；太大 → 原地前后慢慢来回找位置
  // ★2026-12-21 位置环已删：kpos=/psg= 参数随环移除（发了会回 unknown param，属预期）。
  // ★方向保持 P 增益 (V/度)：0=关闭；符号反了会"越偏越补" → 发负值即可（-0.02）
  else if (key == "kyaw") { kyaw = constrain(v, -0.20f, 0.20f); yaw_corr = 0.0f; hdg_tgt = hdg; yawReleaseT0 = 0; }
  // ★松手后延迟锁定朝向 (ms)：0=松手立即锁(旧手感)；300=等惯性转完再锁(默认)。范围 0~1500
  else if (key == "yhold") { yaw_hold_ms = constrain(v, 0.0f, 1500.0f); yawReleaseT0 = 0; hdg_tgt = hdg; }
  else if (key == "ssg") { ssg_sign = (v < 0) ? -1.0f : 1.0f; }
  // ★★原地保持开关（2026-12-25 加；9.59d 语义收窄）：只管【偏航】——待机被拧到哪
  //   就朝哪。前后锁位由速度环 PI 永远负责（旁路已按业主口径整体删除）。
  else if (key == "hold") {
    poseHold = (v > 0.5f);
    speedReset();
    hdg_tgt = hdg; yawReleaseT0 = 0; yaw_corr = 0.0f;
    requestSave();
    lastCmdMsg = poseHold ? "POSE HOLD ON" : "POSE HOLD OFF";
    Serial.printf(">> [HOLD] 原地保持 = %s（%s，存 NVS）\n", poseHold ? "ON" : "OFF",
                  poseHold ? "待机时偏航跟随：拧到哪朝哪（前后由速度环锁位）"
                           : "偏航保持也开（拧了会掰回原朝向）");
  }
  // ★★2026-12-26 颗粒填充计时器：hg=<秒>（网关说"变成沙漏，计时x分钟"就发这条）
  //   **命令即开算**（旧"侧过来才触发"已按用户口径取消）。
  //   ★★★transient=true：不落盘！这是每次用都要重发的一次性指令，
  //     走参数通道末尾的 requestSave() 会写 44 个键（NVS 擦页几十~上百 ms）——
  //     铁律 7 的坑：平衡环一停摆当场摔。计时器绝不能触发 flash 写。
  else if (key == "hg") {
    const float sec = constrain(v, 1.0f, 7200.0f);
    const uint32_t totalMs = (uint32_t)(sec * 1000.0f + 0.5f);
    const float tiltNow = hgSideDeg();
    eyesViewSet(EYE_VIEW_HOURGLASS);               // ★先切页面再置状态（防 core1 的 hourglassUpdate 抢跑清状态）
    hgTotalMs = totalMs;
    hgStartMs = millis();                          // ★立即开算
    hgRemainMs = hgTotalMs; hgState = 2; hgDoneReq = false; hgDoneAt = 0;   // ★9.54 重开计时先清到点时刻
    eyeHgState = 2; eyeHgTotalMs = hgTotalMs; eyeHgRemainMs = hgTotalMs;
    eyeHgRollDeg = hgFlip ? -tiltNow : tiltNow;    // ★与 hourglassUpdate 同一口径（镜像后）
    transient = true;                               // ★不写 NVS（见上面的说明）
    lastCmdMsg = String("HG ") + (int)sec + "s";
    // ★★诊断面包屑：现场一眼分清三种情况：
    //     ① 看到 "view=4" 但没画面 → 画面被字幕页盖住了（eyes.h 的 capBlock 逻辑）
    //     ② 根本没看到这行 → CMD 帧没到固件（网络/UDP 丢包）
    //     ③ 看到了但液面晃动方向反了 → 发 hgflip 镜像
    Serial.printf(">> [HG] 开始计时 %lu 秒（当前 roll=%+.1f°，方向反了发 hgflip）\n",
                  (unsigned long)(hgTotalMs / 1000UL), eyeHgRollDeg);
    Serial.printf(">> [HG] view=%d (4=计时器) capMode=%d capUntil=%+lldms eyeOn=%d\n",
                  (int)eyeViewV, (int)eyeCapMode,
                  (long long)((int32_t)(eyeCapUntil - millis())), (int)eyeOn);
  }
  // ★起身冲刺方向：+1 = 后退（实测）。反了就发 updir=-1。
  else if (key == "updir") { up_dir = (v < 0) ? -1.0f : 1.0f; }
  // ★★9.56/9.58 顶牛游戏：gm=<秒> 开局 / gm=0 中止；gmpush/gmkp/gmkd/gmwin/gmsign 现场调手感。
  //   ★9.58：不再切独立 UI 页——就留在表情页换脸（业主口径）。gmpush 单位改为 rad/s
  //   （CHARGE 的速度目标，手掌顶住时 PI 靠它蓄力；越大搡得越狠）。
  else if (key == "gm") {
    jsAbort("顶牛开局/收摊");                        // ★9.60 互斥：转盘让位
    if (v <= 0.5f) {
      gmAbort("语音/串口 gm=0");                   // ★9.58b 显式清状态（不能只切页面）
      eyesViewSet(EYE_VIEW_EYES);                  // 回表情页（若在别的页）
      lastCmdMsg = "GM ABORT";
      Serial.println(F(">> [GM] 语音/串口中止游戏"));
    } else {
      const uint32_t durMs = (uint32_t)(constrain(v, 1.0f, 300.0f) * 1000.0f);
      gmOdo = 0.0f; gmMinPos = 0.0f; gmSub = 0; gmVdes = 0.0f;
      gmEvtReq = 0; gmDoneAt = 0; gmHotSent = false;
      eyeForceMood = -1; eyeForceUntil = 0;
      eyesViewSet(EYE_VIEW_EYES);                  // ★表情页就是游戏页（换脸，不画 UI）
      gmEndMs = millis() + durMs;
      gmState = 2;
      lastCmdMsg = String("GM ") + (int)v + "s";
      Serial.printf(">> [GM] 顶牛开局 %lus（pushV=%.1frad/s kp=%.1f kd=%.2f win=%.0fcm sign=%+.0f）\n",
                    (unsigned long)(durMs / 1000UL), gmPushV, gmKp, gmKd, gmWin, gmSign);
      Serial.println(F(">> [GM] 顶退距离反了/没反应 → 发 gmsign=-1；搡得不够狠 gmpush 调大"));
    }
  }
  else if (key == "gmpush") { gmPushV = constrain(v, 0.5f, 6.0f); lastCmdMsg = String("GMPUSH ") + gmPushV; }
  else if (key == "gmkp")   { gmKp   = constrain(v, 0.0f, 12.0f); lastCmdMsg = String("GMKP ") + gmKp; }
  else if (key == "gmkd")   { gmKd   = constrain(v, 0.0f, 2.0f);  lastCmdMsg = String("GMKD ") + gmKd; }
  else if (key == "gmwin")  { gmWin  = constrain(v, 10.0f, 100.0f); lastCmdMsg = String("GMWIN ") + gmWin; }
  else if (key == "gmsign") { gmSign = (v < 0) ? -1.0f : 1.0f; lastCmdMsg = String("GMSIGN ") + gmSign; }
  // ★★9.60 裁判转盘（真心话大冒险）：网关先发 lie 卧倒，再 js=<人数>(2/3) 进场；
  //   jsp=1 转一次（停稳发 EVT:GMSPIN,<号>，失败发 0）；js=0 收摊。
  //   现场调：jssrc=0 陀螺投影/1 编码器；jsgs=±1 陀螺符号（总指到镜像方向就翻）；
  //   jsk= 编码器档打滑补偿；jsv= 巡航差速电压。★与顶牛互斥：一边开局另一边自动让位。
  else if (key == "js") {
    if (v <= 0.5f) {
      jsAbort("语音/串口 js=0");
      lastCmdMsg = "JS ABORT";
    } else {
      const uint8_t n = (v >= 2.5f) ? 3 : 2;
      gmAbort("进入裁判转盘");                         // 互斥：顶牛让位
      jsPlayers = n; jsPhase = 0; jsSpinReq = 0; jsEvtReq = 0;
      jsHdg = 0.0f; jsBias = 0.0f; jsRefSeat = 1;      // ★9.60o 进场锚点：正对 = 1 号
      jsState = 2;                                     // ★最后置状态（core1 看到即整体生效）
      lastCmdMsg = String("JS ") + n + "P";
      Serial.printf(">> [JS] 裁判进场：%u 人（先正对 1 号；jsp=1 开转，js=0 收摊）\n", n);
    }
  }
  else if (key == "jsp")   {
    // ★9.60c 自愈：喊转时不在局内（被扶正/起身/意外复位把 jsState 清了）→ 直接复活裁判态
    //   （人数沿用上次；不复活的话网关流程还在走，"第二次就不转了"且无提示）。
    if (jsState != 2) {
      if (jsPlayers < 2) jsPlayers = 2;
      jsPhase = 0; jsEvtReq = 0; jsSpinReq = 0;
      jsHdg = 0.0f; jsBias = 0.0f;
      jsState = 2;
      Serial.println(F(">> [JS] jsp 时不在局内 → 自动复活裁判态（人数沿用上次）"));
    }
    jsSpinReq = 1;
    Serial.printf(">> [JS] jsp 收到（phase=%u，phase0 待命就开转）\n", jsPhase);
    lastCmdMsg = "JSP";
  }
  else if (key == "jssrc") { jsSrc = (v >= 0.5f) ? 1 : 0;     lastCmdMsg = String("JSSRC ") + jsSrc; }
  else if (key == "jsgs")  { jsGs = (v < 0) ? -1.0f : 1.0f;   lastCmdMsg = String("JSGS ") + jsGs; }
  else if (key == "jsk")   { jsK = constrain(v, 0.4f, 2.5f);       lastCmdMsg = String("JSK ") + jsK; }
  else if (key == "jsv")   { jsCruiseV = constrain(v, 0.3f, 2.5f); lastCmdMsg = String("JSV ") + jsCruiseV; }
  // ★9.60k jsw=1：屏幕大字常显自转航向（0~359°，200ms 刷新）——不开转也能看，
  //   【用手拨动机身数字应连续跟变】= 验证陀螺投影链路；jsw=0 关掉并回表情页。
  else if (key == "jsw")   {
    jswShow = (v >= 0.5f) ? 1 : 0;
    if (jswShow) { jsYawShowTick(); }
    else if (eyeViewV == EYE_VIEW_WORD) eyesViewSet(EYE_VIEW_EYES);
    lastCmdMsg = String("JWSHOW ") + jswShow;
  }
  // ★9.59 已删：hpk=/hkd= 锚点弹簧随旁路一并移除（速度环 PI 就是锁位环）
  // ★庆祝1 的偏航标定系数：转不够一圈就调大，转超了就调小（一次标定长期有效）
  else if (key == "yawk") { yaw_k = constrain(v, 1.0f, 60.0f); }
  // ★起身冲刺时长 (ms)：满压向后退多久。太小顶不起来，太大容易过冲（后面靠 PD 刹车）。
  else if (key == "upms") { up_ms = constrain(v, 20.0f, 600.0f); }
  // ★起身压腿【最长等待】(ms)：正常"舵机压到 upang"就开冲，这里只是卡住时的兜底。
  else if (key == "upleg") { up_leg_ms = constrain(v, 20.0f, 500.0f); }
  // ★起身【抬腿时长】(ms)：冲刺跑完后把腿抬回 0° 的时间。**默认 0 = 不抬腿**（腿一直压到交班）。
  //   ★这段电机仍满压 —— 抬腿是撤支点，不是撤力。想试"撤支点"就发 uprel=50。
  else if (key == "uprel") { up_rel_ms = constrain(v, 0.0f, 300.0f); }
  // ★起身【压腿角】(度，负值)：起立时腿从 0° 压到这里再向后退。
  //   ★2026-12-04：深限幅已删，upang 和 smin 走同一道软限幅 —— 写比 smin 更深的会被静默夹到 smin。
  //     所以"要压更深"请改 smin（或直接 upfull=1 压到 smin），不要再指望 upang 突破行程。
  else if (key == "upang") { up_angle = constrain(v, -12.0f, 0.0f); }
  // ★★2026-12-04 舵机行程（度，网页"舵机行程"那一块直接调，不用再改代码重烧）：
  //   smin=   收缩极限（腿压到最低）。默认 −7.2 = 机械极限；调大 = 行程变短。
  //   smax=   伸展极限（腿伸到最高）。默认 +19.8 = 机械极限；调小 = 行程变短。
  //   smid=   中位偏移：正 = 整机抬高一点，负 = 压低。整机"站得高一点/矮一点"改这个。
  //   upfull= 1 = 起立时压到 smin（走到最下位置再后退撑起来）；0 = 仍用 upang。
  //   ★超范围的值会被夹住；但夹完仍可能顶到机械限位 —— 最后还有 SERVO_US_HARD_* 兜底。
  //   ★smin/smax 只能【收窄】到机械极限以内（SVO_EXT_MIN/MAX_DEG），调宽会被静默夹回。
  else if (key == "smin") { svo_ext_min = constrain(v, SVO_EXT_MIN_DEG, 0.0f); }
  else if (key == "smax") { svo_ext_max = constrain(v, 0.0f, SVO_EXT_MAX_DEG); }
  else if (key == "smid") { svo_ext_mid = constrain(v, -10.0f, 10.0f); }
  // ★2026-12-04 表情包：0=经典大虹膜 1=Q版卡通 2=戴眼镜（切换后眼睛任务会整屏重画一次）
  else if (key == "pack") { eyePack = (uint8_t)constrain((int)lroundf(v), 0, 2); }
  else if (key == "upfull") { up_full = (v > 0.5f); }
  // ★庆祝1 原地旋转压差 (V)：大了转得快但会把车甩翻（实测 1.4V 必摔），默认 0.70 起步。
  else if (key == "cyaw") { cel_yaw = constrain(v, 0.10f, 2.00f); }
  // ★起身姿态锁的方向：+1 = 后仰对应 A-mid>0（实测 A≈+28.6）。反了发 upg=-1。
  else if (key == "upg")  { up_gate_sign = (v < 0) ? -1.0f : 1.0f; }
  else if (key == "spin")  { spinV = v; spinUntil = millis() + 700; }
  else if (key == "vtest") {
    // ★台架语音测试开关：vtest=1 强制开麦（不需要真的"倒下"）。
    //   ★生效条件 running==0（电机停用）→ 没接电机时先发 `stop` 再发 `vtest=1`。
    //     接上电机后 running=1，这一项自动失效，平衡时绝不会误开麦克风。
    bool on = (v > 0.5f);
    if (on && running) {
      // ★★2026-12-03：不再拒绝，改成【自动停机后开麦】。
      //   理由：vtest=1 是人工显式命令，用户就是要"上台架测语音"；
      //   拒绝只会让人卡在"到底还差哪一步"（实战里用户为此卡了一整轮）。
      //   安全性不变：running=0 → 电机不出力，台架语音只在停机/卧倒状态工作。
      running = false;
      remoteReset(); speedReset();
      Serial.println(F(">> vtest=1: 已自动执行 stop（电机卸力）→ 台架模式准备开麦"));
      Serial.println(F("   ★若机器人此刻站着，它会直接倒 —— 这是台架测试，请手扶或放平。"));
    }
    {
      asrBench = on;
      lastCmdMsg = asrBench ? "voice bench ON" : "voice bench OFF";
      Serial.printf(">> voice bench %s (running=%d)\n", asrBench ? "ON" : "OFF", running ? 1 : 0);
    }
  }
  // ★★页面模式开关（2026-12-21）：vmode=1 语音模式（摇杆无效）/ vmode=0 遥控模式（麦克风关）
  else if (key == "vmode") {
    voiceMode = (v > 0.5f);
    requestSave();
    lastCmdMsg = voiceMode ? "MODE: VOICE" : "MODE: CTRL";
    Serial.printf(">> mode = %s\n", voiceMode ? "VOICE (joystick disabled)" : "CTRL (mic off)");
  }
  // ★★平衡中语音开关（2026-12-21）：vb=1 站立平衡时也开麦（仍需喊"小派小派"）。
  //   与 vtest（台架）互不相干：vb 管"平衡中"，vtest 管"没电机时验证链路"。
  else if (key == "vb") {
    voiceWhileRun = (v > 0.5f);
    requestSave();
    lastCmdMsg = voiceWhileRun ? "voice-run ON" : "voice-run OFF";
    Serial.printf(">> voice while balancing: %s (存 NVS)\n", voiceWhileRun ? "ON" : "OFF");
  }
  // ★★语音行程指令（2026-12-21）：go=<cm>（正=前进/负=后退） turn=<deg>（正=左/负=右）
  else if (key == "go") {
    const float cm = constrain(v, -300.0f, 300.0f);
    if (fabsf(cm) < 2.0f)         Serial.println(F(">> go: |cm| >= 2"));
    else if (!running)            Serial.println(F(">> go: need running (balance on) first"));
    else if (autoDrv || autoTurn || actId != ACT_NONE)
                                  Serial.println(F(">> go: another routine/action is running"));
    else if (fell) {
      // ★卧倒中收到行程：挂起 + 先起立，站稳后接棒执行（见 pendGoCm 的接棒块）
      pendGoCm = cm; pendTurnDeg = 0.0f; pendT0 = millis();
      uint8_t why = actGate(ACT_STANDUP);
      if (why == 0) {
        actStart(ACT_STANDUP);
        Serial.printf(">> GO %.1fcm 挂起：卧倒中 → 先起立，站稳后自动执行\n", cm);
      } else {
        pendGoCm = 0.0f;
        Serial.printf(">> go REJECT: 卧倒且起立被拒(%s)\n", actGateMsg(why));
      }
    }
    else {
      autoDrv = true; autoDrvDir = (cm > 0) ? 1.0f : -1.0f;
      autoDrvTgtRad = fabsf(cm) / 100.0f / WHEEL_R_M;
      autoDrvAcc = 0.0f; autoDrvAccCmd = 0.0f; odoCalDone = false; odoFlip = false; autoDrvT0 = millis();
      Serial.printf(">> GO %.1fcm (%.2frad) dir=%+.0f\n", cm, (double)autoDrvTgtRad, (double)autoDrvDir);
      lastCmdMsg = String("GO ") + cm + "cm";
    }
  }
  else if (key == "turn") {
    const float deg = constrain(v, -1080.0f, 1080.0f);
    if (fabsf(deg) < 5.0f)        Serial.println(F(">> turn: |deg| >= 5"));
    else if (!running)            Serial.println(F(">> turn: need running (balance on) first"));
    else if (autoDrv || autoTurn || actId != ACT_NONE)
                                  Serial.println(F(">> turn: another routine/action is running"));
    else if (fell) {
      // ★卧倒中收到转身：同 go= 的挂起-起立-接棒
      pendTurnDeg = deg; pendGoCm = 0.0f; pendT0 = millis();
      uint8_t why = actGate(ACT_STANDUP);
      if (why == 0) {
        actStart(ACT_STANDUP);
        Serial.printf(">> TURN %+.0fdeg 挂起：卧倒中 → 先起立，站稳后自动执行\n", deg);
      } else {
        pendTurnDeg = 0.0f;
        Serial.printf(">> turn REJECT: 卧倒且起立被拒(%s)\n", actGateMsg(why));
      }
    }
    else {
      autoTurn = true; autoTurnTgt = fabsf(deg);
      autoTurnYaw = turnCmdSign * ((deg > 0) ? 1.0f : -1.0f) * yaw_max * 0.85f;
      autoTurnHdg0 = hdg; autoTurnT0 = millis();
      Serial.printf(">> TURN %+.0fdeg (cmd_yaw %+.2f)\n", (double)deg, (double)autoTurnYaw);
      lastCmdMsg = String("TURN ") + deg + "deg";
    }
  }
  else if (key == "tdir") { turnCmdSign = (v < 0) ? -1.0f : 1.0f;
    Serial.printf(">> turn cmd sign=%+.0f（左转发正数；实际方向反了就 tdir=-1）\n", (double)turnCmdSign); }
  else if (key == "tsc")  { turnEstScale = constrain(v, 0.5f, 4.0f); requestSave();
    Serial.printf(">> turn est scale=%.2f（转多了调小/转少了调大；NVS 已存）\n", (double)turnEstScale); }
  // ★skate=1/0 显式开关（网关序列编排用）：和 `skate` toggle 语义一致但不需要知道当前状态
  else if (key == "skate") {
    const bool on = (v > 0.5f);
    if (on == skate_on) { /* 状态没变，不动 */ }
    else if (on && !running)            lastCmdMsg = "REJECT skate=1: STOPPED";
    else if (on && !balancedNow())      lastCmdMsg = "REJECT skate=1: NOT BALANCED";
    else {
      skate_on = on;
      if (on) { skate_ph = 0.0f; skate_env = 0.0f; }
      lastCmdMsg = on ? "skate ON" : "skate OFF";
    }
    Serial.printf(">> %s\n", lastCmdMsg.c_str());
  }
  else if (key == "liev")  { lieSpinV = constrain(v, -volt_limit, volt_limit); }  // 卧倒脉冲电压 (V，负=向后倒/正=向前倒)
  else if (key == "afmt")  {
    // ★运行时切换语音声道格式：0=MONO(每帧2字节) / 1=STEREO(每帧4字节，和"能出声的独立测试"同款)
    //   不落 NVS：这是现场排障用的开关，重启回默认。
    int f = (v > 0.5f) ? ASR_FMT_STEREO : ASR_FMT_MONO;
    if (f != asrFmt) { asrFmt = f; asrApplyFmt(); }
    else Serial.printf(">> ASR fmt already %s\n", (asrFmt == ASR_FMT_STEREO) ? "STEREO" : "MONO");
  }
  // ★★2026-12-04 语音换表情：`face=0..6` 强制表情，8 秒后自动交还状态机。
  //   0闭眼 1平静 2专注 3笑 4兴奋 5困 6晕（语音"笑一个/生气/难过"由网关翻成 face=N）。
  //   ★必须限时：语音说"笑一个"若锁住不放，机器人后面摔了/忙了眼睛还是一张笑脸。
  //   ★不写 NVS：表情是瞬时状态，重启回 eyeForceMood=-1 跟随机器人。
  else if (key == "face") {
    eyeForceMood  = (v < 0) ? -1 : (int8_t)constrain(v, 0.0f, 6.0f);
    eyeForceUntil = (eyeForceMood < 0) ? 0 : (millis() + EYE_FACE_HOLD_MS);
    // ★transient：表情是瞬时情绪，不是参数 —— 绝不能因为"笑一个"就往 flash 里写一次 NVS
    //   （网页按钮连点十下 = 十次擦写；下面统一 return，跳过 saveParams）
    transient = true;
    // ★★给网页回显：handleSet 会把 lastCmdMsg 原样回给浏览器，所以手机上点「笑一个」
    //   就能看到"face=3"这行字 —— 这是**固件侧**的确认，不用连串口也能判断命令到没到板子。
    //   ★transient 分支在 saveParams 之前就 return 了，所以这里必须自己写 lastCmdMsg。
    lastCmdMsg = String("face=") + (int)eyeForceMood + " 已生效 8s";
    Serial.printf(">> FACE: 强制表情 %d，%lums 后交还状态机\n",
                  (int)eyeForceMood, (unsigned long)EYE_FACE_HOLD_MS);
  }
  // ★★2026-12-22 语音高度调节：常态伸展偏移（度，正=抬高），叠加在 sL/sR 上。
  //   "高一点"→ sgo=+3（步进）；"升到最高"→ sgt=10（绝对）；"降到最低"→ sgt=0。
  //   ★瞬时状态不落 NVS（transient）：重启回 0 = 中位姿态，跟 face= 同一个道理。
  else if (key == "sgo") {
    svoHgtOff = constrain(svoHgtOff + v, 0.0f, 10.0f);
    transient = true;
    lastCmdMsg = String("HGT off=") + String(svoHgtOff, 1) + "deg";
    Serial.printf(">> HGT: 常态伸展偏移 = %+.1f deg (步进 %+.1f)\n", svoHgtOff, v);
  }
  else if (key == "sgt") {
    svoHgtOff = constrain(v, 0.0f, 10.0f);
    transient = true;
    lastCmdMsg = String("HGT off=") + String(svoHgtOff, 1) + "deg";
    Serial.printf(">> HGT: 常态伸展偏移 = %+.1f deg (绝对)\n", svoHgtOff);
  }
  // ★强制表情（只用于调试/拍照）：emood=0..6 固定，emood=-1 交回"跟随机器人状态"。
  //   和 face= 的唯一区别是 **不过期**（eyeForceUntil=0），调试时想一直盯着某个表情用这个。
  //   ★2026-11-05 修：以前 eyeForceMood 只声明没人读，这条命令是死的；现在 eyes.h
  //     统一走 eyesEffMood()，emood=1 能立刻把眼睛强制成睁开的平静表情（排障用）。
  else if (key == "emood") {
    eyeForceMood  = (v < 0) ? -1 : (int8_t)constrain(v, 0.0f, 6.0f);
    eyeForceUntil = 0;                      // 调试命令：锁住不过期
    transient = true;                       // 同上：调试量不进 NVS
  }
  // ★屏幕自检（★排障第一命令）：全屏刷纯色 4 秒后自动恢复，不用重启。
  //   scr=0红 1绿 2蓝 3白 4黑。屏变色 = SPI/接线/init 全通（问题在眼睛渲染）；
  //   屏不变色 = 硬件/供电/背光问题（跟眼睛代码一点关系都没有）。
  //   ★这里【既不 delay 也不碰 SPI】：handleSerial 跑在 core1 的 400Hz 控制环里，
  //     delay 4 秒必摔；而眼睛渲染在 core0，两个核同时发 SPI 事务会互相踩。
  //     现在只递一个 volatile 票，刷屏/保持/恢复全部由 core0 的 eyesTask 执行。
  else if (key == "scr")   { eyesSelftest((uint8_t)constrain(v, 0.0f, 4.0f)); transient = true; }
  else if (key == "psign") {
    // ★翻 psign 会把 theta 整体取反 → 目标角 mid_angle 必须跟着取反，
    //   否则平衡点会跑到反方向去（表现为"翻完 psign 之后彻底站不住了"）。
    if ((v < 0) != (psign < 0)) mid_angle = -mid_angle;
    psign = (v < 0) ? -1.0f : 1.0f;
  }
  else if (key == "baud") {
    uint32_t nb = (uint32_t)v;
    if (nb == 115200UL || nb == 460800UL || nb == 921600UL) {
      Serial.end();
      Serial.begin(nb);
      Serial.printf(">> baud = %lu\n", (unsigned long)nb);
    } else {
      Serial.println(F(">> baud must be 115200 / 460800 / 921600"));
    }
  }
  else {
    // ★★2026-12-04 晚：原来只打印，网页那边永远看到 "OK" —— 分不清"命令生效了"和
    //   "固件根本不认识这个参数"（旧固件收到 face=3 就是这种静默失败）。
    //   现在把失败原因写进 lastCmdMsg，handleSet 会原样回给浏览器。
    lastCmdMsg = String("!! unknown param: ") + key;
    Serial.println(F("!! unknown param"));
    return;
  }

  // ★vlim / bv 改完必须同步到 SimpleFOC 的 driver/motor（并自动算有效限幅），否则库里钳位还是旧值
  if (key == "vlim" || key == "bv") applyVoltLimit();

  if (transient) return;          // ★改了就跑，绝不碰 flash
  // ★★2026-12-04【这条原来是 saveParams()，是"切表情包把机器人放倒"的元凶】
  //   参数通道（`pack=` / `kp=` / `mid=` …）跑在 core1 的 400Hz 平衡环里，
  //   而 saveParams() 要写 44 个键、擦一页 flash = 几十~上百毫秒 → 直立环停摆 → 当场摔倒。
  //   现在只递票，落盘交给 core0 的 saveTask（见 requestSave 的注释）。
  requestSave();
  Serial.printf(">> %s = %.4f  (saved to NVS)\n", key.c_str(), v);
  // ★符号类命令回显全部符号 + 有效方向，避免"发了但看不出变没变"
  if (key == "sign" || key == "psign" || key == "s1" || key == "s2") {
    Serial.printf(">> NOW: sign=%+.0f s1=%+.0f s2=%+.0f psign=%+.0f  EFFECTIVE(balance)=%+.0f  mid=%+.2f\n",
                  sign_all, sign1, sign2, psign, sign_all * psign, mid_angle);
  }
}

// ★有效限幅 = min(用户意图, 总线电压-0.5)。bus 一掉，命令范围自动缩进总线可给范围内，
//   消除"命令超出总线→FOC 非线性→发抖"的根因（低于 7.4V 发抖即此）。
float calcVoltLimit() { return fmaxf(1.0f, fminf(vlim_user, bus_volt - 0.5f)); }

// ★电池电压 ADC 采样（200ms 一次，多次平均抗噪声）。业务逻辑放这里，控制环只管用结果。
//   ★只在 bv_auto=true 时覆盖 bus_volt；用户发过 bv= 后 bv_auto=false，采样只读电量不再改总线电压。
//   ★用 analogReadMilliVolts（core 3.x 自带 eFuse 校准），比 analogRead 原始值准。
void sampleBatteryVolt() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < VBAT_SAMPLE_MS) return;
  last = now;

  const int N = 8;
  uint32_t acc = 0;
  for (int i = 0; i < N; i++) {
    acc += analogReadMilliVolts(VBAT_PIN);
    delayMicroseconds(100);
  }
  float adc_v = (float)acc / N / 1000.0f;          // 分压中点电压 (V)
  float vbat  = adc_v * VBAT_DIV_K;                // 还原电池总电压

  // 合理性钳位：2S 电池合理范围 6.0~9.0V；超出说明分压接错/没接/读数异常 → 丢弃
  if (vbat < 6.0f || vbat > 9.0f) return;

  // ★★2026-12-04：**电量显示必须滤波**（用户："测电压的滤波一下再显示，一直跳变很大"）。
  //   跳变有三个来源，都得治：
  //     ① 量化：2S 电池 VBAT_EMPTY..FULL 只跨 1.0V 对应 100% → **1% ≈ 10mV**；
  //     ② ADC 噪声：8 次平均后仍有 ±20mV ≈ ±2%；
  //     ③ 负载压降（最大头）：喇叭一响电流 ~1A，内阻 100mΩ 就是 100mV ≈ **10%** 的假跳变。
  //   两手一起上：
  //     · 一阶低通 τ≈1.6s（把 ① ② 压平）
  //     · **油量表特性**：往上涨立刻跟（省电/卸载恢复），往下降每 2 秒最多 1%
  //       —— 负载压降是"瞬时塌"，不是真掉电，不该让数字跟着跳。
  //   ★只滤【显示/电量】这条支路；bus_volt 保持单次实测值：
  //     它喂 volt_limit 给 FOC 限幅，含义是"现在给不出更多电压了"，滤波反而会让限幅滞后。
  static float    vbatLp    = 0.0f;
  static uint32_t pctStepMs = 0;
  if (vbatLp < 1.0f) vbatLp = vbat;                            // 首帧直接赋值（别从 0 慢慢爬）
  else               vbatLp += (vbat - vbatLp) * 0.12f;

  int pct = (int)lroundf((vbatLp - VBAT_EMPTY) / (VBAT_FULL - VBAT_EMPTY) * 100.0f);
  pct = constrain(pct, 0, 100);
  if (batt_pct < 0 || pct >= batt_pct) { batt_pct = pct; pctStepMs = now; }
  else if (now - pctStepMs >= 2000u)   { batt_pct = batt_pct - 1; pctStepMs = now; }

  if (bv_auto) {
    bus_volt = vbat;
    applyVoltLimit();                              // ★bus_volt 变了要同步 FOC 限幅
  }
}

// ★把限幅同步到 SimpleFOC 的 driver/motor。
//   BUG 修复记录：driver/motor 的 voltage_limit 只在 setup 里赋值过一次，
//   所以运行时发 vlim= 只改了全局变量，库里的钳位仍是旧值 → 命令"看起来生效"其实没生效。
//   库内部 initFOC() 会做 `if(voltage_limit > driver->voltage_limit) voltage_limit = driver->voltage_limit`，
//   所以 driver 和 motor 两边都要改。
void applyVoltLimit() {
  volt_limit = calcVoltLimit();
  driver1.voltage_limit = volt_limit;
  driver2.voltage_limit = volt_limit;
  motor1.voltage_limit = volt_limit;
  motor2.voltage_limit = volt_limit;
  motor1.updateVoltageLimit(volt_limit);
  motor2.updateVoltageLimit(volt_limit);
}

// ===================== WiFi 摇杆遥控 + 网页调试（core 0 任务，不阻塞控制环）=====================
void handleRoot() {
  // ★同 handleCtrl：这一页有 21KB（CSS+JS 都内嵌），响应头 + 响应体是两次 write，
  //   Nagle 会让第二次等第一次的 ACK → 白等一个 RTT（软 AP 下 30~80ms）。
  server.client().setNoDelay(true);
  // ★★禁用手机端页面缓存：HTML 是编译进固件的，改完重刷后手机若用缓存旧页会加载旧版页面。
  //   强制每次重新拉取，避免用户"刷新页面才生效"的错觉。
  server.sendHeader("Cache-Control", "no-store, max-age=0");

  // ★2026-12-04 改零拷贝分块：旧版要三份 21KB（PAGE_PAD 拷贝 → replace 结果 → _prepareHeader
  //   拼接，峰值 60KB 连续堆），开麦时分配不出 → WebServer 静默返回空 → 手机"连上了但一个字不回"。
  //   分块每块只额外占 19 字节（chunk 头），与页面大小无关。
  static const char PH[] = "__ROBOT_IP__";
  const char* p = strstr(PAGE_PAD, PH);
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);      // → Transfer-Encoding: chunked
  server.send(200, "text/html", "");
  // ★★sendContent(buf,0) 不是"发空块"，而是【发结束块 + 把 _chunked 置 false】（WebServer.cpp:754）：
  //   一旦发出，后面所有块全被丢弃。所以中间任一段长度为 0 必须跳过，不能照发。
  if (p) {
    const size_t lead = (size_t)(p - PAGE_PAD);       // 占位符之前的 HTML
    String ip = WiFi.localIP().toString();            // 地址是 DHCP 分的、经常变，直接写进页面
    const char* tail = p + strlen(PH);
    if (lead)            server.sendContent(PAGE_PAD, lead);
    if (ip.length())     server.sendContent(ip.c_str(), ip.length());
    if (*tail)           server.sendContent(tail, strlen(tail));
  } else {
    server.sendContent(PAGE_PAD, strlen(PAGE_PAD));
  }
  server.sendContent("", 0);                            // 结束块（"0\r\n\r\n"）
  if (ESP.getFreeHeap() < 45000)
    Serial.printf(">> WEB root served, heap=%u (偏低但已分块，不影响)\n",
                  (unsigned)ESP.getFreeHeap());
}

// ★不再维护"参数名清单"：直接遍历 POST 里的全部字段交给 execCommand。
//   原来是 KEYS[] / 网页 JS 数组 / 循环长度三处必须同步，加一个参数必踩坑；
//   现在加参数只需要 ① 网页加一行 input ② execCommand 里加一个分支。
void handleSet() {
  lastCmdMsg = "";
  for (int i = 0; i < server.args(); i++) {
    String k = server.argName(i), v = server.arg(i);
    if (!v.length()) continue;
    execCommand(k == "cmd" ? v : k + "=" + v);
  }
  // ★把动作被拒绝的原因带回浏览器（否则点了按钮没反应，看不出是"锁"还是"没收到"）
  server.send(200, "text/plain", lastCmdMsg.length() ? lastCmdMsg : "OK");
}

// ★摇杆指令入口：vx/yaw 归一化 [-1,1]，固件再乘 v_max / yaw_max（带方向符号）。
//   收到即更新 cmd_ms；控制环侧若 millis()-cmd_ms > CMD_TIMEOUT 自动归零（松手/断连都停）。
// ★★遥测串（挂 /ctrl 回包，见摇杆页里那段说明）。70 字节左右，12.5Hz。
//   ★为什么用 String 逐段拼而不是 snprintf("%f")：ESP32 某些配置下 printf 的 %f 会打空，
//     而 String(float, n) 走的是 dtostrf 的等价路径，稳定。这个函数在关键路径上，
//     **宁可慢一点也不要打出空值**（空值会让人误判成"车没动"）。
static String telemetry() {
  String t;
  t.reserve(96);
  t += "A"; t += String(theta, 2);
  t += " S"; t += String(wheel_speed, 2);
  t += " T"; t += String(tilt_offset, 2);
  t += " U"; t += String(U, 2);
  // ★2026-12-21：原 "P"（posDist 位置环累计位移）已随位置环删除。
  //   ★不要往这里加新字段：前端按字母解析，多余字段可能打乱解析（要加就同步改前端）。
  // ★★2026-11-03 加 5 个状态位；2026-11-26 第 6 位语音；2026-12-03 第 7 位台架语音；
  //   2026-12-21 第 8 位语音/遥控模式
  //   F 后面 8 个字符：b=可庆祝 u=可起立 s=滑冰中 r=运行中 a=动作中 v=语音中 t=台架语音 m=语音模式
  //   ★2026-12-18（README 9.44）：bal 判据统一走 balancedNow()，和 st、/params 一份实现。
  {
    float d   = theta - mid_angle, sd = d * up_gate_sign;
    const bool balOk = balancedNow();
    const bool upOk  = (actId == ACT_NONE && running && sd >= UP_GATE_MIN && sd <= UP_GATE_MAX
                  && fabsf(gyro_dps) <= UP_GATE_RATE);
    char fb[12];
    fb[0] = ' '; fb[1] = 'F';
    fb[2] = balOk     ? '1' : '0';
    fb[3] = upOk      ? '1' : '0';
    fb[4] = skate_on  ? '1' : '0';
    fb[5] = running   ? '1' : '0';
    fb[6] = (actId != ACT_NONE) ? '1' : '0';
    fb[7] = asrActive ? '1' : '0';
    fb[8] = asrBench  ? '1' : '0';
    fb[9] = voiceMode ? '1' : '0';
    fb[10] = 0;
    t += fb;
  }
  // ★★遥测串到此为止：A/S/T/U/O/P + 7 个状态位，共约 74 字节、12.5Hz，足够手机实时显示与平衡判读。
  return t;
}

void handleCtrl() {
  // ★★TCP_NODELAY：ESP32 的 WiFiClient 默认开着 Nagle 算法。
  //   Nagle 的规则是"有未确认的小包时，后来的小包先攒着"。而一次 HTTP 响应是
  //   【响应头】+【响应体】两次 write → 第二次要等第一次的 ACK 回来才发 → 白等
  //   最多一个 RTT（软 AP 下 30~80ms）。遥控要的就是这几十毫秒。
  //   ★这一行是整个遥控链路上性价比最高的改动：socket 层一开，后面全都受益。
  server.client().setNoDelay(true);
  float vx = 0.0f, yaw = 0.0f;
  if (server.hasArg("vx"))  vx  = server.arg("vx").toFloat();
  if (server.hasArg("yaw")) yaw = server.arg("yaw").toFloat();
  vx = constrain(vx, -1.0f, 1.0f);
  // ★后退限速：2026-12-21 用户口径改到 2/3（原 55%）。只压后退，前进保持满量程。
  if (vx < 0.0f) vx *= VX_REV_SCALE;
  // ★★2026-12-21 语音/遥控模式（用户口径）：语音对话 + 遥控同时跑会挤卡 WiFi 链路
  //   （音频上行 50 包/s + TTS 下行 + 25Hz /ctrl HTTP 三路抢同一张网卡）。
  //   语音模式：**摇杆输入直接忽略**（遥测照常回包，页面不僵死）；遥控模式：正常。
  //   切换由页面"模式"按钮发 vmode=，两种模式都与平衡无关（平衡逻辑不看这个位）。
  if (voiceMode) {
    cmd_vx  = 0.0f;
    cmd_yaw = 0.0f;
  } else {
    cmd_vx  = vx  * v_max   * VX_SIGN;
    cmd_yaw = constrain(yaw, -1.0f, 1.0f) * yaw_max * YAW_SIGN;
    cmd_ms  = millis();
  }
  // ★回包：**带遥测**（约 70 字节），见 telemetry() 上面的说明。
  //   旧版这里只回 "OK"（2 字节），理由写在下面，但那条理由针对的是 1.2KB 的 JSON：
  //   "别把状态塞进 /ctrl 省一次请求" —— 25Hz × 1.2KB = 30KB/s，会拖慢控制包排队。
  //   现在塞的是 70 字节：12.5Hz × 70B = 0.9KB/s，**比 JSON 小 33 倍**，
  //   换来的是"拔掉串口线也能在手机上看实时数据"——这是排障的唯一可行通道
  //   （插上线本身就等于给机器人加了一个外加约束，1Hz 振荡测不到）。
  server.send(200, "text/plain", telemetry());
}

void handleParams() {
  server.client().setNoDelay(true);   // ★同 handleCtrl：这串 JSON 也是"头+体"两次 write，Nagle 会白等一个 RTT
  float err = theta - (mid_angle + tilt_offset);
  String j = "{";
  // ★预分配：这串 JSON 现在约 1050~1150 字符（67 个键，hgt/hg/kdf 删掉后少了 3 个），
  //   靠 += 一段段长会把堆反复 realloc
  //   （网页 2Hz 轮询，长时间跑会碎成渣）。reserve 一次到位，之后 append 全在已分配的缓冲里。
  //   ★加字段时记得同步放大这个数：超了就开始 realloc，core0 一抖，遥控就"卡一下"。
  j.reserve(1600);
  j += "\"kp\":" + String(kp_bal,4) + ",\"kd\":" + String(kd_bal,4) + ",\"kps\":" + String(kp_spd,4) + ",\"kis\":" + String(ki_spd,4) + ",\"kds\":" + String(kds_spd,4) + ",\"ffg\":" + String(ff_gain,2) + ",";
  j += "\"mid\":" + String(mid_angle,3) + ",\"vlim\":" + String(vlim_user,2) + ",\"bv\":" + String(bus_volt,2) + ",\"vlim_eff\":" + String(volt_limit,2) + ",";
  // ★电量百分比（2026-11-19）：网页顶栏显示。bv_auto=1 表示电压是 ADC 实时采样
  j += "\"pct\":" + String(batt_pct) + ",\"bvauto\":" + String(bv_auto ? "true" : "false") + ",";
  // ★语音状态（2026-11-26）：true = 卧倒中 I2S/UDP 已开，PC 可直接对话
  j += "\"voice\":" + String(asrActive ? "true" : "false") + ",\"asrpc\":\"" + asrPcIp.toString() + "\",";
  // ★★网络信息（2026-12-03 STA 模式）：地址由路由器分配、经常变，
  //   电脑端 `改网络.py` 用它确认"找到的机器人是哪一台、连的是哪个 WiFi"。
  j += "\"ip\":\"" + WiFi.localIP().toString() + "\",\"ssid\":\"" + wifiSsid + "\",\"sta\":" +
       String(wifiStaOk ? "true" : "false") + ",";
  j += "\"sign\":" + String((int)sign_all) + ",\"s1\":" + String((int)sign1) + ",\"s2\":" + String((int)sign2) + ",\"psign\":" + String((int)psign) + ",";
  j += "\"bl\":" + String(balL,3) + ",\"br\":" + String(balR,3) + ",";
  j += "\"vmax\":" + String(v_max,1) + ",\"ymax\":" + String(yaw_max,2) + ",\"tmax\":" + String(max_tilt,1) + ",";
  j += "\"ftilt\":" + String(fall_tilt,0) + ",";
  j += "\"svo1\":" + String(svoTgt[0],0) + ",\"svo2\":" + String(svoTgt[1],0) + ",";
  j += "\"svo1c\":" + String(svoCur[0],0) + ",\"svo2c\":" + String(svoCur[1],0) + ",";
  // ★滑冰：skate=开关状态（网页按钮据此高亮），skamp/skhz=幅度/频率
  j += "\"skate\":" + String(skate_on ? "true" : "false") + ",\"skamp\":" + String(skate_amp,1) + ",\"skhz\":" + String(skate_hz,2) + ",";
  // ★转向压弯（开环）：sv = 归一化打舵量，sext/scon = 满舵时的伸/收角度
  j += "\"sv\":" + String(sv_dbg,2) + ",\"sext\":" + String(steer_ext,1) + ",\"scon\":" + String(steer_con,1) + ",";
  j += "\"vmax\":" + String(v_max,1) + ",\"ymax\":" + String(yaw_max,2) + ",\"tmax\":" + String(max_tilt,1) + ",";
  // ★字段名用 hdt（heading target），不能用 hdg —— 两个键会撞名，后者覆盖前者
  j += "\"hdg\":" + String(hdg,1) + ",\"hdt\":" + String(hdg_tgt,1) + ",\"ycor\":" + String(yaw_corr,3) + ",\"kyaw\":" + String(kyaw,3) + ",\"yhold\":" + String(yaw_hold_ms,0) + ",";
  j += "\"ssg\":" + String((int)ssg_sign) + ",\"updir\":" + String((int)up_dir) + ",";
  j += "\"upms\":" + String(up_ms,0) + ",\"upleg\":" + String(up_leg_ms,0) + ",\"uprel\":" + String(up_rel_ms,0) + ",";
  j += "\"upang\":" + String(up_angle,1) + ","
       "\"smin\":"  + String(svo_ext_min,2) + ",\"smax\":" + String(svo_ext_max,2) + ","
       "\"smid\":"  + String(svo_ext_mid,2) + ",\"upfull\":" + String(up_full ? 1 : 0)
       + ",\"pack\":" + String(eyePack) + ","
       "\"cyaw\":" + String(cel_yaw,2) + ",\"yawk\":" + String(yaw_k,1) + ",";
  // ★左右腿高度微调（st1/st2）：网页只读回显，改值走串口或 /set 的 st1= / st2=
  j += "\"st1\":" + String(svo_trim[0],2) + ",\"st2\":" + String(svo_trim[1],2) + ",";
  j += "\"act\":" + String(actId) + ",";
  // ★动作准入锁状态（网页据此禁用按钮 + 显示原因）；bal 判据统一走 balancedNow()（README 9.44）
  {
    float d = theta - mid_angle, sd = d * up_gate_sign;
    const bool balOk = balancedNow();
    const bool upOk  = (actId == ACT_NONE && running && sd >= UP_GATE_MIN && sd <= UP_GATE_MAX
                  && fabsf(gyro_dps) <= UP_GATE_RATE);
    j += "\"dg\":" + String(d,1) + ",\"upg\":" + String((int)up_gate_sign) + ",";
    j += "\"bal\":" + String(balOk ? "true" : "false") + ",\"upok\":" + String(upOk ? "true" : "false") + ",";
  }
  j += "\"running\":" + String(running?"true":"false") + ",\"fell\":" + String(fell?"true":"false") + ",";
  j += "\"A\":" + String(theta,2) + ",\"G\":" + String(gyro_dps,2) + ",\"Spd\":" + String(wheel_speed,3) + ",";
  j += "\"L\":" + String(spdL,3) + ",\"R\":" + String(spdR,3) + ",\"U\":" + String(U,3) + ",\"Err\":" + String(err,2) + ",\"Hz\":" + String(loopHz,0);
  // ★遥控诊断（WiFi 卡顿排查）：cmdD=超时误触发累计次数（看增量）、cmdA=当前是否在线、cmdS=静默毫秒数。
  //   网页端不强制消费这三个字段，只给抓包/手看用。
  j += ",\"cmdD\":" + String((unsigned long)cmdDropCnt) + ",\"cmdA\":" + String(((millis() - cmd_ms) < CMD_TIMEOUT) ? 1 : 0)
     + ",\"cmdS\":" + String((unsigned long)(millis() - cmd_ms)) + ",\"cmdT\":" + String(CMD_TIMEOUT)
     + ",\"gmx\":" + String((unsigned long)gapMax);
  j += "}";
  server.send(200, "application/json", j);
}

// ---- 改网络：网页/脚本改完存 NVS，然后重启生效 ----
void handleWifi() {
  server.client().setNoDelay(true);
  String ssid = server.hasArg("ssid") ? server.arg("ssid") : String("");
  String pass = server.hasArg("pass") ? server.arg("pass") : String("");
  ssid.trim(); pass.trim();
  if (ssid.length() == 0) {
    server.send(400, "text/plain", "missing ssid");
    return;
  }
  prefs.begin("balance", false);
  prefs.putString("wssid", ssid);
  prefs.putString("wpass", pass);
  prefs.end();
  server.send(200, "text/plain", "OK: wifi saved, rebooting...");
  Serial.printf(">> WiFi saved via HTTP: %s / %s -> reboot\n", ssid.c_str(), pass.c_str());
  delay(300);            // ★先把 HTTP 回包发出去再重启，否则浏览器只看到"连接被重置"
  ESP.restart();
}

void wifiTask(void* pv) {
  server.on("/",        HTTP_GET,  handleRoot);
  server.on("/set",     HTTP_POST, handleSet);
  server.on("/ctrl",    HTTP_POST, handleCtrl);
  server.on("/params",  HTTP_GET,  handleParams);
  server.on("/wifi",    HTTP_GET,  handleWifi);
  server.on("/wifi",    HTTP_POST, handleWifi);
  // ★最轻量连通性探针：~60 字节纯文本、全走栈缓冲、零堆分配。
  //   打不开 `/` 时先开 /ping：回 pong = 网络通、问题在首页；回不来 = IP/网段/AP隔离/https 裸跳。
  //   顺带回 heap —— 低于 20000 就说明当时真的没内存发 21KB 页面。
  server.on("/ping", HTTP_GET, [](){
    char b[112];
    snprintf(b, sizeof(b), "pong ip=%s heap=%u rssi=%d voice=%d up=%lus\n",
             WiFi.localIP().toString().c_str(), (unsigned)ESP.getFreeHeap(),
             (int)WiFi.RSSI(), asrActive ? 1 : 0, (unsigned long)(millis() / 1000));
    server.send(200, "text/plain", b);
  });
  server.onNotFound([](){ server.send(404, "text/plain", "nf"); });
  if (wifiStaOk) {
    IPAddress ip = WiFi.localIP();
    Serial.printf(">> WiFi STA '%s' IP=%s  ->  http://%s/   (mDNS: http://%s.local/)  [%s]\n",
                  wifiSsid.c_str(), ip.toString().c_str(), ip.toString().c_str(), WIFI_MDNS_NAME, FW_VER);
  } else {
    Serial.println(F(">> WiFi AP fallback 'WheelBot' (no password) -> http://192.168.4.1/"));
  }
  server.begin();
  // ★delay(1) 而不是 2：每多等 1ms 就多 1ms 的响应延迟，遥控链路上这 1ms 是白送的。
  //   仍然必须 yield —— 不 yield 会把 core0 的 idle/看门狗饿死。
  for (;;) { server.handleClient(); delay(1); }
}

// ===================== 语音：全双工 I2S + UDP（只在卧倒时跑）=====================
//   逐字节照搬独立工程 asr_test/esp32_send_receive.ino 的已验证协议；
//   唯一区别是三层门控：asrWant(fell) → asrStart() → asrActive 逐包复查。
typedef struct {
  uint8_t  cmd;                       // 0=音频 1=新语句（清 DMA + 预缓冲）   ★2 原先=打断，已删（见 BRK 帧那段注释）
  int16_t  pcm[ASR_PKT_SAMPLES];
} asr_play_item_t;

static WiFiUDP asrUdpTx, asrUdpRx;
// ★2026-12-21：asrPlayQ 的声明在文件上部（spUnderSaved 旁边）—— `src` 诊断命令要读它。
static TaskHandle_t  asrRecH = NULL, asrRxH = NULL, asrPlayH = NULL;
static uint32_t asrTxSeq      = 0;    // 上行序号（PC 不依赖它，但保持协议一致）
static uint32_t asrRxExpected = 0;    // 下行期望序号
static bool     asrRxStarted  = false;

// ★★2026-12-05：电量查询应答 —— 对网关的 `battq` 回一行 "STAT<pct>,<vbat>"。
//   ★单发一次，不用 asrSendCtl（那条重发 3 遍）：电量包重复没有意义，
//     还会让网关把同一秒的电量记 3 次、日志刷 3 行。
//   ★batt_pct 可能是 -1（ADC 还没采到有效值）——照样回，网关自己判断"还算不算数"。
void asrSendStatus() {
  char b[48];
  snprintf(b, sizeof(b), "STAT%d,%.2f", batt_pct, bus_volt);
  asrUdpTx.beginPacket(asrPcIp, ASR_PC_PORT);
  asrUdpTx.write((const uint8_t*)b, strlen(b));
  asrUdpTx.endPacket();
  Serial.printf(">> BATTQ → %s\n", b);
}

// ★★2026-12-22：行程完成事件 —— go=/turn= 走完（或超时放弃）时发 "EVT:GO"/"EVT:TURN"。
//   滑冰等多步序列的编排（网关线程）用事件接棒：动作一完成立刻下一步。
//   取代"按估算时长死等"——估算永远不准，实测滑冰在每棒之间空等 10 来秒。
//   ★★2026-12-25 补上 asrTxMux：asrUdpTx 是【共享】的 UDP 对象，
//   录音任务也在用它发上行音频帧。两个任务同时 beginPacket/endPacket
//   会把包体交错 → PC 侧收到半截帧 → 那一包音频变成垃圾（现场表现为"偶尔爆音"）。
//   asrSendCtl 早就拿了锁，只有这里漏了 —— 而 2026-12-25 新增的
//   EVT:PUSH/TWIST 是【每 1.5s 就可能来一次】的高频事件，正好会撞上录音帧。
//
//   ★★【调用点必须在 400Hz 控制环里也能安全调用】—— PUSH/TWIST 就在
//   updateWheelSpeed() 里发。所以这里的锁等待必须是【非阻塞】的：
//   等锁 = 停直立环 = 摔。拿不到锁就放弃这一条事件（下一轮还会再报）。
static void asrSendEvtWait(const char* tag, uint32_t waitMs) {
  char b[24];
  snprintf(b, sizeof(b), "EVT:%s", tag);
  if (!asrTxMux) return;
  if (xSemaphoreTake(asrTxMux, pdMS_TO_TICKS(waitMs)) != pdTRUE) return;
  asrUdpTx.beginPacket(asrPcIp, ASR_PC_PORT);
  asrUdpTx.write((const uint8_t*)b, strlen(b));
  asrUdpTx.endPacket();
  xSemaphoreGive(asrTxMux);
}

// 控制环里用：非阻塞（waitMs=0）。丢了不致命 —— 事件下一轮还会再报。
void asrSendEvt(const char* tag) {
  asrSendEvtWait(tag, 0);
}

// ★9.56 带载荷的事件（"EVT:GMEND,1,23.4"）：gmTask 用（core0，可等锁）
static void asrSendEvtData(const char* tag, const char* payload, uint32_t waitMs) {
  char b[40];
  snprintf(b, sizeof(b), "EVT:%s,%s", tag, payload);
  if (!asrTxMux) return;
  if (xSemaphoreTake(asrTxMux, pdMS_TO_TICKS(waitMs)) != pdTRUE) return;
  asrUdpTx.beginPacket(asrPcIp, ASR_PC_PORT);
  asrUdpTx.write((const uint8_t*)b, strlen(b));
  asrUdpTx.endPacket();
  xSemaphoreGive(asrTxMux);
}

// 控制帧重发 3 次：UDP 可能丢，卧倒/站起这种一次性事件不能靠运气
static void asrSendCtl(const char* s){
  if (!asrTxMux) return;
  if (xSemaphoreTake(asrTxMux, pdMS_TO_TICKS(100)) != pdTRUE) return;
  for (int i = 0; i < 3; i++) {
    asrUdpTx.beginPacket(asrPcIp, ASR_PC_PORT);
    asrUdpTx.write((const uint8_t*)s, strlen(s));
    asrUdpTx.endPacket();
    delay(15);
  }
  xSemaphoreGive(asrTxMux);
}

// ---- 录音：20ms 一包，带本地 RMS 标志（PC 端自己重算，这个字节只是保留协议）----
//   ★声道格式随 asrFmt 变：MONO 每帧 2 字节；STEREO 每帧 4 字节（只取左声道）。
//   ★线格式永远不变：上行仍是 645B 的【单声道】PCM，PC 端脚本不用改。
static void asrTaskRecord(void* arg){
  static int16_t raw[ASR_PKT_SAMPLES * 2], pcm[ASR_PKT_SAMPLES];
  static uint8_t pkt[ASR_UP_PKT];
  uint32_t lastWarnMs = millis();
  uint32_t failCnt = 0;
  while (1) {
    if (!asrActive) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    const bool stereo = (asrFmt == ASR_FMT_STEREO);
    const size_t rxBytes = stereo ? (ASR_PCM_BYTES * 2) : ASR_PCM_BYTES;
    size_t total = 0;
    while (total < rxBytes) {
      size_t r = 0;
      // ★★2026-12-03 两个致命修正：
      //   ① 超时 20ms → 100ms。一个 DMA buffer 正好是 20ms 的数据（320 帧@16k），
      //      20ms 超时卡在临界点上，启动初期极容易一次都读不满 —— 读不满就丢，
      //      丢了重来，永远凑不够 640 字节 → 一包音频都发不出去。
      //   ② 读不满时【必须让步】。本任务优先级 4，比同核的 asrTaskCtl(3) 高，
      //      只要这里不阻塞，就会把 asrTaskCtl 彻底饿死 ——
      //      现场表现就是"一开麦，PC 那边连 HI 心跳都收不到了"，极难联想到录音任务。
      esp_err_t e = i2s_read(I2S_NUM_0, ((uint8_t*)raw) + total, rxBytes - total,
                             &r, pdMS_TO_TICKS(100));
      if (r == 0) break;
      total += r;
      if (e != ESP_OK) break;
    }
    if (total < rxBytes) {
      failCnt++;
      if (millis() - lastWarnMs > 3000) {
        lastWarnMs = millis();
        Serial.printf("!! ASR REC 读不到 I2S 数据（累计 %u 次）—— 查 MIC_SD(GPIO7)/采样率/引脚占用\n",
                      (unsigned)failCnt);
      }
      vTaskDelay(pdMS_TO_TICKS(5));   // ★绝不允许空转
      continue;
    }
    asrI2sBytes += (uint32_t)total;   // ★自检用：真正从 I2S 拿到的字节数

    float sumSq = 0.0f;
    for (int i = 0; i < ASR_PKT_SAMPLES; i++) {
      int32_t s = stereo ? raw[2*i] : raw[i];    // 立体声只取左声道
      sumSq += (float)s * s;
      int32_t a = s * ASR_REC_GAIN;
      pcm[i] = (int16_t)constrain(a, -32768, 32767);
    }
    float rms = sqrtf(sumSq / ASR_PKT_SAMPLES);

    pkt[0] = asrTxSeq & 0xFF;
    pkt[1] = (asrTxSeq >> 8)  & 0xFF;
    pkt[2] = (asrTxSeq >> 16) & 0xFF;
    pkt[3] = (asrTxSeq >> 24) & 0xFF;
    pkt[4] = (rms > ASR_RMS_TH) ? 1 : 0;
    memcpy(pkt + 5, pcm, ASR_PCM_BYTES);
    asrTxSeq++;

    // ★2026-12-21：上行只发 UDP → PC 网关（Sophon 直连分流分支已整体移除）。
    // 拿不到锁就丢这一包（PC 端会用静音补洞），绝不与 VOICE_ON/OFF 控制帧交错
    if (xSemaphoreTake(asrTxMux, 0) == pdTRUE) {
      asrUdpTx.beginPacket(asrPcIp, ASR_PC_PORT);
      asrUdpTx.write(pkt, sizeof(pkt));
      // ★★endPacket 返回 0 = 根本没发出去（堆不够时 lwIP 分配不到 pbuf 就是这样）。
      //   旧代码不看返回值、无条件 asrTxPkts++ → 串口显示 tx=50/s，PC 端 audio=0/s，
      //   查半天网络，实际是内存。现在失败单独计数，一眼能看出来。
      if (asrUdpTx.endPacket()) asrTxPkts++;
      else                      asrTxFail = asrTxFail + 1;   // volatile 不能 ++（C++20 弃用）
      xSemaphoreGive(asrTxMux);
    }

    // ★★2026-12-04 晚：把 core1 检测到的摇动/敲击峰发上去（**单发**，不重发）
    //   ★为什么不用 asrSendCtl（那条重发 3 遍）：重复的峰会毁掉间隔计算 ——
    //     "摇三下"到了 PC 变成"摇九下"，节奏彻底乱。这条必须一次一帧。
    //   ★跟着音频包走：这条路径只在 asrActive（卧倒开麦）时执行，
    //     正好符合"摇动唤醒只在卧倒时生效"的口径，不用另外加门控。
    //   ★每包最多排 2 个：摇两秒也就 8~10 个峰，20ms 一包足够排空。
    {
      uint32_t tms;
      float amp;
      // ★★2026-12-05：**播报期间不上报峰**。喇叭一出声，装在壳体上的 MPU 就跟着抖，
      //   摇动检测会把"自己的声音"认成"有人在摇它"。更糟的是这些包和音频包抢同一把
      //   发送锁，会把上行音频挤瘦（现场："几乎识别不了了，偶尔才行"）。
      //   ★用"播放队列还有没有货"来判，不需要新增标志。
      const bool quiet = (asrPlayQ == NULL) || (uxQueueMessagesWaiting(asrPlayQ) == 0);
      for (int k = 0; k < 2 && quiet && shkPop(&tms, &amp); k++) {
        char ev[32];
        snprintf(ev, sizeof(ev), "PEAK%lu,%.2f", (unsigned long)tms, amp);
        if (xSemaphoreTake(asrTxMux, pdMS_TO_TICKS(20)) == pdTRUE) {
          asrUdpTx.beginPacket(asrPcIp, ASR_PC_PORT);
          asrUdpTx.write((const uint8_t*)ev, strlen(ev));
          asrUdpTx.endPacket();
          xSemaphoreGive(asrTxMux);
        }
      }
    }
  }
}

// ---- 接收下行：HELLO 学到 PC IP；音频包做去重/补静音/新语句检测 ----
static void asrTaskRx(void* arg){
  static uint8_t buf[ASR_DOWN_PKT];
  static asr_play_item_t item;
  while (1) {
    int len = asrUdpRx.parsePacket();
    // ★HELLO/ACK 即使语音关着也要处理 —— PC 脚本开机就要靠它找到我们
    if (len > 0 && len != ASR_DOWN_PKT) {
      uint8_t ctl[192];
      // ★★2026-12-04 晚修：原来取 len<192，紧接着又写 ctl[cn]=0 —— 恰好 192 字节的包
      //   会把终止符写到数组外面（踩栈）。改成最多读 191，留一个字节放 '\0'。
      int cn = asrUdpRx.read(ctl, (len < 191) ? len : 191);
      // ★★只要收到过包，就认为"发包的这台"就是电脑 → 自动学它的 IP。
      //   以前是写死 PC_IP，DHCP 一换地址就变成"上行通、下行不通"，最难查的那种故障。
      if (cn > 0) {
        IPAddress from = asrUdpRx.remoteIP();
        if (!(from == asrPcIp)) {
          // ★2026-12-04 只采纳【同一子网】的源地址：PC 常有两块网卡（有线 + 连热点），
          //   两块都发包时会盲目跟随"最近那个"，asrPcIp 在网段间来回跳 → 一半音频发进黑洞。
          IPAddress me = WiFi.localIP();
          const bool sameSubnet = (from[0] == me[0]) && (from[1] == me[1]) && (from[2] == me[2]);
          if (sameSubnet) {
            asrPcIp = from;
            Serial.printf(">> ASR PC learned: %s\n", asrPcIp.toString().c_str());
          }
        }
        ctl[cn] = 0;
        if (strncmp((const char*)ctl, "HELLO", 5) == 0) {
          // 回 "HI <本机IP>"，让电脑端脚本自动发现我们（从此不用手填 IP）
          char hi[40];
          snprintf(hi, sizeof(hi), "HI %s", WiFi.localIP().toString().c_str());
          if (xSemaphoreTake(asrTxMux, pdMS_TO_TICKS(50)) == pdTRUE) {
            asrUdpTx.beginPacket(asrPcIp, ASR_PC_PORT);
            asrUdpTx.write((const uint8_t*)hi, strlen(hi));
            asrUdpTx.endPacket();
            xSemaphoreGive(asrTxMux);
          }
        }
        // ★★2026-12-03 新增：字幕帧 "TXT<who><GB2312 文本>"
        //    PC 在每句音频之前发一包，屏幕把这句写进字幕页（who: '0'=AI '1'=用户说的）。
        //    ★文本在 PC 端就从 UTF-8 转成 GB2312，单片机上不用带转码表。
        // ★★2026-12-04 晚：hold 从 8000 改成 CAP_HOLD_MS（120s）。
        //    用户报"回复还没播完字幕就跳回表情了" —— 根因就是这个 8 秒固定 TTL：
        //    一句长回答的音频经常 9~15s（日志里"说完→结束=9.3s/9.99s"），播到一半 TTL 到期，
        //    屏幕自动回表情页。现在 TTL 只当**兜底**（PC 崩了不至于永远停在字幕页），
        //    真正的收尾由 PC 在音频发完后发 "CAPE" 帧来清（见下一个分支）。
        else if (cn > 4 && ctl[0] == 'T' && ctl[1] == 'X' && ctl[2] == 'T') {
          // ★9.60m 转盘报号大字（P1/P2/P3）展示期内不切字幕页 —— 否则停稳瞬间
          //   网关的指认播报字幕立刻把大字顶掉（业主："显示时间太少了"）。音频照播。
          if (asrActive && !(jsState == 2 && jsWordAt != 0))
            eyesCaption((const char*)(ctl + 4), (ctl[3] == '1') ? 1 : 0, CAP_HOLD_MS);
        }
        // ★★2026-12-04 晚新增：字幕收尾帧 "CAPE"
        //    一段回复的音频（整段，不是单句）发完了 → 把字幕收掉，屏幕回表情页。
        //    ★只清 eyeCapUntil 不清 eyeCapMode（理由见 eyes.h 的 eyesCaptionClear 注释）。
        //    ★PC 侧是"音频发完后延迟 1.2s"才发，让最后一句字留得住眼睛。
        else if (cn >= 4 && ctl[0] == 'C' && ctl[1] == 'A' && ctl[2] == 'P' && ctl[3] == 'E') {
          if (asrActive) eyesCaptionClear();
        }
        // ★★2026-12-04 新增：命令帧 "CMD<命令文本>"
        //    用途：PC 语音网关说"站起来"就把 act3 发过来，用户不用再点按钮。
        //    ★走 execCommand()，和串口/网页【完全同一条路】，所以 actGate 的准入锁
        //      （没后仰 / 角度过大 / 还在翻滚 → 拒绝）照样生效，不是绕过安全逻辑的旁路。
        //    ★这个分支在 !asrActive 判断【之前】，所以语音通道已经关掉也照样能执行。
        //    ★从 core0 调 execCommand 是既成做法（网页 /set 也在 core0），
        //      saveParams 内部有跨核锁，不会和 core1 抢 NVS。
        else if (cn > 3 && ctl[0] == 'C' && ctl[1] == 'M' && ctl[2] == 'D') {
          String c((const char*)(ctl + 3));
          c.trim();
          if (c.length()) {
            // ★★2026-12-22 命令去重：网关为抗 UDP 丢包把同一命令连发 3 次（60ms 间隔）。
            //   音频流 50 包/s 持续占链路，短命令帧偶发被挤丢（实测"坐下"网关已下发、
            //   这里连 CMD from PC 都没打）→ 网关重发，这里 500ms 内同文本去重。
            //   ★增量命令（sgo=/sgt=）不去重 —— 每一条都该叠加执行。
            static String dedupLast;
            static uint32_t dedupT = 0;
            bool incr = c.startsWith("sgo=") || c.startsWith("sgt=");
            if (!incr && c == dedupLast && millis() - dedupT < 500) {
              Serial.printf(">> CMD dedup: %s（500ms 内重发，忽略）\n", c.c_str());
            } else {
              dedupLast = c; dedupT = millis();
              Serial.printf(">> CMD from PC: %s\n", c.c_str());
              execCommand(c);
            }
          }
        }
        // ★★2026-12-04 晚：这里原来是一个 "BRK" 打断帧（PC 检测到插话 → 让固件清队列静音），
        //   整块已删（PC 侧的打断判定也一起删了——用户："不适合我们"）。
        //   ★要恢复必须三处一起加：① 这条 BRK 帧解析 ② asrPlayQ 的 cmd==2 分支
        //     ③ PC 侧 BargeGate 判定。只恢复固件 → 播放照样卡在 240ms 旧队列里；
        //     只恢复 PC → "PC 认为打断了、机器人还在念后半句"。
        //   ★固件对未知控制帧是【直接丢弃】（不报错、不阻塞），所以老版 PC 发 BRK 也不会出事。
      }
      // ★★2026-12-23 删掉"处理完控制帧后倒空 socket"——这是"每句第一个词听不全"
      //   的确定性根因：PC 每句都是【先发字幕帧、紧接着发音频】（间隔 ~1ms），
      //   字幕帧到达后机器人解析的几毫秒里，段首抢跑的音频包已经进了 socket 缓冲，
      //   这行把缓冲里的音频连同垃圾一起 read() 丢掉 → 播放从词中间开始。
      //   音频包本身有序号守卫（旧包 diff<0 直接丢）、新段有 cmd==1 清 DMA，
      //   根本不需要这里兜底清 socket。
      continue;
    }
    if (!asrActive) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }

    if (len == ASR_DOWN_PKT) {
      int n = asrUdpRx.read(buf, ASR_DOWN_PKT);
      if (n == ASR_DOWN_PKT) {
        uint32_t seq;
        memcpy(&seq, buf, 4);
        int32_t diff = (int32_t)(seq - asrRxExpected);
        // ★★2026-12-30 网关重启自愈：网关进程重启后 _tx_seq 从头计数，机器人这边的
        //   asrRxExpected 还停在几万 → 之后每一包 diff 都是巨大负数，全被当"旧包"丢掉
        //   = "网关单独重启后机器人永远没声，但命令/字幕/LLM 应答都正常"（控制帧不走序号）。
        //   两条出路：① diff 大幅负 = 立即重新对齐；② 连续 50 拍都是"旧包"（回退量小、
        //   和乱序分不开时）也强制重新对齐。重新对齐走 cmd=1（清 DMA+预缓冲），听感正确。
        static uint16_t oldRun = 0;
        if (!asrRxStarted || diff > ASR_NEW_GAP || diff <= -(int32_t)ASR_NEW_GAP || oldRun >= 50) {
          if (asrRxStarted && diff <= -(int32_t)ASR_NEW_GAP)
            Serial.printf(">> [RX] 下行序号大幅回退（diff=%d）= 网关重启过 → 重新对齐\n", diff);
          else if (asrRxStarted && oldRun >= 50)
            Serial.println(F(">> [RX] 连续 50 拍旧包 = 发送方序号基准已重置 → 重新对齐"));
          item.cmd = 1;                       // 新回复：清 DMA + 预缓冲
          xQueueSend(asrPlayQ, &item, 0);
          asrRxStarted = true;
          oldRun = 0;
        } else if (diff < 0) {
          // ★★v7.1i 2026-12-25：旧包/重复包必须真的丢掉！
          //   原来这个分支是空的、没有 continue → 落进下面的 memcpy/xQueueSend
          //   把旧包又排了一遍（还回卷 asrRxExpected=seq+1）→ 网络一乱序/重发
          //   立刻变成"重复两个词 + 补静音"，听感就是句中卡住、那两个词听不清。
          oldRun++;
          asrRxOld = asrRxOld + 1;
          continue;
        } else {
          oldRun = 0;
        if (diff > 0) {
          uint32_t fill = ((uint32_t)diff > ASR_MAX_FILL) ? ASR_MAX_FILL : (uint32_t)diff;
          item.cmd = 0;
          memset(item.pcm, 0, ASR_PCM_BYTES);
          for (uint32_t g = 0; g < fill; g++)
            if (xQueueSend(asrPlayQ, &item, 0) != pdPASS) asrQDrop = asrQDrop + 1;
        }
        }                         // ★9.61 else { oldRun=0; if(diff>0){…} } 的闭合（check.py 拦的这处）
        item.cmd = 0;
        memcpy(item.pcm, buf + 4, ASR_PCM_BYTES);
        if (xQueueSend(asrPlayQ, &item, 0) != pdPASS) asrQDrop = asrQDrop + 1;  // 队列满=播放跟不上
        asrRxExpected = seq + 1;
        asrRxPkts++;
        asrLastAudioMs = millis();   // ★判读量：最后一包音频到了多久（见 asr 命令）
      }
    } else {
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
}

// ---- 播放：独立任务钉 core1（语音期间平衡已停，core1 空闲）----
// ★★2026-12-03：把整块 PCM 写进 I2S，写不满就继续补。
//   独立工程用的是 portMAX_DELAY（永远写满）；集成版为了"不死等"改成 20ms 超时，
//   而 640 字节正好就是一个 DMA buffer（20ms）—— 超时卡临界，DMA 快满时只写进去一部分，
//   剩余样本被静默丢弃（旧代码连 w 都没检查）→ 听感就是"某个字卡一下 / 被拖长"。
//   ★这就是"独立测试不卡、集成版卡"的唯一差异点，和打印、WiFi、LLM 都无关。
static void asrI2sWriteAll(const void* buf, size_t bytes){
  const uint8_t* p = (const uint8_t*)buf;
  size_t done = 0;
  uint32_t t0 = millis();
  /* ★★2026-12-21（README 9.46）：整个写期间持 asrI2sMux —— 唯一的卸载点
   *   （asrApplyFmt）拿不到锁就不会卸载，从根上消灭"写一半驱动被拆"的 PANIC。 */
  if (asrI2sMux && xSemaphoreTake(asrI2sMux, pdMS_TO_TICKS(500)) != pdPASS) {
    asrPlayDrop = asrPlayDrop + (uint32_t)(bytes / 2);   // 锁被 afmt 占着：这包放弃，下包再来
    return;
  }
  while (done < bytes) {
    size_t w = 0;
    i2s_write(I2S_NUM_0, p + done, bytes - done, &w, pdMS_TO_TICKS(100));
    if (w > 0) { done += w; continue; }
    if (millis() - t0 > 500) {            // 真写不进去就放弃，绝不卡死（但要记账）
      asrPlayDrop = asrPlayDrop + (uint32_t)((bytes - done) / 2);
      break;
    }
    vTaskDelay(1);
  }
  if (asrI2sMux) xSemaphoreGive(asrI2sMux);
}

/* ★★★2026-12-21：spQDrop/spQMax 已随 Sophon 直连移除（它们只统计直连下行路径）。
 *   spUnderSaved 留守 —— asrTaskPlay 两段式等待的记账，网关模式照样用。 */

static void asrTaskPlay(void* arg){
  static asr_play_item_t item;
  static const int16_t silence[ASR_PKT_SAMPLES] = {0};
  static int16_t txbuf[ASR_PKT_SAMPLES * 2];
  bool prebuf = true;
  while (1) {
    if (!asrActive) { vTaskDelay(pdMS_TO_TICKS(20)); prebuf = true; continue; }
    const bool stereo = (asrFmt == ASR_FMT_STEREO);
    /* ★★★2026-12-11 两段式等待 —— 专治"0.5 秒卡一下"里那些小的抖动。
     *   先等 20ms，没来再等 60ms（合计 80ms，正好对齐 DMA 余量 4×20ms）。
     *   80ms 内补上数据 = DMA 里的真实音频还没放完就续上 = 完全无缝
     *   （GIL/网络的 20~80ms 抖动大量落在这个窗口，这是主力救回通道）。
     *
     *   ★★★2026-12-22 深夜 v2（用户现场："现在的声音更差了，会有明显的停顿"）——
     *   第一版修复（20ms 没等到就 i2s_zero_dma_buffer）**改错了**：它把 20~80ms
     *   内能无缝救回的抖动全部变成了"吞 80ms 静音"的可听顿挫。
     *   正确做法：等待期间 DMA 在放真实音频（不清零、保无缝）；**80ms 窗口结束
     *   仍无数据 → DMA 已放空、即将开始循环最后一块音尾 → 此刻立即清零**，
     *   循环音尾被压到几 ms 不可闻，之后循环的是静音。
     *   两全：小抖动无缝（保留旧优点），大断流不鬼畜（修掉旧缺陷）。 */
    bool got = (xQueueReceive(asrPlayQ, &item, pdMS_TO_TICKS(20)) == pdPASS);
    if (!got) {
      got = (xQueueReceive(asrPlayQ, &item, pdMS_TO_TICKS(60)) == pdPASS);
      if (got) {
        spUnderSaved = spUnderSaved + 1;      // 记账：这次"卡"被 DMA 余量无缝吸收
      } else {
        /* 80ms 窗口耗尽仍无数据：DMA 已放空并即将循环音尾 → 立即清零。
         * 循环音尾时长 = 从放空到这里的时间（远小于 20ms，不可闻）。
         * ★2026-12-23 修"叮-咚破音"：beep（460ms）全程持 asrI2sMux 往 DMA
         *   写正弦波，这里的清零原来【不持锁】—— 语音模式下队列空转，
         *   每 80ms 就把 beep 正在填的 DMA 清掉一次，叮的波形被拦腰剁好几刀。
         *   现在：拿不到锁（=beep 正在播）就跳过清零，锁空闲（=没有别的写入者）
         *   才清，语义不变。 */
        if (asrI2sMux == NULL || xSemaphoreTake(asrI2sMux, 0) == pdPASS) {
          i2s_zero_dma_buffer(I2S_NUM_0);
          if (asrI2sMux) xSemaphoreGive(asrI2sMux);
        }
      }
    }
    if (got) {
      if (item.cmd == 1) {
        // ★2026-12-23 同上：beep 播放期间（TTS 段首跳号包可能追上 beep 尾部）
        //   不能清 DMA —— 持锁清零的语义保留，拿不到锁就跳过（prebuf 照常置位）。
        if (asrI2sMux == NULL || xSemaphoreTake(asrI2sMux, 0) == pdPASS) {
          i2s_zero_dma_buffer(I2S_NUM_0);       // 丢掉上一句残留，立即静音
          if (asrI2sMux) xSemaphoreGive(asrI2sMux);
        }
        prebuf = true;
        continue;
      }
      // ★cmd==2（打断票）已随 BRK 帧一起删除，见 asrTaskRx 里那段"打断已整块删除"的说明。
      if (prebuf) {
        // ★2026-12-21：直连模式的 8 包预缓冲已随 Sophon 移除，恒为网关的 4 包。
        const int wantPre = ASR_PREBUF_PKTS;
        TickType_t t0 = xTaskGetTickCount();
        while (uxQueueMessagesWaiting(asrPlayQ) < (UBaseType_t)(wantPre - 1) &&
               (xTaskGetTickCount() - t0) < pdMS_TO_TICKS(ASR_PREBUF_MS)) {
          vTaskDelay(pdMS_TO_TICKS(5));
        }
        prebuf = false;
      }
      // ★立体声时把单声道复制成 L/R（和"能出声的独立测试"写法一致）
      if (stereo) {
        for (int i = 0; i < ASR_PKT_SAMPLES; i++) { txbuf[2*i] = item.pcm[i]; txbuf[2*i+1] = item.pcm[i]; }
        asrI2sWriteAll(txbuf, ASR_PCM_BYTES * 2);
      } else {
        asrI2sWriteAll(item.pcm, ASR_PCM_BYTES);
      }
    } else {
      if (stereo) {
        memset(txbuf, 0, sizeof(txbuf));
        asrI2sWriteAll(txbuf, ASR_PCM_BYTES * 2);
      } else {
        asrI2sWriteAll(silence, ASR_PCM_BYTES);
      }
    }
  }
}

// ---- 开关 I2S：只在门控翻转时调用，站立期间 I2S 驱动完全卸载 ----
static bool asrI2sInstall(){
  const bool stereo = (asrFmt == ASR_FMT_STEREO);
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX);
  cfg.sample_rate = ASR_SR;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  // ★MONO=ONLY_LEFT(每帧2字节) / STEREO=RIGHT_LEFT(每帧4字节)
  cfg.channel_format = stereo ? I2S_CHANNEL_FMT_RIGHT_LEFT : I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  // ★2026-12-04 8→4：DMA 按方向各一份，全双工双份，8×320×4B×2=20.5KB → 4 份 10.2KB。
  //   4 份×20ms=80ms 硬件缓冲够用。★不要低于 3：只有 2 份时实测容易 xrun（吱一声）。
  cfg.dma_buf_count = 4;
  cfg.dma_buf_len = ASR_PKT_SAMPLES;
  cfg.use_apll = false;
  esp_err_t e = i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
  if (e != ESP_OK) {
    Serial.printf(">> ASR I2S install FAILED err=%d (voice disabled)\n", (int)e);
    return false;
  }
  i2s_pin_config_t pins = {};
  pins.bck_io_num   = ASR_BCLK_PIN;
  pins.ws_io_num    = ASR_WS_PIN;
  pins.data_out_num = ASR_SPK_PIN;
  pins.data_in_num  = ASR_MIC_PIN;
  // ★★2026-12-17 硬件改版后说明：GPIO7 现在只属于麦克风 SD，但"交给 I2S 前先释放成
  //   输入"这一步仍然保留 —— 它保证 periman 上该脚不挂在别的 GPIO 外设上，
  //   i2s_set_pin 才能成功（旧代码没检查返回值的教训见铁律 25：接口参数对≠底层接通）。
  pinMode(ASR_MIC_PIN, INPUT);
  esp_err_t ep = i2s_set_pin(I2S_NUM_0, &pins);
  if (ep != ESP_OK) {
    Serial.printf(">> ASR i2s_set_pin FAILED err=%d -> 引脚没接上，语音关闭\n", (int)ep);
    i2s_driver_uninstall(I2S_NUM_0);
    return false;
  }
  i2s_set_clk(I2S_NUM_0, ASR_SR, I2S_BITS_PER_SAMPLE_16BIT,
              stereo ? I2S_CHANNEL_STEREO : I2S_CHANNEL_MONO);
  asrI2sInstalled = true;              // ★9.46：装好的驱动从此不再因关麦卸载
  return true;
}

static void asrStart(){
  if (asrI2sReady) return;
  /* ★★9.46：驱动装过就【不重装】——关麦不再卸载，这里直接复用。
   *   afmt 切声道格式由 asrApplyFmt 自己完成卸载+重装（持锁），别处一律不碰。 */
  if (!asrI2sInstalled) {
    if (!asrI2sInstall()) return;
  }
  xQueueReset(asrPlayQ);
  asrRxExpected = 0; asrRxStarted = false; asrTxSeq = 0;
  asrTxPkts = asrRxPkts = 0; asrI2sBytes = 0; asrTxFail = 0;
  asrI2sReady = true;
  asrActive = true;
  i2s_zero_dma_buffer(I2S_NUM_0);
  asrSendCtl("VOICE_ON");
  Serial.printf(">> ASR VOICE ON [PC gateway]  BCLK%d WS%d MIC%d SPK%d  fmt=%s  PC=%s\n",
                ASR_BCLK_PIN, ASR_WS_PIN, ASR_MIC_PIN, ASR_SPK_PIN,
                (asrFmt == ASR_FMT_STEREO) ? "STEREO" : "MONO",
                asrPcIp.toString().c_str());
}

static void asrStop(){
  if (!asrI2sReady) return;
  /* ★★2026-12-21（README 9.46）：这里【绝不卸载 I2S 驱动】——
   *   旧行为：asrActive=false + 等 60ms + i2s_driver_uninstall。但播放任务
   *   （core1）单次迭代最长 500ms+ 都在 i2s_write 里，60ms 根本等不到它出来，
   *   卸载瞬间 = 播放任务拿着已释放的驱动对象继续写 = PANIC 复位
   *   （现场 backtrace 实锤：i2s_write ← asrI2sWriteAll ← asrTaskPlay）。
   *   新行为：只停喂数据。驱动留着（asrI2sInstalled=true），下次开麦直接复用，
   *   DMA 里残留的 ≤80ms 音频自然放完，无感知。 */
  asrActive = false;
  asrI2sReady = false;
  // ★2026-12-17 硬件改版：EN 已硬接 3.3V，GPIO7 不再是 M1_EN —— 旧的"抢回 GPIO7 置高"
  //   逻辑删除。现在 GPIO7 纯粹是麦克风 SD，这里绝不能再把它驱成输出（会顶住 INMP441）。
  asrSendCtl("VOICE_OFF");
  Serial.printf(">> ASR VOICE OFF (upright) tx=%u rx=%u\n",
                (unsigned)asrTxPkts, (unsigned)asrRxPkts);
}

/* ★★2026-12-22：动作确认提示音"叮-咚"（CMDbeep → 本地合成播放，见 execCommand 注释）。
 *   波形与旧 PC 版一致：880Hz 110ms + 30ms 间隙 + 1174.7Hz 120ms，20ms 淡入/60ms 淡出。
 *   ★不经 asrPlayQ 队列、不受 asrActive 门控 —— 直接持 asrI2sMux 锁写 I2S：
 *     · 站着关麦时也要能响（语音 CMD 帧在门控之前处理，beep 一定到得了）
 *     · 与播放任务互斥（同一把锁），不会交叉写 I2S
 *   ★尾部补 200ms 静音：关麦状态下没有播放任务喂静音，不垫的话 DMA 循环 beep 尾音
 *     （这正是 PC 发音频时代的竞态根源，本地版必须自己垫干净）。
 *   ★驱动没装时先装（首次上电从未开麦就发 beep 的场景）。 */
static void asrBeep(){
  if (!asrI2sInstalled) { if (!asrI2sInstall()) return; }
  if (asrI2sMux && xSemaphoreTake(asrI2sMux, pdMS_TO_TICKS(500)) != pdPASS) return;
  const bool stereo = (asrFmt == ASR_FMT_STEREO);
  auto toneSeg = [&](float f, int ms, float amp){
    int n = ASR_SR * ms / 1000;
    if (n < 1) return;
    static int16_t mono[3200], st[6400];      // 200ms 上限 @16k
    if (n > 3200) n = 3200;
    const int fi = ASR_SR * 20 / 1000, fo = ASR_SR * 60 / 1000;
    for (int i = 0; i < n; i++) {
      float t = (float)i / ASR_SR;
      float env = 1.0f;
      if (i < fi) env = (float)i / fi;
      if (i > n - fo) env = (float)(n - i) / fo;
      mono[i] = (int16_t)(amp * env * sinf(2.0f * PI * f * t) * 11000.0f);
    }
    size_t w;
    if (stereo) {
      for (int i = 0; i < n; i++) { st[2*i] = mono[i]; st[2*i+1] = mono[i]; }
      i2s_write(I2S_NUM_0, st, n * 4, &w, pdMS_TO_TICKS(100));
    } else {
      i2s_write(I2S_NUM_0, mono, n * 2, &w, pdMS_TO_TICKS(100));
    }
  };
  auto silenceSeg = [&](int ms){
    int n = ASR_SR * ms / 1000;
    static int16_t mono0[3200], st0[6400];
    memset(mono0, 0, sizeof(int16_t) * (size_t)n);
    size_t w;
    if (stereo) {
      memset(st0, 0, sizeof(int16_t) * (size_t)n * 2);
      i2s_write(I2S_NUM_0, st0, n * 4, &w, pdMS_TO_TICKS(100));
    } else {
      i2s_write(I2S_NUM_0, mono0, n * 2, &w, pdMS_TO_TICKS(100));
    }
  };
  toneSeg(880.0f, 110, 1.0f);
  silenceSeg(30);                             // 音间小间隙
  toneSeg(1174.7f, 120, 1.0f);
  silenceSeg(200);                            // ★尾垫 200ms：DMA 循环的最后 80ms 恒为静音
  if (asrI2sMux) xSemaphoreGive(asrI2sMux);
}

/* ★★9.57 顶牛游戏的"憋劲"哼声（core0 本地合成，姿势同 asrBeep）：
 *   业主口径："使劲儿的那种声音，憋着劲儿的感觉" →
 *   mode 0 = 三声低频"嗯！嗯！嗯！"（音节内音高上扬 + 9Hz 颤音 + 二次谐波=嗓音感）；
 *   mode 1 = 下滑的长"呼——"（泄劲/松手）。
 *   ★不经播放队列、持 asrI2sMux 直接写 I2S（站着也要能哼），与 TTS 播放互斥。 */
static void gmVoice(int mode) {
  if (!asrI2sInstalled) { if (!asrI2sInstall()) return; }
  if (asrI2sMux && xSemaphoreTake(asrI2sMux, pdMS_TO_TICKS(500)) != pdPASS) return;
  const bool stereo = (asrFmt == ASR_FMT_STEREO);
  auto seg = [&](float f0, float f1, int ms, float amp, float tremHz) {
    int n = ASR_SR * ms / 1000;
    if (n < 1) return;
    if (n > 3200) n = 3200;
    static int16_t mono[3200], st[6400];
    const int fi = ASR_SR * 15 / 1000, fo = ASR_SR * 60 / 1000;
    float ph = 0.0f;
    for (int i = 0; i < n; i++) {
      const float f = f0 + (f1 - f0) * ((float)i / (float)n);
      ph += 2.0f * PI * f / ASR_SR;
      float env = 1.0f;
      if (i < fi) env = (float)i / fi;
      if (i > n - fo) env = (float)(n - i) / fo;
      if (tremHz > 0.0f) env *= 0.75f + 0.25f * sinf(2.0f * PI * tremHz * (float)i / ASR_SR);
      const float s = sinf(ph) + 0.35f * sinf(2.0f * ph);
      mono[i] = (int16_t)(amp * env * s * 10000.0f);
    }
    size_t w;
    if (stereo) {
      for (int i = 0; i < n; i++) { st[2 * i] = mono[i]; st[2 * i + 1] = mono[i]; }
      i2s_write(I2S_NUM_0, st, n * 4, &w, pdMS_TO_TICKS(100));
    } else {
      i2s_write(I2S_NUM_0, mono, n * 2, &w, pdMS_TO_TICKS(100));
    }
  };
  if (mode == 0) {
    for (int k = 0; k < 3; k++) {
      seg(130.0f, 178.0f, 170, 1.0f, 9.0f);   // "嗯!"（憋劲：音节内上扬+颤）
      seg(1.0f, 1.0f, 90, 0.0f, 0.0f);        // 音节间小间隙
    }
    seg(1.0f, 1.0f, 200, 0.0f, 0.0f);         // 尾垫 200ms（防 DMA 循环尾音）
  } else {
    seg(430.0f, 150.0f, 380, 0.9f, 5.0f);     // "呼——"泄劲下滑
    seg(1.0f, 1.0f, 200, 0.0f, 0.0f);
  }
  if (asrI2sMux) xSemaphoreGive(asrI2sMux);
}

/* ★★2026-12-25 沙漏结束提示任务（core0）：
 *   到点时 core1 的 loop 只置 hgDoneReq；这里负责响两遍提示音 + 发 EVT:HG 让网关播报。
 *   ★为什么必须独立任务：asrBeep 里的 i2s_write 会阻塞几百 ms，放进 400Hz 平衡环 = 必摔。 */
static void hgTask(void* arg){
  (void)arg;
  for (;;) {
    if (hgDoneReq) {
      hgDoneReq = false;
      // ★先响两遍本地提示音，再发 EVT:HG 让网关播报 —— 反过来会因为提示音占着 I2S，
      //   TTS 音频包在队列里堆积丢掉开头几个字（"时间到啦"被截成"到啦"）。
      asrBeep();
      vTaskDelay(pdMS_TO_TICKS(260));
      asrBeep();
      // ★core0 独立任务，可以放心等锁（等不到也只是丢一次通知）
      asrSendEvtWait("HG", 50);
    }
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

/* ★★2026-12-26 顶牛游戏事件任务（core0）：消费 core1 置的事件票 → 发 EVT 给网关。
 *   1=顶上（憋劲哼声 + taunt）2=松手（泄劲长呼 + 台词）3=快输了 4=结束（响铃+带载荷）。
 *   ★顶住期间每 ~2.6s 自动补一声憋劲哼（玩家按着它就一直"嗯——嗯——"地较劲）。 */
static void gmTask(void* arg){
  (void)arg;
  uint32_t lastStrainMs = 0;
  for (;;) {
    const uint8_t ev = gmEvtReq;
    if (ev != 0) {
      gmEvtReq = 0;
      char pay[16];
      switch (ev) {
        case 1: gmVoice(0);
                asrSendEvtData("GMPUSH", "", 50); break;
        case 2: gmVoice(1);
                asrSendEvtData("GMREL", "", 50); break;
        case 3: snprintf(pay, sizeof(pay), "%.0f", (double)gmEvtCm);
                asrSendEvtData("GMHOT", pay, 50); break;
        case 4: asrBeep();
                vTaskDelay(pdMS_TO_TICKS(260));
                snprintf(pay, sizeof(pay), "%u,%.1f", gmEvtRes, (double)gmEvtCm);
                asrSendEvtData("GMEND", pay, 50); break;
      }
      lastStrainMs = millis();
    } else if (gmState == 2 && gmSub == 1 && millis() - lastStrainMs > 2600UL) {
      gmVoice(0);                                // 憋劲循环哼（CHARGE 搡着期间的"背景音"）
      lastStrainMs = millis();
    }
    // ★★9.60 裁判转盘的指认事件：1=停稳指人（先提示音再报号）2=转盘失败（超时/卡住）
    const uint8_t je = jsEvtReq;
    if (je != 0) {
      jsEvtReq = 0;
      if (je == 1) {
        char pay[8];
        asrBeep();
        vTaskDelay(pdMS_TO_TICKS(200));
        snprintf(pay, sizeof(pay), "%u", jsEvtWho);
        asrSendEvtData("GMSPIN", pay, 50);
        Serial.printf(">> [JS] EVT:GMSPIN,%s（指认已上报）\n", pay);
      } else {
        asrSendEvtData("GMSPIN", "0", 50);
        Serial.println(F(">> [JS] EVT:GMSPIN,0（转盘失败已上报）"));
      }
    }
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

// ---- core0 监控任务：5ms 轮询唯一门控，站立时音频任务只是空转 ----
//   顺带每秒广播一次 "HI <本机IP>"：让电脑端脚本自动发现我们，
//   DHCP 换地址也不会出现"上行通、下行不通"（最难查的那类故障）。
//   ★★门控每次翻转都打印一行原因 —— 否则用户只看到"语音莫名其妙关了"，
//      不知道是 fell 变了、bench 变了还是 running 变了（2026-12-03 实战踩过）。
static void asrTaskCtl(void* arg){
  uint32_t hiT0 = 0;    // 自检打印节拍
  uint32_t hiT1 = 0;    // HI 广播节拍（★与打印分开，见下方注释）
  bool lastWant = false;
  bool first = true;
  while (1) {
    bool want = asrWant;
    // ★★台架模式的安全互锁：asrBench 开着时如果 running 变成 1（电机开始出力），
    //   立刻关掉它 —— 互锁保留（语音属于卧倒/台架模式，不与平衡并存；EN 硬接后
    //   已无引脚冲突，但"平衡时开麦"本来就不是支持的用法，别放宽）。
    if (asrBench && running) {
      asrBench = false;
      Serial.println(F(">> ★★bench voice auto-closed: running=1 (voice is for lying-down mode only)"));
    }
    if (first || want != lastWant) {
      first = false; lastWant = want;
      Serial.printf(">> ASR GATE %s | fell=%d A=%+.1f Rl=%+.1f ftilt=%.0f | act=%u running=%d bench=%d\n",
                    want ? "OPEN (开麦)" : "SHUT (关麦)",
                    fell ? 1 : 0, theta, angDiff(rollLp, rollRef), fall_tilt,
                    actId, running ? 1 : 0, asrBench ? 1 : 0);
      if (!want) {
        if (asrBench)
          Serial.println(F("   ↑ 原因：台架语音被安全互锁关闭（电机开始出力）"));
        else if (!fell) {
          Serial.println(F("   ↑ 原因：俯仰(A) 和 滚转(Rl) 都没超阈值 -> fell=0，语音按设计关闭"));
          // ★★这行打印发生在"关麦那一刻"。fell 要连续超阈值 80ms 才置位，
          //   所以开机/放倒的瞬间 Rl 已经很大、fell 还是 0 是【正常】的。
          if (fabsf(angDiff(rollLp, rollRef)) > 60.0f)
            Serial.println(F("   (滚转已超阈值，正在 80ms 确认期内 —— 若 1s 内没出现 OPEN 才是真卡住)"));
        }
      }
    }
    if (want && !asrI2sReady) asrStart();
    else if (!want && asrI2sReady) asrStop();

    // ★2026-12-21：方案分流已随 Sophon 直连移除 —— 网关模式什么都不用做，
    //   PC 自己发 HELLO 来绑 IP。

    uint32_t now = millis();
    // ★★★2026-12-04 【"一秒卡一次"的直接原因】原来这个 1 秒定时器里同时打 ASR LINK
    //   和发 HI 广播：6 个 UDP 包（bcast/sub × 4444/4446 + PC 单播）+ 2 次 localIP().toString()。
    //   每次都要 pbuf_alloc → heap 以 1 秒为周期在 3.8KB↔25KB 摆动 → 下行 644B pbuf 分不到
    //   → 丢包 → 补静音 → "断断续续"。已拆成 打印 5s / 广播 10s。
    if (now - hiT0 >= 5000) {
      hiT0 = now;
      // ★★2026-12-03：语音链路每秒自检（只在开麦时打，站立不刷屏）。
      //   一行同时给出三个数，故障立刻分类：
      //     i2s 不涨          → 麦克风没出数据（GPIO7=MIC_SD 未使能 / 接线 / DMA）
      //     i2s 涨、tx 不涨   → 卡在 asrTxMux 或 UDP 发不出去
      //     tx 涨、PC 收不到  → 纯网络问题（防火墙入站 / AP 隔离 / IP 不对）
      {
        // ★2026-12-04 速率必须按【实际时间】换算：周期从 1s 改成 5s 时忘了除法，
        //   曾打出 i2s=160000 / tx=250（正好 5 倍），极易误判成"链路突然变快了"。
        static uint32_t lastTx = 0, lastBytes = 0, lastRx = 0, lastMs = 0;
        if (asrActive) {
          uint32_t dtms = lastMs ? (now - lastMs) : 5000u;
          if (dtms < 200u) dtms = 200u;          // 防除零（首轮/被抢占后紧挨着打印）
          uint32_t i2sRate = (uint32_t)((uint64_t)(asrI2sBytes - lastBytes) * 1000ull / dtms);
          uint32_t txRate  = (uint32_t)((uint64_t)(asrTxPkts  - lastTx)   * 1000ull / dtms);
          uint32_t rxRate  = (uint32_t)((uint64_t)(asrRxPkts  - lastRx)   * 1000ull / dtms);
          uint32_t hp = (uint32_t)ESP.getFreeHeap();
          // ★健康基线：i2s 应 ≈32000 B/s（16k×2B）、tx ≈50 pkt/s、rx ≈50 pkt/s。
          //   rx 明显低于 50 = 下行在丢包（PC 没发 or 无线丢），播报就会断续。
          Serial.printf(">> ASR LINK i2s=%u B/s  tx=%u pkt/s (total %u ok, %u FAIL)  rx=%u pkt/s (total %u)  wifi=%d rssi=%d heap=%u%s\n",
                        (unsigned)i2sRate, (unsigned)txRate, (unsigned)asrTxPkts,
                        (unsigned)asrTxFail, (unsigned)rxRate, (unsigned)asrRxPkts,
                        (int)WiFi.status(), WiFi.RSSI(),
                        (unsigned)hp, (hp < 20000) ? "  ★堆偏低" : "");
          // ★2026-12-21：直连模式诊断行已随 Sophon 移除。网关侧抖动证据保留：
          //   spUnderSaved = "队列空但被 I2S DMA 余量救回来"的次数 —— 它在涨而
          //   播放丢样本不涨 = 抖动真实存在、已经被吃掉（听感应该顺）。
          if (spUnderSaved)
            Serial.printf("   抖动被 DMA 余量吸收 %u 次（队列空但 80ms 内补上了）\n",
                          (unsigned)spUnderSaved);
          // 播放侧丢样本：只有非 0 才打，避免刷屏（0 = 固件这一段没丢，"卡"在 PC 侧）
          if (asrPlayDrop || asrQDrop)
            Serial.printf("   ★播放丢样本 %u 个 / 队列满 %u 次（解释见 asrPlayDrop 注释）\n",
                          (unsigned)asrPlayDrop, (unsigned)asrQDrop);
          lastRx = asrRxPkts;
        }
        lastTx = asrTxPkts; lastBytes = asrI2sBytes; lastRx = asrRxPkts; lastMs = now;
      }
    }
    // ★★HI 广播单独走 10 秒节拍（原与打印挤在同一个 1 秒定时器里，见上方长注释）
    if (now - hiT1 >= 10000) {
      hiT1 = now;
      char hi[40];
      snprintf(hi, sizeof(hi), "HI %s", WiFi.localIP().toString().c_str());
      if (xSemaphoreTake(asrTxMux, pdMS_TO_TICKS(20)) == pdTRUE) {
        IPAddress bcast(255,255,255,255);
        IPAddress sub = WiFi.localIP(); sub[3] = 255;
        // ★发到【两个端口】：
        //   4446 = 专用发现端口（给 改网络.py 用，不会和语音网关抢 4444）
        //   4444 = 语音网关那边也监听得到（顺带当"我在线"的心跳）
        for (int port = 0; port < 2; port++) {
          uint16_t P = port ? ASR_HI_PORT : ASR_PC_PORT;
          asrUdpTx.beginPacket(bcast, P);
          asrUdpTx.write((const uint8_t*)hi, strlen(hi));
          asrUdpTx.endPacket();
          asrUdpTx.beginPacket(sub, P);
          asrUdpTx.write((const uint8_t*)hi, strlen(hi));
          asrUdpTx.endPacket();
          if (!(asrPcIp == IPAddress(0,0,0,0))) {
            asrUdpTx.beginPacket(asrPcIp, P);
            asrUdpTx.write((const uint8_t*)hi, strlen(hi));
            asrUdpTx.endPacket();
          }
        }
        xSemaphoreGive(asrTxMux);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ★运行时切换声道格式（串口 afmt=0/1）：不用重烧固件就能 A/B 出"到底哪个格式能出声"
//   ★★2026-12-21（README 9.46）：重装驱动前必须先拿到 asrI2sMux —— 播放任务整个
//   写期间持锁；拿不到（正在放长音频）就放弃本次切换并提示重试，绝不带竞态硬拆。
static void asrApplyFmt(){
  if (!asrI2sMux ||
      xSemaphoreTake(asrI2sMux, pdMS_TO_TICKS(200)) != pdPASS) {
    Serial.println(F(">> ASR fmt 切换被跳过：音频正在播放（稍后再发一次 afmt= 即可）"));
    return;
  }
  const bool wasActive = asrActive;
  asrActive = false;
  if (asrI2sInstalled) {
    i2s_driver_uninstall(I2S_NUM_0);
    asrI2sInstalled = false;
    asrI2sReady = false;
  }
  xSemaphoreGive(asrI2sMux);
  // ★2026-12-17：EN 硬接 3.3V，GPIO7 已不是 M1_EN —— 旧的两行 pinMode/digitalWrite 删除。
  if (wasActive) {
    asrStart();
  }
  Serial.printf(">> ASR fmt = %s\n", (asrFmt == ASR_FMT_STEREO) ? "STEREO(4B/frame)" : "MONO(2B/frame)");
}

void asrInit(){
  asrUdpRx.begin(ASR_ESP_PORT);
  asrTxMux = xSemaphoreCreateMutex();
  asrI2sMux = xSemaphoreCreateMutex();   // ★9.46：i2s_write 与唯一卸载点之间的互斥
  asrPlayQ = xQueueCreate(ASR_QUEUE_DEPTH, sizeof(asr_play_item_t));
  if (!asrPlayQ) { Serial.println(F(">> ASR queue alloc FAILED")); return; }
  xTaskCreatePinnedToCore(asrTaskCtl,   "asrctl", 4096,  NULL, 3, NULL, 0);
  // ★2026-12-04 栈收紧省 6KB（FreeRTOS 栈从堆里一次切好，不按需增长）：
  //   asrrec 的 3 个大缓冲全是 static，栈上只有局部变量；asrply 只做 memcpy+i2s_write。
  //   ★别再往下砍：栈溢出是"莫名重启"，比内存紧张难查十倍。
  xTaskCreatePinnedToCore(asrTaskRecord,"asrrec", 7168, NULL, 4, &asrRecH, 0);
  xTaskCreatePinnedToCore(asrTaskRx,    "asrrx",  4096,  NULL, 4, &asrRxH, 0);
  xTaskCreatePinnedToCore(asrTaskPlay,  "asrply", 5120,  NULL, 4, &asrPlayH, 1);
  xTaskCreatePinnedToCore(hgTask,       "hgtimer", 3072, NULL, 2, NULL, 0);   // ★2026-12-25 沙漏到点响铃
  xTaskCreatePinnedToCore(gmTask,       "gmgame",  3072, NULL, 2, NULL, 0);   // ★2026-12-26 顶牛游戏 EVT
  // ★2026-12-21：Sophon 直连的回调注册与 sophonInit() 已整体移除。
  Serial.println(F(">> ASR ready (IDLE): only starts when fell=1; PC says HELLO to bind IP"));
}

// ===================== WiFi：STA 上网（失败自动回退 AP）=====================
// ★★2026-12-03：AP → STA。语音网关要求机器人和电脑在同一局域网，且电脑自己能上外网。
//   连不上路由器时自动开回退热点，保证手机还能进去改网络（不用拆线）。
void wifiInit() {
  // --- 从 NVS 读网络配置（没有就用默认的 "your-wifi"（占位））---
  prefs.begin("balance", false);
  wifiSsid = prefs.getString("wssid", WIFI_STA_SSID_DEFAULT);
  wifiPass = prefs.getString("wpass", WIFI_STA_PASS_DEFAULT);
  prefs.end();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);            // ★关 WiFi 省电休眠：避免 modem-sleep 周期性唤醒造成延迟抖动/丢包
  WiFi.setHostname(WIFI_MDNS_NAME);
  Serial.printf(">> WiFi STA connecting to '%s' ...\n", wifiSsid.c_str());
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < WIFI_STA_TIMEOUT_MS) {
    delay(120);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifiStaOk = true;
    IPAddress ip = WiFi.localIP();
    Serial.printf(">> WiFi STA OK  IP=%s  http://%s/  mDNS http://%s.local/  [%s]\n",
                  ip.toString().c_str(), ip.toString().c_str(), WIFI_MDNS_NAME, FW_VER);
    // ★★mDNS：地址会变，固定名字比记 IP 靠谱（手机浏览器不一定认 .local，
    //   所以屏幕上的 IP 才是最终手段 —— 两个都留着）。
    if (MDNS.begin(WIFI_MDNS_NAME)) {
      MDNS.addService("http", "tcp", 80);
      Serial.println(F(">> mDNS ready: wheelbot.local"));
    }
    // ★屏幕显示 5 秒 IP：让人抄下来去浏览器访问
    eyesShowIp(ip.toString().c_str(), 5000);
  } else {
    // --- 回退：开 AP 热点，手机还能进去改网络 ---
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(WIFI_AP_IP, WIFI_AP_IP, IPAddress(255,255,255,0));
    WiFi.softAP(WIFI_AP_SSID);   // ★无密码开放热点
    Serial.println(F("!! WiFi STA FAILED -> 开启回退热点 'WheelBot' @192.168.4.1"));
    Serial.println(F("   用网页/串口/改网络.py 填上正确的 WiFi 名和密码，重启即可"));
    eyesShowIp("192.168.4.1", 5000);
  }

  // ★★双核分工：WebServer 任务钉在 core 0（本行最后一个参数 0）；
  //   ESP32 loop() 默认跑在 core 1 → 400Hz 控制环不受 WiFi 协议栈抢占。
  //   ESP-IDF 的 WiFi/lwIP 任务本身也默认钉在 core 0，与 WebServer 同核，天然与控制环隔离。
  xTaskCreatePinnedToCore(wifiTask, "wifi", 12288, NULL, 1, NULL, 0);
}

// ===================== 电机配置（两轮共用的固定项；sensor_direction 由调用点决定）=====================
void configMotor(BLDCMotor& m, BLDCDriver3PWM& d, MagneticSensorI2C& s, Direction dir) {
  d.voltage_power_supply = SUPPLY_V;
  d.voltage_limit = volt_limit;
  d.init();
  m.linkDriver(&d);
  m.linkSensor(&s);
  m.voltage_limit = volt_limit;
  m.velocity_limit = 25.0f;
  m.torque_controller = TorqueControlType::voltage;   // 无电流采样板，只能电压模式
  m.controller = MotionControlType::torque;
  m.sensor_direction = dir;
  m.init();
}

// ===================== setup =====================
/* ★2026-12-21 修编译：用户的 core 3.x 没有 ESP.getResetReason()（EspClass 无该成员），
 *   改用 IDF 原生 esp_reset_reason() + 自写枚举名映射（这些枚举跨 3.x 版本稳定存在）。 */
static const char* resetReasonName(esp_reset_reason_t r)
{
  switch (r) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_SW:        return "SW(重启命令)";
    case ESP_RST_PANIC:     return "PANIC(程序崩溃)";
    case ESP_RST_INT_WDT:   return "INT_WATCHDOG";
    case ESP_RST_TASK_WDT:  return "TASK_WATCHDOG";
    case ESP_RST_WDT:       return "OTHER_WATCHDOG";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT(掉电)";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

void setup() {
  // ★加大串口发送缓冲：必须在 begin 之前设置。
  //   默认 256B 缓冲下，921600 波特率下一行 110 字节会塞满缓冲并阻塞主循环；
  //   给到 1024B 后打印变成"丢行"而不是"卡控制环"（丢一行打印可以接受，卡 1ms 控制环不行）。
  Serial.setTxBufferSize(1024);
  Serial.begin(SERIAL_BAUD);

  /* ★★★2026-12-11 双波特率自报 —— 专治"串口一个字都不打"。
   *   本工程波特率是 921600（115200 下一行 110 字节要 9.5ms，会打断 400Hz 控制环），
   *   而 Arduino 串口监视器默认 115200 —— 对不上时整屏乱码，很多人直接说"没有打印"。
   *   做法：先用 115200 打一行可读的提示，再切回 921600 打真正的横幅。
   *   → 两种波特率下**必然有一行能读**，现场不用再猜"是不是波特率问题"。
   *   ★USB-CDC（S3 原生 USB）忽略波特率，两行都能正常读，无害。
   *   ★begin() 二次调用在 core 3.x 里会先 end() 再重配，是安全的。 */
  Serial.begin(115200);
  delay(30);
  Serial.println();
  Serial.println(F("[115200] readable -> your monitor baud is 115200; firmware uses 921600"));
#if DBG_MIRROR
  /* ★★2026-12-17：这行提示也打到 UART0（先按 115200 起一路，dbgInit 里再切工作波特率）。
   *   旧行为提示行只走 Serial（=USB-CDC）：CDC 在编译时是开的、但用户插在 UART 桥那个口
   *   且监视器开 115200 时，ROM 行能读、之后全是 921600 的乱码 —— 看起来也像"没打印"。
   *   现在两个口 × 两种波特率，任何组合都【必然有一行可读】。 */
  Serial0.begin(115200);
  delay(5);
  Serial0.println();
  Serial0.println(F("[115200] readable -> your monitor baud is 115200; firmware uses 921600"));
#endif
  delay(40);                 // ★不用 flush()：USB-CDC 没连主机时 flush 的等待语义不可靠
  Serial.begin(SERIAL_BAUD);
  delay(30);
  // ★★2026-12-11：UART0 那一路也起来（板载 USB-UART 芯片的口）。
  //   两个 USB 口都插着的时候，从任意一个口都能看到下面这段 —— 见 dbgInit 的注释。
  dbgInit();

  /* ★★★2026-12-11 启动横幅 —— 现场"串口一个字都不打"时的分界线。
   *   · 看到这一段 = 程序至少跑到了 setup()，问题在后面某个初始化。
   *   · 一个字都没有 = 崩在全局构造 / initArduino 之前，或者根本没烧进去。
   *   ★故意打印 __DATE__/__TIME__：能立刻确认"刷进去的到底是不是刚改的这版"。
   *     上次 drawBitmap 那次就是 IDE 用内存里的旧缓冲编了旧代码，
   *     有了编译时间，这种事一眼就能排除，不用再猜。 */
  delay(150);
  dbgOut("\n================================================================\n");
  dbgOut(">> BOOT  %s  %s   (gw-only build v4)\n", __DATE__, __TIME__);
  dbgOut(">> FW_VER %s   ★屏幕上 IP 页也会显示这个版本号\n", FW_VER);
  dbgOut(">> heap=%u  psram=%u  flash=%u  cpu=%uMHz\n",
         (unsigned)ESP.getFreeHeap(),
         (unsigned)ESP.getFreePsram(),
         (unsigned)ESP.getFlashChipSize(),
         (unsigned)getCpuFrequencyMhz());
  /* ★★2026-12-21（README 9.45）：复位原因自报 —— 治"设备整个重启"没有证据的窘境。
   *   · BROWNOUT = 掉电（电池电压被 TLS/WiFi 大电流拉塌）；
   *   · *_WATCHDOG = 看门狗（某个循环卡死不打 yield）；
   *   · PANIC = 程序崩溃（ROM 会先打 Guru Meditation）。 */
  {
    const esp_reset_reason_t rr = esp_reset_reason();
    dbgOut(">> reset reason: %s\n", resetReasonName(rr));
    if (rr == ESP_RST_BROWNOUT) {
      dbgOut(">> ★上次是【掉电复位】：查电池电压/电源线路（WiFi 发射 + 电机大电流）\n");
    } else if (rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_WDT) {
      dbgOut(">> ★上次是【看门狗复位】：看它前面最后在做什么\n");
    } else if (rr == ESP_RST_PANIC) {
      dbgOut(">> ★上次是【程序崩溃】：把 ROM 的 Guru Meditation 行原样发回来\n");
    }
  }
  dbgOut(">> baud=%d  双串口镜像=%s  (SP_ENABLE 已随 Sophon 移除)\n",
         SERIAL_BAUD, DBG_MIRROR ? "开(CDC+UART0)" : "关(仅UART0)");
  dbgOut("================================================================\n");
  // ★★2026-12-11 心跳窗口：开机 60 秒内每 5 秒一行 [HB]，之后自动关。
  //   现场"串口一个字都不打"时，这条就是"程序到底跑没跑"的分界线。
  hbStopAt = millis() + 60000UL;

  // ★电池电压 ADC（GPIO10 = ADC1_CH9）：core 3.x 默认 12bit + 11dB 衰减(0~3.1V)，中点最高 1.95V 够用
  analogReadResolution(12);
  pinMode(VBAT_PIN, INPUT);

  delay(200);
  Serial.printf(">> BAUD %lu  <-- set your serial monitor to this! (send baud=115200 to change)\n",
                (unsigned long)SERIAL_BAUD);

  // ★★2026-12-03：flash 账本，启动只打一次 —— 直接回答"还能塞多少"。
  //   ★★这一版踩过坑：ESP.getFreeSketchSpace() 返回的是 **app 分区总容量**（1310720），
  //      不是剩余量！按"剩余"去读 → 误判还有 1.2MB → 加字库后编译直接 109% 超限。
  //      现在改读分区表：cap = 上限，FREE = cap - used 才是真剩余。
  //   ★字库/功能只吃这个 app 分区，和 RAM 无关；RAM 看的是 Global variables 那行。
  {
    const esp_partition_t* rp = esp_ota_get_running_partition();
    const uint32_t cap  = rp ? (uint32_t)rp->size : 0;
    const uint32_t used = (uint32_t)ESP.getSketchSize();
    const uint32_t freeKb = (cap > used) ? ((cap - used) >> 10) : 0;
    const int pct = cap ? (int)((uint64_t)used * 100u / cap) : 0;
    Serial.printf(">> FLASH chip=%uMB | app partition=%uKB | used=%uKB (%d%%) | FREE=%uKB\n",
                  (unsigned)(ESP.getFlashChipSize() >> 20), (unsigned)(cap >> 10),
                  (unsigned)(used >> 10), pct, (unsigned)freeKb);
    if (pct >= 90)
      Serial.println(F("   ★app 分区快满了 -> Tools: 换 Partition Scheme(如 Huge APP 3MB)，或裁字库"));
  }
  nvsMux = xSemaphoreCreateMutex();   // ★必须在 loadParams / wifiInit 之前建好
  loadParams();
  // ★2026-12-21：语音方案只剩 PC 网关一条路，选择页/方案打印已随 Sophon 移除。
  Serial.println(F(">> voice = PC gateway only (lay down to talk, vtest=1 for bench)"));

  // ★★2026-12-21 舵机中位初始化提前（用户报"开机舵机吓人地动一下"）：
  //   原来 servoInit() 排在 MPU/FOC 初始化之后（setup 尾部）——从上电到那一刻，
  //   GPIO1/2 是悬空输入，舵机信号线上是环境噪声/乱脉冲 → 舵机乱抽。
  //   现在参数一加载完（svo_ext_mid/svo_trim 有了）立刻输出 1500us 中位脉冲，
  //   把悬空窗口从几秒压到毫秒级。
  //   ★bootloader 阶段（上电最初 ~200ms）固件管不到；那一瞬间若还有极轻微一动，
  //   是"悬空 + 断电时腿位漂移"的正常表现，不是 bug。若想彻底无感，只能
  //   给信号线加 10k 下拉（硬件改线），暂时不必。
  servoInit();
  // ★★2026-12-04：延迟落盘任务（core0，低优先级 1）—— 参数写 flash 全部在这里做，
  //   绝不能在 400Hz 控制环里擦 flash（"切个表情包就把自己放倒"就是这么来的，见 requestSave 注释）。
  xTaskCreatePinnedToCore(saveTask, "nvsave", 4096, NULL, 1, NULL, 0);

  // --- I2C 两条总线 ---
  // ★★ 顺序陷阱：MagneticSensorI2C::init() 内部会调用 wire->begin()【无参版】，
  //   而无参 begin 会用【默认引脚 + 默认 100kHz 频率】→ 我们的 400kHz 设置会被冲掉。
  //   所以必须【先 init 再 begin】，把引脚和频率都重新设回来。
  // ★★★2026-11-01 实测：这样【还不够】。prof 打点显示读 MPU 的 14 字节要 1657us，
  //   而 400kHz 理论值只有 380us、100kHz 才是 1530us —— 说明总线其实一直在 100kHz：
  //   ESP32 core 3.x 的 TwoWire::begin() 第二次调用看到 is_initialized 就直接返回，
  //   根本不会重新配置频率。所以这里【先 end() 再 begin()】，强制走一次完整初始化。
  //   （改完必须用 prof 复核 imu 那一项：应该从 ~1650us 掉到 400~600us，总频率上 700Hz+）
  sensorA.init(&Wire);
  sensorB.init(&Wire1);
  Wire.end();                                   // ★关掉无参 begin 建的那条 100kHz 总线
  Wire1.end();
  Wire.begin(I2C_A_SDA, I2C_A_SCL, 400000);     // 总线 A：MPU6050 + MT6701-A
  Wire1.begin(I2C_B_SDA, I2C_B_SCL, 400000);    // 总线 B：MT6701-B（地址相同必须分总线）
  Wire.setClock(400000);                        // ★双保险：有些版本 begin 的频率参数不落地
  Wire1.setClock(400000);

  // 设备在线探测（MT6701 地址 0x06，MPU 0x68/0x69）
  bool encA = i2cProbe(Wire, 0x06);
  bool encB = i2cProbe(Wire1, 0x06);

  // --- MPU6050 ---
  bool mpuOK = mpuInit();
  Serial.printf(">> MPU6050 @0x%02X %s | MT6701-A %s | MT6701-B %s\n", MPU_ADDR,
                mpuOK ? "OK" : "FAIL", encA ? "OK" : "FAIL", encB ? "OK" : "FAIL");
  if (!encA || !encB) Serial.println(F("!! MT6701 not responding - check I2C wiring, and MODE pin must be in I2C mode"));
  if (!mpuOK)       Serial.println(F("!! MPU6050 not responding - check addr 0x68/0x69 and wiring"));

  // --- 陀螺零偏（开机静止 1s 求平均；roll 零点/坡面补偿已在 2026-10-29 整体移除）---
  //   ★★2026-12-22 补静止检测（实锤案例）：开机 1s 里如果机器人在动（手里拿着开机/
  //     开机时被晃/没放稳），运动会整个被当成"零偏"扣掉 → theta 持续漂移 → 平衡点
  //     大幅跑偏（实测漂到 18°），用户被迫 mid=18 硬补 —— 连带把起立姿态窗口
  //     [15,65] 顶掉（后仰 28.6° − 18° = 10.6° < 15）→ 原地起立按钮灰。重启即恢复，
  //     因为重启那次恰好放平了。现在：波动 >3°/s 判"开机在动"→ 自动重采（最多 3 次），
  //     仍不静就打醒目警告。
  float sum = 0.0f;
  bool biasStill = false;
  for (int attempt = 0; attempt < 3 && !biasStill; attempt++) {
    float mn = 1e9f, mx = -1e9f; sum = 0.0f;
    for (int i = 0; i < 200; i++) {
      readMpu();
      float g = gy;
      sum += g;
      if (g < mn) mn = g;
      if (g > mx) mx = g;
      delay(5);
    }
    if (mx - mn < 3.0f) {                 // 1s 内峰峰波动 <3°/s = 真静止（静止噪声 <0.5）
      biasStill = true;
    } else {
      Serial.printf(">> gyro bias: 开机时机器人在动(波动 %.1f°/s) → 放平别动，重采 (%d/3)\n",
                    mx - mn, attempt + 1);
    }
  }
  gBiasY = sum / 200.0f;
  Serial.printf(">> gyro bias y = %+.3f deg/s%s\n", gBiasY,
                biasStill ? "" : "  ★★采样期间一直没静止！theta 会漂，请放平后重启机器人");


  // --- 姿态估计起点用加速度计绝对角，不要从 0 爬 ---
  readMpu();
  theta = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG * psign;

  // --- ★★侧倾基准（2026-12-03）：卧倒检测的第二个轴 ---
  //   ★★直立基准 = 绝对 0 度，【绝不】取开机姿态：躺着开机也要能判倒（旧写法就栽在这）。
  //   这里只把 theta/rollLp 的起点对齐到当前姿态，避免低通从 0 慢慢爬造成"假超限"。
  rollRef = 0.0f;
  rollLp  = (upIsZ ? atan2f(ay, fabsf(az)) : atan2f(az, fabsf(ay))) * RAD2DEG;
  Serial.printf(">> IMU: ax=%+.2f ay=%+.2f az=%+.2f | up-axis=%s | 直立基准=0 deg\n",
                ax, ay, az, upIsZ ? "Z" : "Y");
  Serial.println(F("   (卧倒判据 = |theta-mid|>ftilt  或  |roll|>ftilt+10，任一方向到阈值都算倒)"));
  if (fabsf(ay) > fabsf(az))
    Serial.println(F("   ★开机时重力偏 Y 轴（现在是躺着/斜着）—— 直立基准仍按 0 度算，不影响判倒"));

  // --- 舵机固定中位 ---
  //   ★2026-12-21：servoInit() 已提前到 setup 开头（loadParams 之后立刻执行）——
  //   用户报"开机舵机吓人地动一下"：原来它排在 MPU/FOC 初始化之后，从上电到那时
  //   GPIO1/2 悬空，舵机收到噪声脉冲会乱抽。新位置见 nvsMux/loadParams 之后。

  // --- FOC ×2（电压模式：torque_controller = voltage，move() 传电压）---
  //   ★镜像安装 → 两轮 sensor_direction 必须相反，这处不对称要留在调用点上看得见
  //
  // ★★★2026-11-01 重写这一节，一次修掉两个旧 bug：
  //   【bug 1 返回值判反了】SimpleFOC 2.4.0 的 initFOC() 里 `int exit_flag = 1;` 是"默认成功"，
  //     只有失败才置 0（FOCMotor.cpp:774 起）。所以 **返回 1 = 成功、返回 0 = 失败**。
  //     旧代码写 `if (f1 != 0) 打印 failed` —— 每次开机都把成功当失败打印，
  //     真正失败（返回 0）时一声不吭，带着错的零电角直接进平衡环。
  //   【bug 2 对齐结果不缓存】见 zeroE1 声明处的长注释。
  bool zeC1 = isfinite(zeroE1), zeC2 = isfinite(zeroE2);

  configMotor(motor1, driver1, sensorA, Direction::CW);
  if (zeC1) motor1.zero_electric_angle = zeroE1;   // ★预填 → alignSensor 内部整段跳过
  int f1 = motor1.initFOC();

  // ★★2026-12-17 现场 bring-up（README 9.31，两轮实测定位）：
  //   实测矩阵：CCW+原始接线=卡死 / CW+原始接线=可用（旧机器）/ 换线后 CW+新ze=卡死
  //   → 右电机相线被用户对调后，正确配对是 CCW + 换线后重新 zcal 的零电角。
  //   ★每次动这一侧的相线或本行方向，都必须【架空 zcal 重标】再 eq 验证，顺序不能省。
  configMotor(motor2, driver2, sensorB, Direction::CCW);
  if (zeC2) motor2.zero_electric_angle = zeroE2;
  int f2 = motor2.initFOC();

  if (f1 == 0) Serial.println(F("!! motor1 initFOC FAILED (returned 0) -> check MT6701-A / pole pairs / phase order"));
  if (f2 == 0) Serial.println(F("!! motor2 initFOC FAILED (returned 0) -> check MT6701-B / pole pairs / phase order"));
  Serial.printf(">> FOC: motor1 %s ze=%.3f | motor2 %s ze=%.3f\n",
                zeC1 ? "CACHED" : "FRESH ", motor1.zero_electric_angle,
                zeC2 ? "CACHED" : "FRESH ", motor2.zero_electric_angle);

  // ★这次真的对齐过（不是从缓存读的）才落盘。否则只是把缓存又写一遍，多一次擦写。
  if ((!zeC1 || !zeC2) && f1 != 0 && f2 != 0) {
    zeroE1 = motor1.zero_electric_angle;
    zeroE2 = motor2.zero_electric_angle;
    prefs.begin("balance", false);
    prefs.putFloat("ze1", zeroE1);
    prefs.putFloat("ze2", zeroE2);
    prefs.end();
    Serial.printf(">> zero_electric_angle SAVED ze1=%.3f ze2=%.3f -> next boot skips alignment\n", zeroE1, zeroE2);
    Serial.println(F(">> * 从此开机不再通电对齐，也就不会再出现\"这反那反\"。换电机/磁铁后发 zcal 重标。"));
  }

  // ★★失败必须【锁停】：带着错的零电角进平衡环 = 两轮乱转 = 必摔。
  //   旧版只打印一行，然后照跑 —— 这是"开机偶尔反向"能造成事故的原因。
  if (f1 == 0 || f2 == 0) {
    running = false;
    Serial.println(F("!!! ================ FOC INIT FAILED ================"));
    Serial.println(F("!!! Motors DISABLED. RAISE THE ROBOT, then power cycle to re-align."));
    Serial.println(F("!!! If it keeps failing: check MT6701 wiring / MODE pin / pole pairs."));
    Serial.println(F("!!! ★但【语音/卧倒】仍然可用：手动把机器人放倒(fell=1)就会自动开麦；台架测试发 vtest=1"));
  }
  focReady = (f1 != 0 && f2 != 0);   // ★2026-12-03：run 命令的闸门（FOC 没过就不许出力）

  // ★把限幅同步到库（setup 里也要调一次，保证和 NVS 读出来的值一致）
  applyVoltLimit();

  // ===================== ★开机自检汇总（2026-11-01）=====================
  //   用户口径："这个不是每次开机都应该在检查么"。以前开机是各模块各打各的，
  //   散在五六处、没有一句结论，出问题时要在几十行里自己拼。现在合成一张表 + 一个总判。
  //   ★它只做【诊断汇总】，不改变任何行为：该拦截的（FOC 失败）上面已经锁停了。
  //   ★新板/换线后的读法：先看这张表，7/7 才轮到调参；不是 7/7 先修硬件，别碰 kp/kd。
  {
    bool okMpu = mpuOK, okEncA = encA, okEncB = encB;
    bool okF1  = (f1 != 0), okF2 = (f2 != 0);      // ★1=成功 0=失败（库的语义，别再看反）
    int  pass  = okMpu + okEncA + okEncB + okF1 + okF2 + svoOk[0] + svoOk[1];
    Serial.println(F(">> ================ SELF-CHECK ================"));
    Serial.printf(">>   MPU6050   %s   addr 0x%02X  gyro bias %+.2f deg/s\n",
                  okMpu ? "OK  " : "FAIL", MPU_ADDR, gBiasY);
    Serial.printf(">>   MT6701-A  %s   bus A  SDA%d SCL%d\n", okEncA ? "OK  " : "FAIL", I2C_A_SDA, I2C_A_SCL);
    Serial.printf(">>   MT6701-B  %s   bus B  SDA%d SCL%d\n", okEncB ? "OK  " : "FAIL", I2C_B_SDA, I2C_B_SCL);
    Serial.printf(">>   FOC m1    %s   %s ze=%.3f rad\n", okF1 ? "OK  " : "FAIL",
                  zeC1 ? "CACHED" : "FRESH ", motor1.zero_electric_angle);
    Serial.printf(">>   FOC m2    %s   %s ze=%.3f rad\n", okF2 ? "OK  " : "FAIL",
                  zeC2 ? "CACHED" : "FRESH ", motor2.zero_electric_angle);
    Serial.printf(">>   servo 1/2 %s   LEDC %s/%s @%dHz\n",
                  (svoOk[0] && svoOk[1]) ? "OK  " : "FAIL",
                  svoOk[0] ? "on" : "OFF", svoOk[1] ? "on" : "OFF", SERVO_FREQ);
    // ★2026-12-04 修正误报：这张表在 wifiInit() 之前打印，此刻 wifiStaOk 必然 false、
    //   ip 必然 0.0.0.0。旧版这里直接报 "FALLBACK / STA 连不上"，用户会以为网络坏了。
    //   真实结果看后面 wifiTask 打的 "WiFi STA OK IP=..."。
    Serial.println(F(">>   WiFi      --     尚未初始化（wifiInit 在 READY 之后执行，结果看下面 WiFi STA 那行）"));
    Serial.printf(">>   kp=%.2f kd=%.3f (kd/kp=%.3fs) kps=%.2f kis=%.3f\n",
                  kp_bal, kd_bal, (kp_bal > 0.001f ? kd_bal / kp_bal : 0.0f), kp_spd, ki_spd);
    Serial.printf(">>   poseHold=%s  %s\n", poseHold ? "ON " : "OFF",
                  poseHold ? "待机/语音时旁路速度环+偏航环（被推/被拧不回原位，hold=0 可关）"
                           : "旧行为：速度环+偏航环工作（被推会往回走）");
    Serial.printf(">>   mid=%.2f  vlim=%.1fV (user %.1f / bus %.1f)  sign=%.0f/%.0f/%.0f\n",
                  mid_angle, volt_limit, vlim_user, bus_volt, sign_all, sign1, sign2);
    if (pass == 7) {
      Serial.println(F(">>   => 7/7 PASS   balancing ENABLED"));
      if (!zeC1 || !zeC2) {
        // ★首次标定必须当场验证，否则错值会被存进 NVS、从此"这个轮子永远反着"
        Serial.println(F(">>   !! FIRST ALIGNMENT just ran and was SAVED. Verify it before trusting:"));
        Serial.println(F(">>      keep it RAISED, send 'eq' -> the two wheels must turn the SAME way"));
        Serial.println(F(">>      if one is reversed, send 'zcal' (still raised) to re-align"));
      }
      Serial.println(F(">>   next: 'st'=live state  'zshow'=zero-angle  'eq'=L/R check"));
    } else {
      Serial.printf(">>   => %d/7 PASS   !!! FIX THE 'FAIL' LINES ABOVE FIRST !!!\n", pass);
    }
    Serial.println(F(">> ============================================"));
  }

  Serial.println(F(">> ===== BALANCE CONTROLLER READY ====="));
  // ★★2026-11-05：屏幕必须【先于 WiFi】初始化（排障定序，不要换回去）。
  //   能点亮的独立工程 TFT_EYES 是「无 WiFi、堆很空、RF 安静」；test_balance2 一直不亮，
  //   差别就在这三者。WiFi.softAP() 会吃掉一大块内部堆并起 RF，之后再 new GFX + 10240 栈
  //   的 eyes 任务，极端情况下 xTaskCreate 会失败 → 屏永远黑。先初始化屏，
  //   开机 splash（MakerBaby logo 2 秒）也发生在 WiFi 起之前：看到 logo 但随后变黑 = 供电/RF 被 WiFi 拖垮，证据最干净。
  //   ★splash 里的 delay(3000) 是【故意阻塞】的：setup 阶段电机还没使能，只是开机时间多了 3s，不影响平衡。
  eyesInit();   // ★TFT 眼睛（core 0 任务）；没插屏/没装库只打印一行，不影响平衡
  wifiInit();   // ★启动 WiFi（core 0 任务）；连不上也不影响平衡环，仅串口提示
  asrInit();    // ★语音：只建任务 + 绑定 UDP 4445；I2S 引脚在卧倒前【完全不碰】
  Serial.printf(">> kp=%.3f kd=%.4f kps=%.3f kis=%.4f mid=%.2f vlim=%.2f sign=%.0f/%.0f/%.0f\n",
                kp_bal, kd_bal, kp_spd, ki_spd, mid_angle, volt_limit, sign_all, sign1, sign2);
  Serial.printf(">> motor1 zero_e=%.3f  motor2 zero_e=%.3f\n",
                motor1.zero_electric_angle, motor2.zero_electric_angle);
  Serial.println(F(">> STEP 1: upright PD only (kps=0 kis=0). raise kp until it pushes back, then add kd to stop oscillation."));
}

// ===================== loop =====================
uint32_t lastUs = 0;
uint32_t lastSpdUs = 0;   // ★速度环上次执行的 micros（定周期，见 SPD_PER_US）

void loop() {
  // --- dt ---
  uint32_t us = micros();
  float dt = (us - lastUs) * 1e-6f;
  lastUs = us;
  if (dt <= 0.0f || dt > 0.05f) dt = 0.001f;
  loopHz = 0.95f * loopHz + 0.05f * (1.0f / dt);

  // --- 电池电压采样（内部 200ms 节流；只在 bv_auto 时覆盖 bus_volt 并同步限幅）---
  sampleBatteryVolt();

  // --- IMU + 互补滤波 ---
  readMpu();
  // --- ★★2026-12-05 水平尺读数（只在屏幕处于水平尺模式时才真算）---
  levelUpdate();
  // --- ★★2026-12-11 三轴定轴向导 + 串口心跳（都不受页面限制）---
  //   ★axm：现场定轴用（原始三轴，不做任何映射）；hb：确认串口/程序活着。
  //   两个都自带节流（200ms / 5s），挂在 400Hz 的 loop 里代价可以忽略。
  axMonUpdate();
  hbUpdate();
  // --- ★2026-12-18 imutest 三轴直读（README 9.33.2；stage==0 零开销，只读不动控制量）---
  imuTestUpdate();
  // --- ★★2026-12-04 晚：摇动/敲击峰检测（唤醒用，变量说明见文件上部）---
  //   ★放在 readMpu() 之后：只读 ax/ay/az，不碰任何控制量，对平衡环的影响只是几个浮点比较。
  //   ★出的是"带符号的峰序列"：摇动 = + − + − 交替，敲击 = 同号尖峰。
  {
    static float    aLp   = 1.0f;     // |a| 慢速均值（τ≈125ms @400Hz）
    static float    pkVal = 0.0f;     // 正在跟踪的峰（带符号）
    static uint32_t pkMs  = 0;
    static uint32_t lastPushMs = 0;   // ★上一条真正上报的峰的时刻（最小心距用）
    static bool     armed = true;     // true = 等下一次"越过阈值"
    static uint32_t monMs = 0;

    const float aMag = sqrtf(ax * ax + ay * ay + az * az);
    aLp += 0.02f * (aMag - aLp);
    const float aAc = aMag - aLp;     // 交流分量：摇动时在 ± 之间来回
    const float aa  = fabsf(aAc);

    if (shkMon && aa > shkPeak) shkPeak = aa;      // 校准用

    if (armed)
    {
      if (aa > peakThr) { pkVal = aAc; pkMs = millis(); armed = false; }
    }
    else if (aa > fabsf(pkVal))
    {
      pkVal = aAc; pkMs = millis();                // 同一个峰还在长高
    }
    else if (aa < fabsf(pkVal) * 0.5f)
    {
      // ★★2026-12-05：**最小心距**。摇/敲是人类动作，最快也就 8Hz（半周 60ms+）；
      //   比这更快的一定是"振动"不是"动作"—— 尤其是**喇叭自己出声时壳体在抖**，
      //   那种振动会让这里 2~3ms 出一个峰，一秒几百个 → 上行 PEAK 洪泛 →
      //   和音频包抢同一个 UDP 发送锁 → 音频被拖慢/丢掉 → 现场表现就是"几乎认不出了"。
      if (millis() - lastPushMs >= PEAK_MIN_GAP_MS) {
        shkPush(pkMs, pkVal);
        lastPushMs = millis();
      }
      armed = true; pkVal = 0.0f;
    }
    else if (millis() - pkMs > 250)
    {
      // ★兜底：峰迟迟不回落到一半（被下一段运动接上了），最多 250ms 强制结案。
      //   没有这条，一次长摇只会输出一个峰，节奏信息全丢 → 认不出"摇三下"。
      if (millis() - lastPushMs >= PEAK_MIN_GAP_MS) {
        shkPush(pkMs, pkVal);
        lastPushMs = millis();
      }
      armed = true; pkVal = 0.0f;
    }

    if (shkMon && millis() - monMs >= 500)
    {
      monMs = millis();
      Serial.printf(">> shk: |aAc|peak=%.3fg thr=%.3fg  (aAc=%+.3f aLp=%.3f)\n",
                    shkPeak, peakThr, aAc, aLp);
      shkPeak = 0.0f;
    }
  }
  float theta_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG * psign;  // 加速度计绝对角
  float raw_resid = gy - gBiasY;                 // ★未乘 psign 的残差：零偏自适应必须用它
  // 静止时慢速在线吸收零偏残余，杜绝零偏累积成持续漂移
  if (fabsf(raw_resid) < 3.0f) gBiasY += 0.0001f * raw_resid;
  gyro_dps = raw_resid * psign;
  theta = ALPHA * (theta + gyro_dps * dt) + (1.0f - ALPHA) * theta_acc;

  // --- ★★滚转角（卧倒检测第二轴，2026-12-03）---
  //   直立基准恒为 0（绝对量），竖直分量取绝对值 → 装反也不会翻 180°。
  //   ★低通系数 0.08：500Hz 下时间常数约 25ms —— 摔倒过程 ~0.2s 跟得上，
  //     同时把"加速/刹车带来的线性加速度"这种高频污染压掉一大半。
  rollDeg = (upIsZ ? atan2f(ay, fabsf(az)) : atan2f(az, fabsf(ay))) * RAD2DEG;
  rollLp += 0.08f * angDiff(rollDeg, rollLp);
  // --- ★★2026-12-25 沙漏计时器（只在沙漏页面工作时才算，零额外开销）---
  hourglassUpdate();
  // --- ★★2026-12-26 顶牛游戏（结束判定/屏幕镜像/自动退场，零额外开销在非游戏页）---
  gmUpdate();
  // --- ★★2026-12-30 裁判转盘（真心话大冒险：相位机/让位/停稳事件，零额外开销在非转盘态）---
  jsUpdate();

  // --- 遥控通道（网页摇杆下发，超时自动归零）---
  {
    bool ctrlAlive = (millis() - cmd_ms) < CMD_TIMEOUT;
    // ★诊断：每次"活着→超时"翻转 +1。原地转圈 10 秒看这个增量：
    //   >10  → /ctrl 真在被饿（WiFi RTT / core0 忙），该往网络侧查；
    //   ==0  → 舵机回中位不是超时造成的，去查舵机/动作准入那一路。
    //   ★只统计翻转边沿，不是统计"超时帧数"——否则一断连就涨几千，看不出次数。
    if (ctrlWasAlive && !ctrlAlive) cmdDropCnt++;
    ctrlWasAlive = ctrlAlive;
    // ★包间隔的峰值（每个打印周期结算）：这是"网络到底卡不卡"的唯一硬指标
    if (cmd_ms != 0) {                                 // 开机没收到过包时不统计（否则显示 60 秒）
      uint32_t gap = millis() - cmd_ms;
      if (gap > 60000UL) gap = 60000UL;          // 手机没连时别让它撑爆
      if (gap > gapMax) gapMax = gap;
    }
    float tvx  = ctrlAlive ? cmd_vx  : 0.0f;
    float tyaw = ctrlAlive ? cmd_yaw : 0.0f;

    // ★★前进/后退的转向方向【相同】（2026-11-03 实车纠正；"倒车 yaw 取反"的旧做法已删，
    //   tyaw 全程等于遥控给的方向，没有按 vx 符号做的分支）。
    // ★★动作期间遥控一律归零：三个动作都是"原地"语义，
    //   摇杆会让它一边走一边表演，姿态必崩（尤其是起身/转圈时）。
    if (actId != ACT_NONE) { tvx = 0.0f; tyaw = 0.0f; }
    // ★★2026-12-21 语音行程指令推进（go= / turn=）：优先级盖过摇杆（行程中摇杆无效），
    //   每帧刷新 cmd_ms（否则 400ms 超时把目标归零）。完成后把目标清零，靠 DEC 斜坡刹停。
    if (autoDrv) {
      cmd_ms = millis();
      // ★行程速度只用一半 v_max：满速阶跃会把平衡顶到 toff 饱和（±8°）——
      //   实测（9% 电量）整车剧烈挣扎、Err 摆到 ±16°，里程计根本攒不出进度。
      //   半速足够稳，走了多少厘米由里程计兜底，快慢不重要。
      tvx  = autoDrvDir * v_max * 0.5f;
      tyaw = 0.0f;
      // ★★完成判据 v4（2026-12-21 终版）：改用【指令里程】——积分"实际下发的速度目标"，
      //   与轮速传感器完全解耦。为什么放弃轮速里程：实测（9% 电量）平衡环在行驶中
      //   bang-bang 搏斗，wheel_speed 以 ±20~30 rad/s 高频正负摆动、均值≈0 —— 轮速
      //   积分永远攒不到目标（抱起来空转也一样：前抽+后抽净值为零）。指令里程是
      //   确定性的：以 0.5·v_max 匀速走完 target 需要多久，到点就停，误差只有
      //   加速斜坡那 0.4s，与打滑/挣扎/空转全部无关。
      autoDrvAccCmd += tvx * dt;
      const float progCmd = fabsf(autoDrvAccCmd);
      // 轮速里程降级为调试参考（看真实滚动量，不再参与完成判断）
      autoDrvAcc += wheel_speed * WHEEL_R_M * dt;
      const float progEnc = autoDrvAcc * autoDrvDir * (odoFlip ? -1.0f : 1.0f);
      const uint32_t capMs = (uint32_t)(autoDrvTgtRad * 1200.0f) + 4000UL;
      // ★1Hz 进度打印：cmd=指令里程（完成判据） enc=轮速里程（真实滚动参考）
      static uint32_t goDbgT0 = 0;
      if (millis() - goDbgT0 > 1000) {
        goDbgT0 = millis();
        Serial.printf(">> go: cmd %.1f / %.1f cm | enc %.1f cm  (%lums)\n",
                      progCmd * WHEEL_R_M * 100.0f, autoDrvTgtRad * WHEEL_R_M * 100.0f,
                      progEnc * WHEEL_R_M * 100.0f,
                      (unsigned long)(millis() - autoDrvT0));
      }
      if (progCmd >= autoDrvTgtRad) {
        autoDrv = false; tvx = 0.0f;
        Serial.printf(">> GO done: %.1fcm (enc %.1fcm) @%lums\n",
                      progCmd * WHEEL_R_M * 100.0f, progEnc * WHEEL_R_M * 100.0f,
                      (unsigned long)(millis() - autoDrvT0));
        asrSendEvt("GO");
      } else if (millis() - autoDrvT0 > capMs) {
        autoDrv = false; tvx = 0.0f;
        Serial.printf(">> GO TIMEOUT @%lums (cmd %.1fcm) —— 不该发生，查 v_max 是否为 0\n",
                      (unsigned long)(millis() - autoDrvT0), progCmd * WHEEL_R_M * 100.0f);
        asrSendEvt("GO");
      }
    }
    if (autoTurn) {
      cmd_ms = millis();
      tvx  = 0.0f;
      // 用 |Δhdg|（轮速差积分的航向估计）判转够没有 —— 绝对值，天然免符号校准。
      //   ★2026-12-21 校准系数：实测发 turn=90 机器人转了 ~180 —— hdg 积分的轮距
      //   常数比实车小一倍（估计值只有物理角的一半），乘 turnEstScale 修正。
      //   细调：转多了调小 tsc、转少了调大 tsc（串口 tsc= / NVS 持久化）。
      const float prog = fabsf(hdg - autoTurnHdg0) * turnEstScale;
      const float rem  = autoTurnTgt - prog;
      // ★★2026-12-22 惯性刹车（用户实测 turn=90 总转过头）：不是陀螺仪没在用——
      //   hdg 本来就是陀螺角速率积分；问题是原来【恒速】转到位才撤压差，
      //   车身带着角动量继续滑。改 P 控减速：压差 ∝ 剩余角，接近目标逐渐收油，
      //   残余动量小了自然停准。0.012V/°：90° 时 0.61V（≈原满速），最低 0.10V
      //   爬行防卡，到位判据 rem ≤ 3°。
      float uy = rem * 0.012f;
      if (uy < 0.10f) uy = 0.10f;
      if (uy > yaw_max * 0.85f) uy = yaw_max * 0.85f;
      tyaw = (autoTurnYaw < 0.0f) ? -uy : uy;    // 方向沿用 autoTurnYaw 的符号
      const uint32_t capMs = (uint32_t)(autoTurnTgt * 45.0f) + 4000UL;
      if (rem <= 3.0f) {
        autoTurn = false; tyaw = 0.0f;
        Serial.printf(">> TURN done: %.0fdeg @%lums\n", prog, (unsigned long)(millis() - autoTurnT0));
        asrSendEvt("TURN");
      } else if (millis() - autoTurnT0 > capMs) {
        autoTurn = false; tyaw = 0.0f;
        Serial.printf(">> TURN TIMEOUT @%lums (%.0f/%.0f deg) —— 打滑?\n",
                      (unsigned long)(millis() - autoTurnT0), prog, autoTurnTgt);
        asrSendEvt("TURN");
      }
    }
    // ★★非对称积分（2026-10-29 改写，取消"瞬断分支"）：
    //   规则只有一条 —— 【往目标靠，但每帧最多走 rate·dt】；
    //   rate 按"是在加油还是在收油"选：
    //     同号且 |目标| > |当前|  → 加油（ACC，慢）
    //     其它（含目标=0、含换向）→ 收油（DEC，快）
    //   ★换向时靠 DEC 一路收过 0，不存在"一帧从 +8 跳到 -8"。
    //   ★目标=0 必须落到 DEC 分支：否则松手会按 ACC 慢慢溜，刹不住。
    {
      bool vxAcc = (fabsf(tvx) > fabsf(cmd_vx_lp) + 1e-4f) && (tvx * cmd_vx_lp >= 0.0f);
      // ★★★2026-11-02 【把速度斜坡夹到倾角权限以内】——"要求的速度"和"能给的倾角"必须对得上。
      //   a_max = g·tan(tmax)，轮角加速度上限 = a_max / WHEEL_R_M。
      //   实测（tmax=5°, r=27.5mm）：上限 ≈ **31.2 rad/s²**（旧注释 21.5 是 r=40mm 时代的）。
      //   而原来的 vacc=40 / vdec=80 分别要求 1.6 / 3.2 m/s²
      //   → 需要倾 9.3° / 18.1° 才能做到，**是 tmax 的 2~3.6 倍**
      //   → 速度环整段饱和在 ±tmax → bang-bang → 冲-停-冲-停（波浪式前进的量化解释）。
      //   ★夹住之后起步到满速约 13.5/21.5 ≈ 0.63s，比原来"要求的"慢，但那是**真能做到**的；
      //     原来那 40/80 只是"要求"，车从来没跟上过，只是把自己顶到限幅。
      float aAuthRd = ACC_AUTH();
      float rvx  = vxAcc ? fminf(cmd_acc_vx, aAuthRd) : fminf(cmd_dec_vx, aAuthRd);
      cmd_vx_lp += constrain(tvx - cmd_vx_lp, -rvx * dt, rvx * dt);

      bool yawAcc = (fabsf(tyaw) > fabsf(cmd_yaw_lp) + 1e-4f) && (tyaw * cmd_yaw_lp >= 0.0f);
      float ryaw  = yawAcc ? CMD_ACC_YAW : CMD_DEC_YAW;
      cmd_yaw_lp += constrain(tyaw - cmd_yaw_lp, -ryaw * dt, ryaw * dt);
    }
  }

  // --- ★★2026-12-25 原地保持判定（pose hold）：待机/语音（没有摇杆/自动行程/动作）时
  //     【整套旁路速度环 + 偏航环】，只用直立 PD 站立 → 被推走就停在新位置、被拧到哪就朝哪。
  //     摇杆一动、语音"走/转"行程、动作、停机、摔倒时自动让位给原来的控制环。
  bool holdCtrlOn = (millis() - cmd_ms) < CMD_TIMEOUT;
  bool holdFree = poseHold && running && !fell && (actId == ACT_NONE)
               && !autoDrv && !autoTurn
               && (gmState == 0)                       // ★9.56 顶牛中偏航也跟随（不掰回）
               && (!holdCtrlOn || (fabsf(cmd_vx) < 0.05f && fabsf(cmd_yaw) < 0.05f))
               && fabsf(cmd_vx_lp) < 0.05f && fabsf(cmd_yaw_lp) < 0.05f;

  // --- ★方向保持环（heading hold）：只动左右【差】，不动共同的 U ---
  //   ★"松开方向盘"语义：用户在打方向（|cmd_yaw_lp| 大）、动作中、停机、摔倒时，
  //     目标直接跟随当前朝向 —— 【转向时不跟用户抢】。
  //   ★★2026-11-19 手感修正：原来的 release 一跌破阈值就锁 hdg_tgt，
  //     但电机/车身惯性还在转，锁定后方向环把多转的角度往回拽 = "松手往回走一点"。
  //     现在改成【下降沿后延迟 yaw_hold_ms 再锁定】：期间目标继续跟随 hdg（方向环不介入），
  //     让惯性自然转完，窗口结束时那一刻的朝向才作为保持目标 → 过程连贯、不回拽。
  //   ★纯 P：没有积分就没有 windup，也不会和位置环/速度环抢同一根轴。
  {
    yaw_corr = 0.0f;
    bool steering = (fabsf(cmd_yaw_lp) > YAW_FREE_V);          // 用户正在打方向
    // ★★2026-12-25：holdFree 时也强制跟随（=撤销偏航保持：被人拧了不拧回去）
    bool hardFree = (!running) || fell || (actId != ACT_NONE) || holdFree; // 停机/摔倒/动作/原地保持：强制跟随，不保持

    if (hardFree || steering) {
      // 打舵中 / 不可保持：目标跟随当前朝向，并撤销任何待锁定计时
      hdg_tgt = hdg;
      yawReleaseT0 = 0;
    } else {
      // 松手且正常运行：检测"打舵→松手"下降沿，启动延迟锁定
      if (yawReleaseT0 == 0) yawReleaseT0 = millis();
      uint32_t heldMs = millis() - yawReleaseT0;
      if (heldMs < (uint32_t)yaw_hold_ms) {
        // 惯性窗口内：目标继续跟随，方向环不介入（这是"不回拽"的关键）
        hdg_tgt = hdg;
      } else if (kyaw > 0.001f) {
        // 窗口结束：此刻 hdg_tgt 已被跟随到 hdg，冻结它作为新目标并开始保持
        float e = hdg_tgt - hdg;
        if (fabsf(e) > YAW_GIVEUP_DEG) {
          hdg_tgt = hdg;                       // 打滑/被搬动 → 放弃这次保持，重新基准
        } else if (fabsf(e) > YAW_P_DEAD) {
          yaw_corr = kyaw * (e - (e > 0.0f ? YAW_P_DEAD : -YAW_P_DEAD));
          yaw_corr = constrain(yaw_corr, -YAW_P_MAX, YAW_P_MAX);
        }
      }
    }
  }

  // ★2026-12-21：位置环整体删除（见文件上部说明）。
  //   历史记录：bumpT0/movingExt 判"被推"的 250ms 持续时间判据在这里诞生，
  //   曾用于区分"平衡微摆尖峰"与"真推撞" —— 以后要做"碰一下就停"类功能可参考 README 9.35。

  // --- 速度环 PI（★固定 10ms 周期 = 100Hz，与主循环频率解耦，见 SPD_PER_US 说明）---
  {
    uint32_t nSpdUs = micros();
    if (lastSpdUs == 0) lastSpdUs = nSpdUs;        // ★第一次只记基准：否则首个间隔是"开机至今"
    if (nSpdUs - lastSpdUs >= SPD_PER_US) {
      float sdt = (nSpdUs - lastSpdUs) * 1e-6f;    // ★实测间隔，不用"本帧 dt × 帧数"近似
      lastSpdUs = nSpdUs;
      // ★★9.59d（业主定案）：12-25 的"原地保持旁路"整体删除 ——「速度的 PID 不就是
      //   让他稳定在原地的么，把其他的部分全部删除，就是 12-25 之前的」。
      //   旁路的物理缺陷：倾角恒 0 = 只有直立环扶正，被推之后没有任何环节刹轮子，
      //   车带着被推出来的速度一直溜（"沿着碰它的方向永远走"）。
      //   现在速度环【永远在线】：待机 vdes=0 → 被推 = PI 主动刹停站住（12-25 之前
      //   的原版行为，"被人轻推 → 刹住回位"）。holdFree 仅保留给【偏航】：
      //   待机被拧到哪就朝哪（业主认可的方向行为，方向保持环 hardFree 用它）。
      // --- ★★9.58 顶牛：gmStep 只跑里程计/状态机（10ms 层，dt 准，见 2331 的教训），
      //     控制环【照常跑】—— 下面只用 gmVdes 接管速度目标，PI/前馈/D 原版全力工作。
      if (gmState == 2 && running && !fell) {
        gmStep(sdt);
      }
      float vdes = cmd_vx_lp;
      if (gmState == 2 && running && !fell) vdes = gmVdes;   // ★顶牛接管（HOLD=回原点 / CHARGE=全力搡）
      // ★★★速度环符号：已实测定案（2026-11-03），不要再改这一行。
      //   证据：摇杆前进 → toff 为负；被人轻推 → 刹住回位。两条同时成立才算数。
      //   ★2026-11-02 曾按纸面推翻它，实车变成"要么往前冲、要么往后冲"：toff→theta→U→轮→车身
      //     这条链有 3 个符号环，其中"轮往前转→车身往后倒"是反直觉物理，纸面在那一环翻号。
      //   ★符号链 ≥3 环时只能实测（判据=前进时 toff 符号 + 轻推能否刹住），不要再拿注释反推。
      float verr = (vdes - wheel_speed) * sign_all;   // ★★已实测定案，不要再改（见下）
      // ★★★松手后冻结速度环积分（修"平衡着忽然往后猛退一下"）。
      // ★冻结窗口从摇杆【回中那一刻】起算 SPD_FREEZE_MS(500ms)，与轮速无关。
      //   两次失败别退回去：① |cmd|≤0.30 就泄 → 站着没有 I，坡上必溜（verr=5/0.35≈14rad/s≈0.57m/s）；
      //   ② 用"|轮速|>0.6 算滑行"→ 坡上后溜 11~18rad/s 也被判成滑行，病被自己的判据排除。
      //   判据必须用原始 cmd_vx：斜坡 cmd_vx_lp 要 0.42s 才归零，会漏掉要防的那一段。
      //   ★2026-12-21：原"posHold 接管期间同样冻结"分支随位置环删除 —— 0.95/10ms 的
      //   缓放只服务松手窗口，语义不变（那条分支本来就是 9.35 为双积分振荡加的）。
      {
        if (fabsf(cmd_vx) > 0.30f) relT0 = 0;            // 摇杆一动就结束窗口
        else if (relT0 == 0)       relT0 = millis();     // 刚回中 → 起计时
        bool relWin = (relT0 != 0) && ((millis() - relT0) < (uint32_t)SPD_FREEZE_MS);
        bool spdIdle = relWin && running && !fell && (actId == ACT_NONE);
        if (spdIdle) {
        // 0.95 本来就是按"每 10ms 一次"设计的（τ≈195ms），改定周期后第一次名副其实。
        spd_int *= 0.95f;
        iSat = false;                                // 泄放中 → 一定不在钳位
      } else {
        spd_int += verr * sdt;                       // ★真实时间：主循环频率怎么变都不影响积分速率
        // ★抗饱和按【输出倾角】算，不按积分本身：旧写法硬编码 ±10，kis=0.8 时单独就能顶满
        //   max_tilt，P 项没有说话的机会 → 等效 bang-bang → "冲一段、调一段"的波浪。现 I 恒占 40%。
        float iLim = (ki_spd > 1e-4f) ? (0.40f * max_tilt / ki_spd) : 0.0f;
        spd_int = constrain(spd_int, -iLim, iLim);
        iSat = (iLim > 0.0f) && (fabsf(spd_int) > 0.98f * iLim);
      }
      }   // ← 结束"松手冻结窗口"作用域（relWin / spdIdle 不外泄）
      // ★★★前馈倾角（2026-11-02）：把【想要的加速度】直接翻译成【该摆的姿态】a=g·tanθ。
      //   a_des 取速度斜坡当前斜率 dvdes/dt：斜坡一启动就知道要多少倾角，不用等轮速落后；
      //   P/I 只剩修残差，于是能调很小。缺它则反馈天生慢一拍 —— 误差小→倾角不够（走得懒），
      //   误差大→顶到 tmax（冲），中间没有"刚好" → 只能冲、停、冲。
      //   ★必须低通 τ=100ms：斜坡结束那刻 a_des 是阶跃，不过滤会在 theta_target 上砸 5° 台阶。
      //   ★toff<0 = 物理前进方向，所以"往前加速"对应 θ_ff 为负 → 前面加负号。
      {
        const float TAU_FF = 0.10f;
        const float aAuth  = ACC_AUTH();
        float aDes = (vdes - vdesPrev) / sdt;        // rad/s²（轮），斜坡给的"想要的加速度"
        vdesPrev = vdes;
        aDes = constrain(aDes, -aAuth, aAuth);
        float ffRaw = -RAD2DEG * atanf(aDes * WHEEL_R_M / G_MPS2) * ff_gain;
        tilt_ff += (ffRaw - tilt_ff) * (sdt / (TAU_FF + sdt));   // 一阶低通
        if (ff_gain < 1e-3f) tilt_ff = 0.0f;                     // ffg=0 → 彻底关掉（A/B 用）
      }
      // ★★2026-12-21 速度环 D 项（kds，用户提议）：对 verr 求导 ≈ 轮加速度反馈，
      //   比 P 提前一拍出力 → 给"PI 刹过头→反向漂"的低频极限环（±3cm 摆动）加阻尼。
      //   ★和 P 用同一个 verr：P 的符号已实测定案，D 用同一变量、同一符号约定，
      //     不再单独走一遍符号栈（纸面推 3 环符号必然翻车，见 verr 上面的教训）。
      //   ★求导必须低通（编码器量化噪声经微分放大），τ=80ms；钳位 ±2° 防尖峰顶满 tmax。
      //   ★调法：kds=0.02 起步 → 摆幅变小继续 +0.02 → 出现高频细抖/嗡嗡声就退回一档。
      //     开车起步"点头"变明显也是 D 加过头（它在跟着指令加速度出力，ff 已管这段）。
      //   ★极限：D 治不了静摩擦引起的"停在哪算哪"（那是 PI 死区），只能压摆动幅度。
      float dSpdTerm = 0.0f;
      {
        const float dRaw = (verr - verrPrevSpd) / sdt;
        verrPrevSpd = verr;
        dErrFSpd += (dRaw - dErrFSpd) * (sdt / (0.08f + sdt));   // 一阶低通 τ=80ms
        dSpdTerm = constrain(kds_spd * dErrFSpd, -2.0f, 2.0f);
        if (kds_spd < 1e-4f && kds_spd > -1e-4f) dSpdTerm = 0.0f;  // kds=0 → 彻底旁路
      }
      // ★三项相加后再一起夹到 ±max_tilt：前馈占"意图"、P 占"残差"、I 占"静差"、D 占"阻尼"。
      tilt_offset = constrain(tilt_ff + kp_spd * verr + ki_spd * spd_int + dSpdTerm,
                              -max_tilt, max_tilt);
      // ★9.59d：原地保持旁路已删（原 else 分支闭合括号随之移除）
    }   // ← 定周期闸门
  }     // ← 局部作用域：sdt / nSpdUs 不外泄

  // --- 直立环 PD（★含腿长增益调度：腿一抬高，kp/kd 按 ℓ 比例同增，见 updateKScale）---
  float theta_target = mid_angle + tilt_offset;
  U = kp_bal * (theta - theta_target) + kd_bal * gyro_dps;   // ★D 项直接吃陀螺，不做软件滤波（见上面的复盘）
  U = constrain(U, -volt_limit, volt_limit);

  // --- 摔倒保护（优先级最高）：超阈值并【持续】FALL_CONFIRM_MS → 电机 0 + 清积分 ---
  //   ★跌倒时电机必须停转（否则空转烧电机），但不能"永久锁死"：
  //   一旦姿态回到 mid 附近就自动恢复出力 → 扶正放稳就继续平衡，不用发任何命令。
  //   ★恢复判据用 mid_angle（不是 theta_target），因为速度环此刻已被清零。
  //   ★★2026-11-03 加"确认时间"：**瞬时超限不算倒**。被碰一下，姿态会尖峰冲过阈值再回来，
  //     旧写法在尖峰那一帧就把电切了 → 本来能救的也救不回来。现在要求超限【连续】
  //     保持 FALL_CONFIRM_MS(80ms) 才切电，这 80ms 恰好是满压救车的最后机会。
  //   ★为什么是 80ms 而不是更长：从 35° 倒到地大约 0.17s，80ms 还留着一半余量；
  //     再长就变成"快落地了才切电"，失去保护意义。
  {
    // ★★2026-12-03：两个方向任一超限都算倒。
    //   俯仰（前后倒）走 theta；滚转（侧躺/侧翻）走 rollLp-rollRef。
    //   —— 旧版只有俯仰这一条，机器人侧躺时 theta 恒≈0，永远 fell=0（实战踩过）。
    //   ★★滚转阈值故意比俯仰多 10°：转弯/急加速时的线性加速度会让加速度计算的
    //     roll 假性偏大（±25° 量级），而真侧翻一定到 90°。多这 10° 就够分开两者，
    //     不会因为"拐个弯"就切电。
    float dPitch = fabsf(theta - mid_angle);
    float dRoll  = fabsf(angDiff(rollLp, rollRef));
    bool over = (dPitch > fall_tilt) || (dRoll > fall_tilt + 10.0f);

    if (over) {
      if (fallT0 == 0) fallT0 = millis();                 // 第一次超限 → 起计时
      if ((millis() - fallT0) >= (uint32_t)FALL_CONFIRM_MS) {
        fell = true;
        speedReset();              // ★含 tilt_ff / vdesPrev：否则扶起来那一拍前馈会踹一脚
        U = 0.0f;
        actOkT0 = 0;               // ★离开平衡带 → 稳定计时清零（下次要点按钮得重新站 0.3s）
      }
      // ★确认期之内【不切电】：U 保持满压，让直立环去救
    } else {
      fallT0 = 0;                                       // 回到带内 → 计时复位（下次重新数）
      fell = false;
      if (actOkT0 == 0) actOkT0 = millis();             // 进入平衡带 → 开始计时
    }
  }

  // --- ★语音唯一门控（2026-11-26；2026-12-03/12-21 修订；2026-12-21 加平衡中语音 vb） ---
  //   ★用户口径（2026-12-03）：即使电机没接 / FOC 失败，也必须能语音对话 → 门控不看 running。
  //   ★用户口径（2026-12-21）："希望在平衡控制过程中仍然可以语音对话，这样就更有趣"：
  //       · 主路径：fell=1（躺倒）→ 开麦（不变）
  //       · 平衡路径：running=1 且 vb=1 → 开麦（新增，仍需 PC 端喊"小派小派"）
  //       · 按钮路径：asrBench（台架）→ 开麦（不变）
  //     三条路径互不排斥：躺着语音、站立语音、台架语音共用一条 UDP 链路。
  //   ★台架互锁不变：asrBench 只允许 running=0（那是"没有电机时验证链路"的用途，
  //     平衡中想说话用 vb 通道，两个开关各管各的场景，别混）。
  asrWant = voiceMode                       // ★遥控模式麦克风整体关（用户口径：切遥控就退出语音）
            && ((fell && actId != ACT_STANDUP) || asrBench || (running && voiceWhileRun))
            && !autoDrv && !autoTurn;   // ★行程指令进行中不收语音（用户口径：动作结束再听）

  // --- 语音"做个庆祝动作"的续做：起立完成后自动接上（见 execCommand 的 celeb 分支）---
  //   ★必须等 balancedNow()：刚交班给 PD 的那一瞬间车还在晃，这时拧身体必倒。
  //   ★8 秒还没站稳就放弃，不能一直挂着（否则下次站起来会莫名自己扭）。
  if (actNext != ACT_NONE) {
    if (!running || fell) {
      actNext = ACT_NONE;                       // 又倒了 / 停机 → 作废
    } else if (actId == ACT_NONE && balancedNow() && actGate(actNext) == 0) {
      Serial.printf(">> CELEB: 已站稳，补做庆祝%u\n", actNext);
      actStart(actNext);
      actNext = ACT_NONE;
    } else if (millis() - actNextT0 > 8000) {
      Serial.println(F(">> CELEB: 等站稳超时 8s，放弃补做"));
      actNext = ACT_NONE;
    }
  }

  // --- ★卧倒中挂起的行程指令接棒（2026-12-22）：起立站稳后自动执行 go=/turn= ---
  //   挂起点在 execCommand 的 go=/turn= fell 分支；这里等 actNext（起立）走完、
  //   balancedNow() 过了才启动行程。10s 还没站起来就放弃（别一直挂着）。
  if (pendGoCm != 0.0f || pendTurnDeg != 0.0f) {
    if (actNext != ACT_NONE || actId != ACT_NONE) {
      // 起立还在跑 → 等它
    } else if (!running || fell) {
      Serial.println(F(">> pend GO/TURN: 起立失败/又倒了 → 放弃"));
      pendGoCm = 0.0f; pendTurnDeg = 0.0f;
    } else if (millis() - pendT0 > 10000UL) {
      Serial.println(F(">> pend GO/TURN: 等起立超时 10s → 放弃"));
      pendGoCm = 0.0f; pendTurnDeg = 0.0f;
    } else if (balancedNow() && !autoDrv && !autoTurn) {
      if (pendGoCm != 0.0f) {
        autoDrv = true; autoDrvDir = (pendGoCm > 0) ? 1.0f : -1.0f;
        autoDrvTgtRad = fabsf(pendGoCm) / 100.0f / WHEEL_R_M;
        autoDrvAcc = 0.0f; autoDrvAccCmd = 0.0f; odoCalDone = false; odoFlip = false; autoDrvT0 = millis();
        Serial.printf(">> GO(接棒) %.1fcm：已站稳，开始执行\n", pendGoCm);
      } else {
        autoTurn = true;
        autoTurnTgt = fabsf(pendTurnDeg);
        autoTurnYaw = turnCmdSign * ((pendTurnDeg > 0) ? 1.0f : -1.0f) * yaw_max * 0.85f;
        autoTurnHdg0 = hdg; autoTurnT0 = millis();
        Serial.printf(">> TURN(接棒) %+.0fdeg：已站稳，开始执行\n", pendTurnDeg);
      }
      pendGoCm = 0.0f; pendTurnDeg = 0.0f;
    }
  }

  // --- 舵机目标：常态 = 机身高度 + 转向压弯（开环）；动作期间整体交给 actUpdate() ---
  //   ★★实测修正（2026-10-29，用户实车确认）：最初按"物理前进 ∝ −电压"推出的
  //     (cmd_yaw_lp * sign_all) > 0 = 往左转，**方向搞反了**。
  //     实测结果是：sv > 0 时该让【左伸、右收】。
  //     所以下面两条对调 —— 这与 YAW_SIGN 的实测取值、以及轮子镜像安装的相对关系有关，
  //     靠纸面推导容易在某一层符号上翻掉，只能实车定位。
  //   ★保留 ssg：万一以后改了 YAW_SIGN / 电机接线导致又反了，发 ssg=-1 即可，不用重烧。
  //     （ssg 默认 +1 = 现在这个"正确"方向，所以烧完不用发任何命令。）
  if (actId == ACT_NONE) {
    // sv = 用户的转向意图（-1..1，已按 yaw_max 归一化）
    float sv = (yaw_max > 0.01f)
             ? constrain(cmd_yaw_lp * sign_all * ssg_sign / yaw_max, -1.0f, 1.0f)
             : 0.0f;

    // ★★2026-10-29 回退：转向压弯回到【开环】——只看打舵量，不看 roll 角。
    //   旧结构（会打架 / 会抖）已经全部删掉：没有任何基于姿态的反馈、没有门控、
    //   没有淡入淡出、没有输出限速。sv 是唯一输入，sL/sR 是唯一输出。
    //   方向（实测确认）：sv > 0 → 左伸右收。
    sv_dbg = sv;
    float a    = fabsf(sv);
    float sOut = a * steer_ext;        // 外侧伸展
    float sIn  = a * steer_con;        // 内侧收缩
    float sL = 0.0f, sR = 0.0f;
    if (sv > 0.0f)      { sL =  sOut; sR = -sIn; }   // 左伸右收
    else if (sv < 0.0f) { sL = -sIn;  sR =  sOut; }   // 左收右伸
    // sv == 0 → sL = sR = 0 → 两腿都回伸展 0（这就是"回中"）

    // ---------------- 滑冰模式：只在【前进】时叠加一对反相正弦 ----------------
    //   ★这里是"叠加"，不是"另写一套"：和上面的压弯在同一个 sL/sR 上相加，
    //     sum 之后才下发 → 一个执行器只有一个作者，不会有回中抖动。
    //   ★只有 cmd_vx_lp > 0 才动（前进）。后退/静止/打舵一律不触发。
    {
      // ★摔倒自动关：恢复后不会突然又开始摆，必须人再点一次
      if (fell && skate_on) {
        skate_on = false;
        Serial.println(F(">> skate OFF (fell)"));
      }
      bool skating = skate_on && running && !fell && (cmd_vx_lp > SKATE_VX_MIN);
      float envTgt = skating ? 1.0f : 0.0f;
      float envStep = dt / (SKATE_ENV_MS * 0.001f);        // 250ms 走完 0→1
      skate_env += constrain(envTgt - skate_env, -envStep, envStep);
      // 相位一直推进（不随开关归零）→ 每次进入都是从当前相位接上，没有跳变
      skate_ph += 2.0f * PI * skate_hz * dt;
      if (skate_ph >= 2.0f * PI) skate_ph -= 2.0f * PI;
      skate_now = sinf(skate_ph);
      // ★转向优先：打舵量越大摆动越小（(1-|sv|)），绝不和压弯抢收缩行程
      skate_out = skate_env * skate_amp * (1.0f - fabsf(sv)) * skate_now;
      // ★★不对称摆动（2026-10-30）：去程（伸展）走满 skate_out，回程（收缩）乘 inK 压到
      //   SKATE_IN_MAX 以内。两个分支只是一次比较，没有台阶 —— 过零时 inK 只作用于负半边。
      float inK = (skate_amp > SKATE_IN_MAX) ? (SKATE_IN_MAX / skate_amp) : 1.0f;
      float dL  = (skate_out >= 0.0f) ?  skate_out : (skate_out * inK);
      float dR  = (skate_out >= 0.0f) ? (-skate_out * inK) : (-skate_out);
      sL += dL;
      sR += dR;
    }

    // ★2026-12-22 语音高度调节：常态伸展偏移整体叠加（sgo=/sgt= 维护 svoHgtOff）。
    //   放在压弯/滑冰之后、setStretch 之前：压弯与滑冰的幅度语义不变，整体抬高。
    //   setStretch 内部有行程钳位，叠加超界（如滑冰 12° + 10° > 19.8°）会被夹住。
    sL += svoHgtOff;
    sR += svoHgtOff;

    setStretch(0, sL);
    setStretch(1, sR);    // ★舵机斜率：按"打舵量"【连续混合】—— 打舵时快，静止时慢（调高度柔和）。
    //   ★滑冰**不需要**快档：0.5Hz、6° 的峰值速度只有 2π·0.5·6 ≈ 19°/s = 209us/s，
    //     常态 800us/s 绰绰有余。所以 2026-10-30 把 skate_env 从斜率权重里拿掉，
    //     让这个混合式回到只由 |sv| 决定 —— 滑冰不再顺带改常态斜率，排掉一个可疑耦合。
    svo_slew = SERVO_SLEW_US_S + (SERVO_SLEW_STEER - SERVO_SLEW_US_S) * fabsf(sv);
  } else {
    actUpdate();                               // 动作自己写 svoStretch / svo_slew
    // ★★2026-12-22 动作结束事件：actId 从非 0 归零的瞬间发 EVT:ACT 给网关 ——
    //   卧倒/跳这类短动作的 busy 锁改为事件解锁（动作一结束立刻恢复收音），
    //   不再按估算时长压死（卧倒实际 ~0.6s、busy 曾锁 4s，用户连发指令被丢）。
    static uint8_t actPrevEvt = 0;
    if (actPrevEvt != ACT_NONE && actId == ACT_NONE) asrSendEvt("ACT");
    actPrevEvt = actId;
    // ★动作期间不打舵压弯：actUpdate 独占 svoStretch，转向这条路径整个不参与。
    // ★★庆祝1/2 是"平衡状态下的表演"：PD 必须全程在线保直立。
    //   一旦中途失稳（fell），动作没有任何意义 → 立刻中止，把舵机和电机全部还给常态 PD。
    //   （起立动作例外，它本来就工作在 FELL 状态）
    if (actId == ACT_CELEB1 || actId == ACT_CELEB2) {
      if (fell) {
        Serial.printf(">> ACT %u ABORTED: lost balance (tilt=%+.1f)\n", actId, theta - mid_angle);
        actId = ACT_NONE;
      }
    }
  }

  // --- 原地起立（功能3）：★允许在 FELL 状态下强行出力 ---
  //   ★★2026-10-30 回退版（用户口径）：【0° 直接压到 −8°，再向后退 110ms】。四段：
  //     A 压腿 ：电机【完全不出力】，舵机从伸展 0 压到 standupDepth() 顶住轮子当支点（到位即走，upleg 兜底）
  //     B 冲刺 ：满压【向后】(up_dir=+1) ≥ upms(110ms)，腿保持压着 → 反扭矩把车身甩正
  //     C 抬腿 ：默认【关闭】(uprel=0)。设 >0 才在冲刺后把腿抬回 0°（撤支点，电机仍满压）
  //     D 交班 ：(走完 C 或已满足 B) 且已立起来 → UP_MIX_MS 内线性让位给 PD
  //   ★交班 = 让位，不是"撤力"。撤力（U=0）= 零力矩滑行 = 带着角动量继续转没人刹车，
  //     这正是旧方案"upms 多 10ms 就必过"的原因（13 号铁律）。
  if (actId == ACT_STANDUP && running) {
    uint32_t at      = millis() - actT0;
    float U_open     = up_dir * volt_limit;   // B/C 段的开环电压（up_dir=+1 = 向后）
    float U_pd       = U;                     // ★PD 本帧原始输出（fell 时已被置 0）

    // ---- A 段：舵机真的压到 standupDepth() 就走；卡住才用 upleg 兜底 ----
    //   ★按【实际位置】判，不按时间判：舵机有启动延迟 + 齿轮空程，定时到了腿其实没压到底，
    //     电机一动就是"顶着半压的腿冲"，力全散掉（2026-10-29 用户实测结论，仍适用）。
    bool legSettled = (fabsf(svoCur[0] - svoTgt[0]) <= UP_LEG_TOL_US) &&
                      (fabsf(svoCur[1] - svoTgt[1]) <= UP_LEG_TOL_US);
    bool legDone    = (at >= UP_LEG_MIN_MS) &&
                      (legSettled || at >= (uint32_t)up_leg_ms);
    if (legDone && upDrvT0 == 0) {
      upDrvT0 = millis();
      Serial.printf(">> standup A: leg ->%+.1fdeg @%lums (L=%.0f/%.0f R=%.0f/%.0f us%s)\n",
                    standupDepth(), (unsigned long)at, svoCur[0], svoTgt[0], svoCur[1], svoTgt[1],
                    legSettled ? "" : " TIMEOUT-not-seated");
    }
    uint32_t dAt     = upDrvT0 ? (millis() - upDrvT0) : 0;
    bool driveDone   = upDrvT0 && (dAt >= (uint32_t)up_ms);                        // B 段结束
    bool releaseDone = upDrvT0 && (dAt >= (uint32_t)(up_ms + up_rel_ms));          // C 段结束
    bool giveUp      = upDrvT0 && (dAt >= (uint32_t)(up_ms + up_rel_ms) + UP_EXT_MS);
    bool upright     = !fell;
    // 能交班 = 腿已压好 && (C 段走完且车身已进平衡带 || 到了兜底上限)
    bool canHand     = legDone && ((releaseDone && upright) || giveUp);

    if (!legDone) {
      U = 0.0f;                           // A 压腿段：★电机完全不出力
      upHandAt = 0;
    } else if (!canHand) {
      U = U_open;                         // B 冲刺 / C 抬腿：全程满压（抬腿不撤力）
      upHandAt = 0;
      // ★C 段开始打一行，确认"抬腿"和"还在满压"是同时发生的
      if (up_rel_ms > 0.5f && driveDone && upRelT0 == 0) {
        upRelT0 = millis();
        Serial.printf(">> standup C: release leg ->0deg, keep driving @%lums (d=%lums tilt=%+.1f)\n",
                      (unsigned long)at, (unsigned long)dAt, theta - mid_angle);
      }
    } else {
      // D 交班：开环 → PD 线性混合。upHandAt==0 表示本帧刚开始交班
      if (upHandAt == 0) {
        upHandAt = millis();
        Serial.printf(">> standup D: handover->PD @%lums (d=%lums tilt=%+.1f %s)\n",
                      (unsigned long)at, (unsigned long)dAt, theta - mid_angle,
                      upright ? "upright" : "GIVEUP");
      }
      float k = constrain((float)(millis() - upHandAt) / UP_MIX_MS, 0.0f, 1.0f);
      U = U_open * (1.0f - k) + U_pd * k;
      if (k >= 1.0f) actId = ACT_NONE;    // ★完全交给 PD（本帧下面的输出段就走 PD 分支）
    }
    speedReset();   // 动作期间不跑速度环（否则积分会把目标角顶跑）
  }
  // ★交班后如果又倒了，【不做任何自动补冲】—— 由用户手动再按"原地起立"。
  //   （2026-10-29 用户明确要求：立即倒下不要再冲一次，要手动控制）

  // --- 庆祝1：原地转向压差注入 ---
  //   ★压差直接进输出级（和摇杆的 cmd_yaw_lp 同一条路），但幅度由动作自己定。
  //   ★★2026-10-29 实测修正：原来用 yaw_max*2 ≈ 1.4V → 【转太快，直接摔】。
  //     两个原因：① 两轮反向大力矩，车体绕竖轴猛转，倒立摆被甩翻；
  //              ② 起步瞬间就是满压差 = 冲击，没有缓冲。
  //     现在：幅度用 cel_yaw（默认 0.55V，独立参数 cyaw=），
  //           并且每段起步都走 CYAW_RAMP_MS 线性斜坡（0 → 目标），不再有台阶。
  //   ★段0 往一侧、段1 往回，两侧压差反号 → 转回原位。
  float actYaw = 0.0f;
  if (actId == ACT_CELEB1) {
    float cYaw = constrain(cel_yaw, 0.15f, volt_limit * 0.5f);
    float ramp = constrain((float)(millis() - actPh0) / CYAW_RAMP_MS, 0.0f, 1.0f);
    actYaw = ((actPhase == 0) ? -cYaw : cYaw) * ramp;
  }

  // --- 输出：先 move() 设目标，再 loopFOC() 执行 —— 顺序不能反 ---
  //   （反了的话本帧的电压要等下一帧才生效，等于白丢 1ms 延迟）
  if (millis() < spinUntil) {          // ★空转测试窗口：优先级最高（架空验证方向用）
    motor1.move(spinV * sign_all * sign1);
    motor2.move(spinV * sign_all * sign2);
  } else if (actId == ACT_STANDUP && running) {
    // ★起身：无视 fell，直接给大电压（这就是"用惯性把身体甩回来"）
    float vL = constrain(U * sign_all * sign1 * balL, -volt_limit, volt_limit);
    float vR = constrain(U * sign_all * sign2 * balR, -volt_limit, volt_limit);
    motor1.move(vL);
    motor2.move(vR);
  } else if (actId == ACT_LIE) {
    // ★卧倒：先向前脉冲 LIE_PULSE_MS 把车身向后掀倒（后侧有支撑），随后 LIE_WAIT_MS 零力矩滑行，
    //   等 |θ-mid| > ftilt 的跌倒检测接管（FALL_CONFIRM_MS=80ms 后锁 fell，电机归零）。
    //   ★★2026-12-03：脉冲出力受 running 约束 —— FOC 失败时零电角不可信，绝不许出力；
    //     没电机时本来也推不动，但时序照走，手动把机器人放倒同样能触发 fell=1 → 语音开启。
    uint32_t at = millis() - actT0;
    if (at < (uint32_t)LIE_PULSE_MS && running) {
      motor1.move(lieSpinV * sign_all * sign1);
      motor2.move(lieSpinV * sign_all * sign2);
    } else {
      motor1.move(0);
      motor2.move(0);
      if (at >= (uint32_t)(LIE_PULSE_MS + LIE_WAIT_MS)) actId = ACT_NONE;  // 交还（此时应已被 fell 接管）
    }
    speedReset();   // ★动作期间不跑速度环（和起立一致），避免积分把目标角顶跑
  } else if (jsState == 2 && fell && (jsPhase == 1 || jsPhase == 2)) {
    // ★★9.60 裁判转盘：卧倒差速自转（轮子着地，不需要平衡；fell 态平衡本来就不出力）。
    //   巡航 = 固定压差快转；锁定 = 按剩余角 P 收尾 + 抗堵转顶劲，最后【停在座位方向】。
    //   ★增益符号不猜：jsGainSign 是巡航阶段实测的"压差+1 → 航向±"，锁定直接用
    //     —— 不存在"符号写反一头冲出去"的可能（9.59 系列的教训）。
    float v1;
    if (jsPhase == 1) {
      v1 = constrain(jsCruiseV + jsBoost, -JS_VMAX, JS_VMAX) * jsDir;  // ★9.60c 巡航堵转加压
    } else {
      const float rem = jsTarget - jsHdg;
      // ★★9.60i 脉冲爬步：脉冲中 = 全力度短脉冲（方向 = 剩余角的符号 × 实测增益符号）；
      //   滑行观测中 = 零输出（轮子靠摩擦停住，让陀螺安静量剩余角）。
      if (jsPulseOn) {
        v1 = (float)jsGainSign * JS_PULSE_V * ((rem > 0.0f) ? 1.0f : -1.0f);
        v1 = constrain(v1, -volt_limit, volt_limit);
      } else {
        v1 = 0.0f;
      }
    }
    v1 = constrain(v1, -volt_limit, volt_limit);        // ★9.60c 与起身分支对齐：受 volt_limit 钳
    motor1.move(v1 * sign_all * sign1);
    motor2.move(-v1 * sign_all * sign2);
    speedReset();   // 自转期间速度环不许攒积分（和动作期同一口径）
  } else if (jsState == 2 && running && !fell) {
    // ★★9.60p 裁判局内【禁止自动起立】：转盘把机身甩得半立、跌倒判定瞬间解除时，
    //   平衡环会立刻接管把它"扶正站好"（业主实测"不小心就站起来了"）。游戏中
    //   直立 = 电机全零，让它自己摔回去、fell 重新置位、游戏继续——平衡环接不了管。
    //   （躺不回去的兜底仍是 jsUpdate 里的"2.5s 自动重新卧倒，3 次后收摊"。）
    motor1.move(0);
    motor2.move(0);
    speedReset();
  } else if (running && !fell) {
    // ★balL/balR 配平系数在这里生效：强的一边乘 <1 把电压压下来（电压型 FOC：I=V/R）。
    //   先乘后限幅：保证配平之后仍不超过电源/驱动限压。
    // ★cmd_yaw_lp 是左右轮间压差：左 +、右 -，幅度由 yaw_max 限制。
    // ★yaw_corr = 方向保持环的修正压差，和摇杆的 cmd_yaw_lp 走同一条路（叠加，不覆盖）
    float vL = constrain((U + cmd_yaw_lp + yaw_corr + actYaw) * sign_all * sign1 * balL, -volt_limit, volt_limit);
    float vR = constrain((U - cmd_yaw_lp - yaw_corr - actYaw) * sign_all * sign2 * balR, -volt_limit, volt_limit);
    motor1.move(vL);
    motor2.move(vR);
  } else {
    motor1.move(0);
    motor2.move(0);
  }
  motor1.loopFOC();
  motor2.loopFOC();

  // ★★2026-12-17 eq 结论（必须在 loopFOC 之后：本帧刚更新的 shaft_angle 才是最新）
  if (eqPending && (int32_t)(millis() - eqUntil) >= 0) {
    eqPending = false;
    const float d1 = motor1.shaft_angle - eqAng1;
    const float d2 = motor2.shaft_angle - eqAng2;
    Serial.printf(">> EQ 结果: motor1 增量=%+.3f rad (%+.1f°) | motor2 增量=%+.3f rad (%+.1f°)\n",
                  d1, d1 * RAD2DEG, d2, d2 * RAD2DEG);
    if (fabsf(d1) < 0.05f || fabsf(d2) < 0.05f)
      Serial.println(F("   ★有一只编码器几乎没动 → 查 MT6701 供电/接线/MODE 脚，或该轮被卡住"));
    else if (d1 * d2 > 0.0f)
      Serial.println(F("   同向 OK → 下一步：放地上扶正发 run（建议先用 st 看 A 是否在 ±5° 内）"));
    else
      Serial.println(F("   ★反向：两轮转向不一致 → 先架空 zcal 重标；仍反向就查那一侧相序线 / "
                       "configMotor 的 sensor_direction（镜像安装：左CW 右CCW）"));
  }

  // --- 轮速：用本帧刚更新过的轴角 ---
  updateWheelSpeed();

  // --- 庆祝1 的偏航角估计：左右轮速差积分（没有偏航陀螺可用）---
  //   ω_yaw = (vR - vL)/轮距，v = 轴角速度 × 轮半径 → yaw_k 把这两个几何量合成一个系数
  if (actId == ACT_CELEB1) yawAcc += (spdR - spdL) * yaw_k * dt;

  // --- 舵机：目标→斜率→LEDC（空转/停机时也要走，方便架空调行程）---
  servoUpdate(dt);

  // --- TFT 眼睛：状态 → 表情 + 电压（只写 volatile 变量，渲染在 core0 的 eyesTask）---
  //   ★这段在 400Hz 环里只做几个比较 + 几次赋值，不碰任何绘图/SPI，开销可以忽略。
  //   ★7 种表情的含义见 README 4.4；`emood=n` 可以强制覆盖（调试用）。
  //   ★EYE_DIZZY_MS：摔倒后"眼冒金星"持续多久。太短（<1s）看着像闪了一下，
  //     太长（>5s）就又变成"躺着一直是晕"的老问题。2.5s 是"看见了、但不当成常态"。
  #define EYE_DIZZY_MS 2500UL
  {
    static uint32_t eyeIdleT0 = 0;
    static uint32_t eyeFallT0 = 0;   // ★摔倒那一刻的时刻（用于"眼冒金星"只在瞬间出现）
    eyeBattPct = (int8_t)constrain(batt_pct, -1, 100);  // ★电量百分比（ADC 只读算出，bv= 手填也照常显示）
    // ★2026-12-18 清理（README 9.44）：eyeVolt/eyeVoltLim 写入已删（eyes.h 同步删定义）——
    //   中间电压竖条 UI 2026-12-04 移除后这两个量只写不读。
    const bool moving = (fabsf(cmd_vx_lp) > 0.5f) || (fabsf(cmd_yaw_lp) > 0.15f);
    if (moving) eyeIdleT0 = millis();
    // ★★2026-12-04【"切了表情包之后默认变成晕"的修正】：晕必须是个【瞬间反应】，不是静止状态。
    //   旧写法 `else if (fell) m = EYE_DIZZY;` —— 只要机器人躺着（卧倒聊天的常态！）
    //   就一直显示"晕"，而且切换表情包时正好在盯着脸看，用户就理解成"切换把默认表情改成晕了"。
    //   ★正确语义："摔倒的那一下眼冒金星"，2.5 秒后回到日常的开心。
    //   ★为什么躺着要保持开心而不是睡：卧倒 = 开语音跟人对话，这是它最该有表情的时候。
    if (fell) { if (eyeFallT0 == 0) eyeFallT0 = millis(); }
    else      { eyeFallT0 = 0; }
    const bool fellJustNow = fell && (uint32_t)(millis() - eyeFallT0) < EYE_DIZZY_MS;
    uint8_t m;
    if      (!running)             m = EYE_CALM;     // 停机也睁眼待机（避免黑底细弧被当成"没显示眼睛"）
    else if (fellJustNow)          m = EYE_DIZZY;    // 刚摔倒 → 眼冒金星（只 2.5 秒）
    else if (fell)                 m = EYE_CALM;     // ★躺着（卧倒聊天）→ 日常开心
    else if (actId != ACT_NONE)    m = EYE_HAPPY;    // 庆祝/起立 → 笑眼
    else if (skate_on)             m = EYE_EXCITED;  // 滑冰 → 睁到最大
    else if (moving)               m = EYE_FOCUS;    // 在走/在转 → 眯眼盯方向
    else if (millis() - eyeIdleT0 > 20000UL) m = EYE_SLEEPY;  // 静止 20s → 半闭
    else                           m = EYE_CALM;
    eyeMood  = m;
    // 视线：转向看弯道内侧、前进看前方。★方向反了只是眼神不自然，不影响控制。
    eyeLookX = constrain(cmd_yaw_lp / ((yaw_max > 0.01f) ? yaw_max : 0.01f), -1.0f, 1.0f);
    eyeLookY = -constrain(cmd_vx_lp / ((v_max > 0.01f) ? v_max : 0.01f), -1.0f, 1.0f);
  }

  // --- 串口 / 打印 ---
  //   ★只走串口，不写任何文件。LittleFS 的 flush() 会同步擦除 flash，
  //   阻塞主循环几十毫秒 → 控制环掉频 → 机器人周期性失去支撑摔倒（实测每 3 秒一次）。
  //   所以本程序完全不碰文件系统，需要数据直接复制串口输出即可。
  handleSerial();
  static uint32_t lastPrint = 0;
  // ★★2026-12-03：语音开启期间把打印压到 ≤1 行/秒。
  //   理由不是"打印很慢"（5 行/秒仅占 CPU 0.5%），而是播放任务与主循环同在 core1：
  //   每行 printf 的浮点格式化约 1ms，正好卡在 20ms 音频帧的提交窗口里，
  //   偶尔会把 i2s_write 推迟一帧 → 听感上就是"某个字发顿"。调参时（asrActive=0）不受影响。
  uint32_t pms = (asrActive && printMs < 1000) ? 1000 : printMs;
  if (!quiet && millis() - lastPrint > pms && Serial.availableForWrite() > 160) {
    lastPrint = millis();
    // ★sat 标记：|U| 贴到限幅 = 力矩已用尽。
    //   贴限 + 误差还在变大 → 力矩不够（该加 vlim，不是加增益）
    //   贴限 + 大幅摆动   → Kp 太大或阻尼不足
    bool sat = fabsf(U) > volt_limit * 0.98f;
    // ★字段速查：
    //   三层符号 sg=sign(电机)/s1,s2(单轮)/psign(MPU)：psign 错 → A 反 → 翻 sign 永远没用。
    //   Spd 大且 L≈R = 直线漂移（速度环 kps/kis 能治）；Spd 小且 L≠R = 原地偏航（用 bl/br 配平）。
    //   toff=速度环给直立环的目标偏移：静止时应≈0，稳定停非零值 = mid 就差那么多（mid += toff）。
    //     ★不能靠 Err 判断：Err=θ−(mid+toff)，两个错互相抵消，永远≈0。
    //   r=kd/kp(秒) 才是真正的阻尼比，经验区间 0.08~0.12；现在 0.030=下限的 1/3 → 必然晃。
    //   ISAT=积分顶到钳位 → 速度环退化成 bang-bang（治法：降 kis 或 vmax，不是加 kps）。
    Serial.printf("A:%+.2f Rl:%+.1f G:%+.2f Spd:%+.2f L:%+.2f R:%+.2f U:%+.3f Err:%+.2f toff:%+.2f ff:%+.2f | kp:%.2f kd:%.3f r:%.3f kps:%.2f kis:%.3f mid:%.2f vlim:%.1f bv:%+.2f/%d%% sg:%.0f/%.0f/%.0f %.0fHz gmx:%lums%s%s%s%s\n",
                  theta, angDiff(rollLp, rollRef), gyro_dps, wheel_speed, spdL, spdR, U, theta - (mid_angle + tilt_offset), tilt_offset, tilt_ff,
                  kp_bal, kd_bal, (kp_bal > 0.001f ? kd_bal / kp_bal : 0.0f),
                  kp_spd, ki_spd, mid_angle, volt_limit, bus_volt, batt_pct,
                  sign_all, sign1, sign2, loopHz, (unsigned long)gapMax,
                  sat ? " SAT" : "",
                  iSat ? " ISAT" : "",
                  (millis() < spinUntil) ? " SPIN" : (fell ? " FELL" : (running ? "" : " STOP")),
                  (jsState == 2) ? " JS" : "");
    gapMax = 0;      // ★本周期已结算，重新开始记峰值（不重置就永远显示开机以来的最大值）
  }

}
