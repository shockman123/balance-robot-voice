# 小绵羊 · 轮足平衡机器人（双轮自平衡 + 语音 AI 陪聊）

![小绵羊轮足机器人](docs/img/robot.png)

[▶ 点这里看演示视频](docs/img/demo.mp4)（`docs/img/demo.mp4`，约 20MB）

一台能自己站、自己走、还陪你聊天的桌面轮足机器人。
ESP32-S3 双轮自平衡 + 伸缩腿舵机 + TFT 表情眼 + 离线语音识别 + LLM（DeepSeek）对话。

> 本仓库含全部固件源码、PC 语音网关、3D 打印图纸（STL）、PCB 制板文件（嘉立创 Gerber）。
> 完整开发日志（一年踩坑实录：平衡调参、语音链路、游戏玩法）见 [`docs/开发日志.md`](docs/开发日志.md)。

> 💡 **这是创客宝贝假期班 PBL 项目课程的机器人**：从 PCB 打板、3D 打印、装配到平衡调参与语音编程，可以带着学生完整走一遍。Gerber 文件在 [`pcb/`](pcb/)，可直接在嘉立创下单。

## 它会什么

- **自平衡行走**：速度环 PI + 直立环 PD 双环，掉电自适应限幅；推它会顺从让位并回锚，站立锁位不漂
- **语音对话**：按下说话即聊（无唤醒词），离线 ASR → LLM → 流式 TTS，被打断立即闭嘴
- **动作工具**：LLM tool use 驱动 20+ 动作/查询工具——走/转/起立/卧倒/跳舞/滑冰/换表情/换音色/报时/查电量
- **表情眼**：TFT 屏 6 种情绪 + 表情包画风切换 + 中文字库，开机 Logo 动画
- **玩法**：真心话大冒险转盘（趴下当转盘精确停人）、沙漏计时器（摇一摇水会晃）、水平尺、尺子
- **长期记忆**：让它记住事情，跨关机存档，LLM 自主存取

## 仓库结构

```
firmware/          ESP32-S3 固件（Arduino 框架）
  test_balance2.ino  平衡控制 + 语音链路 + 表情 + 全部玩法（单文件，注释即文档）
  eyes.h             TFT 表情眼渲染（全部表情/转盘/沙漏/水平尺画面）
  font_zh16.h 等     中英文字库（附生成脚本 gen_font_*.py）
  libraries/         Arduino_GFX（已内嵌，开箱即编）
voice_gateway/     PC 语音网关（Python）
  7 平衡机器人语音网关.py   ASR + LLM 工具调度 + TTS + UDP 音频收发（主程序）
  9 语音仿真器.py           没有机器人也能全双工聊（PC 麦克风版）
  memstore.py 等            长期记忆存储
mechanical/        3D 打印图纸（STL ×12：机身/上下腿/腿臂/角装饰/束线板）
pcb/               PCB 制板文件（嘉立创 Gerber，电机驱动+主控底板）
docs/开发日志.md   全版本开发日志（调参记录、故障排查、每一步为什么这么改）
```

## 硬件

| 部件 | 说明 |
|---|---|
| 主控 | ESP32-S3（双核：core1 控制 400Hz，core0 表情/语音） |
| 电机 | 2 × 云台无刷电机 + DRV8313 驱动（PCB 在 `pcb/`，嘉立创 Gerber 直下），SimpleFOC 电压模式，MT6701 磁编码器 ×2（双 I2C 总线） |
| 姿态 | MPU6050（互补滤波出俯仰角） |
| 腿 | 2 × 舵机伸缩腿（LEDC 50Hz，斜率软启动），站立/卧倒/调身高 |
| 显示 | TFT 彩屏（Arduino_GFX），表情眼 |
| 语音 | I2S 麦克风 + 功放小音箱 |
| 电池 | 2S 锂电（8.4V 满电），GPIO 分压测电量 |

详细引脚表见 [`firmware/test_balance2.ino`](firmware/test_balance2.ino) 头部注释（零冲突实测接线）。

## 固件烧录

1. Arduino IDE 装好 ESP32-S3 支持包
2. 打开 `firmware/test_balance2.ino`（`libraries/` 已内嵌 Arduino_GFX，无需另装）
3. 串口 921600（低波特率会打断控制环）
4. 首次配网：串口发 `wifi=你的WiFi名,密码`（或连机器人热点 `WheelBot` 走网页面板），存 NVS 断电不丢
5. 串口命令全表见固件头部注释（`st` 看状态、`act3` 起立、`kp=` 调参……）

## 语音网关

```bash
cd voice_gateway
pip install -r requirements.txt
copy .env.example .env        # 填入 DeepSeek API key
python "7 平衡机器人语音网关.py"
```

- ASR 模型（sherpa-onnx x_asr zipformer，约 100MB）按 `7 平衡机器人语音网关.py` 内 `OFFLINE_ENGINE_DIRS` 的目录名下载，放到 `voice_gateway/` 下即可；没有 Qwen3-TTS GPU 模型时自动退回 Matcha/Melo 本地 TTS
- 机器人与电脑需在同一局域网；网关自动发现机器人 IP（心跳 + 音频上行双通道学习）
- 想先体验对话再买硬件？`python "9 语音仿真器.py"`——纯 PC 麦克风全双工版
- 常用环境变量：`TTS_VOL`（音量）、`SILENCE_END_PKTS`（切句静音时长，默认 1.0s）、`ASR_ENGINE`（识别引擎）

## 3D 打印

`mechanical/` 下 12 件 STL：机身、上下腿×2、腿臂×2、山羊角装饰、束线板等。普通 FDM 即可，无支撑需求（打印参数随各人机器自调）。

## 开源协议

MIT —— 随便用、随便改，记得保留版权声明（© 创客宝贝AI教育 成老师）。
开发日志里的调参经验（平衡 PID、语音延迟优化、误听矫正表）欢迎引用，提个 star 就当请我喝可乐了。

## 鸣谢

- [SimpleFOC](https://simplefoc.com/) / [Arduino_GFX](https://github.com/moononournation/Arduino_GFX) / [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) / [faster-qwen3-tts](https://github.com/) / [DeepSeek](https://deepseek.com)
