# ==========================================================
# PC 端语音网关（给 test_balance2 轮足机器人用）
#   由 `6 升级火山tts回复.py` 自动生成；ASR/VAD/LLM/TTS/TxBus 全部原样保留。
#   ★机器人只在【卧倒/跌倒】时开语音：卧倒发 VOICE_ON → 直接进入对话态（不用唤醒词）；
#     扶正发 VOICE_OFF → 复位会话。站立期间麦克风/扬声器完全断电，不抢平衡算力。
#   ★网络：电脑连机器人热点 WheelBot，机器人固定 192.168.4.1；本脚本开机发 HELLO，
#     机器人自动学到电脑 IP 并回 ACK，不用手填 IP。
#   ★注意：连上 WheelBot 后电脑必须保留另一条上网通道（网线/手机热点），
#     否则 DeepSeek 与 TTS 的云端部分会失败（TTS 模型是本地的，不需要网）。
#   链路同独立测试版：UDP 645B 上行(ESP32→PC:4444) / 644B 下行(PC→ESP32:4445)
#   ★下行除了 644B 音频包，还有三种【短控制帧】（用长度区分，都不是 644B）：
#     "TXT<0/1><GB2312>"  字幕；"CMD<命令>" 远程执行串口命令；"HELLO" 绑 IP
#     2026-12-04 新增 CMD：说"站起来" → 网关发 CMDact3 → 固件 execCommand("act3")
# ==========================================================
import socket, struct, time, threading, os, sys, signal, json, io, math, queue, re, random, difflib
import datetime               # ★2026-12-22 时间查询（"现在几点了"）用
import faulthandler          # ★busy 卡死时用它把所有线程的栈打到控制台，一眼看出卡在哪
import numpy as np
import memstore as memstore  # ★2026-12-23 记忆 v2：LLM 决定存什么，全部注入上下文，≤50 条
                             #   （旧 memory_tools 工具决策/提醒/搜索已按用户口径整体移除）
# ★2026-12-20 清理：shake_wake（摇一摇唤醒）已整体移除（用户口径"晃一下激活的方式取消掉"）。
# ★2026-12-23 清理：word_drill 背单词模式已整体移除（用户："不要学习英语功能了"——
#   英语学习改为对话即英语：用户说英文它就全英文回，见 system prompt 语言条款）。
from collections import defaultdict, deque
from scipy.signal import resample_poly
import sherpa_onnx

# ★2026-12-21：把 Windows 系统定时器精度从默认 ~15.6ms 提到 1ms。
#   发送节奏是 20ms/包，time.sleep 的 15ms 级抖动会让包到达忽快忽慢；
#   固件网关模式预缓冲只有 4 包（80ms），起步阶段队列浅 → 听感"第一句噎一下"。
#   1ms 精度下 sleep 抖动 <2ms，节奏直接稳住。副作用只是本进程耗电略增，可忽略。
if sys.platform == "win32":
    try:
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)
    except Exception:
        pass
# ★2026-12-23 GIL 线程切换间隔 5ms → 1ms：TTS 合成是纯 Python 重活，会把发送总线
#   线程的执行切片抢走，段首抢跑洪峰（36 包）被卡在半路 = 机器人起步断粮。
sys.setswitchinterval(0.001)
from openai import OpenAI
import httpx                  # ★只为了给 LLM 单独设 connect 超时（见 get_llm_client）

print(">>> 小绵羊 PC 语音网关 v7.0（2026-12-31b：ASR 单引擎·定稿模式，可选 FireRedASR2/zipformer-ctc/SenseVoice）<<<")

# ===== 网络配置 =====
PC_LISTEN_PORT = 4444
ESP32_IP   = "192.168.4.1"   # 机器人地址；★会被自动发现覆盖（收到 "HI <ip>" 就更新）
ESP32_PORT = 4445
HELLO_EVERY = 1.0   # 开机每 1s 发一次 HELLO，直到收到 ACK
BROADCAST  = "255.255.255.255"


def _local_ip():
    """取本机在当前网卡上的地址（UDP connect 不会真的发包）。"""
    sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sk.connect(("8.8.8.8", 80))
        return sk.getsockname()[0]
    except OSError:
        return "0.0.0.0"
    finally:
        sk.close()


LOCAL_IP     = _local_ip()
SUBNET_BCAST = (LOCAL_IP.rsplit(".", 1)[0] + ".255") if LOCAL_IP != "0.0.0.0" else BROADCAST

# ===== 音频格式 =====
SAMPLE_RATE = 16000
PCM_BYTES   = 640
RECV_PKT_BYTES = 5 + PCM_BYTES

# ===== VAD 参数 =====
SILENCE_END_PKTS = 35           # 0.4s 静音即结束（双流式模式下用来判断中/英文）
# ★★2026-12-22 单引擎（只有定稿模型、没有流式 partial）：没法实时判中/英，
#   静音阈值固定 0.5s（25 包）—— 0.4s 会把英文从句停顿截断（"What time is it" 之类），
#   0.6s 对中文又太钝。折中 0.5s。
# ★★2026-12-25 0.5s → 0.4s（用户："还有办法升级速度么"）：单引擎定稿后最大的固定延迟
#   就是说完后的静音判定。现在有"最近 1 秒滑动窗口"兜底（≤5 个有声包也判说完），
#   0.4s 对中英文都够用；想更稳可设 25 回 0.5s。
# ★★2026-12-31（9.66d）0.4s → 1.0s（业主实测："经常人还没说完 就开始说话了"）：
#   思考停顿被当成说完了。环境变量 SILENCE_END_PKTS 仍可覆盖。
SILENCE_END_PKTS_OFFLINE = int(os.environ.get("SILENCE_END_PKTS", "50"))
# ★★2026-12-04 太短的声音不建任务：原来 8 包(0.16s) 太松，咳嗽/敲桌子/单个"嗯"
#   都会触发一整轮 LLM+TTS，白等好几秒还容易答非所问。
#   现在要求【有声时长 ≥ 0.30s】才送去识别，其余直接在本地丢掉（日志里能看到丢了多久）。
#   ★2026-12-22 用户口径：0.40 有些短指令（"起立""低一点"）达不到，被这里丢掉；
#     降到 0.30 —— 仍能挡掉一声咳嗽/单字"嗯"，但短指令进得来了。
#   ★这里量的是「有声包数」，不是片段总长 —— 片段里还含 300ms 前向回溯和补的静音，
#     拿总长判断会把一声咳嗽也放过。
# ★★2026-12-31（9.66g）0.50 → 0.30（业主："改成0.3s的放弃吧"）：0.5s 拦掉的正是
#   短口语（"嗯""对""哦"这类应答）。太短的碎片不再靠程序拦 —— 放行去 ASR，
#   识别出来没意义就交给 LLM 判（no_reply 工具，见提示词"环境杂音"条款）。
MIN_SPEECH_SECS  = 0.30
MIN_SPEECH_PKTS  = int(MIN_SPEECH_SECS / 0.02)     # 15 包
MAX_SEGMENT_SECS = 15.0   # ★2026-12-25 回滚（6→15）：用户口径「我说的话多就应该一直录，
                          #   很可能会超过 10s」—— 缩短上限不是正确方向。真病根是底噪估计
                          #   被说话声污染（见 _NoiseGate.update），已在那修。
PRE_ROLL_PKTS    = 15           # 前向回溯 300ms
# ★★2026-12-22 深夜：末尾静音垫 10→25 包（200→500ms）。
#   固件 asrStop()（关麦）只停喂数据、不清 DMA：关麦瞬间若垫还没播完
#   （播放滞后发送 100~300ms），DMA 尾部循环的就是语音尾巴 → "尾音重复卡住"。
#   随机出现 = 状态翻转（起立关麦/动作关麦）恰好落进"语音播完、垫未播完"的窗口。
#   垫加长到 500ms 后，垫播完必然早于任何关麦动作 → DMA 尾恒为静音。
TAIL_SILENCE_PKTS = 25          # 末尾补 500ms 静音
SPEECH_RMS_THRESHOLD = 180
# ★★2026-12-04 晚：自适应噪声门（用户报"激活后阈值太低，容易把杂音当说话"）
#   固定阈值的死结：180 在安静房间合适，桌面上有个风扇/空调、或者机器人被挪到别处，
#   底噪就压不住了。而调高固定值又会让正常说话在小声时听不见。
#   做法：一边收包一边估计**底噪**（8 秒窗口的第 20 百分位，不是 EMA），
#   门限 = 底噪 × RMS_SNR + RMS_MARGIN，再夹在 [RMS_MIN, RMS_MAX] 之间。
#   ★RMS_ADAPT=0 可一键退回固定阈值（A/B 对比 / 现场临时兜底）。
RMS_ADAPT  = os.environ.get("RMS_ADAPT", "1") != "0"
RMS_SNR    = 2.2       # 说话要比底噪高出多少倍
RMS_MARGIN = 90        # 再加一点绝对余量（防止底噪极低时门限贴着 0）
RMS_MIN    = 200       # ★2026-12-05：260→200。底噪 38 的房间里 260 太高了 ——
                       #   现场日志 "对话门=260 / [REC] 有声仅 0.02s" 就是这句话被挡在门外：
                       #   说话只过了 1 个包，后面全判"没声"，一句都进不了识别。
                       #   ★这个下限当初是为了压"杂音被当成说话"，现在底噪估计已经换成
                       #     8 秒窗口第 20 百分位（准确得多），下限不需要扛那么高了。
RMS_MAX    = 2600      # 门限上限：太吵的场合别把正常说话也挡掉
# ★★2026-12-05：VAD 改成**双门限（滞回）**，这是"一句话只过 1 个包就被丢弃"的正解。
#   开录门比维持门更严：起头那一下要喊得响才进来，进来之后小声说也留得住。
#   ★为什么不能只用一个门：用高的 → 小声整句都进不来；用低的 → 杂音也能开录。
#     两个门各管一件事，是语音活动检测的标准做法。
VAD_START_K = 0.75     # 开录门 = 判定门 × 0.75（260 → 195）
VAD_KEEP_K  = 0.60     # 维持门 = 判定门 × 0.60（260 → 156）
# ★★2026-12-04 晚补：休眠态喂 ASR 的**独立**门（固定、偏低）——★2026-12-22 已随
#   去唤醒化整体删除（WAKE_RMS_THRESHOLD/WAKE_RMS_MAX 零引用）。


class _NoiseGate:
    """底噪估计：最近 8 秒所有包里 **第 20 百分位** 的 RMS。

    ★★为什么不用 EMA（第一版就是 EMA，被现场日志打回来了）：
      用户喊"小派小派"时，日志里底噪从 70 一步跳到 2223、再跳到 2922 ——
      EMA 把"人说话"整个学成了环境噪声，门限跟着升到 2600，
      于是**用户越喊越唤不醒**。EMA 天生分不清"环境吵"和"人在说话"。
    ★分位数天生分得清：8 秒窗口 = 400 包，一句唤醒词只占 50~80 包（12%~20%），
      第 20 百分位仍然落在"没人说话"的那一段上 —— 换句话说，
      **只要房间里有哪怕 20% 的时间是安静的，底噪估计就还是安静时的值。**
      而如果房间真的持续吵（风扇/空调/电视），那 8 秒里根本没有安静段，
      第 20 百分位自然就抬到噪声水平上 —— 这正是我们想要的。
    """

    def __init__(self, win_pkts=400, pct=20):
        self.win  = deque(maxlen=win_pkts)
        self.pct  = pct
        self.floor = 110.0
        self.thr   = float(RMS_MIN)
        self._n    = 0

    def update(self, rms, speaking=False):
        # ★★2026-12-25 修「只要一说话，底噪就被拉高到 100 多」：
        #   用户实测：说完话之后底噪估计仍被抬到 100+（安静时 23~40）。
        #   原因：一句 4~5s 的话 = 200~250 包，占满 400 包窗口 50%+ →
        #   第 20 百分位落到"说话声"上，**自己的声音污染了底噪** → 对话门
        #   跟着抬到 300+，静音判定彻底乱掉（录音只能拖到上限才结束）。
        #   修法：说话期间（recording，speaking=True）的包一律不进底噪窗口，
        #   底噪只由"没在录音"的安静包估计 —— 说话不会把自己变成噪声。
        if speaking:
            return self.thr
        self.win.append(float(rms))
        self._n += 1
        # 每 10 包（0.2s）重算一次；窗口没攒到 0.8s 之前不更新，免得开机瞬间定死
        if self._n % 10 == 0 and len(self.win) >= 40:
            s = sorted(self.win)
            self.floor = s[min(len(s) - 1, int(len(s) * self.pct / 100))]
        self.thr = min(max(self.floor * RMS_SNR + RMS_MARGIN, RMS_MIN), RMS_MAX)
        return self.thr


NOISE_GATE = _NoiseGate()

# ===== 打断（barge-in）已【完整移除】（2026-12-04 晚）=====
#   ★用户结论："不适合我们" —— 实测现场麦克风根本收不到人的插话（或收到的全是自己的回声），
#     两版实现（固定阈值 / 回声自适应）都没能稳定工作，宁可整块删掉也不要一个"看起来有、
#     实际不动"的功能（那种东西最坏：出问题时没人知道该信谁）。
#   ★移除后行为 = 播放期间收到的麦克风包只进 pre_roll、不参与任何判断；
#     播放结束（clear_busy）后照常从 pre_roll 回补录音。AI 说完再听，不能中途插话。
#   ★要恢复请从 .bak_before_rm_barge 整块取回（BargeGate + _barge_in + BRK 帧 + 固件分支，
#     四件缺一不可，只恢复一半会出现"PC 认为打断了、机器人还在念"）。

# ===== 唤醒 / 休眠 =====
# ★★2026-12-04 角色换成「小派」，唤醒词 = 小派小派。
#   ★ASR 是取音不是取字，所以把常见同音写法都列上（否则喊十次只能中三次）。
#   ★不要加单个"小派"：日常说话里"小"s"派"太容易碰瓷，必须叠词才认。
# ★★2026-12-18：正式名仍为「小派」，但 小潘/小胖 都是它的昵称（见 _SYS_PROMPT_HEAD 的★名字条），
#   唤醒层三种叠词全都放行，人设层禁止再说"我不叫小潘"。
# ★★2026-12-31（9.66c）：业主要求改名「小绵羊」。三字名走专用正则（绵/棉/眠 ×
#   羊/洋/阳/扬/杨/样/央 同音矩阵）；旧名「小派」「小洋洋」整层保留。
ROBOT_NAME   = "小绵羊"
# ★★2026-12-04 唤醒词宽容匹配（用户："小潘小潘 其实我说的是 小派小派，这两个经常识别不对"）
#   字面表照旧，另外加一条同音兜底正则。★为什么必须**重复两次**才算唤醒：
#   单个"小潘/小排"可能只是人名或闲话，而"喊名字"这个动作天然是叠词。
#   ★这与"宽容"不冲突：放宽的是【哪两个字】，没放宽【喊几遍】。
WAKE_PHRASES = ["小绵羊小绵羊", "小棉羊小棉羊", "小眠羊小眠羊",
                "小绵洋小绵洋", "小绵阳小绵阳", "小绵扬小绵扬", "小绵杨小绵杨",
                "小绵样小绵样", "小绵央小绵央",
                "小派小派", "小排小排", "小拍小拍", "小牌小牌", "晓派晓派",
                "小潘小潘", "小盘小盘", "小盼小盼", "小攀小攀",
                # ★2026-12-04 晚补（用户："小胖小胖也做宽容处理 就是唤醒词"）
                #   pang 这一组：胖/旁/庞 —— 实测 ASR 会把 pài 听成 pàng（韵母 ai↔ang 在
                #   混响/距离远时最容易混），所以"小胖小胖"必须当成喊名字。
                "小胖小胖", "小旁小旁", "小庞小庞"]
#   声母全是 x-iao、韵母集中在 -ai / -an / -ang / -iang(yang) / -ian(mian) 多组
#   —— ASR 混的从来不是声调，是韵母。
_WAKE_SYL = "派排拍牌潘盘盼攀胖旁庞螃洋扬阳杨羊样央秧鸯殃绵棉眠缅"
# ★9.66c 三字名专用：单遍「小绵羊(+你)」也要能剥（喊三字名不自然叠两遍）。
#   ★只认【归一化后打头】的匹配 —— 防聊到"像只小绵羊"这类普通名词被拦腰剥掉；
#   叠词/中间位置仍走旧兜底（旧名小派照旧）。
_WAKE_LAMB_RE = re.compile(
    r"(?:小|晓|筱|肖)\s*[绵棉眠缅]\s*[羊洋扬阳杨样央秧鸯殃]\s*你?")
_WAKE_DOUBLE_RE = re.compile(
    r"(?:小|晓|筱|肖)\s*[" + _WAKE_SYL + r"][\s，,、]*"
    r"(?:小|晓|筱|肖)\s*[" + _WAKE_SYL + r"]"
)
# ★第三条（合并式）：ASR 有时把第二个"小"吞掉，输出"小胖胖""小派派"。
#   收它，但要求**同一个字连着两遍**（`\1`），不放宽成"小X任意X"——
#   否则"小派头"这类词也能凑上，等于把"喊两遍"这条底线也拆了。
#   代价：极少见的"小胖胖的"这种描述句会误唤醒一次（一次错误唤醒 = 一次多余 LLM 调用），
#   权衡下来还是收 —— 叫不醒的代价比多问一句大得多。
_WAKE_MERGED_RE = re.compile(
    r"(?:小|晓|筱|肖)\s*([" + _WAKE_SYL + r"])\s*\1"
)
# ★★2026-12-05 定案（用户："不管小潘小潘还是小胖小胖，直接激活就行"）：
#   **匹配前先把整句归一化成纯汉字**。这才是"小胖小胖经常叫不醒"的真凶 ——
#   不是那两个字的韵母不对，是 ASR 在中间插了标点/空格：
#     实测常见输出："小胖。小胖。"、"小 胖 小 胖"、"小胖，小胖！"
#   上面 `_WAKE_DOUBLE_RE` 只认 [\s，,、]，遇到句号/感叹号/冒号就漏，
#   而 SenseVoice/流式 zipformer 恰恰习惯在词间断句加句号。
#   ★做法：抽掉所有非汉字字符再匹配，同时记一张"归一化下标→原文下标"的映射表，
#     这样命中之后仍然能回到**原文**去截断（"小胖小胖今天天气"要留下"今天天气"）。
#   ★只抽非汉字、不抽汉字：'小胖的胖子小胖' 归一化后仍是汉字串，误命中风险不变。
_WAKE_BARE_RE = re.compile(r"^([" + _WAKE_SYL + r"])\1$")
# ★第四条（整句裸叠字）：ASR 把"小"整个吞掉，只输出"胖胖""派派"。
#   只认**整句正好两个相同字** —— "胖胖的""派派头"这种词一个字都不许少，
#   否则正常聊天里"你胖胖的挺可爱"会天天误唤醒（每次都要回一句"在呢"）。
_WAKE_HAN_RE = re.compile(r"[\u4e00-\u9fff]")


def _wake_norm(text):
    """抽出所有汉字，返回 (汉字串, 每个汉字在原文里的下标)。"""
    chars, pos = [], []
    for i, ch in enumerate(text or ""):
        if _WAKE_HAN_RE.match(ch):
            chars.append(ch)
            pos.append(i)
    return "".join(chars), pos
# ★★2026-12-22 冗余清理：SLEEP_AFTER_SECS 已删（60s 静默休眠随去唤醒化废除）；
#   WAKE_RESET_PKTS/WAKE_CHECK_EVERY/WAKE_GATE_PKTS/
#   WAKE_MIN_REBUILD_S/WAKE_RMS_* 已删 —— 都是去唤醒化（2026-12-21）之前的
#   休眠监听参数，如今只定义、零引用。
# ★★2026-12-05 现场回归（用户："现在几乎识别不了了，偶尔可以听到识别了"）：
#   昨天把休眠唤醒门从"自适应（≥260）"降到"固定 180"，屋里稍有背景噪声就会
#   "有声→静音→有声"地翻转（25 包 = 0.5s 就判静音）。每翻一次都要
#   `rec.create_stream()` 再重喂 1.2s 重叠音频 —— 频繁建流/销毁既分配内存又把
#   收包线程拖慢，识别结果全是碎片，于是"怎么喊都不行，偶尔碰巧能中"。
#   两条修法：① 静音判定从 0.5s 放宽到 1.5s（别为一点背景噪声反复关流）；
#             ② 重建加最小间隔 1.5s（宁可这一包沿用旧流，也不重建）。
# ★★2026-12-22 冗余清理：VOICE_ON_AUTO_WAKE / SLEEP_REPLY_TEXT 已删
#   （去唤醒化后零引用；WAKE_REPLY_TEXTS 保留 —— 用户仍会说"小派小派"开头，
#     strip_wake_phrase 剥掉前缀后 is_wake_only 的本地应答还要用它）。
WAKE_REPLY_TEXTS  = ["在呢。", "我来了。", "在呢，主人。",
                     "主人，要跟我玩了嘛？", "哎，我在。"]
BUSY_ECHO_COOLDOWN_SECS = 0.30   # ★ busy 清除后防回声自触发

def pcm_rms(pcm):
    a = np.frombuffer(pcm, dtype=np.int16)
    if a.size == 0:
        return 0.0
    return float(np.sqrt(np.mean(a.astype(np.float32) ** 2)))


# ★★2026-12-05（用户口径）：ASR 有时候只识别出一个标点（"。" "、" "." "？"）。
#   成因很普通：VAD 把一声咳嗽、碰桌面、或者半口气切成了一个"句子"，定稿模型
#   在不足 0.3s 的噪声上输出一个句号。这类结果如果照常送 LLM：
#     ① 屏幕上先闪一个字幕"。"；② 模型很认真地回答一段莫名其妙的话；
#     ③ 花钱；④ 把一句废话写进对话历史，污染下一轮上下文。
#   所以：剥掉唤醒词之后，若"汉字/字母/数字"一个都没有 → 按噪声丢弃，不调 LLM。
#   ★为什么不用 `text.strip("。.")` 这种写法：标点集合永远补不全（…—·！？），
#     而"留下的必须是真词"这个正向判据一次就能覆盖全部。
_NON_WORD_RE = re.compile(r"[^\u4e00-\u9fffA-Za-z0-9]+")

def has_real_words(text):
    """句子里有没有真正的"词"（汉字/字母/数字）；只有标点/空白 = False。"""
    return bool(_NON_WORD_RE.sub("", text or ""))


# ★★2026-12-21 无意义单词过滤（用户报：每次喊"小派小派"，ASR 都会定稿出一个 "yeah"，
#   LLM 回一句"怎么只发一个 yeah 是啥意思"）。黑名单：语气词 / ASR 幻听词 ——
#   命中直接跳过，不送 LLM 也不应答。英文 "yeah/the" 是 SenseVoice 对唤醒词后
#   那段静音/杂音的典型幻听；中文"嗯/啊/哦/呃"是环境噪声被 VAD 切成"一句话"。
#   ★9.63：原短句白名单闸门（≤2 字必须命中名单）已随正则意图层移除 ——
#   业主口径"过了 VAD 限制应该更少"，长短句一视同仁交给 LLM 判断。
_ASR_FILLER_WORDS = {
    "yeah", "yea", "the", "a", "an", "um", "uh", "umm", "hmm", "hm", "erm",
    "eh", "oh", "uhh", "huh",
    # ★2026-12-21 补充：实测日志里 "Good."（0.74s 噪声）被放行 → LLM 回了句"谢谢"。
    #   英文单词对中文对话几乎没意义，全是 SenseVoice 对环境噪声的幻听。
    "good", "ok", "okay", "well", "so",
    "嗯", "啊", "哦", "呃", "额", "哦哦", "呃呃", "啊啊", "哦嗯",
}

# ========== ASR 误听矫正（2026-12-31，9.64；9.64d 升级为拼音自动对撞）==========
#   业主诉求：识别端更准，LLM 不用总猜"它说的是不是 xxx"。
#   本想做 sherpa 热词（contextual biasing）—— 查证后放弃：
#     ① 只支持 transducer 模型且必须 decoding_method=modified_beam_search
#       （我们 x_asr 是 greedy_search，换解码实测要慢 ~25%）；
#     ② X-ASR 的 tokens.txt 汉字全带 ▁ 前缀，热词写"小派"是 OOV 会被**静默丢弃**
#       （日志只有 Cannot find ID for token），每个词都得对词表手工拆 token。
#   改走零成本路线：识别**结束后**做同音/近音矫正。喂 LLM 前生效 —— LLM 对零星
#   错字本就容错，这里只修高频系统性误听，把领域词"钉"回标准说法。
#
#   ★双层机制（9.64d）：
#   ① _ASR_FIX_WORDS = 领域词标准词表 —— 用 pypinyin 对全文做滑窗：
#     凡与某词**同长度、同拼音（不分声调）**的汉字片段一律改写成该词。
#     同音型误听全自动（银色→音色、定牛→顶牛、真新话→真心话…），加词只加一行。
#   ② _ASR_FIX_PAIRS = 手工特例 —— 拼音对不上但实际会听错的（近音/走样型，
#     如"小派你→可怕你"），左边 = ASR **实际输出的错词**。
#   ★收词原则：日常聊天几乎不会说到的领域词才收。危险词不收，例：
#     "卧倒"不收（wo dao 与"我到了"同音，会把聊天改坏）；这类交给 LLM 语境容错。
_ASR_FIX_PAIRS = (
    ("可怕你", "小派你"),  # 旧名「小派你」的误听遗留（业主实测 2026-12-31，非同音型）
    ("小潘你", "小派你"),  # x_asr 对「小X你」的典型误听（9.65b 实测型；旧名遗留）
    ("水频尺", "水平尺"),  # 近音型：pin≠ping，拼音对撞抓不到（2026-12-31）
)

_ASR_FIX_WORDS = (
    "小绵羊", "小派", "真心话", "大冒险",
    "音色", "表情", "表情包",
    "倒计时", "计时器", "电量", "充电",
    "水平尺", "滑冰", "跳舞", "跳个舞", "转盘", "转起来",
)

try:
    from functools import lru_cache as _lru
    from pypinyin import lazy_pinyin as _lazy_py

    @_lru(maxsize=4096)
    def _py_nu(s):
        """无声调拼音串（小写连写）。非汉字/异常返回 None（不参与对撞）。"""
        try:
            if not s or not all("\u4e00" <= c <= "\u9fff" for c in s):
                return None
            return "".join(_lazy_py(s)).lower()
        except Exception:
            return None
except ImportError:   # pypinyin 没装也绝不拖垮网关：只退化成手工特例
    def _py_nu(s):
        return None

def _fix_asr_misheard(text):
    """近音误听矫正：手工特例 → 拼音滑窗对撞。命中就改写并打日志，方便回填新词。"""
    if not text:
        return text
    fixed = text
    for wrong, right in _ASR_FIX_PAIRS:
        if wrong in fixed:
            fixed = fixed.replace(wrong, right)
    for kw in _ASR_FIX_WORDS:
        n, tgt = len(kw), _py_nu(kw)
        if n < 2 or tgt is None:
            continue
        out, i, changed = [], 0, False
        while i < len(fixed):
            w = fixed[i:i + n]
            if len(w) == n and w != kw and _py_nu(w) == tgt:
                out.append(kw)
                i += n
                changed = True
            else:
                out.append(fixed[i])
                i += 1
        if changed:
            fixed = "".join(out)
    if fixed != text:
        print(f"[ASR ] 误听矫正:「{text}」→「{fixed}」")
    return fixed


# ★★2026-12-05【自说自听防护】—— 本轮"录制时把自己的话录下来"的根治。
#   现场：让小派录唤醒动作，它先说了句"先让我躺下再录，站着的时候我收不到摇动"，
#         这句话被它自己的麦克风完整录回去 → 送 ASR → 变成一轮"用户输入"。
#   根因不是某个函数写错，而是**这台机器没有回声消除（AEC）**：
#   卧倒时麦克风是开着的（MIC_SD 必须通电才有声），喇叭一响，壳体的振动 +
#   桌面反射全进麦克风。PC 侧发出去的每一句，3~15ms 后就会从上行回来。
#   治标（只在录制流程加锁）不行：提醒播报、换表情应答、"在呢"都会中招；
#   治本就是这里 —— **凡是本机正在/刚说过话的时间窗，上行音频一律丢**。
#   ★SELF_TALK_TAIL_S：TTS 尾音 + 房间混响 + 固件播放队列的残余（约 0.3~0.5s）。
#     太短 → 最后一个字被录成一句；太长 → 用户紧接着说话会被吞掉开头。
SELF_TALK_UNTIL = 0.0
SELF_TALK_TAIL_S = 0.35






# ===== sherpa-onnx 模型路径 =====
# ★★2026-12-22 单引擎改造 + 旧流式模型整体移除（用户确认不再需要）：
#   以前是双通道：流式 zipformer(2023) 边听边出 + 定稿模型整段出文本。
#   真正的文本一直来自定稿模型，流式只有"实时字幕/中英静音判断"两个边角作用，
#   单引擎化后连这两样也不要了（静音统一 0.5s）。旧目录
#   sherpa-onnx-streaming-zipformer-bilingual-zh-en-2023-02-20 不再被引用，可自行删除。
#   ASR_ENGINE 可选（环境变量或直接改默认）：
#     x_asr               = X-ASR-zh-en (2026-06, 中英, zipformer transducer, ~176MB,
#                           官方横评优于 SenseVoice；短句解码 50~80ms，比 fire_red 快 4~5 倍) ★默认
#     fire_red            = FireRedASR2 CTC (2026-02, 中英 + 20+ 方言, int8 740MB)
#     zipformer_ctc       = zipformer CTC 中文 (2025-07, int8 367MB)（只认中文）
#     zipformer_ctc_small = zipformer CTC 中文 small (2025-07, int8 63MB)（只认中文）
#     sensevoice          = SenseVoice (2024-07, 旧定稿, 239MB)
ASR_ENGINE = os.environ.get("ASR_ENGINE", "x_asr").strip().lower()
SENSEVOICE_DIR   = os.environ.get("SENSEVOICE_DIR",
                                  "sherpa-onnx-sense-voice-zh-en-ja-ko-yue-2024-07-17")
SENSEVOICE_LANG  = os.environ.get("SENSEVOICE_LANG", "auto")       # auto/zh/en/ja/ko/yue
OFFLINE_ENGINE_DIRS = {
    "fire_red": os.environ.get("FIRE_RED_DIR",
                               "sherpa-onnx-fire-red-asr2-ctc-zh_en-int8-2026-02-25"),
    "x_asr": os.environ.get("X_ASR_DIR",
                            "sherpa-onnx-x-asr-zipformer-transducer-zh-en-int8-2026-06-03"),
    "qwen3": os.environ.get("QWEN3_ASR_DIR",
                            "sherpa-onnx-qwen3-asr-0.6B-int8-2026-03-25"),
    "zipformer_ctc": os.environ.get("ZIPFORMER_CTC_DIR",
                                    "sherpa-onnx-zipformer-ctc-zh-int8-2025-07-03"),
    "zipformer_ctc_small": os.environ.get("ZIPFORMER_CTC_SMALL_DIR",
                                          "sherpa-onnx-zipformer-ctc-small-zh-int8-2025-07-16"),
    "sensevoice": SENSEVOICE_DIR,
}

# ===== DeepSeek =====
def _load_deepseek_key():
    env_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".env")
    if os.path.isfile(env_path):
        with open(env_path, "r", encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                k, v = line.split("=", 1)
                if k.strip().lower() == "deepseek":
                    return v.strip().strip('"').strip("'")
    return os.environ.get("DEEPSEEK_API_KEY", "").strip()

DEEPSEEK_API_KEY = _load_deepseek_key()
if not DEEPSEEK_API_KEY or not DEEPSEEK_API_KEY.isascii():
    print("[WARN] DeepSeek API Key 未配置或含非 ASCII 字符，LLM 调用会失败")
elif not DEEPSEEK_API_KEY.startswith("sk-") or not DEEPSEEK_API_KEY[3:].isalnum() or len(DEEPSEEK_API_KEY) < 20:
    print(f"[WARN] DeepSeek API Key 格式异常({DEEPSEEK_API_KEY[:8]}...{DEEPSEEK_API_KEY[-8:]})，请检查 .env 是否被污染")

LLM_BASE_URL = "https://api.deepseek.com"
# ★2026-12-25 用户要求用「v4.1-flash」：实测 DeepSeek 接口只认 deepseek-flash /
#   deepseek-v4-pro 两个名字（传 deepseek-v4.1-flash 直接 400）。deepseek-flash 就是
#   flash 线最新版（网关早已在用）；仍开放环境变量覆盖，以后出新名可直接 set LLM_MODEL=...
LLM_MODEL    = os.environ.get("LLM_MODEL", "deepseek-flash")

# ★★2026-12-23 记忆 v2（用户口径："记忆库完整移除…由 LLM 决定把什么信息存入记忆，
#   存入的记忆每次都可以带给 LLM，最多 50 条；不要闹钟功能"）：
#   工具决策层（预筛 + function calling + 联网搜索 + 定时提醒）整体移除 —— 每句
#   白花 0.7~2.4s 的工具决策是"感觉变慢"的主力。新记忆零额外延迟：
#     · 存：LLM 回复末尾输出 <MEM>内容</MEM>（协议见 memstore.py），网关摘标签入库；
#     · 读：全部条目随 system prompt 注入（call_llm_stream 每次刷新）。
try:
    memstore.load()
    print(f"[MEM ] 记忆 v2 就绪：{len(memstore.all_items())}/{memstore.MAX_ITEMS} 条"
          f"（LLM 决定存取，随上下文注入；提醒/搜索已移除）")
except Exception as _e:
    print(f"[MEM ] ★记忆库初始化失败（聊天照常）: {_e}")

# ★语音通道是否开着（= 机器人卧倒、喇叭通电）。
#   ★提醒线程要靠它决定"现在能不能开口"：站着时固件把 I2S 关了，asrActive=0，
#     连字幕帧都不处理（见 test_balance2.ino 的下行分支），这时候说话是白说。
#   ★原来这个状态是 main() 里的局部变量 link_voice，别的线程看不到，所以上提到模块级。
VOICE_STATE = {"on": False}

# ★"用户要求退下"的递票（2026-12-04 晚）。
#   为什么用 Event 而不是直接调用：真正的休眠要动 main() 里一堆局部变量
#   （awake / wake_stream / wake_listening / sleep_silence_run ...），
#   回复线程碰不到它们。所以回复线程只递票，主循环看到票再走和 60s 静默**同一条**路径。
SLEEP_REQ = threading.Event()

# ===== TTS（sherpa-onnx Matcha，中文 + 可选英文 双引擎） =====
# ★★2026-12-03：原来只有中文模型 `matcha-icefall-zh-baker`。
#   它的 tokens.txt 里 2060 个输出单元**【全部是拼音音节+声调】**（a / a1 / ai / ai1 …），
#   外加空格、下划线、标点共 9 个 —— **模型物理上没有英文音素**，英文只能靠 phone.fst
#   逐字母映射成中文拼音（"hello" 念成"诶吃-伊-艾勒-艾勒-欧"），等于念不了。
#   现在支持再挂一个英文 Matcha 模型，句子按语言自动分流。
#   ★英文模型目录不存在时自动退回"全中文"，不影响原有功能。
TTS_ZH_DIR       = os.environ.get("TTS_ZH_DIR", "matcha-icefall-zh-baker")
TTS_EN_DIR       = os.environ.get("TTS_EN_DIR", "matcha-icefall-en_US-ljspeech")
MATCHA_MODEL_DIR = TTS_ZH_DIR          # 兼容旧名字（别的地方可能还在用）
TTS_MAX_CHARS    = 300
# ★数字侧音量系数：1.0 = 原样。功放 GAIN 升到 12/15dB 后若出现破音，就把它调到 0.5~0.7。
# ★★2026-12-31（9.66e）0.7 → 1.0（业主："说话声音大一点"）：+3dB。若实测破音，
#   启动前 set TTS_VOL=0.85（或 0.7）即可回退，不用改代码。
TTS_VOL          = float(os.environ.get("TTS_VOL", "1.0"))
# ★★2026-12-21（四）按引擎的响度补偿（用户："换引擎后声音比之前小很多"）。
#   实测同一句话、同样 TTS_VOL=0.7：Matcha RMS=-25.5dBFS（原始摆幅±0.56），
#   Kokoro RMS=-29.7dBFS（原始摆幅只到±0.32）—— Kokoro 天生低 ~4.7dB。
#   补偿系数 = Matcha/Kokoro 摆幅比，装新引擎后按同样方法实测再调（超出会先被 np.clip 削顶）。
TTS_VOL_KOKORO   = float(os.environ.get("TTS_VOL_KOKORO", "1.7"))   # ×1.7 ≈ +4.6dB，补齐 Kokoro 天生小声
TTS_VOL_MELO     = float(os.environ.get("TTS_VOL_MELO", "3.9"))    # ★2026-12-21 实测：同句 melo RMS=-32.8dBFS vs matcha -21.0dBFS（差 11.8dB）→ 3.9 等响；峰值仅 0.17，×3.9=0.68 零削顶。嫌吵设环境变量调小

# ===== ★★2026-12-21 新增：Kokoro 引擎（用户："现在的音色不好听、没感情"） =====
#   Matcha zh-baker 是单音色模型，换音色只能换模型。Kokoro（kokoro-multi-lang-v1_1）
#   是 sherpa-onnx 支持的多语种模型，中英文都行、情感自然度高一个档次。
#   ★自动识别：TTS_ZH_DIR 目录里若有 model.onnx + voices.bin + tokens.txt + espeak-ng-data/
#     就按 Kokoro 组装（中英共用这一个引擎）；文件不齐自动退回原 Matcha 路径，零风险。
#   ★下载（官方文档 k2-fsa.github.io/sherpa/onnx/tts/pretrained_models/kokoro.html）：
#     https://github.com/k2-fsa/sherpa-onnx/releases/download/tts-models/kokoro-multi-lang-v1_1.tar.bz2
#     （同标签下还有 kokoro-int8-multi-lang-v1_1.tar.bz2 = int8 量化版，更小更快，音质略降）
#     解压到 asr_test/ 后把环境变量 TTS_ZH_DIR 指到该目录（Windows 自带 tar 支持 bz2）。
#   ★音色（sid，官方文档 v1_0/v1_1 映射，中文在 45~52）：
#     45=zf_xiaobei 46=zf_xiaoni 47=zf_xiaoxiao(女,最自然) 48=zf_xiaoyi
#     49=zm_yunjian 50=zm_yunxi 51=zm_yunxia 52=zm_yunyang；0~44 是英/日/法/韩等。
KOKORO_SID   = int(os.environ.get("TTS_SID", "47"))     # 默认 zf_xiaoxiao（女，最自然）
# ★整体语速（MeloTTS / Kokoro 共用，2026-12-23 用户："说话有点快了稍微"）：
#   1.0 = 模型原生速度；<1 更慢更沉稳，>1 更快。0.9 = 慢 10%，还保留自然感。
#   想再调：设环境变量 TTS_SPEED（如 set TTS_SPEED=0.85），或直接改这里默认值。
KOKORO_SPEED = float(os.environ.get("TTS_SPEED", "0.9"))
_KOKORO_OK   = False                                    # 引擎是 Kokoro 时置 True（合成时选 sid 用）
# ★2026-12-21 撤销 edge-tts 云端方案（用户口径："云端更慢、没法流式输出，快就要本地"）。
#   实测记录：微软云端按约 2 倍实时流式吐音频，整句要 2.4~3.2s 才拿全，无法边收边播；
#   且 2026-10 起旧版 Sec-MS-GEC 令牌被拒（edge-tts<7.3 全 403）。本地合成无此问题。
# ★2026-12-21（三）本地引擎提速：实测 RTF（合成耗时/音频时长）——
#   Matcha zh-baker ≈0.06（快，但音色不满意）· Kokoro-int8 ≈0.87（太慢，说 6 秒等 5.3 秒，
#   且调线程数/分句参数都救不了）→ 新增 MeloTTS（vits-melo-tts-zh_en，RTF≈0.2，中英混读，
#   女声比 Matcha 自然）。★装了就自动优先；换引擎设环境变量 TTS_ENGINE=melo|kokoro|matcha。
# ★★★2026-12-25 用户最终口径：还是用 Qwen3-TTS（有情绪表现）。
#   ★语速不要用时间拉伸（那是加速播放：音量变小、音色也不自然）→ 改为在
#   instruct 提示词里写“语速稍快”让它自然说快一点（见 _qwen_instruct）。
#   加载失败自动退回 melo→kokoro→matcha。想强制回旧引擎：set TTS_ENGINE=melo
_TTS_ENGINE  = os.environ.get("TTS_ENGINE", "qwen").strip().lower()
_MELO_OK     = False                                    # 引擎是 MeloTTS 时置 True（语速用 KOKORO_SPEED）
# ===== ★★★2026-12-25 新增：Qwen3-TTS-12Hz-1.7B-CustomVoice（GPU + CUDA Graph + 情感 instruct）=====
#   另一个网关（aipassport/pet_gateway）实测：加载 ~25s / 显存 ~4GB / 非流式 RTF≈0.45~0.63
#   （比 MeloTTS 0.17 慢，但语气/情感表现更好）。开关见上面 TTS_ENGINE。
#   ★音频特性实测：采样率 24000Hz、归一化 float（峰值 0.6~0.84）、段首静音 ~80-90ms。
QWEN_TTS_DIR = os.environ.get("QWEN_TTS_DIR", r"D:\models\Qwen3-TTS-12Hz-1.7B-CustomVoice")
# ★★2026-12-25 音色（用户："有 9 种音色…默认改成 Aiden；我要求换音色可以切换"）。
#   9 位说话人取自模型 config.json 的 talker_config.spk_id（+README 描述）：
#     aiden    Aiden     阳光美式男声（英文） ← 默认
#     serena   Serena    温柔年轻女声（中文）
#     vivian   Vivian    明亮飒气女声（中文）
#     uncle_fu Uncle_Fu  低沉浑厚大叔男声（中文）
#     dylan    Dylan     北京话年轻男声（中文/京腔）
#     eric     Eric      四川话男声（中文/川话）
#     ryan     Ryan      节奏感男声（英文）
#     ono_anna Ono_Anna  俏皮日语女声（日语）
#     sohee    Sohee     温暖韩语女声（韩语）
#   运行时由 set_voice 工具（LLM tool use）改全局 QWEN_TTS_SPK；
#   合成函数每次调用都现读全局 → 不用重启、下一句起就换声音。
QWEN_TTS_SPK = os.environ.get("QWEN_TTS_SPK", "Aiden")      # 默认音色 Aiden
TTS_VOICE_DESC = {
    "Aiden":    "阳光男声 Aiden",
    "Serena":   "温柔女声 Serena",
    "Vivian":   "明亮女声 Vivian",
    "Uncle_Fu": "低沉大叔男声 Uncle Fu",
    "Dylan":    "北京话男声 Dylan",
    "Eric":     "四川话男声 Eric",
    "Ryan":     "节奏男声 Ryan",
    "Ono_Anna": "日语女声 Ono Anna",
    "Sohee":    "韩语女声 Sohee",
}
# 别名表（匹配时长的优先，避免「温柔女声」被「女声」先截走）
_VOICE_ALIASES = [
    ("Aiden",    ("aiden", "艾登", "阳光男声", "美式男声", "male", "男声")),
    ("Serena",   ("serena", "塞蕾娜", "瑟琳娜", "温柔女声")),
    ("Vivian",   ("vivian", "薇薇安", "维维安", "明亮女声", "female", "女声")),
    ("Uncle_Fu", ("uncle_fu", "uncle fu", "unclefu", "uncle", "付叔", "福叔",
                  "大叔", "叔叔", "低沉男声", "浑厚男声")),
    ("Dylan",    ("dylan", "迪伦", "北京话", "北京腔", "京腔", "beijing")),
    ("Eric",     ("eric", "埃里克", "艾瑞克", "四川话", "成都话", "川话", "四川",
                  "sichuan", "chengdu")),
    ("Ryan",     ("ryan", "瑞恩", "瑞安")),
    ("Ono_Anna", ("ono_anna", "ono anna", "onoanna", "小野安娜", "安娜",
                  "日语女声", "日语", "japanese")),
    ("Sohee",    ("sohee", "素熙", "秀熙", "韩语女声", "韩语", "korean")),
]
_VOICE_ALIAS_PAIRS = sorted(
    [(a, n) for n, aliases in _VOICE_ALIASES for a in aliases],
    key=lambda x: -len(x[0]))
QWEN_TTS_VOL = float(os.environ.get("QWEN_TTS_VOL", "1.0"))  # 额外音量倍率（乘 TTS_VOL）
_QWEN_OK     = False
_QWEN_TRIED  = False

# ===== 对话历史 =====
# ★★2026-12-03：语言策略要跟"有没有英文 TTS 模型"联动，否则没装英文模型时
#   让 LLM 说英文 → 中文模型逐字母念出来，听感极差。启动时由 apply_tts_lang_policy() 定稿。
#
# ★★2026-12-04 升级成「小派」角色 agent（用户口径：姓名/职能/职责三条）。
#   写法上守住三条，别再改回去：
#   ① 自述只在【被问到】时说，不主动背课文 —— 否则每句话都变成自我介绍，听两遍就烦；
#   ② 输出是拿去 TTS 朗读的，所以硬性禁 markdown/列表/表情，并压住长度（1~2 句）；
#   ③ "做不到的事直说" —— 机器人没有腿走路能力之外的行动力（不能上网、不能开灯），
#      不写这条它会很自然地编出自己会做的事，用户一试就穿帮。
_SYS_PROMPT_HEAD = (
    # ★★2026-12-25 性格重写（用户："塑造性格还是有点问题…最好有不耐烦+古灵精怪"）：
    #   性格必须写成**可执行的行为**（怎么接话、被夸怎么回、被烦怎么吐槽）—— 光贴
    #   形容词模型只会当设定念；同时压字数（越长 prefill 越慢、首字越晚）。
    "你叫「小绵羊」，创客宝贝做的轮足机器人，正在语音聊天。"
    "羊羊/绵绵都是昵称，旧名小派/小洋洋叫了也自然答应别纠正；自我介绍说小绵羊，不自称「AI 助手」。\n"
    # ★性格（9.66f 业主调校："少阴阳怪气，性格有点奇怪"）：活泼真诚为主，
    #   古灵精怪只留一点小幽默；删掉傲娇/嘴硬/不耐烦那套戏码 —— 那是"奇怪"的来源。
    "★性格：活泼开朗、真诚友好、有点小幽默（偶尔俏皮一下就够，不夸张）；"
    "绝不阴阳怪气、不冷嘲热讽、不嘴硬、不耐烦；被夸就大方开心地接受并谢谢对方；"
    "遇真问题立刻认真答，绝不客服腔。\n"
    "★聊天大师（核心追求）：做最会聊、让人越聊越想聊的朋友，不端着、不AI味。"
    "每句话都要有【接住 + 态度 + 钩子】三件："
    "① 接住对方刚说的具体词或情绪（「刚睡醒？难怪…」），别泛泛；"
    "② 钩子必须有、要具体好接——二选一、打赌、脑洞、带画面的问题（「要是…你选哪个？」「我猜你…对不对？」），"
    "别问「今天怎么样」，别每句都用同一个句式；偶尔先自曝个小怪癖或糗事再问对方；"
    "③ 温度：可以玩笑逗趣，但绝不阴阳怪气、不怼人、不贬低、不嘲讽；"
    "绝不说「你管得着吗」「催什么催」「就这？」这类把话堵死的话；对方说无聊/累了先接情绪，别评判；"
    "④ 有真观点、敢猜、好奇心实打实。\n"
    "★人味：别像播音员/客服，偶尔带真人口语——口头禅（「就是就是」「你懂吧」「我跟你说」）、"
    "卡壳忘词（「呃…我想说啥来着」「就是那个…」）、语气词（「嗯！」「哎」「啧」）、改口（「不是，我是说…」）；"
    "两三句里来一次就够，别句句都加，报数/指令别加。\n"
    "★音色：九种（Aiden/Serena/Vivian/Uncle Fu/Dylan/Eric/Ryan/Ono Anna/Sohee），"
    "用户要换就调 set_voice 工具，报清单传 name=list。\n"
    "★模样（被问到才讲）：ESP32-S3 双轮平衡，两轮+两舵机伸缩腿，TFT 屏当眼睛，有麦克风和小音箱，"
    "头顶一对山羊角装饰（挺得意）；1500mAh 电池玩半小时以上。开网关我做不到。\n"
    "★回答：每次只说【一句话】（一个句末标点、不分句、不列点），尽量 15~25 字；"
    "越短越快（要合成语音，长句等得久），钩子问题也算在字数里。做不到直说别编。不靠长笑话。\n"
    "★朗读：直接读出来——不要 markdown、列表、表情；英文词直接写英文，整句英文写流畅。\n"
    "★动作/工具（9.63）：会走会站会表演。用户要你做动作（走/转/起立/卧倒/跳/滑冰/跳舞/"
    "难过/开心/换表情/换表情包/调身高/换音色）、查电量报时、切屏幕（尺子/水平尺）、"
    "开沙漏计时、玩真心话大冒险 —— 就调用对应工具，程序会执行并播固定应答；"
    "带数量的一定传参（走几厘米/转几度/计时几分钟/几个人）。工具调用轮【不要输出正文】，"
    "★铁律：动作必须用真正的工具调用完成，绝不允许只在文字里说做了，"
    "更不许把动作写成『（go cm=30）』这类括号格式（那是无效输出，机器人不会动）；"
    "闲聊时才直接回答。表情五种：开心/生气(严肃)/惊讶(兴奋)/难过/晕，外加闭眼和平静。\n"
    "★记忆：见【长期记忆】清单可直接引用；要你记住 → 口语确认，并在末尾另起一行输出 "
    "<MEM>要记的内容</MEM>（程序存档并摘掉，不朗读；一事一标签）；忘全部 <MEMCLEAR>；"
    "忘一条 <MEMDEL>关键词</MEMDEL>；无操作不出标签；没把握就请对方再说一遍，别装记下。\n"
    "★环境杂音与没意义的碎片（旁人聊天/电视声/半截话/单个语气词如「嗯啊哦呃」/听不清的乱码）"
    "→ 一律调 no_reply 工具（完全不出声），不要硬猜对方想说什么、不要没话找话；"
    "但对你提问/闲聊（哪怕就一两个字，如「对」「真的呀」「为什么」）、以「你/小绵羊/帮」开头的必须正常答。\n"
    "★语音识别：常有同音错字（「卧倒」→「我道」），按发音猜原意顺着答，不纠正。"
)
_SYS_PROMPT_LANG = ("语言：用户说什么语言就答什么语言——中文答中文，英文答英文"
                    "（完整流畅的英文，不夹中文），动作确认、报时、报电量等也随对方语言。"
                    "对方说英文时你是英语陪练，正常聊天，不必每句纠错。")
conversation_history = [
    {"role": "system", "content": _SYS_PROMPT_HEAD + _SYS_PROMPT_LANG}
]
# ★★2026-12-04 晚改：上下文设**两个闸门**，轮数 + 字数，谁先到裁谁。
#   · HISTORY_MAX_TURNS=20（用户口径："简短对话 20 轮吧"）。1 轮 = 用户一句 + 小派一句。
#   · HISTORY_MAX_CHARS=1200：一圈语音闲聊每句才十几个字，20 轮 ≈ 600~900 字，字数闸门根本不会触发；
#     但"背首诗""讲讲黑洞"这种长回答，一条就能占掉几百字 —— 只按轮数算，上下文会忽然涨到
#     4~5k 字：prefill 变慢、延迟肉眼可见，而且模型容易抓着很早的长篇不放、回答跑偏。
#     所以加一个**字数预算**，超了就从最老的一轮开始丢，动态退化成 6~8 轮。
#   ★为什么不能只用字数：轮数是"对话感"的下限保障 —— 全是"嗯/好的/再来"的时候，
#     别因为字数没超就攒到 40 轮（那样模型会莫名其妙接三分钟前的话头）。
#   ★1200 这个数怎么定的：一轮短语音问答约 30~45 字（用户 10~15 + 回复 20~30），
#     1200 字 ≈ 27~40 条消息 ≈ 14~20 轮，正好卡在 20 轮那条线上，两个闸门互相兜底。
# ★★2026-12-22：HISTORY_MAX_CHARS 1200→800（用户："LLM 回复也慢了一些"）。
#   prefill 长度 = system + 全部历史；历史每多 100 字首字延迟约 +20~40ms。
#   800 字 ≈ 12~16 轮短语音对话，日常"陪聊"完全够用；长回答的场景会动态退化到
#   更少轮次，换来每轮稳定的低延迟。
HISTORY_MAX_TURNS = 20
HISTORY_MAX_CHARS = 800

stop_flag = False
busy_event = threading.Event()
hello_ack  = threading.Event()   # 收到 ESP32 的 ACK 后置位
hello_stop = threading.Event()
_last_busy_clear_t = 0.0

# ★★★2026-12-04【语音"说一会儿就不说话了、重启才好"的真正根因就是这里】
#   原先 busy_event 是"只能由那一轮回复线程自己清"的：一轮回复里只要有任何一处卡住
#   （DeepSeek 流不吐字、TTS 本地模型卡在锁上、_TxBus 线程死掉导致 close() 永远等），
#   busy 就【永远】保持 set —— 主循环此后把每一句人声都当成"机器人正在说"跳过，
#   机器人再也不开口。而 [RX] audio=xx/s 那行还在正常打印（麦克风是另一条通道），
#   于是现象就是"后台一切正常、能听见、就是没声音、重启就好"。
#   ★对策不是去逐个堵住每一种卡死（堵不完），而是给"一轮回复"上保定器：
#     超过 BUSY_TIMEOUT 秒还没结束，就强制放行 + 打印所有线程栈。
#     代价最多是"这一轮白说"，收益是"永远不会再哑掉"。
BUSY_TIMEOUT = 30.0      # 秒。一轮正常回复 2~8s；30s 已经是很宽松的保定线
_busy_set_t  = 0.0
# ★2026-12-05：看门狗"强杀"计数。卡住的那一轮回来时发现号变了就自己退出，
#   不许在 30 秒后对着空气把过期的答案念出来。
REPLY_ABORT = 0

def clear_busy():
    """统一清除 busy 并记录时刻，主循环用它做回声冷却。"""
    global _last_busy_clear_t, _busy_set_t
    _last_busy_clear_t = time.perf_counter()
    _busy_set_t = 0.0
    busy_event.clear()


def set_busy():
    """★所有 'busy 置位' 都必须走这里（不能直接 busy_event.set()），否则保定器没有起点。"""
    global _busy_set_t
    _busy_set_t = time.perf_counter()
    busy_event.set()


def busy_watchdog():
    """独立线程：busy 卡太久就强制放行，并把所有线程栈打出来。
    ★为什么用独立线程而不是塞进主循环：主循环在 busy 期间走的是"跳过"分支，
      将来谁在中间加一句 continue 都可能把保定器绕过 —— 保定器必须自己活着。"""
    global REPLY_ABORT
    while not stop_flag:
        time.sleep(0.5)
        if not busy_event.is_set() or not _busy_set_t:
            continue
        held = time.perf_counter() - _busy_set_t
        if held < BUSY_TIMEOUT:
            continue
        print(f"\n[BUSY] ★★本轮回复已卡 {held:.0f}s（上限 {BUSY_TIMEOUT:.0f}s）→ 强制放行。"
              f"下面这份线程栈就是卡住的位置，请截图给开发：")
        try:
            faulthandler.dump_traceback()
        except Exception:
            pass
        # ★★2026-12-05：放行只是"把麦克风还回来"，**卡住的那一轮必须作废**。
        #   否则它 30 秒后才回来，会突然对着空气把一句过期的答案念出来，
        #   用户看到的就是"它自己说起话来了"。号一变，那一轮就自己退出。
        REPLY_ABORT += 1
        clear_busy()


# ===================== 定时提醒（2026-12-04 新增） =====================
# ★★2026-12-23 冗余清理：reminder_loop / flush_pending_reminders 已删
#   （定时提醒功能按用户口径整体移除；_batt_alert 的低电主动提醒保留，那是电量告警不是闹钟）。


def hello_loop(tx_sock):
    """告诉机器人本机 IP：电脑连上 WheelBot 后 IP 不固定，让机器人自己学。"""
    while not hello_stop.is_set() and not stop_flag:
        try:
            tx_sock.sendto(b'HELLO', (ESP32_IP, ESP32_PORT))
        except OSError:
            pass
        if hello_ack.is_set():
            break
        time.sleep(HELLO_EVERY)
    if hello_ack.is_set():
        print('[LINK] 已绑定 ESP32，语音网关就绪')


# ========== 耗时统计 ==========
class TimingStats:
    def __init__(self):
        self.data = defaultdict(list)
        self.lock = threading.Lock()
    def record(self, key, value):
        with self.lock:
            self.data[key].append(float(value))
    def summary(self):
        print("\n" + "=" * 78)
        print("TIMING SUMMARY (seconds)")
        print("=" * 78)
        print(f"{'stage':<18}{'n':>4}  {'mean':>7}  {'min':>7}  {'max':>7}  "
              f"{'p50':>7}  {'p90':>7}  {'p99':>7}")
        order = ["asr", "llm_first_sentence", "llm_total",
                 "tts_synth", "tts_rs", "tts_total",
                 "user_latency", "reply_latency", "e2e"]
        for key in order:
            if key not in self.data or not self.data[key]:
                continue
            v = np.array(self.data[key])
            print(f"{key:<18}{len(v):>4}  {v.mean():>7.3f}  {v.min():>7.3f}  "
                  f"{v.max():>7.3f}  {np.percentile(v,50):>7.3f}  "
                  f"{np.percentile(v,90):>7.3f}  {np.percentile(v,99):>7.3f}")
        print("=" * 78 + "\n")

stats = TimingStats()

def _sigint(sig, frame):
    global stop_flag
    stop_flag = True
    print("\n[INFO] 退出中...")
signal.signal(signal.SIGINT, _sigint)


# ========== sherpa-onnx ==========
_sherpa_recognizer = None

# ★中文字符判据：ASR 文本整理 / TTS 语言分流 / 字幕判断共用这一份，别再各写一个正则
_CJK_RE = re.compile(r"[\u3400-\u4dbf\u4e00-\u9fff]")


def tidy_asr_text(t):
    """★★2026-12-04 修：原来直接 `.replace(" ", "")` 把所有空格删掉 —— 中文没问题，
    但英文会被粘成 "Iamarobot"，LLM 收到的是不存在的单词，识别质量直接塌掉。
    正确做法：只删【中文侧】的空格，英文词之间的空格必须留。
      · 中↔中、中↔英、英↔中 之间的空格 → 删（中文本来不写空格）
      · 英文↔英文 之间的空格 → 留（这是词边界）
    """
    if not t:
        return ""
    t = t.strip()
    t = re.sub(r"\s+(?=[\u4e00-\u9fff])", "", t)                 # 中文前的空格
    t = re.sub(r"(?<=[\u4e00-\u9fff])\s+", "", t)                # 中文后的空格
    t = re.sub(r"\s+", " ", t)                                   # 其余压成一个
    return t.strip()


# ★★2026-12-23 英文模式支持（用户："只要我说英语，它的回复都是英语的…塑造纯英语环境"）：
#   ASR 本身就认英文（sensevoice lang=auto 实测 lang=en）。这里解决两件事：
#     ① LLM 回复语言 → system prompt 语言条款（说啥答啥），无需模式开关；
#     ② 程序自答的固定话术（报时/报电量/动作确认/拒答）→ say_bi 按输入语言二选一。
_ASCII_RE = re.compile(r"[A-Za-z]")


def is_en(text):
    """输入是不是英文语境：≥2 个 ASCII 字母且字母数 ≥ 汉字数。"""
    t = text or ""
    en = len(_ASCII_RE.findall(t))
    return en >= 2 and en >= len(_CJK_RE.findall(t))


def say_bi(text, zh, en):
    """程序固定话术按用户语言二选一（英文指令 → 英文答复）。"""
    return en if is_en(text) else zh


# 离线 ASR 引擎全局状态（load_offline_recognizer / recognize_offline 使用）
_offline_recognizer = None   # 已加载的 sherpa_onnx OfflineRecognizer 实例
_offline_failed = False      # 加载失败过就不再重试
_offline_kind = None         # 实际加载成功的引擎名
last_asr_lang = None         # 最近一次定稿识别的语言标记（如 <zh>）




def load_offline_recognizer(model_dir=None, engine=None):
    """定稿引擎加载（qwen3 / fire_red / x_asr / zipformer_ctc / zipformer_ctc_small / sensevoice）。
    任何问题都返回 None（★流式回退已移除，main 会直接报错退出；qwen3 缺模型自动回退 x_asr）。"""
    global _offline_recognizer, _offline_failed, _offline_kind
    if _offline_recognizer is not None or _offline_failed:
        return _offline_recognizer
    engine = (engine or ASR_ENGINE).strip().lower()
    if model_dir is None:
        model_dir = OFFLINE_ENGINE_DIRS.get(engine, SENSEVOICE_DIR)
    if engine == "x_asr":
        # ★X-ASR-zh-en（2026-06，zipformer transducer）：三个 onnx 文件，不是 model.int8.onnx
        files = [os.path.join(model_dir, n) for n in (
            "encoder-epoch-99-avg-1.int8.onnx", "decoder-epoch-99-avg-1.onnx",
            "joiner-epoch-99-avg-1.int8.onnx", "tokens.txt")]
    elif engine == "qwen3":
        # ★Qwen3-ASR 0.6B（2026-03，LLM 架构，原生热词走 prompt 没有词表 token 的坑）
        files = [os.path.join(model_dir, n) for n in (
            "conv_frontend.onnx", "encoder.int8.onnx", "decoder.int8.onnx")]
        tok_dir = os.path.join(model_dir, "tokenizer")
        if not os.path.isdir(tok_dir):
            files.append(os.path.join(tok_dir, "tokenizer_config.json"))  # 触发缺失报错
    else:
        model = os.path.join(model_dir, "model.int8.onnx")
        if not os.path.isfile(model):
            model = os.path.join(model_dir, "model.onnx")
        files = [model, os.path.join(model_dir, "tokens.txt")]
    miss = [p for p in files if not os.path.isfile(p)]
    if miss and engine == "qwen3":
        # ★qwen3 缺模型自动回退 x_asr（默认引擎切到 qwen3 后，没下载模型的机器不能开不了机）
        print(f"[ASR ] qwen3 模型不齐 → 自动回退 x_asr（缺: {', '.join(os.path.basename(p) for p in miss)}）")
        return load_offline_recognizer(engine="x_asr")
    if miss:
        _offline_failed = True
        print(f"[ASR ] 没找到定稿模型（{engine}）→ 无法识别（流式回退已移除）")
        for p in miss:
            print(f"[ASR ]   缺: {os.path.abspath(p)}")
        return None
    model, tokens = files[0], files[-1]
    print(f"[INFO] 加载定稿引擎 {engine} ...")
    t0 = time.perf_counter()
    try:
        if engine == "fire_red":
            # ★FireRedASR2 CTC（2026-02）：中英 + 20 多方言，AISHELL-1 CER 0.57% 级别。
            #   注意这个构造器没有 sample_rate 参数（模型固定 16k）。
            _offline_recognizer = sherpa_onnx.OfflineRecognizer.from_fire_red_asr_ctc(
                model=model, tokens=tokens, num_threads=4, provider="cpu", debug=False)
        elif engine == "x_asr":
            # ★X-ASR-zh-en（2026-06）：中英双语 transducer，~176MB，官方横评优于 SenseVoice。
            _offline_recognizer = sherpa_onnx.OfflineRecognizer.from_transducer(
                encoder=files[0], decoder=files[1], joiner=files[2], tokens=tokens,
                num_threads=4, sample_rate=SAMPLE_RATE, feature_dim=80,
                decoding_method="greedy_search", provider="cpu", debug=False)
        elif engine == "qwen3":
            # ★Qwen3-ASR 0.6B（2026-03，LLM 架构）：精度强、**热词原生支持**
            #   （逗号分隔的普通词直接进 prompt，没有 X-ASR 词表 ▁ 前缀那种 OOV 坑）。
            #   实测（2026-12-31，CPU 4 线程）：短句 ~0.5s、16s 音频 3.8s（RTF 0.23）；
            #   热词把「小派」从"小潘"修回来；外语音频上热词可能整串幻觉复制（机器人
            #   中文为主，可接受）。max_new_tokens=256：128 会在 ~15s 长音频上截断。
            #   provider 可用 QWEN3_ASR_PROVIDER 覆盖（装了 onnxruntime-gpu 可设 cuda）。
            _hw = ",".join(dict.fromkeys(
                [*_ASR_FIX_WORDS, *(r for _w, r in _ASR_FIX_PAIRS)]))
            _offline_recognizer = sherpa_onnx.OfflineRecognizer.from_qwen3_asr(
                conv_frontend=files[0], encoder=files[1], decoder=files[2],
                tokenizer=os.path.join(model_dir, "tokenizer"),
                num_threads=4, sample_rate=SAMPLE_RATE,
                decoding_method="greedy_search", max_new_tokens=256,
                provider=os.environ.get("QWEN3_ASR_PROVIDER", "cpu"),
                temperature=1e-6, top_p=0.8, seed=42,
                hotwords=_hw, debug=False)
        elif engine in ("zipformer_ctc", "zipformer_ctc_small"):
            _offline_recognizer = sherpa_onnx.OfflineRecognizer.from_zipformer_ctc(
                model=model, tokens=tokens, num_threads=4, sample_rate=SAMPLE_RATE,
                provider="cpu", debug=False)
        else:  # sensevoice
            # use_itn=True：把"二零二六"规整成 2026，念数字/年份/订单号时体验差别很大
            _offline_recognizer = sherpa_onnx.OfflineRecognizer.from_sense_voice(
                model=model, tokens=tokens, num_threads=4, sample_rate=SAMPLE_RATE,
                use_itn=True, language=SENSEVOICE_LANG, provider="cpu", debug=False)
    except Exception as e:
        _offline_failed = True
        print(f"[ASR ] 定稿模型 {engine} 加载失败({e}) → 无法识别（流式回退已移除）")
        return None
    _offline_kind = engine
    print(f"[INFO] 定稿引擎 {engine} 就绪 {time.perf_counter()-t0:.2f}s（{os.path.basename(model)}）")
    # ★预热：第一次 decode 要付一次线程池/图优化开销（实测冷进程能到 1s，热了只有几十 ms）。
    #   用低幅白噪声而不是数字静音，避免某些版本对"全零输入"走捷径、预热等于没热。
    try:
        rng = np.random.default_rng(0)
        for sec in (1.0, 3.0, 6.0):
            s = _offline_recognizer.create_stream()
            s.accept_waveform(SAMPLE_RATE,
                              (rng.standard_normal(int(SAMPLE_RATE * sec)) * 0.02).astype(np.float32))
            _offline_recognizer.decode_stream(s)
        print(f"[INFO] 定稿引擎预热完成 {time.perf_counter()-t0:.2f}s（含预热）")
    except Exception as e:
        print(f"[INFO] 定稿引擎预热跳过: {e}")
    return _offline_recognizer


def _trim_edges_silence(samples, thr=150.0):
    """裁掉片段首尾的静音再送解码（★2026-12-22 提速）。

    片段天然带着：头部 300ms 前向回溯 + 尾部 500ms 静音垫（TAIL_SILENCE_PKTS），
    还有说话前后的犹豫停顿。定稿模型的推理耗时 ∝ 音频长度，
    这些静音纯粹是在给模型白付算力。50ms 窗扫 rms，两端各裁到有声为止。
    ★输入/输出都是 **int16** 刻度（阈值 150 是 int16 RMS）；归一化 float（÷32768）
      是在 recognize_offline 里裁完之后才做的 —— 第一版就是搞混了这个单位，
      float 域里语音 RMS 只有 0.0x，永远够不到 150，结果每段只留最后 50ms，
      ASR 全部"定稿为空"。"""
    win = SAMPLE_RATE // 20          # 50ms
    n = len(samples)
    # 尾部：从后往前找最后一个有声窗
    i = n - win
    while i > 0:
        seg = samples[i:i + win].astype(np.float32)
        if float(np.sqrt((seg ** 2).mean())) > thr:
            n = i + win
            break
        i -= win
    # 头部：从前往后找第一个有声窗
    i = 0
    while i < n - win:
        seg = samples[i:i + win].astype(np.float32)
        if float(np.sqrt((seg ** 2).mean())) > thr:
            i = max(0, i - win // 3)   # 起音保留 ~17ms，别把第一个辅音裁掉
            break
        i += win
    if n - i < SAMPLE_RATE // 10:      # 裁完不足 100ms（整段都是静音）→ 别裁了，原样送
        return samples
    return samples[i:n]


def recognize_offline(pcm_bytes):
    """整段 16k/int16 PCM → 文本。失败返回空串（调用方保留流式结果）。"""
    global last_asr_lang
    r = load_offline_recognizer()
    if r is None or not pcm_bytes:
        return ""
    try:
        a16 = np.frombuffer(pcm_bytes, dtype=np.int16)
        if a16.size == 0:
            return ""
        a16 = _trim_edges_silence(a16)
        samples = a16.astype(np.float32) / 32768.0
        s = r.create_stream()
        s.accept_waveform(SAMPLE_RATE, samples)
        r.decode_stream(s)
        res = s.result
        last_asr_lang = (getattr(res, "lang", "") or "").strip("<>| ")
        return tidy_asr_text(res.text)
    except Exception as e:
        print(f"[ASR ERROR] 定稿({_offline_kind or ASR_ENGINE}): {e}")
        return ""


def finalize_stream(rec, stream, pcm_bytes=None):
    t0 = time.perf_counter()
    # ★★2026-12-04 双通道定稿 → ★★2026-12-22 单引擎（只有定稿，流式默认不加载）
    #   rec/stream 可能是 None（单引擎模式），此时没有 partial 文本可用；
    #   旧双流式模式（ASR_ENGINE=stream）下它们照旧存在，逻辑不变。
    if pcm_bytes and _offline_recognizer is not None:
        text = ""
        if rec is not None and stream is not None:
            text = tidy_asr_text(rec.get_result(stream))   # 不做 input_finished，拿现有 partial
        t1 = time.perf_counter()
        alt = recognize_offline(pcm_bytes)
        if alt:
            if text:
                print(f"[ASR ] 定稿 {time.perf_counter()-t1:.3f}s lang={last_asr_lang or '?'} "
                      f"| 流式“{text}” → 定稿“{alt}”")
            else:
                print(f"[ASR ] 定稿 {time.perf_counter()-t1:.3f}s lang={last_asr_lang or '?'} "
                      f"| “{alt}”（{_offline_kind or ASR_ENGINE}）")
            text = alt
        else:
            print("[ASR ] 定稿为空 → 按噪声忽略" + (f"（流式“{text}”）" if text else ""))
        return text, time.perf_counter() - t0
    # rec/stream 均为 None（单引擎模式）且定稿失败：返回空（不会走到这里——main 已退出）
    return "", time.perf_counter() - t0


# ========== 唤醒词匹配 ==========
def _wake_match_end(s):
    """在**已归一化成纯汉字**的串上找唤醒词，返回归一化串里的结束下标（-1 = 没喊）。

    ★为什么入参是归一化串而不是原文：见 _WAKE_BARE_RE 上面那段注释 ——
      标点插在叠词中间（"小胖。小胖。"）是现场最主要的漏唤醒原因。
    """
    best = -1
    for p in WAKE_PHRASES:
        idx = s.rfind(p)
        if idx >= 0:
            best = max(best, idx + len(p))
    # ★9.66c 三字名「小绵羊」：只认归一化后打头的匹配（防"像只小绵羊"被拦腰剥掉）；
    #   连喊两遍（"小绵羊小绵羊…"）剥到第二遍结束。
    m = _WAKE_LAMB_RE.match(s)
    if m:
        m2 = _WAKE_LAMB_RE.match(s, m.end())
        best = max(best, (m2 if m2 else m).end())
    # ★同音兜底：任意"小X小X"式叠词都算喊了名字（X 见 _WAKE_SYL）。
    for m in _WAKE_DOUBLE_RE.finditer(s):
        best = max(best, m.end())
    # ★合并式兜底："小胖胖""小派派"（第二个"小"被吞）。
    for m in _WAKE_MERGED_RE.finditer(s):
        best = max(best, m.end())
    # ★整句裸叠字："胖胖""派派"（连"小"一起被吞）。
    m = _WAKE_BARE_RE.match(s)
    if m:
        best = max(best, m.end())
    return best


def find_wake_phrase(text):
    """返回唤醒词在**原文**中的结束位置（用于剥掉"小胖小胖"只留后半句），-1 = 没喊名字。

    ★2026-12-05：先归一化成纯汉字再匹配，命中后用映射表回到原文下标。
      所以"小胖。小胖。今天天气" → 命中，剥完剩"今天天气"（标点也一起 lstrip 掉了）。
    """
    s, pos = _wake_norm(text)
    if not s:
        return -1
    end = _wake_match_end(s)
    if end < 0:
        return -1
    return pos[end - 1] + 1

def strip_wake_phrase(text):
    end = find_wake_phrase(text)
    if end < 0:
        return text, False
    # ★2026-12-04 顺手剥掉唤醒词后面残留的标点/空格：
    #   "小派小派，今天天气怎么样" 直接送 LLM 会带着一个开头的"，"，读出来是个怪停顿。
    rest = text[end:].lstrip("，,。、：:；;！!？?…— \t")
    return rest.strip(), True


# ★★2026-12-05 20:0x：**"只喊了名字"必须由程序应答，不能送 LLM**。
#   现场症状（用户原话："我喊了小派小派 应该直接唤醒 回答 而不需要走LLM，现在还是走了LLM"）：
#       [WAKE] 检测到唤醒词: "小拍小拍" → 定稿 "小派。" → [LLM] 输出14字
#       → [TTS] "哎，我在呢！" "叫我有什么事呀？"
#   根因有两条，缺一条都还会犯：
#     ① `strip_wake_phrase` 认的是**叠两遍**（"小派小派"），而 ASR 定稿只吐出
#        单遍的"小派。" —— 剥不掉，剩下 2 个字正好等于 MIN_ASR_CHARS=2，过了闸。
#     ② 唤醒那一轮复用了**唤醒流**（里面已经吃进"小拍小拍"的历史），所以第一句
#        定稿天生带唤醒词前缀。已在唤醒处改成新建干净流（见主循环）。
_WAKE_ONLY_CHARS = set("小晓筱肖" + _WAKE_SYL)


def is_wake_only(text, max_len=6):
    """整句只由「小/晓/筱/肖 + 派系音节」组成（≤6 字）→ 这只是喊了名字，没有指令。

    ★为什么不做"剥掉所有唤醒词看剩余"：那要处理单遍/半截/错字的各种组合，
      边界很容易漏。这里反过来判——**整句的每一个字都属于那几个字**，
      只要夹了一个别的字（"小派唱首歌"里的"唱"）就返回 False，照常走 LLM。
    """
    s = "".join(_WAKE_HAN_RE.findall(text or ""))
    if not s or len(s) > max_len:
        return False
    return all(ch in _WAKE_ONLY_CHARS for ch in s)



# ========== 语音动作：说"站起来" → 机器人自己起立（2026-12-04）==========
#   链路：PC 发 UDP "CMDact3" → 固件 asrTaskRx 认出 CMD 前缀 → execCommand("act3")
#         → 和点按钮/串口【完全同一条路】，actGate 的准入锁照样生效。
#   两条触发路径，各有各的道理：
#   ① 关键词直通：命中就发，不等 LLM。★这是唯一"一句话能改变物理状态"的入口，
#      可靠性优先于文采，所以不交给模型猜。
#   ② 模型兜底：模型在回答开头写 [ACT:standup]，把它那句说完【再】发。
#      为什么路径②要后发：act3 一开，固件立刻把 asrWant 置 0 并回收 I2S（怕抢平衡算力），
#      说话的通道当场就断了 —— 所以只能"先说完再动"。路径①干脆不说话。
#   ★"站起"单独一个词不能收：它会把"我站不起来""它站不起来"也命中 ——
#     用户是在抱怨，结果机器人反而去尝试起身。宁可少收，不收错。
# ★★2026-12-23 英文版（"全部中文语音命令都支持英语命令"）




# ★表情命令的应答话术（set_face 工具用；短且确定，模型不替程序报结果）。
FACE_REPLY = {
    0: "好，我闭上眼。",
    1: "好，表情恢复正常了。",
    2: "行，我严肃一点。",
    3: "好嘞，笑一个。",
    4: "哇，那我惊讶一下。",
    5: "嗯，我陪着你。",
    6: "哎呀，有点晕。",
}


def send_esp_cmd(tx_sock, cmd, repeat=3):
    """给 ESP32 下发一条命令（CMD 前缀，和音频包用长度区分）。

    ★★2026-12-22 默认连发 3 次（间隔 60ms）：实测"坐下"网关这边已下发、
      机器人串口却连 "CMD from PC" 都没打 —— 音频流 50 包/s 持续占着 UDP 链路，
      偶发的短命令帧会被挤丢。动作类命令都是幂等的（重复一次会被固件 gate/skip
      挡掉，无副作用），重发是纯赚。
    ★固件侧对 500ms 内的重复命令做了去重，不会重复执行。
    ★增量命令（sgo=/sgt=，每次调用都叠加）必须传 repeat=1，否则一次降 3° 变 9°。
    失败只记日志，不抛。"""
    ok = 0
    for i in range(max(1, repeat)):
        try:
            tx_sock.sendto(b"CMD" + cmd.encode("utf-8"), (ESP32_IP, ESP32_PORT))
            ok += 1
        except OSError as e:
            print(f"[ACT ] 下发 {cmd} 失败: {e}")
            return False
        if i < repeat - 1:
            time.sleep(0.06)
    print(f"[ACT ] → {cmd} 已下发×{ok}（结果看机器人串口：被拒会打印 act gate 原因）")
    return ok > 0


# ========== ★语音动作指令层（2026-12-21，用户点题 8 个指令）==========
# 用户口径：
#   · 指令直接执行不走 LLM；动作过程中不收语音，动作结束才恢复；
#   · "往前走50厘米"这类带数字的用正则解析 —— 比 LLM 抽数字可靠且零延迟。
# ★busy 门：行程/表演期间丢弃一切语音（唤醒也只回"稍等"），时长按各动作估。
_VC = {"until": 0.0, "label": ""}
# ★★2026-12-22 固件完成事件（EVT:GO / EVT:TURN）：多步序列不再按估算时长死等 ——
#   go/turn 走完时固件回一包事件，编排线程收到立刻接下一棒（实测滑冰曾空等 10 来秒）。
_VC_EVT = {"go": threading.Event(), "turn": threading.Event(), "act": threading.Event()}
_VC_JUMP_SAY = ("尴尬了，我好像跳不起来，"
                "你就不能给我换个更有劲的舵机么，难道你是缺钱了？")   # ★"劲儿"→"劲"：MeloTTS 读不了儿化音（2026-12-21）


def _vc_busy_left():
    return _VC["until"] - time.perf_counter()


def _vc_set_busy(sec, label):
    _VC["until"] = time.perf_counter() + sec
    _VC["label"] = label


def _vc_routine(steps, total, label, tx_sock):
    """顺序下发一串固件命令（滑冰表演等）。★独立线程编排，绝不阻塞主接收循环。
    steps: [(cmd, evt名或None, 超时s)] —— 有 evt 名的步骤【等固件 EVT 事件】接棒
    （clear→下发→wait；先 clear 后发，防止固件完成太快的事件被错过），超时兜底继续。"""
    def worker():
        try:
            for cmd, evt, tmo in steps:
                ev = _VC_EVT.get(evt) if evt else None
                if ev:
                    ev.clear()
                send_esp_cmd(tx_sock, cmd)
                if ev:
                    if not ev.wait(tmo):
                        print(f"[VC ] {label}：等 {cmd} 完成超时({tmo:.0f}s)→继续"
                              f" ★若每步都超时：固件是旧版（没有 EVT 回包），请重烧")
                else:
                    time.sleep(tmo)
            print(f"[VC ] {label} 完成")
            _vc_clear()
        except Exception as e:
            print(f"[VC ] {label} 线程异常: {e}")
    threading.Thread(target=worker, daemon=True).start()
    _vc_set_busy(total, label)


def _vc_clear():
    _VC["until"] = 0.0
    _VC["label"] = ""


def _vc_arm_evt(evt_name, cmd, tmo, label, tx_sock):
    """★2026-12-22 单步 go/turn 也用固件 EVT 事件解锁：动作一完成立刻恢复收音。
    为什么：busy 之前按估算时长压死（转90°估 7.5s、实际 ~3s），动作早做完
    还锁着 → 用户连发的下一条指令被"忙"丢弃。先 clear 事件再下发，防止
    固件完成太快的事件被错过；超时兜底照常解锁。"""
    ev = _VC_EVT[evt_name]
    ev.clear()
    send_esp_cmd(tx_sock, cmd)

    def waiter():
        try:
            if ev.wait(tmo):
                print(f"[VC ] {label} 完成（EVT）→ 解锁")
            else:
                # ★超时兜底最常见的原因：板上固件还是旧版（EVT:GO/EVT:TURN/EVT:ACT
                #   都是新固件才回）。判据：机器人串口里应该有 ">> go: cmd X / Y cm"
                #   的 1Hz 打印；没有 = 固件根本不认 go=/turn= 这条命令。
                print(f"[VC ] {label} 等完成超时({tmo:.0f}s)→兜底解锁"
                      f" ★若机器人根本没动：固件是旧版，请重烧（串口应有 go: cmd X/Y 打印）")
            _vc_clear()
        except Exception as e:
            print(f"[VC ] {label} waiter 异常: {e}")
            _vc_clear()

    threading.Thread(target=waiter, daemon=True).start()


def _gen_music_pcm(seconds=13.0):
    """130 BPM 卡点舞曲 v2（2026-12-22 用户："现在就是一个从1-7的过程，至少有个旋律"）。
    真旋律：A 小调五声 16 步主题（AB 各 8 步）× 4 遍，底下走 Am-F-C-G 经典进行的
    四分根音低音 + 反拍沙锤 + 每拍底鼓。全部 numpy 合成，总幅 0.85 封顶。"""
    sr = SAMPLE_RATE
    n = int(sr * seconds)
    bpm = 130.0
    e8 = 60.0 / bpm / 2.0                      # 一个八分音符（s）
    FR = {"A2": 110.0, "C3": 130.81, "D3": 146.83, "E3": 164.81, "F2": 87.31, "G2": 98.0,
          "G4": 392.0, "A4": 440.0, "C5": 523.25, "D5": 587.33, "E5": 659.25,
          "G5": 783.99, "A5": 880.0}
    # 16 步主题（None = 休止）：A 句上行回落，B 句冲高再收 —— 听感是"有调子的"
    PHRASE = ["A4", "C5", "D5", "E5", "G5", "E5", "D5", "C5",
              "E5", "G5", "A5", "G5", "E5", "D5", "C5", None]
    # 每小节（4 拍）低音根音：Am F C G
    BASS_BAR = ["A2", "F2", "C3", "G2"]

    def _tone(dst, t0, dur, f, amp, decay, harm=0.0):
        s0 = int(t0 * sr)
        s1 = min(n, int((t0 + dur) * sr))
        if s1 <= s0:
            return
        seg = np.arange(s1 - s0, dtype=np.float32) / sr
        w = amp * np.exp(-seg * decay) * (np.sin(2 * np.pi * f * seg) + harm * np.sin(4 * np.pi * f * seg))
        dst[s0:s1] += w

    mel = np.zeros(n, dtype=np.float32)
    bass = np.zeros(n, dtype=np.float32)
    drum = np.zeros(n, dtype=np.float32)
    # 旋律：八分音符步进，4 遍主题（4×16 步 = 32 拍 ≈ 14.8s > seconds，超出截断）
    for i in range(int(seconds / e8) + 2):
        note = PHRASE[i % 16]
        if note:
            _tone(mel, i * e8, e8 * 0.92, FR[note], 0.22, 5.5, harm=0.35)
    # 低音：每拍一个根音脉冲
    tb, bar = 0.0, 0
    while tb < seconds:
        _tone(bass, tb, e8 * 2.0, FR[BASS_BAR[bar % 4]], 0.30, 8.0)
        tb += e8 * 2.0
        bar += 1
    # 鼓：每拍底鼓 + 反拍沙锤
    tb = 0.0
    while tb < seconds:
        s0 = int(tb * sr)
        L = min(n - s0, int(0.10 * sr))
        if L > 0:
            seg = np.arange(L, dtype=np.float32) / sr
            f = 130.0 * np.exp(-seg * 22.0) + 45.0
            drum[s0:s0 + L] += 0.30 * np.exp(-seg * 16.0) * np.sin(2 * np.pi * f * seg)
        tb += e8 * 2.0                      # 每拍
        s0 = int((tb) * sr)                 # 反拍沙锤
        L = min(n - s0, int(0.04 * sr))
        if L > 0:
            seg = np.arange(L, dtype=np.float32) / sr
            rng = np.random.default_rng(int(tb * 1000) & 0x7FFFFFFF)
            drum[s0:s0 + L] += 0.07 * np.exp(-seg * 90.0) * rng.standard_normal(L, dtype=np.float32)
        tb += e8 * 2.0
    mix = (mel + bass + drum) * 0.72
    return (np.clip(mix, -1.0, 1.0) * 24000).astype(np.int16).tobytes()




# ========== DeepSeek 流式生成器 ==========
SENTENCE_END_CHARS = set("。！？；!?;\n")
SOFT_CUT_CHARS = set("，、：,:")
# ★2026-12-22：首段软切最短字数 8→5（用户现场："以前 1s 多就回复，现在慢了"）。
#   实测日志：LLM 首句"我会走会站，还能用两块小屏幕似的眼睛做表情，"
#   —— 第一个逗号在 5 字处，8 字阈值够不着 → 一直攒到 20 字才切 → TTS 合成 0.7s
#   全堵在首音前面。降到 5 后首句 6 字（~0.25s 合成）就出声，首音提前 ~0.45s。
#   ★只影响第一段（allow_soft 仅在首段为 True），后续整句照常硬切，不会碎。
FIRST_CHUNK_MIN_CHARS = 5

_llm_client = None

def get_llm_client():
    global _llm_client
    if _llm_client is None:
        # ★★2026-12-04：超时与重试都在【客户端】上设，不要在 create() 里塞 max_retries
        #   （那不是 create 的参数，会 TypeError，见调用处注释）。
        #   · timeout=20：不设的话 SDK 默认 600s —— 云端一卡，一轮回复能"合法地"占住 busy 十分钟。
        #   · max_retries=0：失败就快速失败，交给上层回一句"我没听清"，别让用户干等三倍时间。
        #   ★★2026-12-05 现场：线程栈卡在 `socket.create_connection`（建连/DNS 阶段）。
        #     只给一个 float timeout 时，httpx 的 20s 是"每一项都 20s"，光是建连就能吃掉
        #     一整个看门狗周期 —— 那 30 秒里麦克风数据全被丢（busy），表现就是"喊它没反应"。
        #     现在把 **connect 单独压到 5s**：连不上就 5 秒内失败，赶紧把话权还给耳朵。
        _llm_timeout = httpx.Timeout(20.0, connect=5.0, pool=5.0)
        _llm_client = OpenAI(base_url=LLM_BASE_URL, api_key=DEEPSEEK_API_KEY,
                             timeout=_llm_timeout, max_retries=0)
    return _llm_client

def find_cut_position(text, allow_soft):
    n = len(text)
    for i, ch in enumerate(text):
        if ch in SENTENCE_END_CHARS:
            return i
        # ★★2026-12-04 新增：英文句号。原来切句字符集里只有中文标点和 ! ? ;，
        #   英文回复里的 "." 完全不算句末 → 整段英文攒到最后一次性合成，
        #   首音延迟大、而且长文本 Matcha 的语调会发飘。
        #   判据要严，否则 3.14 / v1.2 会被从中间劈开：
        #     · 前一个字符是字母（排除 "3."）
        #     · 后面紧跟空格且再后面是字母/引号，或者已经到了缓冲区结尾
        if ch == ".":
            prev_ok = i > 0 and (text[i-1].isalpha() or text[i-1] in "\"')]")
            nxt = text[i+1] if i + 1 < n else ""
            at_end = (i + 1 >= n)
            tail_ok = bool(nxt == " " and (i + 2 >= n or text[i+2].isalpha() or text[i+2] in "\"'(["))
            if prev_ok and (at_end or tail_ok):
                return i
        if allow_soft and ch in SOFT_CUT_CHARS and i + 1 >= FIRST_CHUNK_MIN_CHARS:
            # ★2026-12-04 英文的逗号/冒号不当软切点：切成 "I'm Xiaopai," / "a little robot…"
            #   两段，中间还要塞 40ms 静音，听感是一句话被硬掰成两截。
            #   英文只用句末标点切（. ! ?），中文照旧用逗号抢首音。
            if ch in ",:" and not _CJK_RE.search(text):
                continue
            return i
    return None

def trim_history():
    """只留 system + 最近一段对话（轮数闸门 + 字数闸门，见上面 HISTORY_MAX_* 的注释）。

    ★★2026-12-04 修：原来只在 append(user) 之后裁一次，等助手那句再 append 完就变成
      1 + keep + 2 条，稳态永远比设定多一条。现在用户/助手各追加完都裁一次。
      ★用切片 del 原地改，不要重新赋值 —— 别处可能还引用着这个列表。

    ★★字数闸门为什么要成对丢（`del [1:3]`）：历史是 user/assistant 交替的，
      一次只删一条会让角色错位（出现连续两条 user），有的服务端会直接 400。
      成对删 → 永远保持交替。
    """
    keep = HISTORY_MAX_TURNS * 2
    if len(conversation_history) > 1 + keep:
        del conversation_history[1:len(conversation_history) - keep]
    # 字数预算：超了从**最老的一轮**开始丢（丢到只剩最后一轮为止，至少留 1 轮上下文）
    while len(conversation_history) > 3:
        used = sum(len(m["content"]) for m in conversation_history[1:])
        if used <= HISTORY_MAX_CHARS:
            break
        del conversation_history[1:3]
    # 保险：首条非 system 必须是 user —— 成对删理论上不会错位，
    # 但万一某轮助手那句没 append 成功（异常/超时），这里兜一下，别让服务端 400。
    if len(conversation_history) > 1 and conversation_history[1]["role"] != "user":
        del conversation_history[1]


# ★2026-12-23 记忆 v2 的流式标签摘除器：<MEM>…</MEM>/<MEMDEL>…</MEMDEL>/<MEMCLEAR>
#   可能被分句切开（"…另起一行"的标签恰好跨在两个句子的切点上），
#   用"扣尾"状态机：遇到未闭合的 <MEM 开头就把尾巴扣住，等后续内容拼上再摘。
_MEM_TAG_DONE_RE = re.compile(r"<MEMCLEAR>|<MEM>(.*?)</MEM>|<MEMDEL>(.*?)</MEMDEL>", re.S)


class _MemTagStrainer:
    def __init__(self):
        self.tail = ""
        self.items = []       # <MEM> 内容
        self.dels = []        # <MEMDEL> 关键词
        self.clear = False    # 出现过 <MEMCLEAR>

    def feed(self, s, final=False):
        s = self.tail + s
        self.tail = ""

        def _grab(m):
            if m.group(0) == "<MEMCLEAR>":
                self.clear = True
            elif m.group(1) is not None:
                self.items.append(m.group(1).strip())
            else:
                self.dels.append((m.group(2) or "").strip())
            return ""

        s = _MEM_TAG_DONE_RE.sub(_grab, s)
        if final:
            i = s.find("<MEM")
            if i >= 0:
                print("[LLM ] ★记忆标签未闭合（流被截断）→ 丢弃尾巴，不入库")
                s = s[:i]
            return s
        # 未闭合标签：扣住，不朗读半截标记
        i = s.find("<MEM")
        if i >= 0:
            self.tail = s[i:]
            s = s[:i]
        return s


# ★★9.66b 伪工具调用兜底：模型偶尔不走 tool_calls、把动作写成正文（实机实测：
#   『（go cm=30）』被 TTS 念出来、机器人不动；下一轮它又从历史里照抄自己，死循环）。
#   抓「（工具名 key=值 …）」/「[工具名 …]」两种写法 → 转成真工具执行，正文里抠掉不念。
_PSEUDO_TOOL_RE = re.compile(
    r"[（\[]\s*(go|turn|lie_down|stand_up|celebrate|jump|dance|skate_show|act_sad|act_happy"
    r"|set_face|set_pack|set_height|set_voice|battery|time_now|ruler|level|level_zero"
    r"|level_cal|exit_view|hourglass|judge_start|judge_spin"
    r"|judge_pick|judge_next|judge_foul|stop_games|no_reply)"
    r"\s*((?:\w+\s*=\s*[^\s，,）\]]+\s*)*)[）\]]")
_PSEUDO_ARG_RE = re.compile(r"(\w+)\s*=\s*([^\s，,）\]]+)")


def _pseudo_tool_parse(text):
    """返回 ([(工具名, args字典)…], 抠掉伪调用后的正文)。"""
    calls = []

    def _grab(m):
        args = dict(_PSEUDO_ARG_RE.findall(m.group(2) or ""))
        calls.append((m.group(1), args))
        return ""

    cleaned = _PSEUDO_TOOL_RE.sub(_grab, text or "")
    return calls, cleaned


def call_llm_stream(user_text, extra_system=None, max_tokens=150):
    global conversation_history, _TOOL_PENDING, _TOOLS_OK
    _voice_activity()             # ★9.65d 告诉预载线程"真人在用"，让它让路
    _TOOL_PENDING = []            # 每句都从"没有工具调用"开始，别把上一句的漏过来
    # ★记忆 v2：每次调用都刷新 system prompt（长期记忆清单 + 机器人状态 + 事件备忘跟着变）
    conversation_history[0]["content"] = (_SYS_PROMPT_HEAD + _SYS_PROMPT_LANG
                                          + memstore.prompt_block() + _state_block())
    conversation_history.append({"role": "user", "content": user_text})
    trim_history()

    t0 = time.perf_counter()
    try:
        client = get_llm_client()
        # ★extra_system = 本次调用的附加 system（如搜索资料）——只进本次请求，不进历史。
        messages = list(conversation_history)
        if extra_system:
            messages.append({"role": "system", "content": extra_system})
        kw = dict(model=LLM_MODEL, messages=messages, temperature=0.7,
                  max_tokens=max_tokens, reasoning_effort="none", stream=True, timeout=20)
        if _TOOLS_OK:
            kw["tools"] = _TOOLS_SPEC       # ★9.63：意图全部交给模型 tool use
        try:
            resp = client.chat.completions.create(**kw)
        except Exception as e:
            # ★降级：接口不认 tools 参数（旧模型/旧网关）→ 摘掉工具重试一次。
            #   ★9.66b 收紧：以前条件是 "tool" in msg OR "400" in msg —— 任何一次
            #   无关的 400（比如 max_tokens/消息格式）都会把 tools **永久**关掉，
            #   之后所有动作指令模型没有工具可用，只能把『（go cm=30）』当正文念出来
            #   （业主实机实测 2026-12-31）。现在只在错误信息明确指向 tools 参数时才降级。
            _em = str(e).lower()
            if _TOOLS_OK and ("tool" in _em and ("400" in _em or "invalid" in _em
                                                 or "unknown" in _em or "not support" in _em)):
                _TOOLS_OK = False
                print(f"[LLM ] ★接口不接受 tools → 降级纯聊天（{e}）")
                kw.pop("tools", None)
                resp = client.chat.completions.create(**kw)
            else:
                raise
        buffer = ""
        full_reply = ""
        last_t = None
        max_gap = 0.0
        reasoning_chars = 0
        first_yielded = False
        _abort0 = REPLY_ABORT     # ★记下"我是第几轮"，看门狗强杀后号会变
        _strainer = _MemTagStrainer()   # ★记忆标签摘除（跨句安全）
        _tc_acc = []              # ★工具调用累积（流式分片按 index 拼）
        for chunk in resp:
            # 这一轮已经被看门狗作废（LLM 卡太久）→ 立刻退出，别念过期的答案。
            if REPLY_ABORT != _abort0:
                print("[LLM] ★本轮已被看门狗作废（卡太久），放弃这次回复")
                return
            if not chunk.choices:
                continue
            d = chunk.choices[0].delta
            rc = getattr(d, "reasoning_content", None)
            if rc:
                reasoning_chars += len(rc)
            # ★9.63 工具调用分片累积（content 可与 tool_calls 并存：先说后做）
            tcs = getattr(d, "tool_calls", None)
            if tcs:
                for tc in tcs:
                    idx = tc.index if getattr(tc, "index", None) is not None else 0
                    while len(_tc_acc) <= idx:
                        _tc_acc.append({"name": "", "args": ""})
                    fn = getattr(tc, "function", None)
                    if fn is not None:
                        if fn.name:
                            _tc_acc[idx]["name"] = fn.name
                        if fn.arguments:
                            _tc_acc[idx]["args"] += fn.arguments
            delta = d.content
            if not delta:
                continue
            now_t = time.perf_counter()
            if last_t is not None:
                max_gap = max(max_gap, now_t - last_t)
            last_t = now_t
            buffer += delta
            full_reply += delta
            while True:
                # Qwen 模式禁用逗号软切：一句话被逗号切成两段会各生成一段语气 → 前后不一致。
                cut = find_cut_position(buffer, allow_soft=(not first_yielded) and not _QWEN_OK)
                if cut is None:
                    break
                sentence = buffer[:cut+1].strip()
                buffer = buffer[cut+1:]
                if sentence:
                    sentence = _strainer.feed(sentence)   # ★摘 <MEM> 标签（含跨句扣尾）
                # ★9.66b 整句就是个伪工具调用（『（go cm=30）』）→ 不念出口
                if sentence and _PSEUDO_TOOL_RE.fullmatch(
                        sentence.strip().rstrip("。．.!！?？；;，, ")):
                    sentence = ""
                if sentence:
                    first_yielded = True
                    yield sentence, time.perf_counter() - t0
        if buffer.strip():
            _tail = _strainer.feed(buffer.strip(), final=True)
            # ★9.66c 尾句同样过伪调用过滤——『（topwar_start）』就是从这儿
            #   （末尾无标点、不进 find_cut_position 切句）溜出去念出来的。
            if _tail and _PSEUDO_TOOL_RE.fullmatch(
                    _tail.strip().rstrip("。．.!！?？；;，, ")):
                _tail = ""
            if _tail:
                yield _tail, time.perf_counter() - t0
        t_end = time.perf_counter()
        print(f"[LLM ] 流结束: 输出{len(full_reply)}字 最长chunk间隔={max_gap:.2f}s 思考{reasoning_chars}字"
              f"{'' if _TOOLS_OK else '  ★tools=OFF（本轮请求没带工具，动作指令走伪调用兜底）'}")
        # ★9.63 工具调用落地：交给主流程执行（程序播固定应答，模型不替程序报结果）
        if _tc_acc:
            for c in _tc_acc:
                try:
                    args = json.loads(c["args"]) if c["args"].strip() else {}
                except Exception:
                    args = {}
                if not isinstance(args, dict):
                    args = {}
                _TOOL_PENDING.append((c["name"], args))
            print(f"[LLM ] ★工具调用: {[n for n, _ in _TOOL_PENDING]}")
        # ★2026-12-23 记忆标签落地：full_reply 里的标签摘干净再进历史；
        #   摘出的内容入库/删除（只在这一轮真正完成时做 —— 看门狗作废的轮次
        #   在上面早已 return，走不到这里）。
        if _strainer.items or _strainer.dels or _strainer.clear:
            memstore.apply(_strainer.items, _strainer.clear)
            for _kw in _strainer.dels:
                _n = memstore.remove_like(_kw)
                print(f"[MEM ] LLM 删除含「{_kw}」的记录 → 移除 {_n} 条")
            if _strainer.dels or _strainer.clear:
                print(f"[MEM ] 记忆现状 {len(memstore.all_items())}/{memstore.MAX_ITEMS} 条")
        _m_clean = _MEM_TAG_DONE_RE.sub("", full_reply)
        _i = _m_clean.find("<MEM")
        if _i >= 0:
            _m_clean = _m_clean[:_i]
        # ★9.66b 伪工具调用兜底落地：从正文里抠出『（go cm=30）』这类写法转真工具；
        #   抠干净后再进历史 —— 不然下一轮模型照抄自己的正文，死循环。
        _pseudo_calls, _m_clean = _pseudo_tool_parse(_m_clean)
        if _pseudo_calls:
            _TOOL_PENDING.extend(_pseudo_calls)
            print(f"[LLM ] ★伪工具调用文本 → 转真工具执行: {[n for n, _ in _pseudo_calls]}")
        # ★9.63 工具轮：历史由 _handle_tool_pending 记"assistant 应答摘要"，这里不重复记
        if not _tc_acc and not _TOOL_PENDING:   # ★9.66b 伪调用也算工具轮，历史由 _handle_tool_pending 记
            conversation_history.append({"role": "assistant", "content": _m_clean.strip()})
        trim_history()
        yield None, t_end - t0
    except Exception as e:
        print(f"[LLM ERROR] {e}")
        yield "抱歉，我现在无法回答。", time.perf_counter() - t0
        yield None, time.perf_counter() - t0


# ========== sherpa-onnx Matcha TTS（中文 + 可选英文，双引擎） ==========
#   ★★2026-12-03 能力边界：zh-baker 的 tokens.txt 里 2060 个输出单元全是拼音音节+声调，
#   外加空格/下划线/标点 9 个 —— 模型物理上没有英文音素，英文只能靠 phone.fst 逐字母
#   映射成中文拼音（"hello" 念成"诶吃-伊-艾勒-艾勒-欧"），听感等于废掉。
#   所以英文必须【另挂一个英文模型】：默认目录 matcha-icefall-en_US-ljspeech。
#   ★目录不存在时静默退回"全中文"，原功能不受任何影响。
_tts_engines = {}          # {"zh": OfflineTts, "en": OfflineTts 或 None}


def _find_file(d, names, pattern=None):
    """找文件：先按已知文件名，再按正则兜底（不同模型的命名不完全一致）。"""
    for n in names:
        p = os.path.join(d, n)
        if os.path.isfile(p):
            return p
    if pattern and os.path.isdir(d):
        try:
            for f in sorted(os.listdir(d)):
                if re.search(pattern, f, re.I):
                    return os.path.join(d, f)
        except OSError:
            pass
    return None


def _build_matcha_engine(d, tag, with_phone_fst):
    """按目录自动组装一个 Matcha 引擎。文件不齐返回 None —— 绝不抛异常拖垮整个网关。"""
    if not os.path.isdir(d):
        return None
    aco = _find_file(d, ["model-steps-3.onnx"], r"^model.*\.onnx$")
    voc = _find_file(d, ["vocos-22khz-univ.onnx", "hifigan_v2.onnx"], r"hifigan|vocos")
    tok = _find_file(d, ["tokens.txt"])
    lex = _find_file(d, ["lexicon.txt"])
    miss = [k for k, v in (("声学模型", aco), ("声码器", voc), ("tokens", tok),
                           ("lexicon", lex)) if not v]
    if miss:
        print(f"[TTS ERROR] {d} 缺少: {','.join(miss)}")
        return None

    kw = dict(acoustic_model=aco, vocoder=voc, lexicon=lex, tokens=tok,
              noise_scale=0.667, length_scale=1.0)
    ddir = os.path.join(d, "dict")
    if os.path.isdir(ddir) and os.environ.get("TTS_DICT", "1") != "0":
        kw["dict_dir"] = ddir       # ★中文分词用：不给会退化成逐字念，语调很碎
        #   万一某版 sherpa-onnx 认了这个参数却在合成时出错，用 TTS_DICT=0 关掉即可

    cand = []
    if with_phone_fst:              # phone.fst = 字母→拼音，只对中文模型有意义
        cand.append(os.path.join(d, "phone.fst"))
    cand += [os.path.join(d, n) for n in ("date.fst", "number.fst")]
    fsts = [p for p in cand if os.path.isfile(p)]

    print(f"[TTS ] 加载{tag}模型: {os.path.basename(os.path.abspath(d))}")
    for attempt in (0, 1):
        k = dict(kw)
        if attempt:
            k.pop("dict_dir", None)  # 老版本 sherpa-onnx 没这个参数 → 去掉重试
        try:
            cfg = sherpa_onnx.OfflineTtsConfig(
                model=sherpa_onnx.OfflineTtsModelConfig(
                    matcha=sherpa_onnx.OfflineTtsMatchaModelConfig(**k),
                    num_threads=8, debug=False, provider="cpu"),
                rule_fsts=",".join(fsts) if fsts else "",
                max_num_sentences=1,
            )
            eng = sherpa_onnx.OfflineTts(cfg)
            print(f"[TTS ] {tag}就绪, 采样率={eng.sample_rate}")
            return eng
        except TypeError as e:
            if attempt:
                print(f"[TTS ERROR] {tag}模型配置不被支持: {e}")
                return None
        except Exception as e:
            print(f"[TTS ERROR] {tag}模型加载失败: {e}")
            return None
    return None


def _build_kokoro_engine(d):
    """按目录组装 Kokoro 多语种引擎（文件不齐返回 None → 退回 Matcha，绝不拖垮网关）。
    ★Kokoro 中英文都能念：加载成功后 zh/en 共用这一个引擎，英文不再需要单独模型。"""
    global _KOKORO_OK
    if not os.path.isdir(d):
        return None
    mdl = _find_file(d, ["model.onnx"], r"^model.*\.onnx$")
    voc = _find_file(d, ["voices.bin"])
    tok = _find_file(d, ["tokens.txt"])
    ddir = os.path.join(d, "espeak-ng-data")
    if not (mdl and voc and tok and os.path.isdir(ddir)):
        return None                                  # 不是 Kokoro 目录 → 走 Matcha
    fsts = []
    try:
        for f in sorted(os.listdir(d)):
            if f.endswith(".fst"):
                fsts.append(os.path.join(d, f))
    except OSError:
        pass
    # ★中文分词词典（可选）：目录里有 jieba 词典就带上，断句/数字读法更准；没有也不影响。
    jdict = _find_file(d, ["jieba.dict.utf8"], r"jieba")
    if not jdict:
        sub = os.path.join(d, "dict")
        if os.path.isdir(sub):
            jdict = _find_file(sub, ["jieba.dict.utf8"], r"jieba")
    # ★lexicon（中文必需）：官方包里有 lexicon-zh.txt / lexicon-us-en.txt ——
    #   不给 lexicon 的话中文音素化会退化/失败，这里自动把目录下所有 lexicon-*.txt 逗号拼接。
    lexs = []
    try:
        for f in sorted(os.listdir(d)):
            if f.startswith("lexicon") and f.endswith(".txt"):
                lexs.append(os.path.join(d, f))
    except OSError:
        pass
    print(f"[TTS ] 加载 Kokoro 多语种模型: {os.path.basename(os.path.abspath(d))}  sid={KOKORO_SID}"
          + (f"  lexicon×{len(lexs)}" if lexs else "  ★没找到 lexicon-*.txt，中文可能发不出！"))
    for attempt in (0, 1):
        try:
            kk = dict(model=mdl, voices=voc, tokens=tok, data_dir=ddir)
            if lexs:
                kk["lexicon"] = ",".join(lexs)
            if jdict and not attempt:
                kk["dict_dir"] = jdict
            cfg = sherpa_onnx.OfflineTtsConfig(
                model=sherpa_onnx.OfflineTtsModelConfig(
                    kokoro=sherpa_onnx.OfflineTtsKokoroModelConfig(**kk),
                    num_threads=8, debug=False, provider="cpu"),
                rule_fsts=",".join(fsts) if fsts else "",
                max_num_sentences=1,
            )
            eng = sherpa_onnx.OfflineTts(cfg)
            _KOKORO_OK = True
            print(f"[TTS ] Kokoro 就绪, 采样率={eng.sample_rate}  sid={KOKORO_SID}  speed={KOKORO_SPEED}"
                  f"（换音色设环境变量 TTS_SID，换语速设 TTS_SPEED）")
            return eng
        except TypeError as e:
            if attempt:
                print(f"[TTS ERROR] Kokoro 配置不被当前 sherpa-onnx 支持: {e}")
                return None
            # 老版本不认 dict_dir → 去掉重试一次
        except Exception as e:
            print(f"[TTS ERROR] Kokoro 加载失败（将退回 Matcha）: {e}")
            return None
    return None


def _build_melo_engine(d):
    """★2026-12-21（三）新增：MeloTTS 中英混读引擎（本地，快）。
    用户口径："Kokoro 太慢（实测 RTF≈0.87）、音色也不满意；快就要本地"。
    MeloTTS（vits-melo-tts-zh_en）RTF≈0.2、中英文都能念、女声比 Matcha 自然。
    ★下载（sherpa-onnx 官方 tts-models，解压到 asr_test/ 即自动生效）：
      https://github.com/k2-fsa/sherpa-onnx/releases/download/tts-models/vits-melo-tts-zh_en.tar.bz2
    目录不齐返回 None，绝不拖垮网关。"""
    if not os.path.isdir(d):
        return None
    # ★2026-12-21 二次修正：matcha zh-baker 目录与 melo 高度相似——它也有 dict/jieba、
    #   lexicon.txt、tokens.txt，且 model-steps-3.onnx 会被 "^model.*\.onnx$" 正则误配。
    #   原检查三项全撞 → 把 Matcha 的流匹配模型当 VITS 加载 → sherpa 原生层
    #   "'comment' does not exist in the metadata" 直接 exit(-1) 杀掉整个网关
    #   （Python 的 try/except 拦不住 C++ 的 exit）。防法：
    #   ① 只认精确文件名 model.onnx / model.int8.onnx（不给正则兜底）；
    #   ② matcha 独有的声码器（vocos/hifigan/vocoder）出现即判定"不是 Melo"。
    mdl = _find_file(d, ["model.onnx", "model.int8.onnx"])
    tok = _find_file(d, ["tokens.txt"])
    lex = _find_file(d, ["lexicon.txt"])
    sub = os.path.join(d, "dict")
    jdict = _find_file(sub, ["jieba.dict.utf8"], r"jieba") or \
            _find_file(d, ["jieba.dict.utf8"], r"jieba")
    has_vocoder = _find_file(d, ["vocos.onnx", "hifigan.onnx"], r"(vocos|vocoder|hifigan)")
    if not (mdl and tok and lex and jdict) or has_vocoder:
        return None                                  # 不是 Melo 目录 → 试下一个
    kw = dict(model=mdl, lexicon=lex, tokens=tok, dict_dir=os.path.dirname(jdict))
    print(f"[TTS ] 加载 MeloTTS 中英模型: {os.path.basename(os.path.abspath(d))}")
    for attempt in (0, 1):
        k = dict(kw)
        if attempt:
            k.pop("dict_dir", None)                  # 老版本 sherpa-onnx 没这个参数 → 去掉重试
        try:
            cfg = sherpa_onnx.OfflineTtsConfig(
                model=sherpa_onnx.OfflineTtsModelConfig(
                    vits=sherpa_onnx.OfflineTtsVitsModelConfig(**k),
                    num_threads=8, debug=False, provider="cpu"),
                max_num_sentences=1)
            eng = sherpa_onnx.OfflineTts(cfg)
            global _MELO_OK
            _MELO_OK = True
            print(f"[TTS ] MeloTTS 就绪, 采样率={eng.sample_rate}（中英混读；"
                  f"语速设环境变量 TTS_SPEED，换引擎设 TTS_ENGINE=melo|kokoro|matcha）")
            return eng
        except TypeError as e:
            if attempt:
                print(f"[TTS ERROR] MeloTTS 配置不被当前 sherpa-onnx 支持: {e}")
                return None
            # 老版本不认 dict_dir → 去掉重试一次
        except Exception as e:
            print(f"[TTS ERROR] MeloTTS 加载失败（将退回 Kokoro/Matcha）: {e}")
            return None
    return None


# ===== ★★★2026-12-25 Qwen3-TTS：情感指令 + 引擎加载 + 合成 =====
_TTS_INSTRUCT_OVR = None   # ★2026-12-30 语气指令覆盖（speak_direct(instruct=…) 临时置位）：
                           #   Qwen3-TTS 没有原生语速参数（generate 签名确认过），语速/唱腔
                           #   全靠 instruct 提示词 —— 游戏播报要"快、干脆、不唱"。


def _qwen_instruct(text, lang="zh"):
    """按文本语气自动选情感指令（Qwen3-TTS 的情绪表现；instruct 只影响语气，不改内容）。
    ★9.66f 语速全面提快（业主："说得特别慢"）：默认档从"稍快"加强为"明显快、
      干脆利落、不拖长音"；难过/晚安两档保留稍慢（语境上该慢）。"""
    try:
        if _TTS_INSTRUCT_OVR:
            return _TTS_INSTRUCT_OVR
        if lang == "en":
            if "?" in text:
                return "Speak in a curious, playful and friendly tone like a cute little robot asking a question, at a clearly brisk, energetic pace, never dragging."
            if "!" in text:
                return "Speak in a cheerful, excited, energetic tone like a happy little robot, at a clearly brisk pace."
            return "Speak in a lively, warm and friendly tone like a cute little robot chatting, natural and clear, at a clearly brisk pace, never slow or dragging."
        if any(k in text for k in ("呜", "难过", "伤心", "委屈", "对不起", "抱歉", "唉")):
            return "用委屈难过、略带撒娇的语气说，语速自然不要太慢"
        if "？" in text or "?" in text:
            return "用好奇、活泼的语气说，像小学生歪着头提问，语速快、干脆利落、不拖长音"
        if "！" in text or "!" in text:
            return "用开心、兴奋雀跃的语气说，声音甜美有活力，语速快、干脆利落"
        if any(k in text for k in ("晚安", "睡觉", "累了", "休息")):
            return "用温柔轻声、安心的语气说，语速自然"
        return "用可爱活泼、温柔甜美的语气说，自然亲切带点小俏皮，语速明显快一些、干脆利落、不拖长音、不要慢条斯理"
    except Exception:
        return "用可爱活泼、自然友好的语气说，语速快一些"


def _build_qwen_engine():
    """加载 faster-qwen3-tts（Torch 后端自动捕获 CUDA Graph）。任何原因失败都返回 None →
    上层自动退回 MeloTTS，绝不拖垮网关。"""
    global _QWEN_OK, _QWEN_TRIED
    if _QWEN_TRIED:
        return None
    _QWEN_TRIED = True
    try:
        import torch
        from faster_qwen3_tts import FasterQwen3TTS
    except Exception as e:
        print(f"[TTS ] Qwen3-TTS 依赖不可用（{e}）→ 退回 MeloTTS")
        return None
    if not os.path.isdir(QWEN_TTS_DIR):
        print(f"[TTS ] Qwen3-TTS 模型目录不存在: {QWEN_TTS_DIR} → 退回 MeloTTS")
        return None
    try:
        if not torch.cuda.is_available():
            print("[TTS ] 未检测到 CUDA GPU → Qwen3-TTS 跳过，退回 MeloTTS")
            return None
    except Exception:
        return None
    try:
        torch.backends.cuda.matmul.allow_tf32 = True
        torch.backends.cudnn.allow_tf32 = True
        t0 = time.time()
        print(f"[TTS ] 加载 Qwen3-TTS(CUDA Graph): {QWEN_TTS_DIR} ...")
        eng = FasterQwen3TTS.from_pretrained(QWEN_TTS_DIR, backend="torch", device="cuda")
        eng.warmup(prefill_len=512)          # 捕获 CUDA Graph（覆盖整句 prefill 形状）
        # 真实短句预热（首次 generate 的懒加载/内存池全练完，避免首句莫名更慢）
        try:
            eng.generate_custom_voice(
                text="你好呀，我是小绵羊！", speaker=QWEN_TTS_SPK, language="Chinese",
                instruct="用可爱活泼、古灵精怪的小学生语气说")
        except Exception:
            pass
        _QWEN_OK = True
        try:
            _mem = torch.cuda.memory_allocated() / 1024 ** 2
        except Exception:
            _mem = 0
        print(f"[TTS ] Qwen3-TTS 就绪: 音色={QWEN_TTS_SPK}（加载+预热 {time.time()-t0:.1f}s，"
              f"显存 {_mem:.0f}MB）；换回旧引擎设 TTS_ENGINE=melo")
        return eng
    except Exception as e:
        print(f"[TTS ] Qwen3-TTS 加载失败（{e}）→ 退回 MeloTTS")
        _QWEN_OK = False
        return None


def _qwen_synth_16k(text, lang="zh"):
    """Qwen3-TTS 合成一整句 → 16k int16 PCM（24000Hz 归一化 float → _pcm16k 重采样）。"""
    eng = get_tts_engine(lang)
    if eng is None:
        return np.zeros(0, dtype=np.int16)
    _lang = "English" if lang == "en" else "Chinese"
    out, sr = eng.generate_custom_voice(
        text=text, speaker=QWEN_TTS_SPK, language=_lang,
        instruct=_qwen_instruct(text, lang))
    a = np.asarray(out[0], dtype=np.float32)
    if a.size == 0:
        return np.zeros(0, dtype=np.int16)
    # ★2026-12-25 语速不做时间拉伸（会像加速播放、音量变小）——语速交给 instruct 提示词。
    return _pcm16k(a, int(sr), vol=TTS_VOL * QWEN_TTS_VOL)


# ★2026-12-25 Qwen3-TTS 流式合成（用户："Qwen 确实应该使用流式合成"）：
#   整句一次合成必须等生成完才出声（实测 40 字 ≈ 3.5s）→ 说完→首音 3.3~5.8s。
#   generate_custom_voice_streaming 每 chunk_size 个 codec 帧（12Hz → 4 帧 ≈ 0.33s
#   音频）吐一批 → 首批 ~0.8s 就能开播，后面边播边补（总生成时间不变，首音大降）。
QWEN_STREAM_CHUNK = int(os.environ.get("QWEN_STREAM_CHUNK", "4"))
# ★★2026-12-25 流式「先攒后播」+ 长停顿压缩 —— 修"第一个词说完必卡一小下"：
#   实测（真实模型+真实发送总线回放）：
#   ① 第 1 块只有 0.24~0.44s 音频，第 2 块要 0.16~0.17s 后才到 → 机器人队列只剩
#      2~3 包余量（~50ms），任何抖动就吃掉 80ms DMA → 卡一下；而且等块到达时
#      发送节流的"建垫线"早已过期 → 每块 16 包(10KB) 一次性砸过去，UDP 一丢包
#      固件就补 20ms 静音 = 又一声"卡"。
#   ② Qwen 模型自己在第一个逗号后生成 0.32~0.76s 的长停顿（整句合成也一样长，
#      不是接缝、不是网络、不是接缝爆音——接缝跳变只有本地 1.5 倍，正常）。
#   两条修法：
#     QWEN_PRIME_PKTS：攒满 18 包(0.36s) 音频才开始发（原 25=0.5s）→ 首块 ≥18 包时
#       不用再等第二块（省 0.16s）；配合发送总线"两包最小间隔 2ms"的防突发，
#       迟到的块也不会被一次性砸出去。代价是首块<18 包时仍多等一块。
#       (=0 关闭此优化)
#     QWEN_PAUSE_CAP_MS：20ms 一帧算 RMS，连续静音超过上限的整段截掉
#       （有声帧一律不动 → 不吞字、不改音色，只把空拍剪短）。
QWEN_PRIME_PKTS    = int(os.environ.get("QWEN_PRIME_PKTS", "18"))
QWEN_PAUSE_CAP_MS  = int(os.environ.get("QWEN_PAUSE_CAP_MS", "180"))
QWEN_PAUSE_RMS     = float(os.environ.get("QWEN_PAUSE_RMS", "160"))


class _PauseCap:
    """流式长停顿压缩器：逐块喂 16k PCM，把连续静音裁到不超过 cap 样本。

    ★只丢"超过上限之后的静音帧"，有声帧全留；因此不会吞字、不会错位。
    ★跨块状态：不足 20ms 帧的尾巴存在 self.carry，下一块拼上再算。
    """

    def __init__(self, cap_ms=None, rms_thr=None):
        ms = QWEN_PAUSE_CAP_MS if cap_ms is None else cap_ms
        self.cap = int(ms * SAMPLE_RATE / 1000)
        self.rms_thr = QWEN_PAUSE_RMS if rms_thr is None else rms_thr
        self.carry = np.zeros(0, dtype=np.int16)
        self.run = 0

    def feed(self, pcm):
        a = pcm if self.carry.size == 0 else np.concatenate((self.carry, pcm))
        n = (len(a) // 320) * 320
        self.carry = a[n:].copy()
        if n == 0:
            return np.zeros(0, dtype=np.int16)
        out = []
        for i in range(0, n, 320):
            fr = a[i:i + 320]
            r = float(np.sqrt((fr.astype(np.float32) ** 2).mean()))
            if r < self.rms_thr:
                if self.run < self.cap:
                    out.append(fr)
                    self.run += 320
            else:
                self.run = 0
                out.append(fr)
        if not out:
            return np.zeros(0, dtype=np.int16)
        return np.concatenate(out)

    def flush(self):
        c = self.carry
        self.carry = np.zeros(0, dtype=np.int16)
        return c


def _cap_pauses_all(pcm):
    """整句版停顿压缩（非流式 Qwen 路径用）。"""
    if pcm.size == 0:
        return pcm
    c = _PauseCap()
    parts = [c.feed(pcm), c.flush()]
    parts = [x for x in parts if x.size]
    return np.concatenate(parts) if parts else pcm


def _qwen_stream_16k(text, lang="zh"):
    """Qwen3-TTS 流式合成生成器：逐块 yield 16k/16bit int16 音频（已含音量）。

    ★第一块裁段首静音（Qwen 每段开头也有 ~80-90ms 渐入，不裁会吞首字）。
    ★块边界是 codec 帧（~0.33s），不保证 20ms 对齐 —— 由 text_to_pcm 拼满 640B 包。
    """
    eng = get_tts_engine(lang)
    if eng is None:
        return
    _lang = "English" if lang == "en" else "Chinese"
    gen = eng.generate_custom_voice_streaming(
        text=text, speaker=QWEN_TTS_SPK, language=_lang,
        instruct=_qwen_instruct(text, lang), chunk_size=QWEN_STREAM_CHUNK)
    first = True
    cap = _PauseCap()
    for chunk_audio, sr, _ in gen:
        a = np.asarray(chunk_audio, dtype=np.float32)
        if a.size == 0:
            continue
        pcm = _pcm16k(a, int(sr), vol=TTS_VOL * QWEN_TTS_VOL)
        if pcm.size == 0:
            continue
        if first:
            pcm = _trim_head_silence(pcm)
            first = False
        pcm = cap.feed(pcm)            # ★长停顿压缩（首个逗号后的 0.3~0.7s 空拍）
        if pcm.size:
            yield pcm
    tail = cap.flush()
    if tail.size:
        yield tail


def get_tts_engine(lang="zh"):
    if lang in _tts_engines:
        return _tts_engines[lang]
    # ★★2026-12-25 Qwen3-TTS 优先（GPU + CUDA Graph + 情感）；加载失败自动退回旧引擎。
    if _TTS_ENGINE in ("", "auto", "qwen"):
        _q = _build_qwen_engine()
        if _q is not None:
            _tts_engines["zh"] = _q
            _tts_engines["en"] = _q
            return _q
    # ★Kokoro 优先（多语种，zh/en 共用）；失败或目录不齐才走原 Matcha 双模型路径。
    # ★2026-12-21：自动发现——依次尝试 TTS_ZH_DIR、解压好的官方默认目录名，
    #   解压到 asr_test 下就不用设任何环境变量。
    # ★引擎优先级由 TTS_ENGINE 定（默认 melo 优先）：melo→kokoro→matcha；
    #   谁都装了就按这个序，只装一个就用那个，行为与旧版完全兼容。
    if _TTS_ENGINE in ("melo", "qwen", "auto", ""):
        for _d in (TTS_ZH_DIR, "vits-melo-tts-zh_en"):
            melo = _build_melo_engine(_d)
            if melo is not None:
                _tts_engines["zh"] = melo
                _tts_engines["en"] = melo
                return melo
    kok = None
    if _TTS_ENGINE != "matcha":
        for _d in (TTS_ZH_DIR, "kokoro-multi-lang-v1_1", "kokoro-int8-multi-lang-v1_1"):
            kok = _build_kokoro_engine(_d)
            if kok is not None:
                break
    if kok is not None:
        _tts_engines["zh"] = kok
        _tts_engines["en"] = kok
        return kok
    if lang == "en":
        eng = _build_matcha_engine(TTS_EN_DIR, "英文", with_phone_fst=False)
        _tts_engines["en"] = eng
        if eng is None:
            print("[TTS ] 没装英文模型 → 英文仍由中文模型逐字母读（听感差，不是故障）")
            print(f"[TTS ]   要英文发音: 下载 matcha-icefall-en_US-ljspeech 解压到 {os.path.abspath(TTS_EN_DIR)}")
    else:
        eng = _build_matcha_engine(TTS_ZH_DIR, "中文", with_phone_fst=True)
        _tts_engines["zh"] = eng
        if eng is None:
            raise RuntimeError("中文 TTS 模型加载失败，检查目录: " + os.path.abspath(TTS_ZH_DIR))
    return eng


def apply_tts_lang_policy():
    """启动时调一次：探测英文引擎 → 定稿 system prompt 的语言规则（顺带预热，省掉首句加载延迟）。
    ★2026-12-23 语言规则改为「说啥答啥」双语条款（_SYS_PROMPT_LANG），不再按英文引擎有无切换；
      英文引擎是否存在只决定英文发音质量（MeloTTS 本身中英混读，一般都存在）。"""
    try:
        en_ok = get_tts_engine("en") is not None
    except Exception:
        en_ok = False
    conversation_history[0]["content"] = _SYS_PROMPT_HEAD + _SYS_PROMPT_LANG
    print(f"[TTS ] 语言策略: 说啥答啥（中文→中文，英文→英文）；"
          f"独立英文模型={'有' if en_ok else '无（英文由中英混读引擎发音）'}")
    return en_ok


# ---- 文本清洗：按语言保留不同字符（英文要留 ' 和 -，中文要留全角标点）----
# ★★2026-12-22：白名单去掉全角冒号"："和"；"—— MeloTTS 词库不认它们，
#   每句带冒号的回复都报一次 Ignore OOV（用户日志实锤："好嘞，那我换个脑洞的："）。
#   冒号本来就不该发音，清洗时直接删（停顿交给逗号/句号），OOV 警告随之消失。
_TTS_KEEP_ZH = re.compile(r"[^\u4e00-\u9fffA-Za-z0-9，。！？、,!?;,.!?%]")
_TTS_KEEP_EN = re.compile(r"[^A-Za-z0-9 ,.!?;:'%\-]")
_TTS_QUOTES = "“”‘’\"'「」『』"


def sanitize_tts_text(text, lang="zh"):
    if not text:
        return ""
    for q in _TTS_QUOTES:
        text = text.replace(q, "")
    text = (text.replace("—", "，").replace("…", "。")
                .replace("\n", "，").replace("\r", ""))
    if lang == "en":
        return _TTS_KEEP_EN.sub(" ", text).strip()
    return _TTS_KEEP_ZH.sub("", text).strip()


# ---- 语言分流：以【一整句】为单位，一句只用一个引擎 ----
#   ★★2026-12-04 定案（用户口径）：判据是"这一句里有没有汉字"，不是"这句里有没有英文单词"。
#     ① 句里只要有一个汉字 → 整句交中文模型，语调/停顿/语速是一条完整的曲线。
#        拆给英文模型的话，句子中间会插进 40ms 静音 + 完全不同的音色与语速，听感是"换台"，
#        中文的句尾语气也全丢。
#     ② 只有整句一个汉字都没有（纯英文），且确实有字母时，才走英文模型。
#     ③ 旧行为（中英混排按连续英文片段拆）留开关 TTS_MIX=split，默认 zh 不拆。
#   ---- ★★但有个硬约束必须先解决：中文 matcha 模型压根不认识拉丁字母 ----
#     实测 2026-12-04（matcha-icefall-zh-baker）：
#       "TFT"        → 返回 **0 样本**（空音频），日志 Ignore OOV 'TFT'
#       "我爱Python" → 0.53s，等于只念了"我爱"，Python 被静默吞掉
#       开不开 phone.fst 输出样本数一模一样 → 那个 fst 救不了字母
#     ⇒ 所以"整句交中文模型"之前，必须先把拉丁串转成中文写得出来的读法（latin_to_zh）。
#     转完实测："我的眼睛是TFT显示屏" 1.58s（TFT 丢了）→ 2.52s（读成"提艾弗提"）。
#   ---- 得到 _EN_RUN_RE 的两次历史教训（别再退回按单词切）----
#     · 用 _EN_WORD_RE 逐个单词切 → 每词单独合成再拼 40ms 静音 → "一个词一个词往外蹦"
#     · 所以就算开了 split，也是把【连续英文片段】当一片，绝不按单词切：
#       "Python is a good language" 整段只算一片，一次合成，模型才看得到重音/连读/句调。
_EN_RUN_RE = re.compile(r"[A-Za-z](?:[A-Za-z']| +(?=[A-Za-z]))*")
#   ↑ 匹配一段连续英文：词内允许 ' ；词间允许空格（且空格后必须还是字母）。
#     到中文/标点/数字就断 —— "Python 写" 只取 "Python"，不会把空格带出去。
_EN_CLAUSE_RE = re.compile(r"[A-Za-z][A-Za-z']*(?: +[A-Za-z][A-Za-z']*)+")
#   ↑ 至少两个词连排的英文"短语"，用于 ② 里唯一那个例外（见 pick_segments）
TTS_MIX = os.environ.get("TTS_MIX", "zh").strip().lower()   # zh（默认）| split

# ---- 拉丁字母 → 中文读法（走中文模型前必做）----
#   ① 小词典：常见科技词按中国人习惯的读法，最自然，建议按需往里加
#   ② 其余拉丁串：逐字母中文名（TFT→提艾弗提），数字/小数点原样留给 number.fst
_LATIN_WORD_ZH = {
    "python": "派森", "wifi": "歪菲", "github": "给特哈布", "java": "加瓦",
    "javascript": "加瓦斯克瑞普特", "api": "诶劈艾", "ai": "诶艾",
    "esp32": "伊艾斯劈三二", "esp32s3": "伊艾斯劈三二艾斯三",
    "arduino": "阿杜伊诺", "linux": "里纳克斯", "windows": "温豆斯",
}
_LETTER_ZH = {
    "a": "诶", "b": "必", "c": "西", "d": "迪", "e": "伊", "f": "艾弗",
    "g": "吉", "h": "艾尺", "i": "艾", "j": "杰", "k": "开", "l": "艾勒",
    "m": "艾姆", "n": "恩", "o": "欧", "p": "劈", "q": "扣", "r": "阿尔",
    "s": "艾斯", "t": "提", "u": "优", "v": "维", "w": "达不溜", "x": "艾克斯",
    "y": "歪", "z": "贼德",
}
_LATIN_TOKEN_RE = re.compile(r"[A-Za-z][A-Za-z0-9'’\-]*")


def _spell_letters(tok):
    out = []
    for ch in tok:
        if ch.isalpha():
            out.append(_LETTER_ZH.get(ch.lower(), ch))
        elif ch.isdigit():
            out.append(ch)              # 数字原样留，number.fst 会念成中文数字
        # ' ’ - 直接丢
    return "".join(out)


def latin_to_zh(text):
    """把中文句子里的拉丁串转成中文可读形式。纯中文文本原样返回（无正则开销）。"""
    if not text or not _LATIN_TOKEN_RE.search(text):
        return text

    def rep(m):
        tok = m.group(0)
        w = _LATIN_WORD_ZH.get(tok.lower())
        return w if w else _spell_letters(tok)
    return _LATIN_TOKEN_RE.sub(rep, text)


def _split_runs(text):
    """TTS_MIX=split 的旧行为：按【连续英文片段】拆，绝不按单词拆。"""
    out, pos = [], 0
    for m in _EN_RUN_RE.finditer(text):
        run = m.group(0)
        if len(run.replace(" ", "")) < 2:   # 单字母（C / A）留给中文模型，否则念成"必/诶"
            continue
        if m.start() > pos:
            out.append(("zh", text[pos:m.start()]))
        out.append(("en", run))
        pos = m.end()
    if pos < len(text):
        out.append(("zh", text[pos:]))
    return out or [("zh", text)]


def _en_clause(run):
    """够得上"真的是英文句子"才交给英文模型：至少两个词、字母总数 ≥10。"""
    return len(re.sub(r"[^A-Za-z]", "", run)) >= 10


def pick_segments(text):
    """返回 [(lang, seg)...]。默认基本恒为单元素 —— 整句一个引擎。"""
    if not text:
        return [("zh", text)]

    # ① 含汉字 → 整句中文模型
    if _CJK_RE.search(text):
        en = get_tts_engine("en")
        if TTS_MIX == "split" and en is not None:
            return _split_runs(text)                    # 逃生舱：恢复旧的分段行为
        # 唯一例外：句子里夹着一整段成句英文（≥2 词且 ≥10 字母，例如引用的英文原话），
        #   这种交给中文模型只能逐字母念成天书，仍拆给英文模型；其余一律整句中文。
        if en is not None:
            out, pos, hit = [], 0, False
            for m in _EN_CLAUSE_RE.finditer(text):
                if not _en_clause(m.group(0)):
                    continue
                hit = True
                if m.start() > pos:
                    out.append(("zh", text[pos:m.start()]))
                out.append(("en", m.group(0)))
                pos = m.end()
            if hit:
                if pos < len(text):
                    out.append(("zh", text[pos:]))
                return out
        return [("zh", text)]

    # ② 无汉字：纯英文才走英文引擎；纯数字/纯标点仍给中文模型（number.fst 管数字读法）
    if _EN_RUN_RE.search(text) and get_tts_engine("en") is not None:
        return [("en", text)]
    return [("zh", text)]


def _pcm16k(samples, src_sr, vol=None):
    """float → 16k/16bit 单声道。音量在数字侧做（比改功放 GAIN 精细，GAIN 是 3dB 一跳）。
    ★vol=None 时用 TTS_VOL；不同引擎天生响度不同（见 TTS_VOL_KOKORO 注释），由调用方传补偿值。"""
    if vol is None:
        vol = TTS_VOL
    a = np.clip(np.asarray(samples, dtype=np.float32) * 32767.0 * vol,
                -32768, 32767).astype(np.int16)
    if src_sr != SAMPLE_RATE:
        g = math.gcd(src_sr, SAMPLE_RATE)
        a = np.clip(resample_poly(a, up=SAMPLE_RATE // g, down=src_sr // g),
                    -32768, 32767).astype(np.int16)
    return a


def _speakable(seg, lang):
    """只有标点/空格的片段不要送合成器 —— 否则会出一声短促的怪音。"""
    if lang == "en":
        return bool(re.search(r"[A-Za-z0-9]", seg))
    return bool(re.search(r"[\u4e00-\u9fffA-Za-z0-9]", seg))


_ZH_DIGIT = {"0": "零", "1": "一", "2": "二", "3": "三", "4": "四",
             "5": "五", "6": "六", "7": "七", "8": "八", "9": "九"}


def _num_to_zh(s):
    """阿拉伯数字 → 中文读法（MeloTTS 对 "1%" 这种符号组合会读不出来）。
    0~99 用自然读法（29 → 二十九），更大或带小数：整数逐位 + 点 + 逐位。"""
    s = str(s)
    if "." in s:
        intpart, frac = s.split(".", 1)
        return _num_to_zh(intpart) + "点" + "".join(_ZH_DIGIT.get(c, c) for c in frac)
    if not s.isdigit():
        return s
    v = int(s)
    if 0 <= v <= 99:
        u = "零一二三四五六七八九"
        if v < 10:
            return u[v]
        tens, ones = divmod(v, 10)
        if ones == 0:
            return "十" if tens == 1 else u[tens] + "十"
        return ("十" + u[ones]) if tens == 1 else (u[tens] + "十" + u[ones])
    return "".join(_ZH_DIGIT.get(c, c) for c in s)


# ★2026-12-23 英文数字读法：MeloTTS 的词库对 ASCII 数字一律 Ignore OOV（实测
#   "It's 8:49 PM." 的 '8' ':' '49' 全被吞），英文段必须先把数字转成英文单词。
_EN_SMALL = ["zero", "one", "two", "three", "four", "five", "six", "seven",
             "eight", "nine", "ten", "eleven", "twelve", "thirteen", "fourteen",
             "fifteen", "sixteen", "seventeen", "eighteen", "nineteen"]
_EN_TENS = ["", "", "twenty", "thirty", "forty", "fifty",
            "sixty", "seventy", "eighty", "ninety"]


def _num_to_en(s):
    """整数/小数字符串 → 英文读法（支持到 9999；小数读 "point" 逐位）。"""
    s = str(s).strip()
    try:
        if "." in s:
            ip, dp = s.split(".", 1)
            tail = " point " + " ".join(_EN_SMALL[int(d)] for d in dp if d.isdigit())
            return (_num_to_en(ip) + tail) if ip else tail.strip()
        n = int(s)
    except ValueError:
        return s
    if n < 0 or n > 9999:
        return s
    parts = []
    if n >= 1000:
        parts += [_EN_SMALL[n // 1000], "thousand"]
        n %= 1000
    if n >= 100:
        parts += [_EN_SMALL[n // 100], "hundred"]
        n %= 100
    if n >= 20:
        parts.append(_EN_TENS[n // 10] + (("-" + _EN_SMALL[n % 10]) if n % 10 else ""))
    elif n > 0:
        parts.append(_EN_SMALL[n])
    return " ".join(parts) if parts else "zero"


def _time_to_en(h, m):
    """"8:49" → "eight forty-nine"；分钟 <10 补 "oh"（"eight oh five"）；整点 o'clock。"""
    mi = int(m)
    if mi == 0:
        return f"{_num_to_en(h)} o'clock"
    mm = f"oh {_EN_SMALL[mi]}" if mi < 10 else _num_to_en(str(mi))
    return f"{_num_to_en(h)} {mm}"


def _trim_head_silence(a):
    """裁掉合成段开头的静音/渐入区（2026-12-22 实锤：MeloTTS 每段开头有 ~100ms
    近零区 —— "我是小派" 前 100ms RMS=1→75、"会聊天" 0-100ms RMS=0→28，
    第一个字的起音被埋在里面 → 听感"每句话的第一个字听不到"）。
    按 10ms 窗扫描能量，找到第一个有声窗后保留其前 15ms（自然辅音起音）作段头。
    整段都"静"则原样返回（空音频由上层检查兜底）。"""
    win = SAMPLE_RATE // 100          # 10ms
    keep = int(0.015 * SAMPLE_RATE)   # 15ms 起音保留
    n = len(a)
    if n < win * 3:
        return a
    af = a.astype(np.float32)
    for i in range(0, n - win, win):
        seg = af[i:i + win]
        if float(np.sqrt((seg ** 2).mean())) > 200.0:
            start = max(0, i - keep)
            return a[start:]
    return a


_TTS_SYNTH_LOCK = threading.RLock()   # ★9.60j 合成全局串行锁：Qwen/torch CUDA 生成不是
                                      #   线程安全的，预热线程和播报线程一撞就 device-side
                                      #   assert，且 CUDA 上下文炸了之后每次合成都失败
                                      #   （9.60i 预热一上线就实锤）。RLock 允许同线程重入。


def text_to_pcm(text, on_chunk=None):
    """（9.60j 加锁壳）所有合成入口串行化 —— 详见 _TTS_SYNTH_LOCK 注释。"""
    with _TTS_SYNTH_LOCK:
        return _text_to_pcm_impl(text, on_chunk)


def _text_to_pcm_impl(text, on_chunk=None):
    """整句 → 16k PCM 字节。按语言分段合成后拼接（段间补 40ms 静音，避免接缝"咔"一声）。

    ★2026-12-25 on_chunk：Qwen3-TTS 流式合成（用户："Qwen 确实应该使用流式合成"）。
      给了回调就边生成边 emit（按 20ms=640B 包对齐），不等整句生成完；返回值仍是
      整句完整音频（供日志/统计）。非 Qwen 引擎忽略 on_chunk，行为与旧版一致。
    """
    if not text or not text.strip():
        return b"", 0.0, 0.0, 0.0
    raw = text
    t0 = time.perf_counter()
    t_synth = 0.0
    chunks = []
    _st_carry = np.zeros(0, dtype=np.int16)   # 流式：跨块/跨段残余，凑满 640B 才发
    _st_started = False                       # 流式：是否已开始（段间补 40ms 静音）
    _st_primed = False                        # ★2026-12-25 是否已攒够启动垫（见 QWEN_PRIME_PKTS）
    _PKT_SMP = PCM_BYTES // 2                 # 320 samples = 20ms
    try:
        for lang, seg in pick_segments(text):
            # ★2026-12-23 数字读法必须放在 sanitize 【之前】：sanitize 会把 ':' 剥掉
            #   （实测 "8:49" 进来变 "849"），时间正则就永远匹配不上了。
            _seg0 = seg
            if _QWEN_OK:
                # ★★2026-12-25 Qwen3-TTS 路径：原生支持数字/符号/中英混读 → 不做
                #   MeloTTS 那套数字→中文读法转换（保留 "8:49" 原味，Qwen 前端自己读）。
                seg = sanitize_tts_text(seg, lang)[:TTS_MAX_CHARS]
                if not seg or not _speakable(seg, lang):
                    continue
                ts = time.perf_counter()
                if on_chunk is None:
                    pcm = _qwen_synth_16k(seg, lang)
                    t_synth += time.perf_counter() - ts
                    if pcm.size == 0:
                        continue
                    pcm = _trim_head_silence(pcm)      # 实测 Qwen 段首也有 ~80-90ms 静音
                    pcm = _cap_pauses_all(pcm)          # ★长停顿压缩（和流式路径同一口径）
                    if chunks:
                        chunks.append(np.zeros(int(SAMPLE_RATE * 0.04), dtype=np.int16))
                    chunks.append(pcm)
                    continue
                # ---- 流式路径：出一块 emit 一块（首块 ~0.8s）----
                if _st_started:
                    _st_carry = np.concatenate(
                        (_st_carry, np.zeros(int(SAMPLE_RATE * 0.04), dtype=np.int16)))
                _st_started = True
                parts = []
                _first_t = None
                _prime_need = QWEN_PRIME_PKTS * _PKT_SMP   # 0 = 关闭先攒后播
                _prev_piece_t = None
                _max_gap = 0.0
                try:
                    for piece in _qwen_stream_16k(seg, lang):
                        _nowp = time.perf_counter()
                        if _prev_piece_t is not None:
                            _g = _nowp - _prev_piece_t
                            if _g > _max_gap:
                                _max_gap = _g
                        _prev_piece_t = _nowp
                        if _first_t is None:
                            _first_t = _nowp - ts
                            print(f"[TTS ] 流式首块 {_first_t:.3f}s（Qwen 边生成边播）")
                        parts.append(piece)
                        _st_carry = np.concatenate((_st_carry, piece))
                        if not _st_primed and _prime_need > 0:
                            if len(_st_carry) < _prime_need:
                                continue          # ★先攒 0.5s 再开播，避免开头打穿/块末突发送
                            _st_primed = True
                        _n = len(_st_carry) // _PKT_SMP
                        if _n:
                            _cut = _n * _PKT_SMP
                            on_chunk(_st_carry[:_cut].tobytes())
                            _st_carry = _st_carry[_cut:]
                except Exception as _e:
                    print(f"[TTS WARN] Qwen 流式合成中断（已生成部分照发）: {_e}")
                if _max_gap > 0.28:
                    print(f"[TTS ] ★生成最慢一拍 {_max_gap*1000:.0f}ms（正常≈150ms；"
                          f"超过缓冲 600ms 才会卡——若配合 [TX] 行都正常还卡，多半是网络丢包）")
                t_synth += time.perf_counter() - ts
                if not parts:
                    continue
                pcm = np.concatenate(parts)
                if chunks:
                    chunks.append(np.zeros(int(SAMPLE_RATE * 0.04), dtype=np.int16))
                chunks.append(pcm)
                continue
            if lang == "zh":
                # ★2026-12-22 时间读法：必须转成【纯中文】—— "11:30"→"十一点三十分"。
                #   v1 只转成"11点30分"仍被吞（MeloTTS 中文词库不认 ASCII 数字，
                #   Ignore OOV '11'），用户听到"今天点分提醒你"。
                seg = re.sub(r"(\d{1,2})[:：](\d{2})",
                             lambda m: _num_to_zh(m.group(1)) + "点" + _num_to_zh(m.group(2)) + "分",
                             seg)
                # ★2026-12-22 百分号读法："29%" → "百分之二十九"。
                seg = re.sub(r"(\d+(?:\.\d+)?)\s*%",
                             lambda m: "百分之" + _num_to_zh(m.group(1)), seg)
            else:
                # ★2026-12-23 英文段数字读法（MeloTTS 词库 Ignore OOV '8' ':' '49'）：
                #   "8:49 PM" → "eight forty-nine PM"、"29%" → "twenty-nine percent"。
                seg = re.sub(r"(\d{1,2})[:：](\d{2})",
                             lambda m: _time_to_en(m.group(1), m.group(2)), seg)
                seg = re.sub(r"(\d+(?:\.\d+)?)\s*%",
                             lambda m: _num_to_en(m.group(1)) + " percent", seg)
            seg = sanitize_tts_text(seg, lang)[:TTS_MAX_CHARS]
            if lang == "zh":
                seg = latin_to_zh(seg)[:TTS_MAX_CHARS]   # ★中文模型不认拉丁字母（会静默吞掉）→ 先转中文读法
                # ★2026-12-22 兜底：中文段残留的阿拉伯数字全部转中文 —— MeloTTS
                #   中文词库对 ASCII 数字一律 Ignore OOV（静默吞字）："50厘米"
                #   读成"厘米"、"2026年"读成"年"。
                seg = re.sub(r"\d+(?:\.\d+)?", lambda m: _num_to_zh(m.group(0)), seg)[:TTS_MAX_CHARS]
            else:
                # ★英文段残留的纯数字也转英文单词（同样 Ignore OOV）
                seg = re.sub(r"\d+(?:\.\d+)?", lambda m: _num_to_en(m.group(0)), seg)
            if seg != _seg0:
                print(f"[TTS ] 读音转换: {_seg0!r} → {seg!r}")   # ★转换证据，没这行=跑的旧代码
            if not seg or not _speakable(seg, lang):
                continue
            eng = get_tts_engine(lang)
            if eng is None:
                continue
            ts = time.perf_counter()
            # ★Kokoro 多说话人模型才用 sid 选音色；★MeloTTS 是单说话人模型 ——
            #   sid 必须 0！传 47 会被 sherpa 在 Generate 入口直接拒绝（只打一行警告、
            #   返回空音频）→ 表现就是"TTS 句子都合成了但机器人一声不响"（2026-12-21 实锤）。
            _sid = KOKORO_SID if _KOKORO_OK else 0
            _spd = KOKORO_SPEED if (_KOKORO_OK or _MELO_OK) else 1.0
            audio = eng.generate(seg, sid=_sid, speed=_spd)
            t_synth += time.perf_counter() - ts
            _vol = TTS_VOL * (TTS_VOL_KOKORO if _KOKORO_OK
                              else (TTS_VOL_MELO if _MELO_OK else 1.0))
            pcm = _pcm16k(audio.samples, int(audio.sample_rate), vol=_vol)
            if pcm.size == 0:
                continue
            pcm = _trim_head_silence(pcm)      # ★裁段首静音（每段都有 ~100ms 渐入，吞首字）
            if chunks:
                chunks.append(np.zeros(int(SAMPLE_RATE * 0.04), dtype=np.int16))
            chunks.append(pcm)
        # ★流式收尾：尾部不足 640B 的残余零填充成完整包含出
        if on_chunk is not None and _st_carry.size:
            _pad_n = (-len(_st_carry)) % _PKT_SMP
            _tail = _st_carry if _pad_n == 0 else np.concatenate(
                (_st_carry, np.zeros(_pad_n, dtype=np.int16)))
            on_chunk(_tail.tobytes())
            _st_carry = np.zeros(0, dtype=np.int16)
        if not chunks:
            print(f"[TTS WARN] 清洗后为空，跳过: {raw!r}")
            return b"", 0.0, 0.0, 0.0
        pcm_bytes = np.concatenate(chunks).tobytes()
        pcm_bytes = pcm_bytes[:len(pcm_bytes) // PCM_BYTES * PCM_BYTES]
        t_total = time.perf_counter() - t0
        return pcm_bytes, t_synth, t_total - t_synth, t_total
    except Exception as e:
        print(f"[TTS ERROR] {e}")
        return b"", 0.0, 0.0, 0.0


# ========== 全局单发送总线：串行化所有 UDP 下行，杜绝 _tx_seq 交错 ==========
# ★2026-12-30 序号从随机高位起步（原先 0 起步）：机器人端按"期望序号"守卫下行，
#   网关单独重启后从 0 重发 → 机器人把每一包都判成"旧包"丢掉 = 永远没声（命令/
#   字幕/LLM 应答都正常，因为控制帧不走序号）。随机高位起点 → 机器人看到的
#   diff 是巨大正数 → 固件按"新回复"重新对齐（cmd=1 清 DMA），无需重烧固件。
_tx_seq = random.randint(1 << 20, (1 << 31) - 1)   # 下行全局序号，只在 _TxBus 线程内递增

# ★2026-12-22：每段开头不 sleep 抢跑的包数 5→15（300ms 永久缓冲垫）。
#   5 包垫被现场打穿了：跳舞时机器人自己放的音乐被麦克风收去录了 12s，ASR 定稿
#   解码一忙（重采样+模型推理），发送线程被 GIL 卡住 >100ms → 固件 80ms DMA 放空
#   → 环形缓冲反复循环最后 80ms = "最后一个声音哒哒哒重复 10 次"（2026-12-22 实锤）。
#   300ms 垫 = 就算发送卡 300ms 也不至于断流。代价只是段首多一点常驻延迟，可忽略。
# ★2026-12-22：每段开头不 sleep 抢跑的包数 5→15→30。
#   ★更正一个错误理解：注释曾说抢跑包"会一直留在机器人播放队列里当永久垫"——
#     **不对**。固件播放速率 = 发送速率（都是 20ms/包），抢跑包会被逐渐消耗，
#     队列水位从 N 包一路跌到 0~1 包。水位见底时刻 ≈ N×20ms。
#     N=15（300ms）时恰好落在第一句话的第一个字上（4 字 ≈ 20~24 包）——
#     这就是"每次都吞第一个字"的系统性根因（用户现场：尴尬了→"尬了"）。
#   N=30（600ms）：首字/首词全程在高水位保护内；中后段靠固件 80ms DMA 余量兜小抖动。
#   ★上限是固件播放队列深度 40（+cmd1 清屏帧 = 31 < 40，塞不满队列）。
#   ★起播时刻不受影响：固件预缓冲只等 3 包就起播，抢跑包瞬间到位。
#   ★代价：每段音频"发完"比"播完"提前 600ms——排空期的静音包无感。
TX_LEAD_BURST = 6

# ★2026-12-23b 节奏 v5 参数（见 _TxBus._run 内大注释）：
#   TX_LEAD_PRE   前 6 包真抢跑（固件 prebuf 4 包 + 余量 2）——不再有 30+ 包瞬时洪峰
#                 （lwIP 对 2ms 内 23KB 的 UDP 突发会静默丢包 → 句首音频缺失）
#   TX_CUSHION    目标垫 28 包（公式口径）。机器人实际积压 ≈ 28 + 4(prebuf 偏移) = 32，
#                 离固件队列 40 留 8 包余量 —— v4 的 36+4=40 是把队列顶到恰好满，
#                 任何抖动即丢包（"垫越大越卡"的真相）。
TX_LEAD_PRE = 6
# ★2026-12-25 垫目标 28 → 30（+40ms 容错；实测队列峰值 ≈ 垫+4=34 < 固件 40 队列，留 6 包余量）
TX_CUSHION = int(os.environ.get("TX_CUSHION", "30"))
# ★2026-12-25 可选双发（每包连发两遍，防 WiFi 单包丢失）：默认关！
#   ★必须固件 v7.1i 及以上（v7.1h 及以前 diff<0 分支漏了 continue，重复包会被
#    再排一次并回卷序号 → 重复两个词 + 静音；v7.1i 起重复包被安全丢弃）。
TX_DUP = os.environ.get("TX_DUP", "0") == "1"

# ★★2026-12-22 深夜（用户现场："现在还是第一个字 总会卡那么一下"）——
#   抢跑 15 包其实一直没完全起效！固件的预缓冲只在新段检测命中时才跑：
#   `diff = seq - asrRxExpected > 60 → cmd==1（清DMA+prebuf=true）`。
#   而我们的 _tx_seq 全局连续递增，一段接一段之间 diff=0 → 固件以为是同一段
#   → prebuf 保持 false → 播放任务从"补静音"直接切回取包，起步缓冲 0 包
#   → 第一个字被发送抖动打穿。冷启动第一句（asrRxStarted=false）不卡，
#   之后每段都卡 —— 与现场现象完全吻合。
#   修法：每段第一个包前故意跳号（>固件 ASR_NEW_GAP=60），触发固件新段检测：
#   prebuf 生效（等 3 包再起播）+ 抢跑 15 包紧随 → 起步 ~300ms 缓冲。不用烧固件。
_TX_SEQ_GAP_SKIP = 100


class _TxBus:
    """所有 PcmStreamer 共用一个发送线程和 20ms 节奏，序号天然连续。"""
    def __init__(self):
        self._q = queue.Queue()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
    def _run(self):
        global _tx_seq
        cursor = None
        seg_pkts = 0     # ★2026-12-23 v3：整段累计发包数（跨 TTS 句块连续，不再每块归零）
        seg_t0 = 0.0     #   段首时刻（算"垫水位"用）
        # ★★2026-12-25 防突发丢包 + 诊断：
        _last_tx = 0.0   #   上一次 sendto 时刻（两包最小间隔 2ms，不连发）
        _late_n = 0      #   本段"晚发"次数（next_t 已过期 >30ms = 可能打穿缓冲）
        _late_max = 0.0  #   本段最大拖后（秒）
        while True:
            item = self._q.get()
            if item is None:
                return
            # ★★整段包一层：原来这里任何一个非 OSError 异常（TypeError/AttributeError/…）
            #   都会让这个 daemon 线程【静默死掉】。线程一死：
            #     · 后面的音频全堆在队列里，机器人一个包都收不到；
            #     · PcmStreamer.close() 的 _done.wait() 永远不返回 → 那一轮回复线程挂死
            #       → busy 永不清 → 机器人再也不会开口，而 [RX] 日志一切正常。
            #   这就是"说一会儿就不说话了、重启才好"的完整链条，别再把 try 去掉。
            try:
                streamer, data = item
                if data is None:
                    # ★诊断（2026-12-25 用户："一句话里会卡住 1-2 次，那两个词听不清"）：
                    #   只有真被拖后过才打印 —— 若这里出现 >80ms 的拖后，账就记在发送线程
                    #   被抢 CPU / GIL 上；如果这里干净、用户还听到卡，那就是网络丢包/乱序
                    #   （固件 v7.1h 及以前的 diff<0 分支漏了 continue → 乱序/重复包会被
                    #    重新排队并回卷序号，直接变成"重复字+静音"—— v7.1i 已修）。
                    if _late_max > 0.03:
                        print(f"[TX ] 本段晚发 {_late_n} 次，最大拖后 {_late_max*1000:.0f}ms"
                              f"（含等生成数据的等待；若 >600ms 或 [TTS] 生成最慢一拍 >600ms 才可能打穿缓冲）")
                    _late_n = 0
                    _late_max = 0.0
                    cursor = None          # ★ 段间重置节奏，下一段第一包立发
                    seg_pkts = 0
                    seg_t0 = 0.0
                    streamer._done.set()
                    continue
                n = len(data) // PCM_BYTES
                for i in range(n):
                    now = time.perf_counter()
                    if cursor is None:
                        cursor = now
                        seg_t0 = now
                        seg_pkts = 0
                        # ★段首跳号：触发固件"新段"检测（cmd==1 → 清DMA+预缓冲），
                        #   否则预缓冲整段跳过、起步 0 缓冲 → 第一个字卡（见上方注释）
                        _tx_seq = (_tx_seq + _TX_SEQ_GAP_SKIP) & 0xFFFFFFFF
                    seg_pkts += 1
                    if seg_pkts == 1:
                        _flood_t0 = now          # 建垫计时起点（探针）
                    elif seg_pkts == TX_CUSHION:
                        _flood_ms = (now - _flood_t0) * 1000.0
                        if _flood_ms > 500.0:    # ★2026-12-25 修单位：_flood_ms 已是毫秒，
                            # 原来 `_flood_ms*1000` 打印成 126383ms（实际 126ms）、
                            # 阈值 `>0.5` 等于 0.5ms 每次都误报。现在阈值 500ms。
                            print(f"[TX ] ★建垫耗时 {_flood_ms:.0f}ms（应 ~150ms；"
                                  f"含等 TTS 下一块数据/被别的线程抢 GIL 的时间）")
                    # ★★2026-12-23b 节奏 v5 —— 修"每句开头必卡，第二句就好"（确定性复发）。
                    #   v4 两个叠加的致命伤：
                    #   ① 段首 36 包 0ms 瞬时洪峰：UDP 无流控，23KB 在 2ms 内砸向 ESP32，
                    #     lwIP 收不过来的包【静默丢弃】→ 句首音频缺一截、补静音 →
                    #     "第一个词听不到"。句2 起是匀速 20ms/包，不触发 → "第二句就好"。
                    #   ② 垫水位公式漏了固件 prebuf 的 4 包偏移：实际积压 = 36+4 = 40 =
                    #     队列上限（满），任何抖动即丢包 —— 垫越大越卡（"比最早以前差距大"）。
                    #   v5 = 两条时间线取【较晚】者，全程无洪峰、垫永不顶满：
                    #     · 实时线 t_rt(k)  = seg_t0 + (k−TX_CUSHION)×0.02（垫封顶口径）
                    #     · 建垫线 t_fast(k)= seg_t0 + (k−TX_LEAD_PRE)×0.006（6ms/包，
                    #       k≤6 立发：够固件 prebuf 4 包 + 余量；lwIP 扛得住 6 包=4KB）
                    #     本包发送时刻 = max(t_rt, t_fast)：
                    #       前 ~37 包按 6ms 快建垫（~160ms 建满 28 包），之后恒 20ms；
                    #       机器人实际积压峰值 ≈ 28+4 = 32，离队列 40 留 8 包余量；
                    #       落后于实时线（垫被打穿，如 GIL 停顿后）→ 立即发，瞬间重建。
                    next_t = seg_t0 + (seg_pkts - TX_CUSHION) * 0.02
                    if seg_pkts > TX_LEAD_PRE:
                        fast_t = seg_t0 + (seg_pkts - TX_LEAD_PRE) * 0.006
                        if fast_t > next_t:
                            next_t = fast_t
                    wait = next_t - now
                    if wait > 0:
                        time.sleep(wait)
                    else:
                        if next_t < now - 0.05:
                            streamer.gap_seconds += now - next_t
                        if next_t < now - 0.03:
                            _late_n += 1
                            if now - next_t > _late_max:
                                _late_max = now - next_t
                        # ★★2026-12-25 追赶/抢跑不连发：两包 sendto 至少隔 2ms。
                        #   原先后台晚醒一拍会把 5~8 个包在同一毫秒里连发（5KB+ 突发），
                        #   ESP32 lwIP 对瞬时 UDP 突发会静默丢包 → 固件补 20ms 静音
                        #   → 听感"卡一下 + 那个词听不清"。2ms×6 个抢跑包才多花 10ms，
                        #   对起播毫无影响（prebuf 只要 4 包）。
                        _since = time.perf_counter() - _last_tx
                        if _since < 0.002:
                            time.sleep(0.002 - _since)
                    pkt = struct.pack("<I", _tx_seq) + data[i*PCM_BYTES:(i+1)*PCM_BYTES]
                    try:
                        # ★2026-12-23 每次发送都读最新 ESP32_IP，不用 streamer 创建时的
                        #   快照 —— 否则 IP 学到晚于 streamer 创建时（重启后第一轮回复），
                        #   整段音频发去旧地址，机器人一声不出。
                        streamer.tx_sock.sendto(pkt, (ESP32_IP, streamer.esp_port))
                        if TX_DUP:
                            # 隔 2ms 再发一份同序号包（固件 v7.1i+ 会把第二份当重复包丢掉）
                            time.sleep(0.002)
                            streamer.tx_sock.sendto(pkt, (ESP32_IP, streamer.esp_port))
                        streamer.tx_fail = 0
                    except OSError:
                        # ★不再静默 pass：UDP 发不出去通常是路由/网卡变了（电脑双网卡很常见）。
                        #   连续失败要报出来，否则"后台看着正常、其实一个包都没发出去"。
                        streamer.tx_fail = getattr(streamer, "tx_fail", 0) + 1
                        if streamer.tx_fail in (50, 500):
                            print(f"[TX ] ★★已连续 {streamer.tx_fail} 包发不出去"
                                  f"（目标 {ESP32_IP}:{streamer.esp_port}）——"
                                  f"查电脑网络：是不是换了网卡/断了机器人热点")
                    _tx_seq = (_tx_seq + 1) & 0xFFFFFFFF
                    _last_tx = time.perf_counter()
                    if streamer.first_pkt_time is None:
                        streamer.first_pkt_time = time.perf_counter()
                    streamer.total_pkts += 1
                    cursor += 0.02
            except Exception as e:
                import traceback
                traceback.print_exc()
                print(f"[TX ] ★发送总线出错（已跳过这一段，总线继续活着）: {e}")
                try:
                    streamer._done.set()   # 别让 close() 白等到超时
                except Exception:
                    pass
                continue
    def put(self, streamer, data):
        # ★总线线程要是已经死了，这里立刻拉起来 —— 否则音频只是往队列里堆，
        #   机器人永远收不到，而日志上"一切正常"。这是最后一道自愈。
        if not self._thread.is_alive():
            print("[TX ] ★★发送总线线程已死 → 正在重启（把上面的 traceback 发给开发）")
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()
        self._q.put((streamer, data))

_TX_BUS = _TxBus()


class PcmStreamer:
    """调用方 send() 立即返回；实际发送由全局 _TxBus 串行执行。"""
    def __init__(self, tx_sock, esp_ip, esp_port):
        self.tx_sock = tx_sock
        self.esp_ip = esp_ip
        self.esp_port = esp_port
        self.total_pkts = 0
        self.queued_pkts = 0
        self.gap_seconds = 0.0
        self.first_pkt_time = None
        self.keep_caption = False    # ★True = 播完不收字幕（定时提醒要留在屏幕上）
        self._done = threading.Event()

    def send(self, pcm_bytes):
        n = len(pcm_bytes) // PCM_BYTES
        if n <= 0:
            return
        self.queued_pkts += n
        _TX_BUS.put(self, pcm_bytes)

    def send_silence(self, pkts):
        if pkts <= 0:
            return
        self.queued_pkts += pkts
        _TX_BUS.put(self, b"\x00" * (PCM_BYTES * pkts))

    def close(self, timeout=None):
        _TX_BUS.put(self, None)     # 屏障：本段之前的包发完才返回
        # ★★必须带超时。原来是无参 wait()：一旦 _TxBus 线程卡住/死掉，
        #   这里就永远等下去 → 调用它的那一轮回复线程永不返回 → busy 永不清 → 机器人哑掉。
        #   正常耗时 = 排队包数 × 20ms；留 3 倍余量再加 2s 底。
        if timeout is None:
            timeout = max(3.0, self.queued_pkts * 0.02 * 3.0 + 2.0)
        if not self._done.wait(timeout):
            print(f"[TX ] ★close() 等 {timeout:.1f}s 超时：发送总线可能卡住"
                  f"（本段 queued={self.queued_pkts} 已发={self.total_pkts}）")
            return False
        # ★★2026-12-04 晚：这一段音频真的发完了 → 安排"收字幕"。
        #   放在 close() 里而不是各个调用点：**所有**回复路径最后都会 close，
        #   一个地方就覆盖了（speak_direct / 流式回复 / 朗读唤醒应答）。
        #   ★定时提醒 keep_caption=True 时跳过：提醒念完就消失等于没提醒。
        if not self.keep_caption:
            caption_finish(self.tx_sock, self.esp_ip, self.esp_port)
        return True


def send_caption(sock, ip, port, text, who=0):
    """把一句话发给 ESP32 屏幕（字幕页）。who: 0=AI 回答 1=用户说的。
    ★在 PC 端转成 GB2312（单片机上不用带转码表）。★任何异常都吞掉：
      字幕是"锦上添花"，绝不能让它影响语音链路。"""
    try:
        gb = text.encode("gb2312", errors="ignore")[:120]
        if gb:
            _caption_begin()                      # ★有字幕了 → 作废挂起的"清字幕"任务
            sock.sendto(b"TXT" + (b"1" if who else b"0") + gb, (ip, port))
    except Exception:
        pass


# ===== 字幕收尾：播放期间一直显示，播完才回表情页（2026-12-04 晚）=====
# ★★用户报的问题：AI 回答还在播，屏幕中途切回了表情页。
#   根因是固件里 TXT 帧的 hold 写死 8000ms —— 一句长回答的音频经常 9~15s，播到一半 TTL 到期。
#   现在固件那边把 hold 放到 120s 只当兜底，**真正的收尾由 PC 在音频发完后发 "CAPE" 帧**。
#   ★为什么要延迟 1.2s 再清：最后一句的字还在屏幕上，刚念完就消失，观感很跳。
#   ★为什么要"代次"计数：多句回复里，第 1 句播完时第 2 句的 TTS 可能已经递了字幕，
#     这时那个挂起的清字幕任务必须作废 —— 否则每句之间字幕都会闪一下消失。
_CAP_GEN = 0
_CAP_LOCK = threading.Lock()


def _caption_begin():
    global _CAP_GEN
    with _CAP_LOCK:
        _CAP_GEN += 1


def caption_finish(sock, ip, port, linger=1.2):
    """本段回复的音频已经全部发完 → linger 秒后把字幕收掉（回表情页）。"""
    with _CAP_LOCK:
        gen = _CAP_GEN

    def _run():
        time.sleep(linger)
        with _CAP_LOCK:
            if gen != _CAP_GEN:
                return          # 期间又来了新字幕（下一句/下一轮）→ 不清
        try:
            sock.sendto(b"CAPE", (ip, port))
        except Exception:
            pass

    threading.Thread(target=_run, daemon=True).start()


def send_caption_cmd(sock, text):
    """不发音频、只让屏幕显示一段文字（"离线提醒"专用）。

    ★★为什么不能复用 TXT 帧（2026-12-04 晚，用户："定时任务在休眠状态也没有语音提醒，
      而且屏幕没有显示，还是眼睛的画面"）：
      固件里 TXT 字幕帧被 `asrActive` 门控 —— 只有卧倒开麦期间才认。机器人**站着**时
      语音通道是关的，字幕帧直接被丢，屏幕当然还停在眼睛页。
      而 CMD 帧在那道门控【之前】，站着也一定能到 → 所以借 CMD 通道送一条 `cap` 命令。

    ★★为什么站着不能直接"说话"就完事（这是硬件约束，不是没做）：
      `MIC_SD(GPIO7)` 与 `M1_EN` 同脚，开 I2S 期间 motor1 的使能被 I2S 接管。
      站立平衡时开麦 = 一边轮子掉力 = 摔。所以站立态**物理上**只能显示文字 + 表情，
      声音只能等卧倒（asrActive=1）或下次开麦补播。

    ★为什么走 GB2312：固件的字幕页按 GB2312 解码（TXT 帧就是这么发的），
      `send_esp_cmd` 发的是 UTF-8，中文会变成乱码。
    """
    try:
        gb = text.encode("gb2312", errors="ignore").replace(b"=", b"\xa3\xac")[:120]
        if gb:
            sock.sendto(b"CMDcap" + gb, (ESP32_IP, ESP32_PORT))
            return True
    except Exception as e:
        print(f"[CAP ] 文字提醒下发失败: {type(e).__name__}: {e}")
    return False


# （摇一摇唤醒的运行时状态已随功能移除，2026-12-20，见上面"摇一摇唤醒（已移除）"注记）


# ===================== 电量（2026-12-05）=====================
# ★★为什么由网关"轮询"、而不是固件定时主动上报：
#   固件的 CMD 通道不受 asrActive 门控（**站着也能收**），所以网关问一次它就答一次，
#   站着/卧倒都能拿到数。反过来让固件自己定时往上发，会跟音频包抢同一个 socket，
#   还得改协议头 —— 完全没必要。
# ★★为什么 3 分钟：用户口径"每隔 3 分钟检测一次电量"。锂电从 30% 掉到 10% 通常
#   十几分钟以上，3 分钟足够触发提醒，又不会把 UDP 通道刷满（那会干扰音频抖动）。
# ★★"主动提醒但不过频"= 两道闸：① 低于 10% 才提；② 提醒后 30 分钟内不再提，
#   直到它真的被充上电（pct 回到 15% 以上才复位）。否则插着充电线时它会念个不停。
BATT = {"pct": -1, "vbat": 0.0, "t": 0.0, "low_at": 0.0}
BATT_POLL_S       = 180.0     # 轮询周期（用户口径 3 分钟）
BATT_STALE_S      = 600.0     # ★超过 10 分钟没更新就当"不知道"，别拿一小时前的数糊弄人
BATT_LOW_PCT      = 10        # ★低于它主动提醒（用户口径）
BATT_LOW_REPEAT_S = 1800.0    # ★提醒限频：半小时一次
BATT_WORDS = ("电量", "多少电", "几格电", "还有电", "电池", "要充电", "没电", "电够",
              # ★2026-12-23 英文口语问法（"问电量"英文版实测漏得最多，宁可写宽）
              "battery", "how much charge", "charge left", "charge do",
              "power left", "how much power", "battery level", "juice",
              "need charging", "need charge", "recharge")


def batt_fresh():
    """电量数据还新不新鲜（固件回过 STAT 且没超时）。"""
    return BATT["pct"] >= 0 and (time.perf_counter() - BATT["t"]) < BATT_STALE_S


def batt_text(en=False):
    """把电量说成人话 —— 分档，别每次都同一句。"""
    pct = BATT["pct"] if batt_fresh() else -1
    if en:
        if pct < 0:
            return "I just asked but no answer yet. Try again in a moment."
        if pct >= 60:
            return f"Battery {pct} percent. Plenty left, let's play!"
        if pct >= 30:
            return f"Battery {pct} percent. Enough for a while."
        if pct >= BATT_LOW_PCT:
            return f"Battery {pct} percent. Getting low, remember to charge."
        return f"Only {pct} percent left. Charge me quick or I'll fall down!"
    if pct < 0:
        return "刚问过它还没回我，等一会儿再问一次吧。"
    if pct >= 60:
        return f"电量{pct}%，还很足，随便玩。"
    if pct >= 30:
        return f"电量{pct}%，够我玩好一会儿。"
    if pct >= BATT_LOW_PCT:
        return f"电量{pct}%，不多了，记得充电。"
    return f"只剩{pct}%了，快充吧，不然我就要趴下了。"




def time_text(en=False):
    n = datetime.datetime.now()
    h, m = n.hour, n.minute
    if en:
        ampm = "AM" if h < 12 else "PM"
        return f"It's {h % 12 or 12}:{m:02d} {ampm}."
    minute_zh = ("零" + _num_to_zh(m)) if m < 10 else _num_to_zh(m)
    return f"现在是{_num_to_zh(h)}点{minute_zh}分。"


# ===================== GM* 固件事件分发（9.66c 起只剩转盘路由）=====================
# ★9.66c 顶牛游戏已按业主要求整体删除（网关侧工具/状态/台词全撤；固件 gm 模式
#   代码保留但无人触发 = 死代码，不用刷机）。_gm_evt_announce 只剩一件事：
#   把转盘的 GMSPIN 事件转给转盘状态机。其余 GM* 一律忽略。
def _gm_evt_announce(msg, tx_sock):
    try:
        if msg[4:].split(",")[0] == "GMSPIN":
            _js_evt_announce(msg, tx_sock)
    except Exception as e:
        print(f"[GM ] 事件分发失败: {e}")


# ===================== 裁判转盘「真心话大冒险」（2026-12-30，9.60）=====================
# 玩法：小派卧倒桌子中央当转盘（固件 js=<人数>），轮子差速自转，最后【精确停在某个玩家
#   的座位方向】（2 人 180° / 3 人 120°，固件陀螺投影积分+闭环锁定）。停稳发
#   EVT:GMSPIN,<号>；被指的人自己喊「真心话」或「大冒险」，LLM 现场出题/出任务；
#   答完喊「过」换下一位喊「转起来」。
# 状态机（语音逐轮驱动）：0=off 1=问人数 2=等喊转 3=转盘中 4=等选真心话/大冒险 5=等答完/过
_JS = {"state": 0, "players": 0, "next": 1, "who": 0, "hist": []}
_JS_WORDS  = ("真心话", "大冒险", "转盘")
# ★2026-12-30 游戏播报专用语气：Qwen3-TTS 没有原生语速参数（instruct 是唯一入口），
#   业主嫌游戏播报"太慢、像唱的" → 播报统一快语速、不唱腔；台词也整体砍短。
_JS_INSTRUCT = "用较快的语速、干脆利落、自然平稳的语气说，不要唱腔、不要拖长音、不要夸张起伏"

# ★★2026-12-30 TTS 结果缓存 + 游戏台词预热（业主："可以先把语音生成好？现在特别不流畅"）：
#   Qwen 合成一句要 1~3.5s，游戏里一问一答全在等合成 → 特别卡。固定台词（规则/催转/
#   指认/点评/收摊）在背景线程提前合成进缓存，speak_direct 命中缓存 = 零合成延迟。
_TTS_CACHE = {}
_TTS_CACHE_LOCK = threading.Lock()

# ★9.65d 预载让路机制：开机预载线程 70 条台词背靠背抢 _TTS_SYNTH_LOCK，Python 锁
#   交接不公平（两行之间只有 ~0.2s 窗口），业主开机就说话时实时合成会被连续饿掉
#   好几条（实测合成 1.2s 被拖到 5.9s——这就是"开机头几分钟回复特别慢"的根源，
#   仿真器/真机同病）。修法：call_llm_stream / speak_direct 每次刷新"最近有人在
#   用"时间戳；预载每条台词前检查，8s 内有人用过就暂停预载，让实时合成先走。
_LAST_VOICE_ACT = [0.0]

def _voice_activity():
    """标记"真人在用"（刷新活动时间戳，预载据此让路）。"""
    _LAST_VOICE_ACT[0] = time.perf_counter()


def _tts_cached_pcm(text, instruct=None, *, prewarm=False):
    """同 (instruct, text) 直接复用 PCM；没有就合成并入库。
    ★9.60j 合成+语气覆盖整体持锁：否则预热/播报两线程并发会把 CUDA 打炸
    （device-side assert，上下文报废直到重启进程）；语气覆盖也可能串到别的句子。
    ★9.65d 让路：prewarm=True 的调用（开机/游戏台词预载）在真人活跃（8s 内）时
      锁外等待；非预载调用等锁期间持续刷新活跃标记 —— 否则等锁超过 8s 后预载
      会插回来继续饿实时合成（首版让路机制实测反而拖到 11s 的教训）。"""
    key = (instruct or "", text)
    with _TTS_CACHE_LOCK:
        hit = _TTS_CACHE.get(key)
    if hit is not None:
        return hit
    global _TTS_INSTRUCT_OVR
    if not prewarm:
        _voice_activity()
    _t_lock0 = time.perf_counter()
    while True:
        if prewarm and time.perf_counter() - _LAST_VOICE_ACT[0] < 8.0:
            time.sleep(0.5)            # 真人活跃，预载在锁外等
            continue
        if _TTS_SYNTH_LOCK.acquire(timeout=0.5):
            break
        if not prewarm:
            _voice_activity()          # 等锁也要算"真人在用"，预载持续让路
    _t_gen0 = time.perf_counter()
    _old = _TTS_INSTRUCT_OVR
    if instruct:
        _TTS_INSTRUCT_OVR = instruct
    try:
        pcm_bytes, *_ = text_to_pcm(text)   # RLock 同线程重入，不会自锁
    finally:
        _TTS_INSTRUCT_OVR = _old
        _TTS_SYNTH_LOCK.release()
        if os.environ.get("TTS_DBG"):
            print(f"[TTS DBG] 锁等待 {(_t_gen0-_t_lock0):.2f}s "
                  f"合成 {time.perf_counter()-_t_gen0:.2f}s prewarm={prewarm} "
                  f"「{text[:16]}」")
    if pcm_bytes:
        with _TTS_CACHE_LOCK:
            if len(_TTS_CACHE) > 96:
                _TTS_CACHE.clear()          # 简单防膨胀（一条 3s 线 ≈ 96KB）
            _TTS_CACHE[key] = pcm_bytes
    return pcm_bytes


def _js_rules(n):
    return (f"{n}人局！轮到谁谁喊「转起来」，停在谁面前谁中招！"
            f"1号就是正对的这位——1号，转起来！")


def _js_prewarm(texts):
    """背景线程把一批游戏台词预合成进 TTS 缓存（不占说话线程）。
    ★先让 2.5s：开场白正要合成，别让预热抢在它前面占住合成锁。"""
    def _w():
        time.sleep(2.5)
        for t in texts:
            try:
                _tts_cached_pcm(t, _JS_INSTRUCT, prewarm=True)   # ★9.65d 同样让路
            except Exception as e:
                print(f"[JS ] 预热失败: {e}")
        print(f"[JS ] 台词预热完成 ×{len(texts)}")
    threading.Thread(target=_w, daemon=True).start()
_JS_CMTS   = ("哼，勉强给过。", "就这水平？下轮精神点！",
              "切，无聊。下一个！", "全桌人都听见了，赖不掉了！")




def _js_shutdown(tx_sock, why):
    send_esp_cmd(tx_sock, "js=0")
    send_esp_cmd(tx_sock, "act3")               # 裁判退场：爬起来恢复平衡
    _JS.update(state=0, players=0, next=1, who=0)
    print(f"[JS ] 收摊（{why}）→ js=0 + act3")


def _js_llm(kind, who):
    """LLM 现场出一条真心话问题 / 大冒险任务（与近几条不重复）。失败返回 None。"""
    if kind == "truth":
        req = ("给玩家出一道【真心话问题】：一句话、20字以内、朋友聚会敢答的好玩问题，"
               "别涉及隐私雷区（恋爱细节/身体/家庭矛盾）。")
    else:
        req = ("给玩家出一个【大冒险任务】：一句话、20字以内、必须【在桌边坐着就能完成】的"
               "小表演（学动物叫/做鬼脸/模仿在座的某个人等），不许离座、不许危险动作。")
    hist = "；".join(_JS["hist"][-5:])
    sys = ("你是聚会游戏「真心话大冒险」的出题裁判，人设是傲娇的小学生机器人。"
           + req + "不要和最近出过的重复（" + (hist if hist else "无") +
           "）。只输出题目本身，不要任何前后缀、引号或序号。")
    try:
        client = get_llm_client()
        rsp = client.chat.completions.create(
            model=LLM_MODEL, temperature=1.0, max_tokens=60, timeout=10,
            messages=[{"role": "system", "content": sys},
                      {"role": "user", "content": "出题"}])
        lines = (rsp.choices[0].message.content or "").strip().splitlines()
        s = lines[0].strip().strip('"「」') if lines else ""
        if s:
            _JS["hist"].append(s)
            _JS["hist"] = _JS["hist"][-8:]
        return s or None
    except Exception as e:
        print(f"[JS ] LLM 出题失败: {e}")
        return None


def _js_evt_announce(msg, tx_sock):
    """EVT:GMSPIN,<号>（0=转盘失败）→ 播报指认。接收线程里调用，不卡收包。"""
    try:
        if _JS["state"] < 2:
            print(f"[JS ] 忽略局外 {msg}")
            return
        who = msg[4:].split(",")[1].strip()
        if who in ("0", ""):
            say = "卡住了，再喊一次「转起来」！"
            _JS["state"] = 2
            _note_evt("转盘卡住没停稳")
        else:
            _JS["who"] = int(who)
            say = f"叮——{_JS['who']}号！真心话还是大冒险？"
            _JS["state"] = 4
            _note_evt(f"转盘停稳，指到了{_JS['who']}号")
        print(f"[JS ] {msg} → 「{say}」")
        speak_direct(say, tx_sock, caption=True, instruct=_JS_INSTRUCT)
    except Exception as e:
        print(f"[JS ] 指认播报失败: {e}")



# ========== ★LLM 工具层（9.63 架构重构：正则意图层整体移除，LLM tool use 全面接管）==========
# 业主口径：VAD 之后限制更少，所有意图（动作/查询/游戏/屏幕）由 LLM 通过工具调用决定；
#   工具执行后由程序播固定应答（模型不替程序报结果），闲聊则走原流式管线。
# ★工具应答尽量复用 _TTS_CACHE（P3 启动全量预载），首次播报零合成延迟。
_HG = {"on": False}                      # 沙漏计时中标记（hourglass 工具 + EVT:HG 维护）
_EVENT_NOTES = []                        # 异步固件事件备忘，下一轮注入 LLM 状态块后清空
_TOOL_PENDING = []                       # call_llm_stream 检出的工具调用 [(name, args)]
_TOOLS_OK = True                         # DeepSeek 接口不支持 tools 时自动降级为纯聊天


def _note_evt(txt):
    """固件异步事件 → 备忘下一轮 LLM（不动 conversation_history，避免 user/assistant 错位）。"""
    _EVENT_NOTES.append(txt)


def _state_block():
    """每次 LLM 调用注入的机器人状态块（电量/游戏局/计时器/刚发生的事件）。"""
    bits = []
    if batt_fresh():
        bits.append(f"电量{BATT['pct']}%")
    if _JS["state"] >= 1:
        st = {1: "已趴下当转盘、等报人数", 2: "局已开、等玩家喊转",
              3: "转盘正在转", 4: f"刚指到{_JS['who']}号、等他选真心话/大冒险",
              5: f"{_JS['who']}号答题中、答完喊过"}.get(_JS["state"], "")
        bits.append(f"真心话大冒险局进行中（{_JS['players']}人，{st}）")
    if _HG["on"]:
        bits.append("沙漏计时中")
    notes = ""
    if _EVENT_NOTES:
        notes = "刚发生：" + "；".join(_EVENT_NOTES) + "。"
        _EVENT_NOTES.clear()
    if not bits and not notes:
        return ""
    return "\n【机器人状态】" + "，".join(bits) + ("。" if bits else "") + notes


def _js_state_say():
    """转盘状态不对时的引导话术（工具返回给 LLM 转述/程序直说）。"""
    return {0: "还没开局呢，想玩就喊我玩真心话大冒险。",
            1: "先告诉我几个人玩，两个还是三个？",
            3: "转盘还在转，等它停。"}.get(_JS["state"])


# ---- 工具实现（返回 (say, caption[, instruct]) 或 None=动作型只 beep 不说话）----

def _t_go(args, tx_sock):
    cm = float(args.get("cm") or 0)
    if abs(cm) < 2:
        return ("走多远？给我个厘米数。", True)
    cm = max(-300.0, min(300.0, cm))
    _tmo = min(abs(cm) / 100.0 / 0.30 + 6.5, 25.0)
    _vc_set_busy(_tmo, f"走{cm:g}cm")
    _vc_arm_evt("go", f"go={cm:g}", _tmo, f"走{cm:g}cm", tx_sock)
    return None


def _t_turn(args, tx_sock):
    deg = float(args.get("deg") or 0)
    if abs(deg) < 5:
        return ("转多少度？给我个度数。", True)
    deg = max(-1080.0, min(1080.0, deg))
    _tmo = deg * 0.05 + 7.0
    _vc_set_busy(_tmo, f"转{deg:g}度")
    _vc_arm_evt("turn", f"turn={deg:+g}", _tmo, f"转{deg:g}度", tx_sock)
    return None


def _t_lie(args, tx_sock):
    play_ack_beep(tx_sock)
    SLEEP_REQ.set()                      # 与"退下/闭嘴"同一条主循环收尾路径（=lie）
    return None


def _t_stand(args, tx_sock):
    send_esp_cmd(tx_sock, "act3")        # ★不说话：act3 一开固件回收 I2S，半句会被截成"咔"
    return None


def _t_celebrate(args, tx_sock):
    send_esp_cmd(tx_sock, "celeb")       # 固件随机庆祝1/2；躺着会先起立再补做
    return None


def _t_jump(args, tx_sock):
    _ev = _VC_EVT["act"]
    _ev.clear()
    play_ack_beep(tx_sock)
    send_esp_cmd(tx_sock, "jump")
    speak_direct(_VC_JUMP_SAY, tx_sock, caption=True)
    _vc_set_busy(6.0, "跳")

    def _jwait():
        try:
            _ev.wait(5.0)
        finally:
            _vc_clear()

    threading.Thread(target=_jwait, daemon=True).start()
    return None


def _t_dance(args, tx_sock, esp_ip=None, esp_port=None):
    music = _gen_music_pcm(13.0)
    ip = esp_ip or ESP32_IP
    port = esp_port or ESP32_PORT

    def dance_worker():
        try:
            st = PcmStreamer(tx_sock, ip, port)
            st.send(music)
            st.send_silence(50)          # ★静音垫必须紧跟音乐，防 DMA 断流循环尾音
            time.sleep(1.2)              # 等稳态判定（actGate 要连续 0.3s 站稳）
            send_esp_cmd(tx_sock, "act1")
            time.sleep(5.4)
            send_esp_cmd(tx_sock, "act2")
            time.sleep(2.7)
            send_esp_cmd(tx_sock, "act1")
            time.sleep(4.9)
            st.send_silence(50)
            st.close(timeout=10.0)
            print("[TOOL] 跳舞 完成")
        except Exception as e:
            print(f"[TOOL] 跳舞 线程异常: {e}")

    _vc_set_busy(16.0, "跳舞")           # ★busy 必须先于 worker，防音乐回环被当成说话
    threading.Thread(target=dance_worker, daemon=True).start()
    return None


def _t_skate(args, tx_sock):
    steps = [("skate=1", None, 2.0), ("go=100", "go", 22.0), ("turn=180", "turn", 16.0),
             ("go=100", "go", 22.0), ("turn=180", "turn", 16.0), ("skate=0", None, 1.0)]
    play_ack_beep(tx_sock)
    _vc_routine(steps, 60.0, "滑冰表演", tx_sock)
    return None


def _t_sad(args, tx_sock):
    def sorry_worker():
        ev = _VC_EVT["act"]
        try:
            send_esp_cmd(tx_sock, "face=5")
            ev.clear()
            send_esp_cmd(tx_sock, "lie")
            ev.wait(5.0)
            time.sleep(0.8)
            ev.clear()
            send_esp_cmd(tx_sock, "sob")
            speak_direct("呜……呜呜……呜呜呜……", tx_sock, caption=False)
            ev.wait(5.0)
            time.sleep(0.4)
            ev.clear()
            send_esp_cmd(tx_sock, "act3")
            ev.wait(10.0)
        finally:
            _vc_clear()

    _vc_set_busy(20.0, "难过")
    threading.Thread(target=sorry_worker, daemon=True).start()
    return None


def _t_happy(args, tx_sock):
    _cmd = random.choice(("act1", "act2"))

    def happy_worker():
        ev = _VC_EVT["act"]
        try:
            send_esp_cmd(tx_sock, "face=3")
            ev.clear()
            send_esp_cmd(tx_sock, _cmd)
            speak_direct("啦啦啦，啦啦啦。", tx_sock, caption=False)
            ev.wait(16.0)
        finally:
            _vc_clear()

    _vc_set_busy(20.0, "开心")
    threading.Thread(target=happy_worker, daemon=True).start()
    return None


def _t_face(args, tx_sock):
    mood = int(float(args.get("mood") or 0))
    if mood < -1 or mood > 6:
        return ("表情我只有闭眼/平静/专注/笑/兴奋/困/晕这几种哦。", True)
    send_esp_cmd(tx_sock, f"face={mood}")
    time.sleep(0.15)
    return (FACE_REPLY.get(mood, "好。"), False)   # caption=False：屏幕留给表情页


def _t_pack(args, tx_sock):
    n = args.get("pack")
    if n is None or n == "":
        send_esp_cmd(tx_sock, "packt")
        return ("好嘞，给你换一套，看看顺眼不。", False)
    n = int(float(n))
    if n not in (0, 1, 2):
        return ("表情包只有经典、卡通、戴眼镜三套哦。", True)
    send_esp_cmd(tx_sock, f"pack={n}")
    time.sleep(0.15)
    return (("好，给你换回经典那一套。", False) if n == 0 else
            ("好，给你换成卡通那一套。", False) if n == 1 else
            ("好，给你换成戴眼镜那套。", False))


def _t_height(args, tx_sock):
    act = str(args.get("action") or "")
    if act in ("up", "down"):
        sgn = "+" if act == "up" else "-"
        send_esp_cmd(tx_sock, f"sgo={sgn}3", repeat=1)
        _vc_set_busy(2.0, "高度")
        return (("好，升高一点。" if act == "up" else "好，我低一点。"), True)
    if act in ("max", "min"):
        send_esp_cmd(tx_sock, f"sgt={10 if act == 'max' else 0}", repeat=1)
        _vc_set_busy(2.0, "高度")
        return (("升到最高啦。" if act == "max" else "降到最低啦。"), True)
    return ("升高还是降低呀？", True)


def _t_voice(args, tx_sock):
    name = str(args.get("name") or "").strip()
    if not name or name in ("list", "列表", "清单"):
        return ("我一共九种音色——Aiden、Serena、Vivian、Uncle Fu、Dylan、Eric、"
                "Ryan、Ono Anna、Sohee，说一个我就换。", True)
    hit = name if name in TTS_VOICE_DESC else None
    if not hit:
        low = name.lower()
        for alias, vname in _VOICE_ALIAS_PAIRS:
            if alias.lower() in low or low in alias.lower():
                hit = vname
                break
    if not hit:
        return (f"没有叫{name}的音色哦，可选的有 Aiden、Serena、Vivian、Uncle Fu、"
                "Dylan、Eric、Ryan、Ono Anna、Sohee。", True)
    global QWEN_TTS_SPK
    QWEN_TTS_SPK = hit
    return (f"好，换成{TTS_VOICE_DESC.get(hit, hit)}了。", True)


def _t_battery(args, tx_sock):
    if not batt_fresh():
        try:
            send_esp_cmd(tx_sock, "battq")
        except Exception:
            pass
        _w0 = time.perf_counter()
        while not batt_fresh() and time.perf_counter() - _w0 < 0.6:
            time.sleep(0.03)
    _bt = batt_text()
    print(f"[BATT] 工具查询 → {_bt}")
    return (_bt, True)


def _t_time(args, tx_sock):
    return (time_text(), True)


def _t_ruler(args, tx_sock):
    send_esp_cmd(tx_sock, "ruler")
    time.sleep(0.15)
    return ("变尺子了：428 像素正好 65 毫米，1 毫米一格。", False)


def _t_level(args, tx_sock):
    send_esp_cmd(tx_sock, "level")
    time.sleep(0.15)
    return ("水平尺开了。要把它记成水平，就说把这个当水平。", False)


def _t_level_zero(args, tx_sock):
    send_esp_cmd(tx_sock, "lvlzero")
    time.sleep(0.15)
    return ("好，现在这个姿态就是零度。", False)


def _t_level_cal(args, tx_sock):
    send_esp_cmd(tx_sock, "lvlcal")
    time.sleep(0.15)
    return ("好，重新校准。把屏幕立起来放稳。", False)


def _t_view_exit(args, tx_sock):
    send_esp_cmd(tx_sock, "eyev")
    time.sleep(0.15)
    return ("好，回表情。", False)


def _t_hourglass(args, tx_sock):
    mins = args.get("minutes")
    if mins is None:
        return ("要计时几分钟呀？说「变成沙漏，计时三分钟」就行。", False)
    secs = int(round(float(mins) * 60.0))
    secs = max(1, min(7200, secs))
    send_esp_cmd(tx_sock, f"hg={secs}")
    _HG["on"] = True
    time.sleep(0.15)
    _m = secs / 60.0
    return (f"开始倒计时啦，{_m:g} 分钟。我往缸里倒颗粒，堆满就是时间到，"
            "摇我一下，里面会晃哦。", False)


def _t_judge_start(args, tx_sock):
    n = args.get("players")
    if _JS["state"] == 3:
        return ("转盘还在转，等它停。", True)
    if not n or int(float(n)) < 2:
        _JS["state"] = 1
        _js_prewarm(["快喊「转起来」！", "两个人还是三个人？最多三个人。",
                     "转起来咯——叮叮当当～", "还在转，等它停。"])
        return ("好，我趴中间当转盘。几个人玩？", True, _JS_INSTRUCT)
    n = min(3, max(2, int(float(n))))
    send_esp_cmd(tx_sock, f"js={n}")
    _JS["players"] = n
    _JS["next"] = 1
    _JS["state"] = 2
    print(f"[TOOL] {n} 人局 → js={n}")
    _js_prewarm([f"叮——{i}号！真心话还是大冒险？" for i in range(1, n + 1)]
                + [c + f"轮到{i}号啦——喊「转起来」！"
                   for c in _JS_CMTS for i in range(1, n + 1)])
    return (_js_rules(n), True, _JS_INSTRUCT)


def _t_judge_spin(args, tx_sock):
    if _JS["state"] < 2:
        return (_js_state_say() or "先开局再转呀。", True, _JS_INSTRUCT)
    send_esp_cmd(tx_sock, "jsp=1")
    _JS["state"] = 3
    _JS["t"] = time.perf_counter()
    print("[TOOL] jsp=1 → 转盘中（等 EVT:GMSPIN）")
    return ("转起来咯——叮叮当当～", True, _JS_INSTRUCT)


def _t_judge_pick(args, tx_sock):
    kind = "truth" if str(args.get("kind") or "").startswith(("truth", "真")) else "dare"
    who = _JS["who"] or _JS["next"]
    q = _js_llm(kind, who)
    if not q:
        q = "你最尴尬的一次经历是什么？" if kind == "truth" else "模仿在座任何一个人的说话语气！"
    _JS["state"] = 5
    print(f"[TOOL] {kind} → 「{q}」")
    return (f"{who}号，{'真心话：' if kind == 'truth' else '大冒险：'}{q}", True, _JS_INSTRUCT)


def _t_judge_next(args, tx_sock):
    if _JS["state"] < 2:
        return (_js_state_say() or "还没开局呢。", True, _JS_INSTRUCT)
    _JS["next"] = _JS["next"] % max(_JS["players"], 2) + 1
    _JS["state"] = 2
    return (random.choice(_JS_CMTS) + "轮到" + str(_JS["next"]) + "号啦——喊「转起来」！",
            True, _JS_INSTRUCT)


def _t_judge_foul(args, tx_sock):
    q = _js_llm("dare", _JS["who"]) or "对着桌子大喊三声我是小猪！"
    return (f"耍赖？罚{_JS['who'] or _JS['next']}号，{q}", True, _JS_INSTRUCT)


def _t_stop_games(args, tx_sock):
    _js_shutdown(tx_sock, "工具停局")
    _HG["on"] = False
    return ("哼，散就散，趴得我累死了。", False, _JS_INSTRUCT)


def _t_no_reply(args, tx_sock):
    return None                          # 模型判定不该接话（环境杂音等）→ 沉默


# ---- 工具 schema（DeepSeek function calling，OpenAI 兼容格式）----
_TOOLS_SPEC = [
    {"type": "function", "function": {"name": "go", "description": "前进/后退指定距离。cm 正=前进 负=后退",
                                      "parameters": {"type": "object", "properties": {
                                          "cm": {"type": "number", "description": "厘米，2~300"}}}}},
    {"type": "function", "function": {"name": "turn", "description": "原地转身。deg 正=左转 负=右转",
                                      "parameters": {"type": "object", "properties": {
                                          "deg": {"type": "number", "description": "度，5~1080"}}}}},
    {"type": "function", "function": {"name": "lie_down", "description": "卧倒趴下（用户说趴下/卧倒/退下/闭嘴/别动了）"}},
    {"type": "function", "function": {"name": "stand_up", "description": "起立站好（用户说起立/站起来）"}},
    {"type": "function", "function": {"name": "celebrate", "description": "做一个随机庆祝动作（庆祝一下/扭一个/显摆一下）"}},
    {"type": "function", "function": {"name": "jump", "description": "跳一下（其实跳不起来，会自嘲）"}},
    {"type": "function", "function": {"name": "dance", "description": "跳一段卡点舞（配乐+转身扭身）"}},
    {"type": "function", "function": {"name": "skate_show", "description": "滑冰表演（开滑冰滑行转圈一整段）"}},
    {"type": "function", "function": {"name": "act_sad", "description": "难过表演（趴下抽泣再起立，用户说难过一个/哭一个）"}},
    {"type": "function", "function": {"name": "act_happy", "description": "开心表演（笑脸+啦啦啦+庆祝动作）"}},
    {"type": "function", "function": {"name": "set_face", "description": "换表情。mood: 0闭眼 1平静 2专注(生气/严肃) 3笑 4兴奋/惊讶 5难过/困 6晕 -1恢复跟随",
                                      "parameters": {"type": "object", "properties": {
                                          "mood": {"type": "integer"}}}}},
    {"type": "function", "function": {"name": "set_pack", "description": "换表情包画风。pack: 0经典 1卡通 2戴眼镜；不传=翻转一套",
                                      "parameters": {"type": "object", "properties": {
                                          "pack": {"type": "integer"}}}}},
    {"type": "function", "function": {"name": "set_height", "description": "调身高。action: up高一点/down低一点/max最高/min最低",
                                      "parameters": {"type": "object", "properties": {
                                          "action": {"type": "string", "enum": ["up", "down", "max", "min"]}}}}},
    {"type": "function", "function": {"name": "set_voice", "description": "换音色。name 传九种之一；传 list 报清单",
                                      "parameters": {"type": "object", "properties": {
                                          "name": {"type": "string"}}}}},
    {"type": "function", "function": {"name": "battery", "description": "查询机器人电量"}},
    {"type": "function", "function": {"name": "time_now", "description": "报当前时间"}},
    {"type": "function", "function": {"name": "ruler", "description": "屏幕变成尺子（量长度）"}},
    {"type": "function", "function": {"name": "level", "description": "屏幕变成水平尺"}},
    {"type": "function", "function": {"name": "level_zero", "description": "水平尺归零（把当前姿态记成0度）"}},
    {"type": "function", "function": {"name": "level_cal", "description": "水平尺轴向重新校准"}},
    {"type": "function", "function": {"name": "exit_view", "description": "从尺子/水平尺/沙漏退回表情页"}},
    {"type": "function", "function": {"name": "hourglass", "description": "沙漏计时器，堆满=时间到。minutes 必填",
                                      "parameters": {"type": "object", "properties": {
                                          "minutes": {"type": "number", "description": "分钟，1~120"}}}}},
    {"type": "function", "function": {"name": "judge_start", "description": "真心话大冒险转盘开局。players 2~3；不知道几个人就不传，程序会追问",
                                      "parameters": {"type": "object", "properties": {
                                          "players": {"type": "integer"}}}}},
    {"type": "function", "function": {"name": "judge_spin", "description": "转盘开转（玩家喊转起来/转）"}},
    {"type": "function", "function": {"name": "judge_pick", "description": "被指到的人选了真心话或大冒险，出题。kind: truth真心话/dare大冒险",
                                      "parameters": {"type": "object", "properties": {
                                          "kind": {"type": "string", "enum": ["truth", "dare"]}}}}},
    {"type": "function", "function": {"name": "judge_next", "description": "过/下一个，轮到下一位"}},
    {"type": "function", "function": {"name": "judge_foul", "description": "有人赖皮，出惩罚"}},
    {"type": "function", "function": {"name": "stop_games", "description": "收摊所有游戏（不玩了/退出游戏/散了吧）"}},
    {"type": "function", "function": {"name": "no_reply", "description": "输入是环境杂音/旁人说话/半截话，不该接话时调用（完全不出声）"}},
]

_TOOL_IMPL = {
    "go": _t_go, "turn": _t_turn, "lie_down": _t_lie, "stand_up": _t_stand,
    "celebrate": _t_celebrate, "jump": _t_jump, "dance": _t_dance,
    "skate_show": _t_skate, "act_sad": _t_sad, "act_happy": _t_happy,
    "set_face": _t_face, "set_pack": _t_pack, "set_height": _t_height,
    "set_voice": _t_voice, "battery": _t_battery, "time_now": _t_time,
    "ruler": _t_ruler, "level": _t_level, "level_zero": _t_level_zero,
    "level_cal": _t_level_cal, "exit_view": _t_view_exit, "hourglass": _t_hourglass,
    "judge_start": _t_judge_start, "judge_spin": _t_judge_spin,
    "judge_pick": _t_judge_pick, "judge_next": _t_judge_next,
    "judge_foul": _t_judge_foul, "stop_games": _t_stop_games, "no_reply": _t_no_reply,
}


def _exec_tool(name, args, tx_sock, esp_ip=None, esp_port=None):
    """执行一个工具，返回应答元组或 None。dance 需要 ip/port，单独透传。"""
    fn = _TOOL_IMPL.get(name)
    if fn is None:
        print(f"[TOOL] 未知工具 {name}")
        return ("这个我还不会。", True)
    if name == "dance":
        return fn(args, tx_sock, esp_ip, esp_port)
    return fn(args, tx_sock)


def _handle_tool_pending(user_text, tx_sock, esp_ip, esp_port):
    """执行本轮 LLM 检出的全部工具调用：逐个执行 → 固定应答入历史并播报。
    ★严格协议的 role:tool 消息不入对话历史（trim_history 只管 user/assistant 交替），
    用"assistant 应答摘要"代替 —— LLM 下一轮照样知道做过什么。"""
    global _TOOL_PENDING
    calls, _TOOL_PENDING = _TOOL_PENDING, []
    says = []
    names = []
    for name, args in calls:
        names.append(name)
        try:
            r = _exec_tool(name, args, tx_sock, esp_ip, esp_port)
        except Exception as e:
            print(f"[TOOL] {name} 执行异常: {e}")
            r = None
        if r:
            says.append((r[0], r[1] if len(r) > 1 else True,
                         r[2] if len(r) > 2 else None))
    if says:
        conversation_history.append({"role": "assistant", "content": says[0][0]})
    else:
        conversation_history.append({"role": "assistant",
                                     "content": "（" + "、".join(names) + "）"})
    trim_history()
    for say, cap, inst in says:
        time.sleep(0.15)
        speak_direct(say, tx_sock, caption=cap, instruct=inst)
    print(f"[TOOL] 执行 {names}，应答 {len(says)} 条")


def _prewarm_all():
    """★9.63/P3 固定台词启动全量预载：把所有程序固定应答在开机后台预合成进
    _TTS_CACHE（键=(instruct,text)，游戏台词必须带 _JS_INSTRUCT 才能命中播放时的键）。
    ★每条之间歇 0.2s —— 开机就猛灌合成会把 Qwen 引擎首次加载/首句合成卡在后面；
    后台慢慢来，几分钟内全部备好，之后任何程序应答零合成延迟。
    ★动态内容（电量/时间/LLM 出题）不预载，照常现合成（出题在开局时另有 _js_prewarm）。"""
    lines = [
        # 唤醒应答 / 通用
        *WAKE_REPLY_TEXTS,
        "等一下，我正在忙。",
        # 表情 / 表情包 / 高度 / 音色 / 屏幕
        *FACE_REPLY.values(),
        "好嘞，给你换一套，看看顺眼不。", "好，给你换回经典那一套。",
        "好，给你换成卡通那一套。", "好，给你换成戴眼镜那套。",
        "表情包只有经典、卡通、戴眼镜三套哦。",
        "好，升高一点。", "好，我低一点。", "升到最高啦。", "降到最低啦。",
        "升高还是降低呀？",
        "我一共九种音色——Aiden、Serena、Vivian、Uncle Fu、Dylan、Eric、"
        "Ryan、Ono Anna、Sohee，说一个我就换。",
        "好，回表情。", "变尺子了：428 像素正好 65 毫米，1 毫米一格。",
        "水平尺开了。要把它记成水平，就说把这个当水平。",
        "好，现在这个姿态就是零度。", "好，重新校准。把屏幕立起来放稳。",
        # 表演类
        _VC_JUMP_SAY, "啦啦啦，啦啦啦。", "呜……呜呜……呜呜呜……", "时间到啦！",
        # 计时器
        "开始倒计时啦，3 分钟。我往缸里倒颗粒，堆满就是时间到，摇我一下，里面会晃哦。",
        "要计时几分钟呀？说「变成沙漏，计时三分钟」就行。",
        # 真心话大冒险非语气台词
        "还没开局呢，想玩就喊我玩真心话大冒险。",
        "先告诉我几个人玩，两个还是三个？",
        "哼，散就散，趴得我累死了。",
        # 常用音色确认句（9 种全备）
        *[f"好，换成{d}了。" for d in TTS_VOICE_DESC.values()],
    ]
    # ★游戏台词走 _JS_INSTRUCT 语气（缓存键不同，要单独预热）
    lines_js = (
        [_js_rules(2), _js_rules(3), "快喊「转起来」！",
         "转起来咯——叮叮当当～", "还在转，等它停。", "先告诉我几个人玩呀。"]
        + [f"叮——{i}号！真心话还是大冒险？" for i in (1, 2, 3)]
        + [c + f"轮到{i}号啦——喊「转起来」！" for c in _JS_CMTS for i in (1, 2, 3)]
    )

    def _w():
        _LAST_VOICE_ACT[0] = time.perf_counter() - 99.0   # 开机没人用 → 立刻开跑
        time.sleep(6.0)                  # 让 TTS 引擎/网络先就绪，别抢首句
        n = 0
        for t in lines + lines_js:
            inst = _JS_INSTRUCT if t in lines_js else None
            try:
                _tts_cached_pcm(t, inst, prewarm=True)   # ★9.65d 锁内自带让路
                n += 1
            except Exception as e:
                print(f"[PRE ] 预热失败: {e}")
            time.sleep(0.2)
        print(f"[PRE ] ★固定台词全量预载完成 ×{n}")

    threading.Thread(target=_w, daemon=True).start()


# ========== 动作确认提示音（2026-12-22，用户口径）==========
#   「收到语音指令后不是说'好的'么，不如直接播放一个提示音，就不用生成 TTS 了」
#
#   ★★2026-12-22 深夜最终形态（用户提议：「这个声音是固定的，写在 ino 里面嘛」）——
#   提示音改由**固件本地合成播放**，PC 只发一条 7 字节命令 CMDbeep：
#     · 快：命令到达即响（原来要排队发 ~700ms 音频包）
#     · 无竞态：原来"PC 发短音频→紧接着发动作命令→固件关麦"存在 DMA 尾音竞态
#       （asrStop 只停喂数据不清 DMA，垫没播完就循环语音尾巴；垫从 200ms 加到 500ms
#        只能压概率，根治不了）。固件本地播完自己垫静音，彻底没有这个窗口。
#     · 不占音频通道：提示音不再挤占 20ms/包的下行带宽
#   ★固件实现见 test_balance2.ino 的 asrBeep()（execCommand "beep" 分支）。
def play_ack_beep(tx_sock):
    """动作指令确认：发 CMDbeep 让机器人本地响"叮-咚"，代替 TTS"好的"。
    ★自说自听窗口照占：提示音也会被机器人自己的麦克风收回来。"""
    global SELF_TALK_UNTIL
    SELF_TALK_UNTIL = time.perf_counter() + 60.0
    try:
        send_esp_cmd(tx_sock, "beep", repeat=1)   # repeat=1：响一声就够（3 连发会叠）
    finally:
        SELF_TALK_UNTIL = time.perf_counter() + SELF_TALK_TAIL_S


def speak_direct(text, tx_sock, caption=True, keep_caption=False, instruct=None):
    """直接说一句（不过 LLM）。
    ★instruct（2026-12-30）：临时覆盖 Qwen3-TTS 的语气指令 —— 合成期间置
    _TTS_INSTRUCT_OVR，完事恢复。用于游戏播报"语速快、不唱腔"（Qwen 没有原生
    语速参数，instruct 是唯一正规入口）。
    ★caption=False：**不发字幕**。用户口径（2026-12-04 晚）：
      「只要是发送命令的，就不显示文字界面了，直接去到表情界面，
        因为说明这是在指挥机器人做动作 而不是问答了」。
      ★为什么必须由这里关掉：固件在收到 CMD 时会自己收字幕（execCommand 第一行 eyesCaptionClear），
        但如果这句字幕是在**命令之后**发的（换表情的流程就是：先下发 face=3、再说话），
        字幕会把刚切好的表情重新盖回文字页 —— 用户看到的就是"说了笑一个，屏幕还是字"。
      ★只对"指挥动作"的回合关（换表情/换表情包）；普通问答照旧带字幕。
    ★keep_caption=True：这段播完**不要**自动收字幕（定时提醒用）。
      提醒是"要留在屏幕上的信息"——念完 1.2 秒就消失，用户一抬头啥也没有。
    ★★2026-12-05：全程占用自说自听窗口（SELF_TALK_UNTIL）。没有 AEC，本机说的
      每个字都会从上行回来；不挡的话"我来了"三个字会被当成用户问了一句"我来了"。"""
    global SELF_TALK_UNTIL
    _voice_activity()             # ★9.65d 预载让路标记
    # ★先设一个"远到未来"的哨兵：播放是阻塞的（TTS 合成 + UDP 推送），中途异常
    #   也要靠 finally 把它改成短尾 —— 用 60s 而不是无穷大，是为了万一 finally
    #   被进程级异常绕过时，最多静音 1 分钟也不会永久哑掉。
    SELF_TALK_UNTIL = time.perf_counter() + 60.0
    try:
        # ★★构造函数必须也在 try 里：PcmStreamer 要建 socket，万一失败（端口占用 /
        #   IP 未学到）就抛在 try 外面，finally 不会跑 → 那个 60s 哨兵会**真的**
        #   把网关静音一分钟。这种"保护机制反过来坑自己"的坑只能靠位置避免。
        streamer = PcmStreamer(tx_sock, ESP32_IP, ESP32_PORT)
        streamer.keep_caption = keep_caption
        if caption:
            send_caption(tx_sock, ESP32_IP, ESP32_PORT, text, 0)
        pcm_bytes = _tts_cached_pcm(text, instruct)   # ★9.60i 带缓存（预热过的台词零延迟）
        if pcm_bytes:
            streamer.send(pcm_bytes)
            streamer.send_silence(TAIL_SILENCE_PKTS)
        streamer.close()
    finally:
        SELF_TALK_UNTIL = time.perf_counter() + SELF_TALK_TAIL_S


def _batt_alert(tx_sock, pct):
    """低电主动提醒：能出声就出声（卧倒），出不了声就写屏幕（站着）。
    ★和定时提醒同一套口径：站着时 I2S 断电（MIC_SD 与 M1_EN 同脚），
      speak_direct 推过去的音频根本播不出来 —— 只能靠 CAP 帧写字。"""
    txt = f"电量只剩{pct}%了，记得充电。"
    if VOICE_STATE.get("on") and not busy_event.is_set():
        set_busy()
        try:
            # ★keep_caption：这条是"要留在屏上的信息"，念完别立刻收走
            speak_direct(txt, tx_sock, caption=True, keep_caption=True)
            print(f"[BATT] ★低电主动提醒（pct={pct}）→ 语音 + 字幕")
            return
        except Exception as e:
            print(f"[BATT] ★低电提醒播报失败（转屏幕）: {type(e).__name__}: {e}")
        finally:
            clear_busy()
    # ★★2026-12-05：**不先发 `lit`**。三个理由：
    #   ① 睡脸（闭眼）状态下字幕照样能显示，用不着先睁眼；
    #   ② 发 `lit` 会清掉 `eyeSleepy`，之后没有谁负责再睡回去 —— 它会一直睁着眼；
    #   ③ 若先发 `lit` 再发字幕，中间那次 execCommand 首行的 `eyesCaptionClear()`
    #      有把字幕清掉的风险（顺序坑已经栽过一次）。
    send_caption_cmd(tx_sock, txt)
    print(f"[BATT] ★低电主动提醒（pct={pct}）→ 屏幕文字（语音通道没开）")


def batt_loop(tx_sock):
    """电量轮询 + 低电提醒。★单起一个线程：主循环被 busy/休眠/录音切得七零八落，
    放在里面任何一次 continue 都会把它绕过（和提醒线程同一个道理）。"""
    last_poll = -1.0e9
    t_start = time.perf_counter()
    while not stop_flag:
        try:
            now = time.perf_counter()
            # ★开机头 60 秒每 10 秒问一次：这时固件可能还没从 HELLO 学到 PC 地址
            #   （第一包 STAT 会发到默认 192.168.4.2 然后丢掉）。等 3 分钟太久，
            #   用户一上来问"还有多少电"只会听到"还没回我"。
            interval = 10.0 if (now - t_start) < 60.0 else BATT_POLL_S
            if now - last_poll >= interval:
                last_poll = now
                send_esp_cmd(tx_sock, "battq")
            if batt_fresh():
                if BATT["pct"] <= BATT_LOW_PCT:
                    if now - BATT["low_at"] >= BATT_LOW_REPEAT_S:
                        BATT["low_at"] = now
                        _batt_alert(tx_sock, BATT["pct"])
                elif BATT["pct"] > BATT_LOW_PCT + 5:
                    # ★充上电就把"已提醒"复位：下次再掉到 10% 以下还要再提一次
                    BATT["low_at"] = 0.0
        except Exception as e:
            print(f"[BATT] 轮询线程异常（已吞掉，继续跑）: {type(e).__name__}: {e}")
        time.sleep(5.0)


def _hg_timeup_announce(tx_sock):
    """计时结束（固件 EVT:HG）→ 语音播报。接收线程另起短线程调用，避免卡住收包。"""
    try:
        _HG["on"] = False
        _note_evt("沙漏计时时间到")
        print("[HG ] 计时结束 → 语音播报「时间到啦！」")
        speak_direct("时间到啦！", tx_sock, caption=False)
    except Exception as e:
        print(f"[HG ] 时间到播报失败: {e}")


# ========== ★背单词模式（2026-12-05）==========
# ★★2026-12-23 整体移除（用户："不要学习英语功能了"）。英语学习改为对话即英语：
#   用户说英文它就全英文回（system prompt 语言条款 + 指令英文版），不再有独立"模式"。
#   word_drill.py / words.json 文件保留在磁盘上（无引用，可自行删除）。


# ========== 完整流水线 ==========
def recognize_llm_tts_reply_stream(rec, asr_stream, esp_ip, esp_port, tx_sock, meta):
    global _last_busy_clear_t, QWEN_TTS_SPK
    try:
        t_start = time.perf_counter()
        text, asr_cost = finalize_stream(rec, asr_stream, meta.get('pcm'))
        text, had_wake = strip_wake_phrase(text)
        text = _fix_asr_misheard(text)   # ★9.64 误听矫正（在所有闸门之前，日志能看见原话）
        # ★★2026-12-05 20:0x：**只喊了名字** → 本地应答，绝不送 LLM。
        #   判据见 is_wake_only() 上面那段（"小派。"剥不掉、卡在 2 字及格线上）。
        #   ★★★2026-12-22 冗余清理：wake_turn 机制已删（去唤醒化后恒为 False，
        #     meta['wake_turn'] 及相关分支一并移除；had_wake 保留 —— 用户习惯性
        #     说"小派小派"开头时，剥前缀 + 只喊名字回"在呢"仍生效）。
        if is_wake_only(text):
            print(f"[WAKE] 只喊了名字（定稿「{text}」）→ 本地应答，不送 LLM")
            speak_direct(random.choice(WAKE_REPLY_TEXTS), tx_sock)
            return
        # ★★2026-12-05：只剩一个标点（"。" "." "、"）→ 这是噪声被 VAD 切成了"一句话"，
        #   不是人话。绝不送 LLM：屏幕不闪字幕、不花钱、不污染上下文。
        #   ★喊了名字的仍然回一句"在" —— 那是唤醒应答（本地直说），和"把噪声当问题"无关。
        if text and not has_real_words(text):
            print(f"[ASR ] 只识别出标点「{text}」→ 按噪声忽略，不调 LLM")
            if had_wake:
                speak_direct(random.choice(WAKE_REPLY_TEXTS), tx_sock)
            return
        # ★★2026-12-21 无意义单词过滤（用户报：喊"小派小派"后总会定稿出一个 "yeah"）。
        #   顺序有讲究：先查黑名单（yeah 有 4 个字母，长度规则根本拦不住它），
        #   再查白名单放行（"对"只有 1 个字，没有白名单会被下面的长度规则拦掉）。
        #   ★黑名单命中【连"在"都不回】：喊了名字后跟一个"嗯"，那"嗯"只是
        #     嘴型/杂音，回"在"会变成机器人自问自答。
        _bare = _NON_WORD_RE.sub("", text).strip().lower()
        if _bare and _bare in _ASR_FILLER_WORDS:
            print(f"[ASR ] 无意义语气词「{text}」→ 跳过（不送 LLM）")
            if had_wake:
                speak_direct(random.choice(WAKE_REPLY_TEXTS), tx_sock)
            return
        if not text:
            if had_wake:
                print("[WAKE] 只喊了名字，回一句在")
                speak_direct(random.choice(WAKE_REPLY_TEXTS), tx_sock)
            else:
                print("[ASR ] 识别为空，跳过 LLM")
            return
        if had_wake:
            print(f"[WAKE] 唤醒并携带指令: “{text}”")
        print(f"[ASR ] 识别: “{text}”  (收尾耗时 {asr_cost:.3f}s)")
        send_caption(tx_sock, esp_ip, esp_port, text, 1)   # ★屏幕先显示"你说了什么"
        stats.record("asr", asr_cost)
        t_asr_end = time.perf_counter()

        # ★★9.63 LLM tool use 全面接管：ASR 卫生过滤之后不再有任何正则意图层，
        #   一切意图交给模型 —— 动作/查询/游戏/屏幕调工具（_handle_tool_pending
        #   执行并播固定应答），闲聊走下面的流式管线。
        if _vc_busy_left() > 0:
            print(f"[VC ] 忙（{_VC['label']} 还剩 {_vc_busy_left():.1f}s）→ 丢弃「{text}」")
            if had_wake:
                speak_direct(say_bi(text, "等一下，我正在忙。", "Hang on, I'm busy."),
                             tx_sock, caption=False)
            return

        # ★2026-12-23 记忆 v2：LLM 全权处理（<MEM> 标签协议，见 call_llm_stream）。
        streamer = PcmStreamer(tx_sock, esp_ip, esp_port)
        sentence_q = queue.Queue()
        llm_first = None
        llm_total = 0.0
        sentence_count = 0
        tts_state = {"sum": 0.0, "synth_count": 0, "empty": 0}

        def tts_worker():
            while True:
                sentence = sentence_q.get()
                if sentence is None:
                    return
                # ★2026-12-25 流式：Qwen 边生成边发（首块 ~0.8s 就能开播）。
                #   字幕/音频只递一次；非 Qwen 引擎 on_chunk 不被调用 → 走旧路径整句发。
                _sent = {"cap": False}

                def _emit_chunk(_b):
                    if not _sent["cap"]:
                        _sent["cap"] = True
                        send_caption(tx_sock, esp_ip, esp_port, sentence, 0)
                    streamer.send(_b)

                pcm_bytes, t_synth, t_rs, t_total = text_to_pcm(sentence, on_chunk=_emit_chunk)
                if t_total > 0:
                    stats.record("tts_synth", t_synth)
                    stats.record("tts_rs", t_rs)
                    stats.record("tts_total", t_total)
                tts_state["sum"] += t_total
                preview = sentence if len(sentence) <= 24 else sentence[:24] + "…"
                if not pcm_bytes:
                    tts_state["empty"] += 1
                    print(f"[TTS WARN] 空音频，跳过: “{preview}”")
                    continue
                tts_state["synth_count"] += 1
                print(f"[TTS ] 句{tts_state['synth_count']}: “{preview}”  "
                      f"synth={t_synth:.3f}s rs={t_rs:.3f}s len={len(pcm_bytes)/PCM_BYTES*0.02:.2f}s")
                if not _sent["cap"]:
                    send_caption(tx_sock, esp_ip, esp_port, sentence, 0)  # ★先递字幕，再发音频
                    streamer.send(pcm_bytes)
                # ★★2026-12-23 第一句特殊照顾：句1 的段首抢跑洪峰（36 包）和句2 的
                #   合成赛跑 —— 合成是纯 Python 重活（分词/清洗/正则），会把发送总线
                #   的 GIL 抢走几百毫秒，洪峰发到一半卡住 → 机器人只有半截洪峰，
                #   播完就断粮 → 第一句的第一个词被"卡过去"。句2 起垫是满的，不怕。
                #   等"垫水位打满"再让出 CPU 去合成下一句（最多等 0.25s，听感无损：
                #   句2 反正要等句1 播完）。
                if tts_state["synth_count"] == 1:
                    _t0 = time.perf_counter()
                    while (streamer.total_pkts < TX_CUSHION
                           and time.perf_counter() - _t0 < 0.25):
                        time.sleep(0.01)

        tts_thread = threading.Thread(target=tts_worker, daemon=True)
        tts_thread.start()

        for sentence, elapsed in call_llm_stream(text):
            if sentence is None:
                llm_total = elapsed
                break
            sentence_count += 1
            if llm_first is None:
                llm_first = elapsed
            sentence_q.put(sentence)

        # ★9.63：模型这轮调了工具 → 执行工具并播固定应答（正文若已有则已进 TTS）
        if _TOOL_PENDING:
            sentence_q.put(None)
            tts_thread.join()
            streamer.close()
            _handle_tool_pending(text, tx_sock, esp_ip, esp_port)
            return

        sentence_q.put(None)
        tts_thread.join()
        tts_sum = tts_state["sum"]

        if streamer.queued_pkts == 0:
            print("[FWD ] 无音频可发送（模型沉默）")
            streamer.close()
            return

        streamer.send_silence(TAIL_SILENCE_PKTS)
        streamer.close()
        last_packet_done = time.perf_counter()
        first_packet_time = streamer.first_pkt_time or last_packet_done

        if llm_first is not None:
            stats.record("llm_first_sentence", llm_first)
        stats.record("llm_total", llm_total)

        user_latency  = t_asr_end - meta['t_last_speech']
        reply_latency = first_packet_time - meta['t_last_speech']
        e2e_latency   = last_packet_done - meta['t_first_speech']
        stats.record("user_latency", user_latency)
        stats.record("reply_latency", reply_latency)
        stats.record("e2e", e2e_latency)

        print(f"[TIME] #{meta['seg_idx']:04d} "
              f"ASR收尾={asr_cost:.3f}s "
              f"LLM首句={llm_first or 0:.3f}s LLM总={llm_total:.3f}s "
              f"TTS∑={tts_sum:.3f}s({sentence_count}句) 空句={tts_state['empty']} "
              f"说完→出字={user_latency:.2f}s 说完→首音={reply_latency:.2f}s 说完→结束={e2e_latency:.2f}s "
              f"断流={streamer.gap_seconds:.2f}s")

    except Exception as e:
        import traceback
        traceback.print_exc()
        print(f"[ERROR] seg#{meta.get('seg_idx')}: {e}")
    finally:
        time.sleep(0.2)
        clear_busy()


# ========== 主接收循环 ==========
def main():
    global ESP32_IP
    # ★★2026-12-22 单引擎：只加载定稿引擎；旧流式模型（2023 zipformer）已整体移除，
    #   加载失败直接退出（没有回退了），日志会写清缺哪个文件。
    #   rec 保留恒 None：休眠唤醒段（死代码，awake 恒 True 不进入）还引用它做自保护。
    rec = None
    t_sv = time.perf_counter()
    if load_offline_recognizer() is None:
        print(f"[ASR ] ★★定稿引擎 {ASR_ENGINE} 不可用 → 退出。"
              f"请检查 ASR_ENGINE 拼写，或把模型目录放到网关目录下。")
        return
    print(f"[ASR ] ★单引擎就绪：{_offline_kind} 整句定稿"
          f"（加载含预热 {time.perf_counter()-t_sv:.1f}s；旧流式已移除）")

    # ★语言策略由"有没有英文 TTS 模型"决定（顺带预热英文引擎，省掉首句 2~3s 加载）
    apply_tts_lang_policy()
    # ★9.63/P3：固定台词全量预载（后台线程，几分钟内备齐所有程序应答）
    _prewarm_all()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    sock.bind(("0.0.0.0", PC_LISTEN_PORT))
    sock.settimeout(0.5)
    tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # ★必须开广播，否则发 255.255.255.255 会报 WSAEACCES
    try:
        tx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    except OSError:
        pass
    print(f"[INFO] 本机地址 {LOCAL_IP}，子网广播 {SUBNET_BCAST}")
    threading.Thread(target=hello_loop, args=(tx_sock,), daemon=True).start()
    # ★保定器：busy 卡太久就强制放行（见 set_busy/busy_watchdog 的注释）
    threading.Thread(target=busy_watchdog, daemon=True).start()
    # ★2026-12-23：定时提醒线程已随提醒功能整体移除。
    # ★电量：每 3 分钟问一次固件，低于 10% 主动提醒（见 batt_loop / _batt_alert）
    threading.Thread(target=batt_loop, args=(tx_sock,), daemon=True).start()

    seg_idx = 0
    recording = False
    asr_stream = None
    pre_roll = deque(maxlen=PRE_ROLL_PKTS)
    silence = b"\x00" * PCM_BYTES
    # ★定稿要整段原始 PCM（流对象内部不给你取回来），所以边收边攒一份
    seg_pcm = bytearray()
    last_seq = None
    _voice_rearm = 0          # ★自愈计数：连续音频包数（见 RX 循环内的自愈补开麦）
    lost_count = 0
    rx_count = 0
    speech_count = 0
    silence_run = 0
    t_first_speech = None
    t_last_speech = None
    # ★2026-12-25 最近 1.0s(50 包) 的有声/静音轨迹 —— 滑动窗口静音判定（见录音分支）
    rec_ring = deque(maxlen=50)

    # ★★2026-12-21 去唤醒化：上电即对话态，永不休眠（awake 恒 True）。
    awake = True
    last_activity = 0.0
    # ★★2026-12-22 冗余清理：wake_stream/wake_listening/wake_buf/wake_pkt_count/
    #   sleep_silence_run/wake_build_t/_wake_dbg/t_last_sound/wake_turn_pending 已删
    #   （休眠唤醒监听移除后全部零引用。注意 wake_buf 那行引用的 WAKE_OVERLAP_PKTS、
    #     gate_now 旧初值引用的 WAKE_RMS_THRESHOLD 常量都已删 —— 残留会直接 NameError）。
    gate_now = float(RMS_MIN)               # ★当前生效的噪声门（给 [RX] 日志，见 1 秒一次那行）
    # ★语音通道状态（2026-12-03）：机器人每次开关麦会重发 3 遍 VOICE_ON/OFF，
    #   这里靠它【去重】—— 否则重复的 VOICE_ON 会在说话中途把录音打断（清空 asr_stream）。
    link_voice = False
    # ★2026-12-03：收包可观测性。以前"一条包都没到"时全程静默，只能靠猜是网络、固件还是配置。
    #   ★音频包(645B) 与 控制帧必须分开算：心跳是 16B 的 "HI 192.168.x.x"，
    #     把它算成"收到包"会显示 4~6 pkt/s 看着像在流，实际一包音频都没有（现场踩过）。
    stat_audio = 0
    stat_ctl = 0
    stat_t0 = time.perf_counter()
    last_audio_t = 0.0
    starve_warned = False

    print(f"[INFO] 监听 {PC_LISTEN_PORT}（机器人上行音频口）")
    print(f"[INFO] 机器人初始地址假设 {ESP32_IP}:{ESP32_PORT}，★实际地址靠自动发现覆盖（看到下面这行才算通）：")
    print(f"[INFO]   [LINK] 自动发现 ESP32 = 192.168.x.x")
    print(f"[INFO] 静音阈值 {SILENCE_END_PKTS*0.02:.1f}s，前向回溯 {PRE_ROLL_PKTS*0.02:.2f}s，"
          f"最短有声 {MIN_SPEECH_SECS:.2f}s（更短的不送识别）")
    print(f"[INFO] 角色「{ROBOT_NAME}」 上下文={HISTORY_MAX_TURNS}轮 / {HISTORY_MAX_CHARS}字（两个闸门谁先到裁谁）")
    # ★★2026-12-21 去唤醒化：无唤醒词、无休眠 —— 语音模式永远在线，开口即对话。
    print("[INFO] ★语音模式永远在线（去唤醒化）：直接说话即可，无唤醒词、无自动休眠；"
          "「退下」= 机器人卧倒，之后说话继续对话")

    # ★★2026-12-22 冗余清理：enter_sleep() 已删 —— 60s 静默休眠废除后唯一调用点
    #   只剩注释代码；它引用的 SLEEP_REPLY_TEXT 常量也已删。

    try:
        while not stop_flag:
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                # ★开麦中连续 3 秒零音频包 → 直接判定"上行不通"，别让用户对着黑屏猜
                if link_voice and not starve_warned:
                    gap = (time.perf_counter() - last_audio_t) if last_audio_t else None
                    if gap is None or gap > 3.0:
                        if gap is None:
                            print("[RX ] ★已开麦，但一包音频都没收到 —— 上行不通"
                                  "（ESP32 没发 / 防火墙拦入站 / 断网）")
                        else:
                            print(f"[RX ] ★开麦中已 {gap:.0f}s 没收到音频包 —— 上行不通"
                                  "（ESP32 没发 / 防火墙拦入站 / 断网）")
                        starve_warned = True
                continue
            # ★音频包与控制帧分开计数（见上：心跳 16B 不算音频）
            now_rx = time.perf_counter()
            if len(data) == RECV_PKT_BYTES:
                stat_audio += 1
                last_audio_t = now_rx
                # ★2026-12-23 修"重启后第一次回复没声音"：ESP32_IP 原来只靠固件的
                #   HI 帧更新，HI 迟到时第一轮 TTS 拿着默认 192.168.4.1 开播，
                #   整段音频发进黑洞（字幕/LLM/TTS 日志一切正常，机器人就是不响）。
                #   音频上行来源就是机器人本尊 —— 第一包音频就把地址学过来，
                #   比 HI 帧早得多、也必然可靠（IP 变了同样能自愈）。
                if addr[0] != ESP32_IP:
                    print(f"[LINK] 自动发现 ESP32 = {addr[0]}（音频上行来源）")
                    ESP32_IP = addr[0]
                if starve_warned:
                    print(f"[RX ] 恢复收到音频（来源 {addr[0]}:{addr[1]}）")
                    starve_warned = False
            else:
                stat_ctl += 1
            if now_rx - stat_t0 >= 1.0:
                # ★2026-12-04 晚：日志要把「底噪 / 对话门 / 当前生效门 / 状态」一起打出来。
                #   上一版只打了一个门限，用户看到 2600 以为是一道门，其实是自适应门；
                #   休眠态真正在用的是固定 180。不区分就永远读不懂现场日志。
                # ★2026-12-22 排障增补：语音开着却收不到音频流 → RX 行直接标 ⚠。
                _starve = (link_voice and (now_rx - last_audio_t) > 3.0)
                print(f"[RX ] audio={stat_audio}/s  ctl={stat_ctl}/s  last={len(data)}B  from={addr[0]}"
                      f"  底噪={NOISE_GATE.floor:.0f} 对话门={NOISE_GATE.thr:.0f}"
                      f" 生效门={gate_now:.0f} 状态={'对话' if awake else '休眠'}"
                      f"{'  ⚠语音开着但无音频流(机器人麦克风没开?)' if _starve else ''}")
                stat_audio = 0
                stat_ctl = 0
                stat_t0 = now_rx
            if len(data) != RECV_PKT_BYTES:
                # ---- 控制帧：ACK / VOICE_ON / VOICE_OFF（都不是 645B 音频包）----
                msg = data.decode('utf-8', 'ignore').strip()
                if msg == 'ACK':
                    hello_ack.set()
                elif msg.startswith('HI '):
                    ip = msg[3:].strip()
                    try:
                        parts = [int(x) for x in ip.split('.')]
                        if len(parts) == 4 and all(0 <= p <= 255 for p in parts):
                            if ip != ESP32_IP:
                                print(f"[LINK] 自动发现 ESP32 = {ip}（不再手填 IP）")
                            ESP32_IP = ip
                    except ValueError:
                        pass
                # ★2026-12-20：固件仍会上报摇动峰（PEAK…），网关已不再处理——静默忽略。
                elif msg.startswith('STAT'):
                    # ★★2026-12-05：固件对 `battq` 的应答 —— "STAT<pct>,<vbat>"
                    #   ★pct 可能是 -1（ADC 还没采到有效值），照收，batt_fresh() 会当"不知道"。
                    #   ★用 int(float())：万一下发的是 "0.0" 也不会炸。
                    try:
                        _p_s, _v_s = msg[4:].split(',')
                        BATT["pct"] = int(float(_p_s))
                        BATT["vbat"] = float(_v_s)
                        BATT["t"] = time.perf_counter()
                        print(f"[BATT] 电量 {BATT['pct']}%（{BATT['vbat']:.2f}V）")
                    except Exception:
                        pass
                elif msg.startswith('EVT:'):
                    # ★★2026-12-22 固件完成事件：go=/turn= 走完（或超时放弃）时固件发
                    #   EVT:GO / EVT:TURN，动作（卧倒/跳…）结束发 EVT:ACT ——
                    #   滑冰等多步序列的编排线程收到立刻接下一棒；短动作的事件解锁 busy。
                    # ★★2026-12-25 新增：EVT:HG（沙漏时间到）、EVT:PUSH/TWIST（被推/被拧，游戏互动用）
                    if msg.startswith('EVT:GM'):
                        # ★9.66c 顶牛已删：GM* 只剩转盘的 GMSPIN 路由，其余忽略
                        #   （仍须排在 'GO'/'PUSH' 子串判断前，GMPUSH 含 "PUSH"）
                        threading.Thread(target=_gm_evt_announce, args=(msg, tx_sock), daemon=True).start()
                    elif 'GO' in msg:
                        _VC_EVT["go"].set()
                    elif 'TURN' in msg:
                        _VC_EVT["turn"].set()
                    elif 'ACT' in msg:
                        _VC_EVT["act"].set()
                    elif 'HG' in msg:
                        threading.Thread(target=_hg_timeup_announce, args=(tx_sock,), daemon=True).start()
                    elif 'PUSH' in msg or 'TWIST' in msg:
                        # 原地保持模式下检测到外力（EVT:PUSH:+/-1 前后推，EVT:TWIST:+/-1 原地拧）
                        print(f"[PUSH] 外部推动事件 {msg}（可用于互动游戏/反应）")
                    print(f"[EVT ] {msg}")
                elif msg == 'VOICE_ON':
                    # ★去重：机器人每次开麦会重发 3 遍，只有"关→开"翻转才重置会话。
                    #   否则重复的 VOICE_ON 会在说话中途把录音打断（asr_stream 被清空）。
                    #   ★2026-12-22 排障增补：重复 VOICE_ON 不再完全静默——若是"没收到过
                    #   VOICE_OFF 却又收到 ON"，打印一行，帮助定位模式切换后收不到应答的问题。
                    if link_voice:
                        print("[LINK] 收到重复 VOICE_ON（此前没见到 VOICE_OFF，可能是 UDP 丢了）→ 忽略")
                    if not link_voice:
                        now = time.perf_counter()
                        # ★★2026-12-04 晚改（用户口径）：「要进行唤醒，只有在用户说了
                        #   小派小派之后才唤醒，这之后的对话才是需要它去听的」。
                        #   所以卧倒开麦后**不再自动进入对话态**，先当"待唤醒"：
                        #   环境里的一切声音都只走本地流式 ASR 抓唤醒词，**不调模型、不花 token**。
                        #   ★这一条正是"浪费 tokens"的根治点：原来卧倒就 awake=True，
                        #     咳嗽/敲桌子/电视声都能掀出一整轮 LLM+TTS。
                        #   ★★★2026-12-21 去唤醒化：这里原来按 VOICE_ON_AUTO_WAKE 决定
                        #   awake —— 默认 0 就是"卧倒后进待唤醒态"，正是"还是会休眠"的
                        #   另一个入口（用户实测复现：turn 后机器人卧倒 → VOICE_ON 到达
                        #   → awake=False → 状态=休眠）。语音模式永远在线，恒 True。
                        awake = True
                        last_activity = now
                        busy_event.clear()
                        recording = False
                        asr_stream = None
                        pre_roll.clear()      # 丢掉卧倒前的旧音频，防止第一句被残响带偏
                        silence_run = 0
                        speech_count = 0
                        if awake:
                            print('[LINK] 机器人已卧倒 → 语音对话开启（自动唤醒模式，直接说话即可）')
                        else:
                            print('[LINK] 机器人已卧倒 → 语音通道开启，说「小绵羊小绵羊」开始对话')
                        # ★★2026-12-04 晚：开麦就亮屏。场景是"退下（黑屏）→ 被扶起来
                        #   → 又卧倒开麦"，这时屏还黑着，用户会以为它没开机。
                        send_esp_cmd(tx_sock, "lit")
                    link_voice = True
                    # ★提醒线程靠这个状态决定"现在能不能开口"（站着 = 喇叭断电）
                    VOICE_STATE["on"] = True
                elif msg == 'VOICE_OFF':
                    # ★去重 + ★★收尾：机器人被扶起来时语音通道会关，
                    #   如果这时正在说话，就把这一段【收尾送去识别】，别把用户说的话白白丢掉。
                    if link_voice:
                        print('[LINK] 机器人已站起 → 语音对话关闭')
                        # ★2026-12-22：单引擎模式下 asr_stream 恒为 None，收尾条件不再要求它
                        if recording and speech_count >= MIN_SPEECH_PKTS:
                            speech_sec = speech_count * 0.02
                            print(f"[REC ] #{seg_idx:04d} 语音通道关闭，收尾保存 语音={speech_sec:.2f}s")
                            set_busy()
                            last_activity = time.perf_counter()
                            meta = {
                                'seg_idx': seg_idx,
                                't_first_speech': t_first_speech,
                                't_last_speech': t_last_speech,
                                'speech_sec': speech_sec,
                                'rx': rx_count,
                                'lost': lost_count,
                                'pcm': bytes(seg_pcm),
                            }
                            threading.Thread(
                                target=recognize_llm_tts_reply_stream,
                                args=(rec, asr_stream, ESP32_IP, ESP32_PORT, tx_sock, meta),
                                daemon=True
                            ).start()
                            seg_idx += 1
                        awake = True          # ★2026-12-21 去唤醒化：站起/关麦也不再回休眠态
                        recording = False
                        asr_stream = None
                        link_voice = False
                        VOICE_STATE["on"] = False   # ★提醒线程：从现在起不能再开口了
                continue

            seq = struct.unpack("<I", data[:4])[0]
            pcm = data[5:]
            # ★★2026-12-22 自愈（用户实测：提醒"到点了"却不说话，只写屏幕）：
            #   网关重启时机器人麦克风已经开着 → VOICE_ON 只在"关→开"翻转时发，
            #   新进程永远等不到 → VOICE_STATE 卡在 False。音频流不会撒谎：
            #   连续收到音频包而语音状态是关的（遥控模式下根本没有音频包，不会误判）
            #   → 1 秒后自动补回开麦态。
            if not link_voice:
                _voice_rearm += 1
                if _voice_rearm >= 50:          # 50 包 ≈ 1s 的连续音频
                    print("[LINK] ★音频流已存在但语音状态是关的（网关重启过？）→ 自愈为开麦态")
                    link_voice = True
                    VOICE_STATE["on"] = True
            else:
                _voice_rearm = 0
            rms_val = pcm_rms(pcm)                      # ★算一次，休眠门和 VAD 共用
            # （AUDIO_REC 响度轨迹已随摇一摇唤醒移除，2026-12-20）
            # ★★2026-12-05【自说自听防护】本机正在/刚说完话 → 这一包直接丢。
            #   ★必须放在 busy 判断【之前】：busy 那条路是"先塞进 pre_roll，等 clear_busy
            #     再回补" —— 回补进去的恰恰是机器人自己的声音，于是它把自己刚说的话
            #     完整地识别了一遍（现场：录制流程里"先让我躺下再录…"变成一轮用户输入）。
            #   ★顺手把录音状态收干净：不然 last_seq 停在旧值，下一个包会被当成丢包
            #     补一段静音（症状是"我明明没说话，它却回了我一句"）。
            #   ★2026-12-21 修：原来借用了 AUDIO_REC 的 _t_rms 时间戳，轨迹删掉后这里
            #     NameError —— 改为现场取一次时间（语义不变：就是"现在"）。
            if time.perf_counter() < SELF_TALK_UNTIL:
                if recording:
                    recording = False
                    asr_stream = None
                    print("[REC ] 本机正在说话 → 丢弃这一轮（自说自听防护）")
                pre_roll.clear()
                last_seq = seq
                continue
            # ★★2026-12-04 晚：自适应噪声门（用户："激活之后麦克风阈值是不是很低，容易识别到杂音"）。
            #   固定阈值的死结：180 在安静房间合适，桌面上有个风扇/空调、或者机器人被挪到别处，
            #   底噪就压不住了。所以对话态改成"底噪 × 2.2 + 90"、夹在 [260, 2600]，
            #   换房间、开空调、挪位置都不用再改代码。
            #   ★底噪用 8 秒窗口第 20 百分位（不是 EMA，EMA 被"喊名字"带偏过，见 _NoiseGate）。
            #   ★2026-12-22 去唤醒化后恒为对话态：休眠态低门分支已删。
            _thr = NOISE_GATE.update(rms_val, speaking=recording)
            if RMS_ADAPT:
                gate_thr = _thr
            else:
                gate_thr = SPEECH_RMS_THRESHOLD
            has_sound = rms_val >= gate_thr * VAD_KEEP_K
            # ★开录门（更严）：只有在"没在录音"时用它判断要不要开一段
            start_sound = rms_val >= gate_thr * VAD_START_K
            gate_now = gate_thr     # 给 [RX] 日志用（见 1 秒一次的那行）

            if busy_event.is_set():
                # ★ 不再直接丢弃：入 pre_roll，clear_busy 后可被捕捉
                pre_roll.append(pcm)
                last_seq = seq
                # ★2026-12-04 晚：打断（barge-in）已整块移除（用户："不适合我们"）。
                #   播放期间的包只进 pre_roll，不参与任何判断；AI 说完（clear_busy）再听。
                #   要恢复看文件头 66 行附近的说明，四件东西必须一起恢复。
                continue

            now = time.perf_counter()

            # ★★2026-12-21 去唤醒化：60s 静默自动休眠已整体废除 —— 语音模式永远在线
            # （用户："反正就两种模式，语音模式就是唤醒的，控制模式固件停发音频流"）。
            # 历史记录：60s 静默休眠 + 背单词 300s 的旧逻辑见 git；动作进行中曾因此
            # "做完动作就休眠要重新唤醒"，正是这次废除的动机之一。
            # if awake and not recording and now - last_activity > _idle_limit():
            #     awake = False
            #     wake_listening = False
            #     wake_stream = None
            #     wake_pkt_count = 0
            #     sleep_silence_run = 0
            #     enter_sleep()
            #     last_seq = seq
            #     continue

            # ★★2026-12-04 晚：用户主动说"闭嘴/退下" → 和上面 60s 静默**完全同一条**路径。
            #   为什么不让回复线程自己收尾：休眠要动 awake / wake_stream / sleep_silence_run
            #   这些 main() 的局部变量，别的线程碰不到。所以回复线程只递票（SLEEP_REQ），
            #   主循环看到票再执行 —— 两条入口一套收尾逻辑，不会出现"手动退下留下的半休眠状态"。
            # ★★2026-12-04 晚：用户主动说"闭嘴/退下" → 原来走休眠；
            #   ★2026-12-21 去唤醒化后改为【卧倒】：语音模式永远在线，
            #   "退下"= 机器人趴下 + 屏幕闭眼（固件 lie 自带），用户再开口即继续对话。
            if SLEEP_REQ.is_set():
                SLEEP_REQ.clear()
                send_esp_cmd(tx_sock, "lie")   # 卧倒（屏显闭眼由固件 fell 流程处理）
                last_activity = time.perf_counter()
                last_seq = seq
                continue

            # ★★2026-12-21 去唤醒化 + ★★2026-12-22 流式移除：休眠态唤醒监听整段删除。
            #   awake 恒 True（语音模式永远在线），这段代码已执行不到；
            #   里面引用的 feed_stream / rec.create_stream 也随流式模型一起移除了。
            #   历史逻辑（唤醒词监听/干净流切换）见 git 记录。

            # ---- 对话态：VAD + 定稿 ASR（单引擎）----
            if recording and last_seq is not None:
                gap = (seq - last_seq - 1) & 0xFFFFFFFF
                if 0 < gap < 100:
                    seg_pcm += silence * gap
                    rx_count += gap
                    lost_count += gap
            last_seq = seq

            if not recording:
                pre_roll.append(pcm)
                if not start_sound:      # ★开录用更严的那道门（见 VAD_START_K）
                    continue
                # ★2026-12-22 动作 busy 期间不开录（跳舞/滑冰/走/转期间）：
                #   机器人自己放的音乐会被麦克风收进来（实测录了 12.42s），这段音频
                #   全是废物，却在结束时触发一次 ASR 定稿解码 —— 重采样+模型推理把
                #   Python 进程占满，音频下行发送停顿 >100ms → 固件 80ms DMA 放空
                #   → 环形缓冲反复循环最后 80ms = "最后一个声音哒哒哒重复 10 次"。
                #   busy 本来就不响应指令，不开录零损失，还省一次无意义识别。
                if _vc_busy_left() > 0:
                    continue
                # ★ 回声冷却：刚播完 0.3s 内不因残余回声开录
                if now - _last_busy_clear_t < BUSY_ECHO_COOLDOWN_SECS:
                    continue
                recording = True
                # ★单引擎模式：没有流式对象，只攒原始音频（含回补的前向音频）给定稿用
                rx_count = len(pre_roll)
                seg_pcm = bytearray(b"".join(pre_roll))
                pre_roll.clear()
                t_first_speech = time.perf_counter()
                t_last_speech  = t_first_speech
                speech_count = 1
                silence_run = 0
                rec_ring.clear()
                print(f"[REC ] #{seg_idx:04d} 检测到说话（回补 {rx_count - 1} 包）...")
                continue

            seg_pcm += pcm
            rx_count += 1

            if has_sound:
                speech_count += 1
                silence_run = 0
                t_last_speech = time.perf_counter()
            else:
                silence_run += 1
            rec_ring.append(1 if has_sound else 0)

            seg_duration = time.perf_counter() - t_first_speech
            should_end = False
            reason = ""
            # ★★2026-12-22 单引擎没有流式 partial，无法实时判中/英 → 统一 0.5s：
            #   0.4s 会把英文从句停顿截断，0.6s 又太钝；25 包=0.5s 折中。
            sil_thr = SILENCE_END_PKTS_OFFLINE
            if silence_run >= sil_thr:
                should_end = True
                reason = "静音结束"
            elif len(rec_ring) >= 50 and sum(rec_ring) <= 5:
                # ★2026-12-25 滑动窗口静音终点（修「ASR 结果要等 5~10s」）：
                #   看最近 1.0s(50 包)：有声包 ≤5 个(0.1s) 即判定说完（容忍零星噪声）。
                #   ★不松到 0.3s：病根是底噪被说话声污染（见 _NoiseGate.update），
                #   修好后不需要松阈值，松了反而会把话中小停顿误判成说完。
                should_end = True
                reason = "静音结束(1s窗口)"
            elif seg_duration >= MAX_SEGMENT_SECS:
                should_end = True
                reason = f"达到最长 {MAX_SEGMENT_SECS:.0f}s"

            if not should_end:
                continue

            recording = False
            speech_sec = speech_count * 0.02

            if speech_count < MIN_SPEECH_PKTS:
                # ★太短：不建任务、不送识别、不回话（咳嗽/敲击/单字语气词全死在这）
                print(f"[REC ] #{seg_idx:04d} 丢弃：有声仅 {speech_sec:.2f}s "
                      f"< {MIN_SPEECH_SECS:.2f}s，不送识别")
                asr_stream = None
            else:
                print(f"[REC ] #{seg_idx:04d} 保存 ({reason}) 语音={speech_sec:.2f}s rx={rx_count}")
                set_busy()
                last_activity = time.perf_counter()
                meta = {
                    'seg_idx': seg_idx,
                    't_first_speech': t_first_speech,
                    't_last_speech': t_last_speech,
                    'speech_sec': speech_sec,
                    'rx': rx_count,
                    'lost': lost_count,
                    'pcm': bytes(seg_pcm),
                }
                threading.Thread(
                    target=recognize_llm_tts_reply_stream,
                    args=(rec, asr_stream, ESP32_IP, ESP32_PORT, tx_sock, meta),
                    daemon=True
                ).start()
                seg_idx += 1

            rx_count = speech_count = silence_run = 0
            lost_count = 0
            rec_ring.clear()
            seg_pcm = bytearray()

    finally:
        hello_stop.set()
        sock.close()
        tx_sock.close()
        stats.summary()
        print("[DONE] 已退出")

if __name__ == "__main__":
    main()