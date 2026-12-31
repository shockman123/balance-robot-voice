# -*- coding: utf-8 -*-
"""
小绵羊语音仿真器（2026-12-31，9.64e 全双工版）—— 不用机器人，纯 PC 感受对话。

复用网关同款链路（import 整个网关模块，不是复制品）：
    PC 麦克风(16k) → 能量 VAD 切句 → x_asr 定稿识别
    → 唤醒词剥离 → 误听矫正(9.64) → 噪声/语气词闸门
    → LLM(tool use) → 工具执行 → TTS(Qwen3) → 电脑喇叭播放

★全双工效果（9.64e）：麦克风常驻监听线程。
    · 机器人说话时你直接开口 → 播放立即停（✂ 打断），后面没念的句子不念了，
      本轮未执行的工具作废，你打断的那句话接着被识别、当作新指令处理；
    · 合成间隙/思考间隙开口同样有效（那阵没在放音，用普通门限）；
    · 没有回声消除，打断门限 = 普通门限 × BARGE_SCALE 且需持续 200ms ——
      自触发（喇叭声被判成你说话）就把 BARGE_SCALE 调大或调低喇叭音量；
      打断不灵就调小。

和真机的差异（仿真口径）：
    · 所有发往固件的命令（go=/turn=/js=/gm=…）只打印 [固件] 日志，不外发；
    · 依赖固件异步事件的环节不会触发（转盘转完报号、顶牛搡动、电量真实值）——
      电量用假数据 87%，转盘/顶牛只走开局台词；
    · 其余（聊天、记忆、出题、音色、动作应答台词）与真机完全一致。

用法：
    cd voice_gateway
    python "9 语音仿真器.py"
说完停顿约 1 秒自动切句送识别；播放中开口可打断；Ctrl+C 退出。
"""
import importlib.util
import os
import sys
import time
import socket
import random
import threading
from collections import deque
from queue import Queue, Empty

import numpy as np
import sounddevice as sd

HERE = os.path.dirname(os.path.abspath(__file__))
GW_PATH = os.path.join(HERE, "7 平衡机器人语音网关.py")

# ---------------------------------------------------------------- 加载网关模块
print("加载网关模块（同款 ASR/LLM/TTS/工具链）...")
_spec = importlib.util.spec_from_file_location("gw_sim", GW_PATH)
gw = importlib.util.module_from_spec(_spec)
sys.modules["gw_sim"] = gw
_spec.loader.exec_module(gw)

SR = gw.SAMPLE_RATE                 # 16000
FRAME = gw.PCM_BYTES // 2           # 20ms = 320 样本
TTS_SR = 16000                      # 网关 TTS 输出已是 16k int16 PCM

# 全双工调参（自触发→调大 BARGE_SCALE 或调低喇叭音量；打断不灵→调小）
BARGE_SCALE = 3.0     # 播放中打断门限 = 普通门限 × 此倍率
BARGE_HOT = 10        # 播放中需连续 N 帧（20ms/帧 = 200ms）超门限才算打断
SILENCE_FRAMES = 50   # 1.0s 静音切句 —— 对齐真机 SILENCE_END_PKTS=50（9.66d：
                      #  业主"人还没说完就开始说话"，0.5s 会把思考停顿当说完）
MIN_UTT_SECS = 0.4    # 短于这个时长当噪声丢弃

_PLAY = {"on": False}     # 有音频正在喇叭上播（含配乐）
_BARGE = {"fired": False} # 监听线程在播放期间检出"用户开口"
UTT_Q = Queue()           # 监听线程产出的完整句子（int16 PCM bytes）

# ---------------------------------------------------------------- 替身注入
def _sim_send_esp_cmd(sock, cmd, repeat=3):
    """固件命令替身：只打印，不外发。"""
    print(f"   →[固件] {cmd}")

def _play_barge(pcm_bytes):
    """播放一段 PCM（非阻塞轮询式）。用户打断 → 立刻停，返回 False；播完 True。"""
    if not pcm_bytes:
        return True
    a = np.frombuffer(pcm_bytes, dtype=np.int16)
    _PLAY["on"] = True
    try:
        sd.play(a, TTS_SR)
        dur = len(a) / TTS_SR
        t0 = time.time()
        while time.time() - t0 < dur:
            time.sleep(0.05)
            if _BARGE["fired"] or not UTT_Q.empty():
                sd.stop()
                return False
        return True
    finally:
        _PLAY["on"] = False

def _sim_speak_direct(text, tx_sock=None, caption=True, keep_caption=False, instruct=None):
    """speak_direct 替身：同款缓存合成（预热台词零延迟），喇叭播放，可被开口打断。"""
    if not text:
        return
    print(f"[小绵羊] {text}")
    _play_barge(gw._tts_cached_pcm(text, instruct))

gw.send_esp_cmd = _sim_send_esp_cmd
gw.speak_direct = _sim_speak_direct

# ---------------------------------------------------------------- 音频流替身
class _SimPcmStreamer:
    """PcmStreamer 替身：send() 的音频直接在电脑喇叭播放（配乐等流式通道），
    不外发 UDP。配乐同样可被开口打断（后台 watcher 盯打断标志）。"""

    def __init__(self, tx_sock=None, ip=None, port=None):
        self.keep_caption = False

    def send(self, pcm_bytes):
        if not pcm_bytes:
            return
        a = np.frombuffer(pcm_bytes, dtype=np.int16)
        sd.play(a, TTS_SR)
        _PLAY["on"] = True

        def _watch():
            dur = len(a) / TTS_SR
            t0 = time.time()
            try:
                while time.time() - t0 < dur:
                    time.sleep(0.05)
                    if _BARGE["fired"]:
                        sd.stop()
                        break
            finally:
                _PLAY["on"] = False

        threading.Thread(target=_watch, daemon=True).start()

    def send_silence(self, pkts):
        pass

    def close(self, timeout=None):
        pass

gw.PcmStreamer = _SimPcmStreamer

# 工具执行用的真 UDP 池（127.0.0.1 自收自发排空，杜绝 Windows ICMP 复位报错）
_sink = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
_sink.bind(("127.0.0.1", 0))
_sink.settimeout(1.0)
_sink_port = _sink.getsockname()[1]

def _drain():
    while True:
        try:
            _sink.recv(2048)
        except socket.timeout:
            continue
        except OSError:
            return

threading.Thread(target=_drain, daemon=True).start()
SIM_TX_SOCK = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# 假电量（真机 STAT 帧才有的数据；每轮刷新时间戳防"过期"）
def _fake_battery():
    gw.BATT.update(pct=87, t=time.perf_counter(), low_at=0.0)

# ---------------------------------------------------------------- 合成工作线程
# ★9.65d 实测教训：①合成不能与 LLM 流式接收同进程并发（1.1s 被毒化到 8s，OpenAI
#   客户端后台线程与合成互抢 GIL）→ 先把 LLM 流收完再提交合成；
#   ②合成耗时 ≈ 音频时长 × 0.5~0.7（40 字长句要 6s）→ 长句按逗号切子句流式合成：
#     第 1 子句 ~0.6s 合成完就开播，后面边播边合。代价是子句接缝处语气可能略不
#     一致（听感不行就把 CLAUSE_MAX 调大/调 0 关闭）。
import re as _re
_CLAUSE_MAX = 18          # 超过这个字数的句子切子句；0 = 关闭切分
_CLAUSE_SPLIT_RE = _re.compile(r"([，、：；…])")

def _split_clauses(text):
    if _CLAUSE_MAX <= 0 or len(text) <= _CLAUSE_MAX:
        return [text]
    segs = _CLAUSE_SPLIT_RE.split(text)
    chunks, cur = [], ""
    for seg in segs:
        cur += seg
        if _CLAUSE_SPLIT_RE.fullmatch(seg or ""):
            chunks.append(cur)
            cur = ""
    if cur.strip():
        chunks.append(cur)
    # 太碎的合并回邻块（<4 字的独词没必要单开一段）
    merged = []
    for c in chunks:
        if merged and (len(merged[-1]) < 4 or len(c) < 4):
            merged[-1] += c
        else:
            merged.append(c)
    return merged or [text]

SYN_Q = Queue()

def _synth_worker():
    while True:
        job = SYN_Q.get()
        if job is None:
            return
        text, out_q = job
        try:
            for part in _split_clauses(text):
                out_q.put(gw._tts_cached_pcm(part, None))
        except Exception as e:
            print(f"[TTS ] 合成失败: {e}")
        finally:
            out_q.put(None)


# ---------------------------------------------------------------- 麦克风监听
_noise_rms = 60.0   # 开机标定

def _calibrate_mic():
    """录 1s 环境噪声，自适应定能量门：既不太灵（键盘声切句）也不太钝。"""
    global _noise_rms
    print("标定环境噪声（保持安静 1 秒）...")
    frames = []
    q = Queue()

    def cb(indata, frames_, t, status):
        q.put(bytes(indata))

    with sd.InputStream(samplerate=SR, channels=1, dtype="int16",
                        blocksize=FRAME, callback=cb):
        t0 = time.time()
        while time.time() - t0 < 1.0:
            try:
                frames.append(q.get(timeout=0.5))
            except Empty:
                break
    if frames:
        all_pcm = b"".join(frames)
        _noise_rms = max(gw.pcm_rms(all_pcm), 20.0)
    print(f"环境噪声 RMS≈{_noise_rms:.0f} → 普通门限≈{_gate():.0f}，"
          f"打断门限≈{_gate()*BARGE_SCALE:.0f}")

def _gate():
    return max(_noise_rms * 3.0, 150.0)

def _monitor_loop(mic_q):
    """常驻监听线程：能量 VAD 状态机。
    空闲起音 = 连续 3 帧超门限（保留 300ms 前向回溯，起音不丢头）；
    播放中打断 = 连续 BARGE_HOT 帧超 打断门限（×BARGE_SCALE，喇叭自听声过不了），
    触发即置 _BARGE，并从这一刻起收音（被打喇叭盖住的开头丢弃 —— 本来也听不清）；
    收尾 = 静音 1.2s 或 15s 上限 → 整句入 UTT_Q。"""
    pre = deque(maxlen=15)
    speech = False
    buf = bytearray()
    hot = 0
    sil = 0
    while True:
        try:
            pcm = mic_q.get(timeout=2.0)
        except Empty:
            continue
        rms = gw.pcm_rms(pcm)
        playing = _PLAY["on"]
        if not speech:
            gate = _gate() * (BARGE_SCALE if playing else 1.0)
            if rms >= gate:
                hot += 1
                if hot >= (BARGE_HOT if playing else 3):
                    speech = True
                    buf = bytearray()
                    if not playing:
                        buf.extend(b"".join(pre))   # 空闲起音：保留前向回溯
                    else:
                        _BARGE["fired"] = True      # ✂ 打断信号
                    pre.clear()
            else:
                hot = 0
            pre.append(pcm)
        else:
            buf.extend(pcm)
            if rms < _gate() * 0.6:
                sil += 1
            else:
                sil = 0
            if sil >= SILENCE_FRAMES or len(buf) >= SR * 15:
                if len(buf) >= int(SR * MIN_UTT_SECS):
                    UTT_Q.put(bytes(buf))
                speech = False
                buf = bytearray()
                sil = 0
                hot = 0

# ---------------------------------------------------------------- 单轮对话
def one_turn(pcm):
    text = gw.recognize_offline(pcm)
    if not text:
        print("[ASR] 定稿为空，跳过")
        return
    text, had_wake = gw.strip_wake_phrase(text)
    text = gw._fix_asr_misheard(text)
    if gw.is_wake_only(text):
        _sim_speak_direct(random.choice(gw.WAKE_REPLY_TEXTS))
        return
    if text and not gw.has_real_words(text):
        print(f"[ASR] 只识别出标点「{text}」→ 忽略")
        return
    _bare = gw._NON_WORD_RE.sub("", text).strip().lower()
    if _bare and _bare in gw._ASR_FILLER_WORDS:
        print(f"[ASR] 语气词「{text}」→ 跳过")
        return
    print(f"[你] {text}")
    _fake_battery()
    _BARGE["fired"] = False
    t_turn = time.perf_counter()

    def _submit(sent):
        """提交一句到合成 worker（长句自动切子句流式合成），返回子句输出队列。"""
        out_q = Queue()
        SYN_Q.put((sent, out_q))
        return out_q

    shown = []
    aborted = False
    t_first_audio = None
    try:
        # ★9.65d 实测：LLM 流式连接还开着时做合成会被毒化 8 倍（1.1s→8s，OpenAI
        #   客户端后台线程与合成互抢 GIL）。所以先把流快速收完（回复就 1~2 句，
        #   全程 ~1-2s），再批量提交合成 —— 播放第 1 句时 worker 合成第 2 句
        #   （此时无 LLM 流，合成是正常的 1.1s），合成时间照样藏在播放里。
        for sent, _dt in gw.call_llm_stream(text):
            if sent is None:
                break
            shown.append(sent)
            print(f"[小绵羊]{sent}", end="", flush=True)
        # ★9.65d 长句切子句流式合成：每个回复句拿回一个 out_q，子句边合边播
        #   （第 1 子句 ~0.6s 合完就开播，后面的子句藏在播放里继续合成）。
        def _consume(q):
            nonlocal t_first_audio
            while True:
                pcm = q.get()                       # None = 本句合完
                if pcm is None:
                    return True
                if _BARGE["fired"] or not UTT_Q.empty():
                    return False
                if t_first_audio is None:
                    t_first_audio = time.perf_counter() - t_turn
                if not _play_barge(pcm):
                    return False
                time.sleep(0.03)                    # 子句间小停
        for sent in shown:
            if not _consume(_submit(sent)):
                aborted = True
                break
        if shown:
            print(f"   （首句出声 {t_first_audio:.1f}s）" if t_first_audio else "")
    except Exception as e:
        print(f"[LLM ERROR] {e}")
        return
    finally:
        # 打断/收尾：清空本轮还没合成的队列项（worker 对已 get 的照常合成，无害）
        while True:
            try:
                SYN_Q.get_nowait()
            except Empty:
                break

    if aborted:
        sd.stop()
        print(" ✂（被你打断了）")
        part = "".join(shown).strip()
        # 保持 user/assistant 交替，下一轮 LLM 才不会错位
        gw.conversation_history.append(
            {"role": "assistant", "content": part if part else "（被打断，没说完）"})
        gw.trim_history()
        gw._TOOL_PENDING = []       # 打断 = 本轮工具作废
        return

    if gw._TOOL_PENDING:
        # 工具执行：动作命令走替身日志，应答台词走喇叭，配乐走本地流（与真机同一份）
        gw._handle_tool_pending(text, SIM_TX_SOCK, "127.0.0.1", _sink_port)

# ---------------------------------------------------------------- 入口
def main():
    print("=" * 60)
    print("小绵羊语音仿真器 —— 纯 PC 全双工体验版（固件命令只打印不外发）")
    print("=" * 60)
    if gw.load_offline_recognizer() is None:
        print("[ASR] 定稿引擎不可用 → 退出")
        return
    gw.apply_tts_lang_policy()
    gw._prewarm_all()               # 固定台词后台预载，与真机同款
    _calibrate_mic()

    mic_q = Queue(maxsize=400)
    def _mic_cb(indata, frames_, t, status):
        try:
            mic_q.put_nowait(bytes(indata))
        except Exception:
            pass                    # 满了丢帧：处理线程被 ASR 卡一下也别堵回调

    threading.Thread(target=_monitor_loop, args=(mic_q,), daemon=True).start()
    threading.Thread(target=_synth_worker, daemon=True).start()
    _sim_speak_direct("仿真就绪，跟我聊天吧！说话可以随时打断我。")

    with sd.InputStream(samplerate=SR, channels=1, dtype="int16",
                        blocksize=FRAME, callback=_mic_cb):
        while True:
            try:
                print("● 聆听中…（播放中大声开口即可打断）")
                pcm = UTT_Q.get(timeout=120.0)
            except Empty:
                continue
            except KeyboardInterrupt:
                print("\n再见！")
                return
            try:
                one_turn(pcm)
            except KeyboardInterrupt:
                print("\n（打断本轮）")
            except Exception as e:
                print(f"[轮次异常] {type(e).__name__}: {e}")
            # 动作期间（busy）不抢麦：与真机"忙时闭嘴"口径一致，别把配乐听成说话
            if gw.busy_event.is_set():
                print("（动作进行中，等它完事…）")
                while gw.busy_event.is_set():
                    time.sleep(0.3)

if __name__ == "__main__":
    main()
