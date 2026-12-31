# -*- coding: utf-8 -*-
"""背单词模式（2026-12-05）—— 纯逻辑，无 I/O、无网络，可直接单测。

用户口径：
  「我说"我要背单词"，进入背单词模式，机器人屏幕中间就显示一个单词，随机从词库中
    抽取，然后朗读，然后语音说汉语意思。屏幕只需要显示单词即可 —— 这样可以放得很大，
    不用中文字库了。然后我会说"下一个""OK""记住了"之类的，他就跳下一个单词，
    直到我说"今天就背到这儿吧""返回""不背了""返回主页""返回表情"就代表已经背完了，
    返回 AI 对话模式。」

★三条设计约束（决定了下面每一个选择）：
 1. **屏幕只显示英文** → 固件用内置 ASCII 字体按长度自适应放大，
    完全不需要 GB2312 字库，字号可以放到几乎满屏。
 2. **这个模式里绝不调 LLM** → 它是纯状态机（抽词 / 朗读 / 判意思 / 翻页）。
    交给模型只会慢好几秒，而且模型会"替你把没做的事说成做完了"（本项目已经栽过两次：
    换表情包、录制唤醒动作）。
 3. **判中文意思不调模型** → 拿词库释义做**包含匹配**：用户说"就是苹果"、"苹果啊"、
    "apple" 都算对。近义词不认（如"果子"），但会把正确释义显示/说出来，比"错了"有用。
"""

import random
import re

# ===================== 词库 =====================
# 格式：(英文, 中文释义)。释义里用 `|` 分隔多个说法，任一命中即算对。
# ★选词原则：小学到初中高频、**读音不会被 ASR 认错**的实词优先。
#   像 see/sea、write/right 这种同音对，用户念出来 ASR 分不清，判对错会误伤，故避开。
BUILTIN_WORDS = [
    # —— 食物 ——
    ("apple", "苹果"), ("banana", "香蕉"), ("orange", "橙子|橘子"),
    ("water", "水"), ("milk", "牛奶"), ("bread", "面包"), ("rice", "米饭"),
    ("egg", "鸡蛋|蛋"), ("cake", "蛋糕"), ("juice", "果汁"),
    # —— 学习用品 / 学校 ——
    ("book", "书|书本"), ("pen", "钢笔|笔"), ("pencil", "铅笔"),
    ("desk", "书桌|课桌"), ("chair", "椅子"), ("school", "学校"),
    ("teacher", "老师|教师"), ("student", "学生"), ("class", "班级|课"),
    ("homework", "作业"), ("question", "问题"), ("answer", "答案"),
    # —— 人与家庭 ——
    ("friend", "朋友"), ("family", "家庭|家人"), ("mother", "妈妈|母亲"),
    ("father", "爸爸|父亲"), ("brother", "兄弟|哥哥|弟弟"),
    ("sister", "姐妹|姐姐|妹妹"), ("home", "家"), ("room", "房间"),
    ("window", "窗户"), ("door", "门"), ("table", "桌子"), ("bed", "床"),
    # —— 科技 / 编程（机构特色） ——
    ("computer", "电脑|计算机"), ("phone", "电话|手机"), ("code", "代码|编码"),
    ("robot", "机器人"), ("program", "程序"), ("bug", "缺陷|虫子|漏洞"),
    ("loop", "循环"), ("file", "文件"), ("screen", "屏幕"),
    # —— 时间 ——
    ("time", "时间"), ("day", "天|白天"), ("week", "星期|周"),
    ("month", "月|月份"), ("year", "年"), ("morning", "早上|上午"),
    ("night", "夜晚|晚上"), ("today", "今天"), ("tomorrow", "明天"),
    ("yesterday", "昨天"),
    # —— 形容词 ——
    ("happy", "高兴|开心|快乐"), ("sad", "难过|伤心"), ("big", "大|大的"),
    ("small", "小|小的"), ("long", "长|长的"), ("short", "短|短的"),
    ("hot", "热|热的"), ("cold", "冷|冷的"), ("fast", "快|快的"),
    ("slow", "慢|慢的"), ("new", "新|新的"), ("old", "旧|老|旧的"),
    ("good", "好|好的"), ("bad", "坏|坏的"), ("easy", "容易|简单"),
    ("hard", "难|困难|硬的"), ("beautiful", "漂亮|美丽"),
    # —— 动词 ——
    ("run", "跑|跑步"), ("walk", "走|走路"), ("jump", "跳|跳跃"),
    ("read", "读|阅读"), ("speak", "说|讲"), ("listen", "听"),
    ("watch", "看|观看"), ("learn", "学习|学会"), ("play", "玩|游戏"),
    ("work", "工作|干活"), ("help", "帮助|帮忙"), ("open", "打开"),
    ("close", "关闭|关上"), ("start", "开始"), ("finish", "完成|结束"),
    # —— 颜色 ——
    ("red", "红色|红"), ("blue", "蓝色|蓝"), ("green", "绿色|绿"),
    ("yellow", "黄色|黄"), ("black", "黑色|黑"), ("white", "白色|白"),
    # —— 动物 / 自然 ——
    ("cat", "猫"), ("dog", "狗"), ("bird", "鸟"), ("fish", "鱼"),
    ("tree", "树|树木"), ("flower", "花|花朵"), ("sun", "太阳"),
    ("moon", "月亮"), ("star", "星星|星"), ("rain", "雨|下雨"),
]

# ===================== 意图词表 =====================
# ★顺序铁律：**exit → next → 说意思**。
#   "今天背到这儿" 含 "这儿"，"不背了" 含 "不"；先判 next 的话，
#   "不背了" 里的 "背" 不会命中 next，但 "继续" 会 —— 而 "不继续了" 必须走 exit。
#   所以 exit 永远最先，且 exit 里要包含所有"否定式"说法。

START_WORDS = (
    "我要背单词", "我想背单词", "我要背单词了", "开始背单词", "进入背单词",
    "背单词", "背单词吧", "背单词模式", "学单词", "练单词", "背英语单词",
    "背单词吗", "来背单词", "练练单词",
)

NEXT_WORDS = (
    "下一个", "下一個", "下一个单词", "下一个词", "换一个", "换下一个",
    "ok", "okay", "OK", "好的下一个", "next",
    "记住了", "记住", "会了", "我会了", "过了", "跳过", "继续", "继续吧",
    "对了", "认识", "这个会", "这个认识",
)

# ★否定式的"我记不住"不能当 next（否则用户说"没记住"直接跳词，等于剥夺了看答案的机会）
NEG_NEXT_WORDS = (
    "没记住", "记不住", "不会", "不知道", "忘了", "没学会", "不认识", "想不起来", "不懂",
)

EXIT_WORDS = (
    "今天就背到这儿", "今天背到这儿", "背到这儿", "就背到这儿", "背到这儿吧",
    "不背了", "不想背了", "不学了", "不想学了", "不背单词了",
    "返回主页", "返回表情", "回到主页", "回到表情", "回到对话",
    "返回", "退出背单词", "结束背单词", "退出单词", "结束吧", "收工",
    "退出", "再见",
)

# 词库里出现频率过高、且容易和其他指令撞的，开机不做特殊处理 —— 保持简单。


def _bare(text):
    """去掉标点/空白/语气尾巴，只留核心指令。"""
    t = re.sub(r"[\s，。！？、,.!?~～…—·\-—\"'（）()【】\[\]：:；;]+", "", text or "")
    for tail in ("吧", "呀", "啊", "哦", "了啦", "啦", "呢", "嘛", "哈"):
        if len(t) > 2 and t.endswith(tail):
            t = t[:-len(tail)]
    return t.lower()


def _hit(text, words):
    """在归一化文本里找词表命中项，返回命中的那个词（便于日志），否则 None。

    ★两头都归一：词表本身就带标点/大小写的，先归一一次；句子也归一。
      否则 "OK" 和 "ok." 会互相不认（同一类病在唤醒词那里已经栽过一次）。
    """
    t = _bare(text)
    if not t:
        return None
    for w in words:
        bw = _bare(w)
        if bw and bw in t:
            return w
    return None


def wants_start(text):
    """要不要进入背单词模式。返回命中的词，否则 None。"""
    return _hit(text, START_WORDS)


def wants_exit(text):
    """要不要退出背单词模式。★必须最先判（"返回主页"含"返回"，都归这里，不冲突）。"""
    return _hit(text, EXIT_WORDS)


def wants_next(text):
    """要不要跳到下一个词。★否定式（"没记住"）不算 —— 先返回 None 让程序给答案。"""
    if _hit(text, NEG_NEXT_WORDS):
        return None
    return _hit(text, NEXT_WORDS)


def _only_han(s):
    return re.sub(r"[^\u4e00-\u9fff]+", "", s or "")


def check_meaning(said, en, zh):
    """用户说的中文意思对不对。★不调模型：包含匹配就够。

    · 释义里 `|` 分隔的任一说法命中即算对（"兄弟姐妹" 认 "哥哥" / "弟弟"）
    · 用户说英文单词本身也算对（孩子常直接重复一遍）
    · 只留汉字再比：ASR 常给"苹果。"、"，就是苹果" 这种带标点的
    """
    s = _only_han(said)
    if not s:
        # 没有汉字：可能是直接念了英文
        return bool(en) and en.lower() in (said or "").lower()
    for z in re.split(r"[|,，;；/、]", zh or ""):
        z = _only_han(z)
        if not z:
            continue
        # ★单字释义（"猫""狗""蛋"）必须**整句精确相等**才算对：
        #   "苹果"里的"苹"不能算对"苹果"是"苹"，但"猫"就得能认。
        if z == s:
            return True
        if len(s) >= 2 and (z in s or s in z):
            return True
    return bool(en) and en.lower() in (said or "").lower()


# ===================== 状态机 =====================
class Drill:
    """一轮背单词的会话状态。★不做 I/O，网关负责朗读和屏幕。"""

    def __init__(self, words=None, rng=None):
        # ★用 is not None：传空列表就该是"空"，不能被 `if words` 悄悄换成内置词库
        self.pool = list(BUILTIN_WORDS if words is None else words)
        self.rng = rng or random.Random()
        self.seen = set()
        self.cur = None
        self.count = 0          # 本轮已出几个词
        self.miss = 0           # 当前词错了/跳过几次（决定什么时候直接给答案）

    # ---------- 生命周期 ----------
    def start(self):
        """开始新一轮，返回第一个词。"""
        self.seen.clear()
        self.count = 0
        self.cur = None
        return self.next_word()

    def next_word(self):
        """抽下一个词（本轮不重复，抽完一轮自动重来）。返回 {"en","zh"} 或 None。"""
        if not self.pool:
            return None
        rest = [w for w in self.pool if w[0] not in self.seen]
        if not rest:                     # 词库走完一遍 → 重新洗牌
            self.seen.clear()
            rest = list(self.pool)
        pick = self.rng.choice(rest)
        self.seen.add(pick[0])
        self.cur = pick
        self.count += 1
        self.miss = 0
        return self.word()

    def word(self):
        if not self.cur:
            return None
        return {"en": self.cur[0], "zh": self.cur[1]}

    def remaining(self):
        return max(0, len(self.pool) - len(self.seen))

    # ---------- 判分 ----------
    def judge(self, said):
        """判用户这一句。返回 (状态, 说明)：
        · "right"  说对了
        · "wrong"  说了中文但不对
        · "again"  没听懂/说无关的话
        """
        w = self.word()
        if not w:
            return "again", ""
        if check_meaning(said, w["en"], w["zh"]):
            return "right", w["zh"]
        # ★单字（"嗯""啊"）不判错，只当没听清 —— 判错会逼着孩子对着空气解释
        if len(_only_han(said)) >= 2:
            return "wrong", w["zh"]
        return "again", w["zh"]


def load_words(path=None):
    """可选：从 JSON 覆盖内置词库。格式 `[["apple","苹果"], ...]` 或 `{"words": [...]}`。

    ★读失败就**静默回落到内置词库**并打印原因 —— 背单词功能不能因为一个文件坏掉而消失。
    """
    if not path:
        return None
    import json
    import os
    if not os.path.isfile(path):
        return None
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        rows = data.get("words") if isinstance(data, dict) else data
        out = []
        for r in rows or []:
            if isinstance(r, (list, tuple)) and len(r) >= 2:
                en, zh = str(r[0]).strip(), str(r[1]).strip()
            elif isinstance(r, dict) and r.get("en"):
                en, zh = str(r["en"]).strip(), str(r.get("zh", "")).strip()
            else:
                continue
            if en and zh:
                out.append((en, zh))
        return out or None
    except Exception as e:
        print(f"[WORD] 词库读取失败（{e}）→ 用内置词库")
        return None
