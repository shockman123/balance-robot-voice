# -*- coding: utf-8 -*-
"""
小派机器人的「工具层」：记忆库 + 定时提醒 + 联网搜索（2026-12-04 新增）

为什么要单独一个模块，而不是塞进网关：
  网关已经 1840 行，而且里面是「音频流 → VAD → ASR → LLM → TTS → UDP」这条脆弱链路，
  工具逻辑跟它没有共享状态。分开放，两边都能单独跑测试。

★★设计上守住三条（都是这个项目踩过的教训）：
  ① **工具由模型决定，不由正则决定**。用户原型：「我们可能真的需要一个 function call
     的类似功能来调用，以后也可能有别的功能需要添加」。所以这里是标准的 OpenAI
     tools schema + tool_choice="auto"，加新工具只要往 TOOL_SPECS 里塞一条 + 在
     _dispatch() 里加一个分支。
  ② **开口的话由程序生成，不交给模型**。跟换表情那条一个道理：模型会把"没做"说成
     "已经做好了"。记忆存了什么、提醒定在几点，程序自己知道，就自己说。
  ③ **“查记忆”必须能容忍口语差异**。用户说"我的明信片在哪"，存的是"我把明信片夹在
     日记本里了" —— 字面不同。这里用 中文 bigram + 拼音音节 双重打分，而不是简单 substring。

存储：同目录 `memory_store.json`，原子写（先写 .tmp 再 os.replace），
      这样断电/杀进程不会留下半个文件。
"""

import os
import re
import json
import time
import datetime
import threading

try:
    from pypinyin import lazy_pinyin
    _HAS_PY = True
except Exception:                                   # 没装就退化成纯 bigram 匹配
    _HAS_PY = False
    def lazy_pinyin(s):
        return list(s)


# ===================== 配置 =====================
# ★支持用环境变量覆盖路径：跑测试时别去动真实的记忆库（这也是这条能被离线测的原因）。
MEM_PATH = os.environ.get("MEM_PATH") or os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "memory_store.json")

# 工具决策用哪个模型：实测 deepseek-flash 在 8/8 路由上全对，而且比 v4-pro 快 ~1.8s。
# ★ 只有"判断质量"不够时才换 pro —— 语音场景里延迟比智商更贵。
LLM_MODEL_TOOL = os.environ.get("LLM_MODEL_TOOL", "deepseek-flash")
TOOL_TIMEOUT   = 12.0
# 决策输出很短（一次工具调用约 40~80 token）。给多了模型就会开始"解释自己"，
# 反而拖慢并增加胡说概率。
TOOL_MAX_TOKENS = 160

# 预筛：**只在看起来像指令时才花一次 LLM 调用**。
# ★为什么需要它：工具决策要多花 0.7~2.4s，普通闲聊（"今天天气不错""讲个笑话"）
#   不该背这个成本。这层只负责"要不要去问模型"，**不负责判断用户想干什么** ——
#   真正的决定永远是模型做的，所以词表宁可写宽（误判的代价只是多一次 0.7s 的调用）。
_PREFILTER_WORDS = (
    "记", "提醒", "别忘", "忘了", "备忘", "存一下", "存下",
    "查", "找", "搜", "在哪儿", "在哪", "哪里", "放哪",
    "上次", "之前说", "我刚才说", "告诉过你",
    # ★2026-12-04 补：用户问"我晚上要开什么会来着？"——一个触发词都没有，
    #   被预筛挡掉了，模型根本没机会判断。这类"回忆式提问"的共性是带了这些虚词：
    "来着", "说过", "叫啥", "哪个", "哪一天", "哪天", "安排在", "是什么",
    "几点", "什么时候", "资料", "新闻", "天气", "多少钱", "怎么样", "多少度",
)
# ★"怎么样" 会把"你怎么样"这种寒暄也带进预筛 —— 故意留着：
#   宁可多问一次模型，也别让"这个手机怎么样"漏成没有搜索的瞎答。

# 疑问句的形态（"X呢""X在哪""X是什么""X几点"）—— 见 prefilter() 的说明，
# 这类句子**必须**交给模型判断，光靠关键词会漏。
_Q_RE = re.compile(r"[？?]|吗|呢|哪|什么|啥|几点|多少|谁|怎么|为什么|多久|是不是|有没有|来着")

# ★2026-12-22 内容创作类（见 prefilter 内注释）：工具层帮不上忙的纯生成请求
# ★2026-12-22 补：能力问答类 —— "你会干啥/能做什么"一个工具触发词都没有，
#   之前靠疑问句形态放行后白花一次工具决策（~1.5s），答案明明是 LLM 自己就能答的。
_TOOL_SKIP_RE = re.compile(
    r"笑话|谜语|脑筋急转弯|故事|古诗|诗|唱歌|唱首|唱个|逗我|开心|表演"
    r"|会干啥|会什么|能干啥|能做什么|能做啥|会做啥|什么功能|都会啥|都会什么")

_store_lock = threading.Lock()
_client = None
_store = {"version": 1, "items": []}


# ===================== 基础工具 =====================
def _now():
    return datetime.datetime.now()


def _parse_dt(s):
    """尽量宽容地解析时间串；失败返回 None。
    ★为什么宽容：模型给的格式不总是完全一致（"2026-12-04 19:00" / "19:00" / 带秒）。
      解析失败就当"没有提醒时间"，绝不能抛异常把整轮回复搞崩。"""
    if not s:
        return None
    s = str(s).strip().replace("/", "-").replace("T", " ")
    s = re.sub(r"\s+", " ", s)
    fmts = ("%Y-%m-%d %H:%M", "%Y-%m-%d %H:%M:%S", "%Y-%m-%d", "%H:%M", "%H:%M:%S")
    for f in fmts:
        try:
            dt = datetime.datetime.strptime(s, f)
        except ValueError:
            continue
        if f.startswith("%H"):                       # 只有时分 → 落到今天
            n = _now()
            dt = n.replace(hour=dt.hour, minute=dt.minute, second=0, microsecond=0)
        return dt
    return None


def _fmt_human(dt):
    """把时间说成人话："今天 19:00" / "明天 08:00" / "12月6日 09:30"。"""
    if dt is None:
        return ""
    today = _now().date()
    d = dt.date()
    delta = (d - today).days
    hm = f"{dt.hour:02d}:{dt.minute:02d}"
    if delta == 0:
        return f"今天 {hm}"
    if delta == 1:
        return f"明天 {hm}"
    if delta == -1:
        return f"昨天 {hm}"
    return f"{dt.month}月{dt.day}日 {hm}"


# ===================== 存储（原子写） =====================
def _load():
    global _store
    if not os.path.isfile(MEM_PATH):
        _store = {"version": 1, "items": []}
        return
    try:
        with open(MEM_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict) and isinstance(data.get("items"), list):
            _store = data
        else:                                        # 老版本/坏结构 → 兜底成空库
            _store = {"version": 1, "items": []}
    except Exception as e:
        print(f"[MEM ] ★记忆库读取失败（{e}）→ 本轮以空库运行，**不会覆盖原文件**")
        _store = {"version": 1, "items": []}


def _save():
    """原子写：先写 .tmp 再 replace。★直接 open('w') 写到一半断电 = 整个记忆库变空。"""
    tmp = MEM_PATH + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(_store, f, ensure_ascii=False, indent=1)
        os.replace(tmp, MEM_PATH)
        return True
    except Exception as e:
        print(f"[MEM ] ★记忆库写入失败: {e}")
        return False


def _new_id():
    # ★带微秒：同一次对话里"记一下A"紧接着"记一下B"是完全可能的，
    #   只用秒级时间 + len%100 会撞号，而 mark() 是按 id 找记录的 —— 撞号会改错条。
    return "m" + _now().strftime("%Y%m%d%H%M%S%f")[:-3]


# ===================== 记忆读写 =====================
def add_memory(text, remind_at=None, advance_min=0):
    """存一条。返回 (记录, 是否新提醒)。"""
    text = (text or "").strip()
    if not text:
        return None
    dt = _parse_dt(remind_at)
    rec = {
        "id": _new_id(),
        "type": "reminder" if dt else "fact",
        "text": text,
        # ★★2026-12-05 加：把**关键词**一起存下来。
        #   用户原话：「如果记录了，那么记录的关键词是什么 应该显示一下？
        #             然后我就知道该怎么查询了」。
        #   ★它同时是查询的第二条通道（见 score()）：只靠 bigram 时，
        #     "刚才我记得宽度是多少" 这种整句查询会被稀释到 0.16，够不到 0.22 阈值。
        "kw": keywords(text),
        "created": _now().strftime("%Y-%m-%d %H:%M:%S"),
    }
    if dt:
        rec["remind_at"] = dt.strftime("%Y-%m-%d %H:%M")
        adv = max(0, int(advance_min or 0))
        # ★★三种时间情况必须分开处理（实测踩过：日志说"不会触发"却当场触发了）
        #   ① 时间已经明显过去（>2 分钟）：记下来但**不触发**。否则用户下午 5 点说
        #      "提醒我 3 点开会"，1 秒后喇叭突然念一句"到点了，今天15:00"，莫名其妙。
        #      记录本身还有价值（他可能想留个痕），所以标记 fired+announced。
        #   ② 提前量已经过去了但时间本身还没到：把提前量清零，**到点**再提醒。
        #      例：18:50 说"19:00 的课提前 10 分钟提醒我" —— 提前点就是现在，
        #      照算会在下一秒念"还有 10 分钟"，而刚才那句确认已经说过了。
        #   ③ 正常情况：照用户说的提前量走。
        now = _now()
        if dt <= now - datetime.timedelta(minutes=2):
            rec["advance_min"] = adv
            rec["fired"] = True
            rec["announced"] = True
            rec["expired"] = True
            print(f"[MEM ] 提醒时间 {dt:%m-%d %H:%M} 已经过去了 → 只存档不触发")
        else:
            if dt - datetime.timedelta(minutes=adv) <= now + datetime.timedelta(seconds=60):
                adv = 0
            rec["advance_min"] = adv
            rec["fired"] = False
            rec["announced"] = False
    with _store_lock:
        _store["items"].append(rec)
        _save()
    return rec


def _norm(s):
    """归一化：去标点/空格，只留中英文数字。"""
    return re.sub(r"[^\u4e00-\u9fa5a-zA-Z0-9]", "", (s or "").lower())


def _bigrams(s):
    s = _norm(s)
    if len(s) < 2:
        return {s} if s else set()
    return {s[i:i + 2] for i in range(len(s) - 1)}


def _pys(s):
    """拼音音节集合。★用整音节而不是首字母：'明信片' vs '名字' 首字母都是 mxp/mz，
    但音节完全不同。首字母只适合做索引，不适合做相似度。"""
    s = _norm(s)
    if not s:
        return set()
    return set(p for p in lazy_pinyin(s) if p and p.strip())


# ===================== 关键词（2026-12-05）=====================
# ★为什么要有这一层：用户的追问是「记录的关键词是什么，应该显示一下」。
#   两个原因都成立：
#     ① **可观测**：他看见"存的是「宽度是60」，关键词 宽度/60"，就知道该怎么问；
#     ② **可检索**：只靠 bigram 时，整句查询会被稀释（"刚才我记得宽度是多少" vs
#        "宽度是60" 只重合 "宽度/度是" 两个，0.16 分，够不到 0.22 阈值）——
#        关键词命中是**精确命中**，不该被句子长度冲淡。
_MEASURE_LABELS = (
    "长度", "宽度", "高度", "厚度", "深度", "直径", "半径", "周长",
    "角度", "倾角", "坡度", "水平度", "距离", "尺寸", "数值", "读数",
    "重量", "面积", "体积", "电压", "电流", "温度",
)

# 明显不是"测量值"的量词/场景 —— 出现就不当测量速记（防止"我今年20岁""一共3个"被存）
# ★2026-12-05 修正：原来按"句子里出现'个'就排除"，把用户真话
#   「现在测的**这个**东西长度是40」误杀了。现在只靠"测量词 + 唯一数字"两个条件，
#   这个表只留给以后需要时用。
_NOT_MEASURE_CTX = ("岁", "元", "块", "人", "次")

# 数值后面可以跟的单位（连单位一起存，"宽度是60毫米"比"宽度是60"更好查）
_UNIT_RE = r"(mm|cm|dm|km|m|毫米|厘米|分米|米|度|°|克|kg|公斤|伏|v|瓦|w|毫安|安)"


def _norm_keep_dot(s):
    """归一化但**保留小数点**。★_norm 会把 "12.5" 变成 "125"，
    测量值最怕这个 —— 12.5mm 存成 125mm 是不会报错的错。"""
    return re.sub(r"[^\u4e00-\u9fa5a-zA-Z0-9.]", "", (s or "").lower())


def keywords(text):
    """抽出这条记忆的"关键词"：测量名 + 数字 + 剩下的名词性片段。

    ★克制：**只用于展示和"精确命中"加分**，不取代 bigram 打分。
      改打分是全局风险（会撞掉 32 条记忆单测），加一条正交通道更安全。
    """
    t = _norm(text)
    if not t:
        return []
    out = []
    for m in _MEASURE_LABELS:
        if m in t:
            out.append(m)
    for n in re.findall(r"\d+(?:\.\d+)?", _norm_keep_dot(text)):
        if n not in out:
            out.append(n)
    # 去掉测量名和数字后剩下的连续汉字片段（≥2 字）当补充词
    rest = t
    for m in _MEASURE_LABELS:
        rest = rest.replace(m, " ")
    rest = re.sub(r"\d+(?:\.\d+)?", " ", rest)
    for seg in re.split(r"[^a-zA-Z\u4e00-\u9fff]+", rest):
        # ★片段里只要含口语填充词就整段丢掉："刚才我记得宽度是多少" 会被切成
        #   「刚才我记得」「是多少」两段，两段都带 stop 词 → 关键词只剩「宽度」。
        #   ★不这么做的后果：这些填充片段会**撑大 kw_hit 的分母**，
        #     1/3 的命中率达不到阈值 0.5，等于这条通道白加（这是第一次跑测就抓到的）。
        if any(s in seg for s in _STOP_SEGS):
            continue
        if len(seg) >= 2 and seg not in out:
            out.append(seg)
    return out[:6]


# 口语填充词，不算关键词（否则每条记忆都带一堆"刚才/我记得"）
_STOP_SEGS = {
    "刚才", "我记", "记得", "记录", "一下", "这个", "东西", "现在", "测的",
    "帮我", "记住", "告诉", "多少", "什么", "就是", "已经", "然后", "还有",
}


def _hard_kws(kws):
    """"硬关键词"：测量名 + 纯数字。

    ★为什么分软硬：一段口语里"宽度"是唯一的信息点，"刚才我记得""是多少"是噪声。
      kw_hit 如果拿**全部**关键词当分母，噪声越多命中率越低 —— 实测
      "刚才我记得宽度是多少" 只能拿到 1/3，够不到 0.5 的门槛。
      硬关键词做分母 = "你问的那几个量/数，库里都有吗"，这才是用户的本意。
    """
    return [k for k in kws
            if k in _MEASURE_LABELS or re.fullmatch(r"-?\d+(?:\.\d+)?", k or "")]


def kw_hit(query, text, kw=None):
    """查询词与记忆的关键词重合度（0~1）。★精确命中通道。

    ★分母优先用**硬关键词**（测量名/数字）；只有查询里一个硬词都没有时
      才退回全部关键词（那时候多半是"明信片"这类普通名词查询）。
    """
    q = set(keywords(query))
    if not q:
        return 0.0
    t = set(kw if kw is not None else keywords(text))
    if not t:
        return 0.0
    base = set(_hard_kws(q)) or q
    return len(base & t) / len(base)


def parse_measure(text):
    """从「宽度是60」「长度 40」「记一下高度12.5毫米」里抽出 `(量, 数值)`；不是测量陈述返回 None。

    ★约束很硬（宁可不认，也不要乱存）：
      · 必须正好**一个测量名** + **一个数字**
      · ★**不做"含'个/岁/元'就排除"** —— 用户的真实说法是
        "现在测的**这个**东西长度是40"，里面就有"个"。用"测量词 + 唯一数字"两个条件
        就够了："我今年20岁""一共3个"因为没有测量词，已经被挡在外面。
      · 数字后面紧跟单位的（mm/毫米/度…）连单位一起存，查询时更准。
    """
    raw = text or ""
    t = _norm(raw)
    labels = [m for m in _MEASURE_LABELS if m in t]
    if len(labels) != 1:
        return None
    nums = re.findall(r"-?\d+(?:\.\d+)?", _norm_keep_dot(raw))
    if len(nums) != 1:
        return None
    m = re.search(r"(-?\d+(?:\.\d+)?)\s*(" + _UNIT_RE + r")?", _norm_keep_dot(raw))
    val = (m.group(1) + (m.group(2) or "")) if m else nums[0]
    return labels[0], val


def auto_measure(text):
    """**测量速记**：本地直存，不调模型。返回要说的话，或 None（不是测量陈述）。

    ★用户场景：「在尺子模式下，经常需要帮忙记录一些数据」——
      他连续报"宽度是60""长度是40"，希望每句都立刻记下、立刻有反馈。
      ★为什么必须走本地：模型按 `_TOOL_SYS` 的规则，**陈述事实一律不存**
        （那条规则是为了防"顺口提的事被自作主张记下来"），所以"宽度是60"永远存不进去。
        但"量词 + 数字"是**结构化**的，本地判得比模型准，还省掉 0.6~1.5s。
      ★答复由程序生成，不由模型 —— 否则就会出现日志里那种
        "模型说'记下了'、其实什么都没存"。
    """
    pm = parse_measure(text)
    if not pm:
        return None
    label, val = pm
    rec = add_memory(f"{label}是{val}", None, 0)
    if not rec:
        return None
    print(f"[MEM ] 速记(本地) {rec['type']} #{rec['id']}: {rec['text']} | 关键词: {rec['kw']}")
    return f"好，{label} {val}，记下了。"


def score(query, text):
    """0~1 的相似度：中文 bigram 占 7 成，拼音音节占 3 成。
    ★为什么不直接 substring：用户问"我的明信片在哪"，存的是"我把明信片夹在日记本里" ——
      字面一个都不重合的片段很多，但 bigram（明信/信片）能对上，拼音还能补上同音错字。"""
    qb, tb = _bigrams(query), _bigrams(text)
    if not qb:
        return 0.0
    s = 0.7 * (len(qb & tb) / len(qb))
    if _HAS_PY:
        qp, tp = _pys(query), _pys(text)
        if qp:
            s += 0.3 * (len(qp & tp) / len(qp))
    return round(s, 3)


def search_memory(query, top=3, min_score=0.22):
    """按相关度返回命中的记忆（新的优先，同分时后面的记录赢）。

    ★★2026-12-05：加了**关键词精确命中**通道（不取代 bigram，取两者较大）。
      原因见 keywords()：整句查询会被句子长度稀释到阈值以下，而"宽度"四个字
      在 "宽度是60" 里是**精确命中**，不该因为用户多说了一句"刚才我记得"就查不到。
    """
    with _store_lock:
        items = list(_store["items"])
    scored = []
    for i, r in enumerate(items):
        sc = _match_score(query, r.get("text", ""), r.get("kw"))
        if sc >= min_score:
            scored.append((sc, i, r))
    scored.sort(key=lambda x: (-x[0], -x[1]))
    return [r for _, _, r in scored[:top]]


def _query_core(q):
    """把口语查询削成"核心短语"：剥掉开场白（我/上次/说的…）和问尾（是多少/几点/在哪…）。

    ★为什么要它（2026-12-21，用户报"要求记录的东西有些查不到"）：
      「我上次说的网课是几点」整句对「晚上7点40上网课」只有 0.2 分，够不到 0.22 阈值 ——
      开场白和问尾把 bigram 分母撑大了。削成「网课」之后 bigram+拼音双双命中。
      ★只用在 recall 未命中后的**重查通道**，不动主查询 —— 主查询的分数还要打日志给用户看。"""
    t = _norm(q)
    t = re.sub(r"^(请|麻烦|帮我|你|我们|我)+", "", t)
    t = re.sub(r"(上次|之前|刚才|那天|前面|早晚|然后)+", "", t)
    t = re.sub(r"(说的|让你记的|让你存的|记的|记录的|提到的|让你提醒的)+", "", t)
    t = re.sub(r"(是多少|是几|几点|是什么|在哪儿|在哪|哪里|哪儿|多少|什么|啥|来着|吗|呢|是)+$", "", t)
    return t


def _match_score(query, text, kw=None):
    """最终排序分 = max(bigram 相似度, 关键词命中 × 0.9)。"""
    s = score(query, text)
    k = kw_hit(query, text, kw)
    if k >= 0.5:
        s = max(s, round(0.9 * k, 3))
    return s


def _store_size():
    with _store_lock:
        return len(_store["items"])


def _best_score(query):
    """库里最相关那条的分数 —— 只用于日志。
    ★为什么要有这个日志：用户报"我明明记了，它说没有"时，第一件要分清的是
      「库是空的」还是「有记录但没匹配上（阈值/措辞问题）」。没有这个数字就只能猜。"""
    with _store_lock:
        items = list(_store["items"])
    return max((_match_score(query, r.get("text", ""), r.get("kw")) for r in items), default=0.0)


def top_candidates(query, n=3):
    """查询未命中时，列出"最接近的几条"（分数 + 文本 + 关键词）。

    ★用户原话：「如果记录了，那么记录的关键词是什么 应该显示一下？
      然后我就知道该怎么查询了」—— 光说"最高分 0.15"他没法行动；
      **把候选和它们的文本摆出来**，他一眼就知道自己是记成"宽度是60"还是没记上。
    """
    with _store_lock:
        items = list(_store["items"])
    rows = [(_match_score(query, r.get("text", ""), r.get("kw")), r) for r in items]
    rows.sort(key=lambda x: -x[0])
    return [(round(s, 2), r.get("text", ""), r.get("kw") or []) for s, r in rows[:n]]


# ===================== 提醒 =====================
def due_reminders(now=None):
    """到点（含提前量）且还没触发过的提醒。"""
    now = now or _now()
    out = []
    with _store_lock:
        for r in _store["items"]:
            if r.get("type") != "reminder" or r.get("fired"):
                continue
            dt = _parse_dt(r.get("remind_at"))
            if not dt:
                continue
            fire_at = dt - datetime.timedelta(minutes=int(r.get("advance_min") or 0))
            if now >= fire_at:
                out.append(r)
    return out


def mark(r, **kw):
    """改一条记录的字段并落盘（fired / announced）。"""
    with _store_lock:
        for it in _store["items"]:
            if it.get("id") == r.get("id"):
                it.update(kw)
                break
        _save()


def pending_reminders():
    """已经到点、但当时没能开口说的提醒 —— 等下次进入语音对话补播。"""
    with _store_lock:
        return [r for r in _store["items"]
                if r.get("type") == "reminder" and r.get("fired") and not r.get("announced")]


def stats():
    with _store_lock:
        items = list(_store["items"])
    n_fact = sum(1 for r in items if r.get("type") == "fact")
    n_rem = sum(1 for r in items if r.get("type") == "reminder")
    n_pend = sum(1 for r in items if r.get("type") == "reminder"
                 and r.get("fired") and not r.get("announced"))
    return f"{len(items)} 条（备忘 {n_fact} / 提醒 {n_rem}，待补播 {n_pend}）"


# ============ ★2026-12-05：把"我记了什么"直接说出来 / 打出来 ============
# 用户原话：「如果记录了，那么记录的关键词是什么 应该显示一下？然后我就知道该怎么查询了」
# ★两个入口：
#   · 串口 `memlist`（网关）→ 打印每条的 id / 文本 / 关键词 / 时间，**不占对话轮次**
#   · 语音「你记了什么」→ 只念最近 3 条（TTS 念不了长清单）
_LIST_WORDS = ("你记了什么", "你记了些什么", "都记了什么", "记了哪些", "记住什么了",
               "有什么记录", "看看记录", "记忆里有什么", "你记得什么", "念一下记录")


def wants_list(text):
    """要不要报菜名（列出最近记的东西）。"""
    t = _norm(text)
    if not t:
        return None
    for w in _LIST_WORDS:
        if _norm(w) in t:
            return w
    return None


def list_memories(limit=8):
    with _store_lock:
        items = list(_store["items"])
    out = list(reversed(items[-limit:]))
    return out


def render_list(limit=8):
    """串口用的多行清单。"""
    items = list_memories(limit)
    if not items:
        return "[MEM ] 记忆库是空的"
    lines = [f"[MEM ] 最近 {len(items)} 条（新 → 旧）："]
    for r in items:
        typ = "提醒" if r.get("type") == "reminder" else "备忘"
        when = r.get("created", "")
        lines.append(f"  #{r.get('id')}  {typ}  {when}  {r.get('text')}")
        lines.append(f"        关键词: {r.get('kw') or []}"
                     + (f"  提醒时间 {r.get('remind_at')}" if r.get("remind_at") else ""))
    return "\n".join(lines)


def say_list(limit=3):
    """语音播报版：只念最近 3 条，去掉句号。"""
    items = list_memories(limit)
    if not items:
        return "我这儿还什么都没记。"
    parts = [r.get("text", "").strip().rstrip("。") for r in items]
    return "最近记的是：" + "；".join(parts) + "。"


# ===================== 联网搜索（无 key，直连抓页面） =====================
_UA = {
    "User-Agent": ("Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 "
                   "(KHTML, like Gecko) Chrome/120.0 Safari/537.36"),
    "Accept-Language": "zh-CN,zh;q=0.9",
}


def _clean(s):
    return re.sub(r"\s+", " ", (s or "")).strip()


def _bing(query, n):
    import requests
    from bs4 import BeautifulSoup
    r = requests.get("https://cn.bing.com/search",
                     params={"q": query, "setlang": "zh-Hans", "ensearch": "0"},
                     headers=_UA, timeout=8)
    r.raise_for_status()
    soup = BeautifulSoup(r.text, "lxml")
    out = []
    for li in soup.select("li.b_algo"):
        a = li.select_one("h2 a")
        if not a:
            continue
        title = _clean(a.get_text())
        cap = li.select_one("p") or li.select_one(".b_caption")
        snippet = _clean(cap.get_text()) if cap else ""
        if title:
            out.append({"title": title, "snippet": snippet,
                        "url": a.get("href", "")})
        if len(out) >= n:
            break
    return out


def _baidu(query, n):
    """兜底。百度 HTML 结构常变，且对无 cookie 的请求可能只给半页 —— 所以只当备胎。"""
    import requests
    from bs4 import BeautifulSoup
    r = requests.get("https://www.baidu.com/s", params={"wd": query},
                     headers=_UA, timeout=8)
    r.raise_for_status()
    soup = BeautifulSoup(r.text, "lxml")
    out = []
    for div in soup.select("div.result, div.c-container"):
        a = div.select_one("h3 a")
        if not a:
            continue
        title = _clean(a.get_text())
        cap = div.select_one(".c-abstract, .content-right_8Zs40, span")
        snippet = _clean(cap.get_text()) if cap else ""
        if title:
            out.append({"title": title, "snippet": snippet, "url": a.get("href", "")})
        if len(out) >= n:
            break
    return out


# ---- 天气短路：搜索引擎给"百科词条"，而用户要的是温度和降水 ----
_WCODE = {
    0: "晴", 1: "晴间多云", 2: "多云", 3: "阴", 45: "雾", 48: "雾凇",
    51: "毛毛雨", 53: "小雨", 55: "中雨", 56: "冻雨", 57: "冻雨",
    61: "小雨", 63: "中雨", 65: "大雨", 66: "冻雨", 67: "冻雨",
    71: "小雪", 73: "中雪", 75: "大雪", 77: "雪粒",
    80: "阵雨", 81: "阵雨", 82: "强阵雨", 85: "阵雪", 86: "强阵雪",
    95: "雷阵雨", 96: "雷阵雨伴冰雹", 99: "雷阵雨伴冰雹",
}
# 默认真实城市（用户常驻乌鲁木齐；可用环境变量 MY_CITY 覆盖）
MY_CITY = os.environ.get("MY_CITY", "乌鲁木齐")


def _city_from(query):
    """从"乌鲁木齐今天天气怎么样"里抠出城市名；抠不到用 MY_CITY。"""
    q = re.sub(r"(今天|明天|后天|现在|这边|这里|当地|的|天气|气温|温度|怎么样|如何|多少度|冷不冷|热不热)",
               " ", query or "")
    q = re.sub(r"[^\u4e00-\u9fa5a-zA-Z]", "", q).strip()
    return q or MY_CITY


def weather(query):
    """返回一句人话，失败返回 ""。★无 key：open-meteo 地理编码 + 预报两个公开接口。"""
    import requests
    city = _city_from(query)
    try:
        g = requests.get("https://geocoding-api.open-meteo.com/v1/search",
                         params={"name": city, "count": 1, "language": "zh"},
                         timeout=6).json()
        if not g.get("results"):
            return ""
        loc = g["results"][0]
        f = requests.get("https://api.open-meteo.com/v1/forecast", params={
            "latitude": loc["latitude"], "longitude": loc["longitude"],
            "current": "temperature_2m,weather_code",
            "daily": "temperature_2m_max,temperature_2m_min",
            "timezone": "Asia/Shanghai", "forecast_days": 1,
        }, timeout=6).json()
        cur = f.get("current") or {}
        day = f.get("daily") or {}
        t = cur.get("temperature_2m")
        code = cur.get("weather_code")
        desc = _WCODE.get(int(code), "") if code is not None else ""
        hi = (day.get("temperature_2m_max") or [None])[0]
        lo = (day.get("temperature_2m_min") or [None])[0]
        name = loc.get("name") or city
        if t is None:
            return ""
        s = f"{name}现在 {round(t)} 度"
        if desc:
            s += f"，{desc}"
        if hi is not None and lo is not None:
            s += f"。今天最高 {round(hi)} 度，最低 {round(lo)} 度。"
        else:
            s += "。"
        return s
    except Exception as e:
        print(f"[SRCH] 天气接口失败: {type(e).__name__}: {str(e)[:60]}")
        return ""


def _tidy_text(s, limit=1200):
    """把网页正文/摘要洗成能交给 LLM 的干净文本。
    ★实测踩到的噪声（真出现过）：百科词条后面挂 `[48] [89]` 脚注、结尾有
      `…阅读更多`、整段外文人名地名、连续空白 —— 都要清掉。
    ★和旧的 _clean_snippet（只留一句给 TTS 念）不同：这里的输出是给**模型看的资料**，
      所以保留多个句子、截到 limit 字。"""
    s = _clean(s)
    s = re.sub(r"^\d{4}年\d{1,2}月\d{1,2}日\s*[·\-—]?\s*", "", s)   # "2025年7月28日 ·" 前缀
    s = re.sub(r"\[\d+\]", "", s)                       # [48] [89] 脚注
    s = re.sub(r"[（(]\s*[)）]", "", s)                  # 空括号
    s = re.sub(r"(…|\.\.\.)?\s*阅读更多.*$", "", s)      # …阅读更多
    s = re.sub(r"(展开全文|收起全文|点击查看|广告|下载客户端)", " ", s)
    s = s.strip(" 　·-—|")
    if not s:
        return ""
    cjk = len(re.findall(r"[\u4e00-\u9fa5]", s))
    if cjk < len(s) * 0.20:                            # 外文/符号占绝对多数 → 对中文对话没用，丢
        return ""
    if len(s) > limit:
        # 在句号/问叹号处截断，切不出就在逗号处收尾
        head = s[:limit]
        k = max(head.rfind("。"), head.rfind("！"), head.rfind("？"))
        if k >= limit * 0.5:
            return head[:k + 1]
        k = max(head.rfind("，"), head.rfind("；"), head.rfind(","))
        if k >= limit * 0.5:
            return head[:k + 1]
        return head + "…"
    return s


def _fetch_page(url, limit=1200, timeout=6):
    """抓一个结果页的**正文**（不是只有搜索摘要）。
    ★为什么需要：用户原话「搜索的东西好像都被省略了很多，只有一些标题啥的」——
      搜索引擎的 snippet 只有 60~90 字，模型拿它整理不出像样的回答。
      抓正文后模型才有料可用；抓不到就退回用摘要。
    ★2026-12-21 实测：只用 User-Agent，百度百科/知乎直接 403 —— 必须带
      Referer + Accept 等整组头装成浏览器点击过去的（从搜索结果页点进来的）。"""
    import requests
    from bs4 import BeautifulSoup
    if not url or not url.startswith("http"):
        return ""
    hdr = dict(_UA)
    hdr.update({
        "Accept": ("text/html,application/xhtml+xml,application/xml;q=0.9,"
                   "image/avif,image/webp,*/*;q=0.8"),
        "Referer": "https://cn.bing.com/search",
        "Accept-Encoding": "gzip, deflate",
        "Connection": "keep-alive",
        "Upgrade-Insecure-Requests": "1",
    })
    try:
        r = requests.get(url, headers=hdr, timeout=timeout, allow_redirects=True)
        r.raise_for_status()
        soup = BeautifulSoup(r.text, "lxml")
        for tag in soup(["script", "style", "noscript", "header", "footer",
                         "nav", "aside", "form"]):
            tag.decompose()
        txt = _tidy_text(soup.get_text(" "), limit)
        return txt if len(txt) >= 60 else ""        # 太短 = 登录页/反爬页，没价值
    except Exception as e:
        print(f"[SRCH] 正文抓取失败 {url[:60]}: {type(e).__name__}: {str(e)[:60]}")
        return ""


# ★2026-12-21 实测：这些站对无 cookie 的脚本硬封锁（403，加 Referer/cookie 都没用），
#   别在它们身上浪费时间 —— 直接跳过，把机会留给能抓的页面。
_BLOCKED_HOSTS = ("baike.baidu.com", "zhihu.com", "zhuanlan.zhihu.com",
                  "wenku.baidu.com", "xueshu.baidu.com", "weixin.qq.com")


def _enrich_with_content(results, max_pages=6, max_ok=2):
    """给结果补正文（content 字段）。失败静默 —— 模型还能用摘要。
    ★多试几条：排在前面的常是百科/知乎这种抓不到的站，跳过它们往后找。"""
    ok = 0
    tried = 0
    for r in results:
        if ok >= max_ok or tried >= max_pages:
            break
        url = r.get("url", "")
        if not url or any(h in url for h in _BLOCKED_HOSTS):
            continue
        tried += 1
        body = _fetch_page(url)
        if body:
            r["content"] = body
            ok += 1
    return ok


def web_search(query, n=6):
    """返回 [{title, snippet, url, content?}]。天气走专用接口，其余先 bing 后 baidu。
    ★2026-12-21：结果会再由 _enrich_with_content 抓正文 —— 交给 LLM 整理回答，
      不再像旧版那样直接把 90 字摘要 TTS 念出去（用户口径：搜索结果要交给模型组织）。
    ★为什么不用付费 API：用户口径「他直接自己查询就可以了，反正是 python 可以直接运行脚本」。
      代价是可能被反爬限流 —— 所以必须有兜底源，且失败要能优雅降级成"没查到"，
      绝不能让搜索失败把整轮对话拖崩。"""
    if "天气" in (query or "") or "气温" in (query or "") or "多少度" in (query or ""):
        w = weather(query)
        if w:
            # direct=True：这句话直接念，不要再套"网上说："
            return [{"title": "天气", "snippet": w, "url": "", "direct": True}]
    for fn, name in ((_bing, "bing"), (_baidu, "baidu")):
        try:
            res = fn(query, n)
            if res:
                n_ok = _enrich_with_content(res)
                print(f"[SRCH] {name}: {len(res)} 条，抓到正文 {n_ok} 篇")
                return res
            print(f"[SRCH] {name} 返回 0 条")
        except Exception as e:
            print(f"[SRCH] {name} 失败: {type(e).__name__}: {str(e)[:80]}")
    return []


def render_search_context(search):
    """把搜索结果排成给 LLM 的资料块（不是给人念的）。
    ★正文优先，没抓到正文的条目退回摘要。"""
    q = search.get("query", "")
    res = search.get("results", [])
    parts = [f"【搜索资料】关键词「{q}」，刚从网上搜到："]
    used = 0
    for i, r in enumerate(res, 1):
        body = _tidy_text(r.get("content") or "", 1000) or _tidy_text(r.get("snippet") or "", 200)
        if not body:
            continue
        used += 1
        parts.append(f"◆ 资料{used}：{r.get('title', '')}\n{body}")
    if used == 0:
        parts.append("（没有取到可用的正文）")
    return "\n\n".join(parts)


# ===================== 工具定义（给模型看的） =====================
TOOL_SPECS = [
    {
        "type": "function",
        "function": {
            "name": "save_memory",
            "description": ("用户【明确要求你记住】或【明确让你到点提醒】时调用。"
                            "必须句子里有「记一下/帮我记/记住/记着/别忘了/提醒我」这类动词。"
                            "★用户只是**陈述**一件事（「我晚上7点有网课」「钥匙在抽屉里」）"
                            "而没有要求你记 → 绝对不要调用。"
                            "例：帮我记一下我把明信片夹在日记本里了；"
                            "帮我记一下晚上7点有网课，提前10分钟提醒我。"),
            "parameters": {
                "type": "object",
                "properties": {
                    "text": {"type": "string",
                             "description": "要记住的内容，保留用户原话里的细节（物品名、地点、时间）"},
                    "remind_at": {"type": "string",
                                  "description": ("需要到点主动提醒时填，格式 YYYY-MM-DD HH:MM，"
                                                  "必须结合当前时间把“晚上7点”“明天早上8点”换算成具体日期；"
                                                  "只是备忘、不需要定时提醒时留空")},
                    "advance_min": {"type": "integer",
                                    "description": "提前多少分钟提醒；用户没说就填 0"},
                },
                "required": ["text"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "recall_memory",
            "description": ("用户要查【以前让你记过的事】时调用。"
                            "例：查一下我的明信片在哪里；我上次说的那个网课是几点。"),
            "parameters": {
                "type": "object",
                "properties": {
                    "query": {"type": "string", "description": "要查的关键内容，只用关键词，不要整句"},
                },
                "required": ["query"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "web_search",
            "description": ("用户问【外部世界的实时/未知信息】时调用：新闻、天气、比分、价格、"
                            "某个东西是什么、某个地方在哪。"
                            "★注意：问“我以前让你记的事”用 recall_memory，不要用这个。"),
            "parameters": {
                "type": "object",
                "properties": {
                    "query": {"type": "string", "description": "搜索关键词，精简，2~10 个字"},
                },
                "required": ["query"],
            },
        },
    },
]

_TOOL_SYS = (
    "你是小派机器人的工具调度器。当前时间：{now}（{week}）。\n"
    "\n"
    "【最关键的一条】只有用户**明确要求你记住**时才调用 save_memory。\n"
    "  明确要求 = 句子里有「记一下 / 帮我记 / 记住 / 记着 / 别忘了 / 提醒我」这类动词。\n"
    "  仅仅**陈述事实**（「钥匙在抽屉里」「我晚上7点有网课」「我明天要去学校」）→ **绝不保存**。\n"
    "  用户只是在聊天、或者顺口提一件事，你不要自作主张替他记。\n"
    "\n"
    "其余判断：\n"
    "  · 查以前记过的事 → recall_memory（用户问「X在哪 / X呢 / 上次说的Y」都算）\n"
    "  · ★用户问**某个具体的量是多少**（「宽度是多少」「长度多少」「刚才记的是多少」\n"
    "    「量出来那个数是多少」）→ recall_memory，query 只给那个量名（如「宽度」），\n"
    "    **不要把整句口语塞进 query** —— 整句会把相似度稀释掉，查不到。\n"
    "  · ★用户报一个**测量数值**（长度/宽度/高度/角度/直径…+ 数字，例如「宽度是60」\n"
    "    「高度12.5」）→ 调用 save_memory 存成「宽度是60」。这是测量场景的连续报数，\n"
    "    即使没说「记」也要存。（普通陈述句仍然不存，见最上面那条。）\n"
    "  · 问外部实时信息（新闻/天气/价格/是什么）→ web_search\n"
    "  · 打招呼、闲聊、讲笑话、问你是谁、让你做动作 → 一个工具都不要调\n"
    "宁可少调用，也不要为了显得勤快而调用。"
)

# ★★"漏记"是语音场景里最糟的失败：用户以为记住了，其实什么都没存，明天才发现。
#   实测同一句"帮我记一下，我晚上7点要参加个网课"4 次里有 1 次被判断成闲聊
#   （模型偶发，temperature=0 也不保证逐字可复现）。
#   对策不是自己写正则去抢判断权，而是**发现"明显是记东西"时再问模型一次**，
#   并明确告诉它"这句很可能要调工具" —— 判断权仍然在模型手里，只是多给一次机会。
_STRONG_MARKERS = ("帮我记", "记一下", "记住", "记着", "别忘了", "别忘记",
                   "提醒我", "记得提醒", "到时候提醒", "帮我存")
_NUDGE = ("★注意：这句用户明确要求【记住/提醒】，如果你上一轮判断成了普通闲聊，"
          "请重新判断 —— 这种情况应当调用 save_memory。")


# ===================== 模型侧：决定调不调工具 =====================
def init(api_key, base_url="https://api.deepseek.com", model=None):
    global _client
    from openai import OpenAI
    _client = OpenAI(base_url=base_url, api_key=api_key,
                     timeout=TOOL_TIMEOUT, max_retries=0)
    _TRIM_LEGACY()
    _load()
    if model:
        globals()["LLM_MODEL_TOOL"] = model
    print(f"[MEM ] 记忆库就绪：{stats()}")
    print(f"[MEM ] 文件：{MEM_PATH}")
    return True


def _TRIM_LEGACY():
    """占位：以后老格式迁移写在这里（现在无需处理）。"""


def prefilter(text):
    """便宜的"要不要问模型"开关。注意：它**不判断意图**，只负责省一次调用。

    ★★2026-12-04 实测漏判（用户现场日志）：问「明信片呢」「我的明信片」时，
      这句话里一个触发词都没有 —— 预筛直接把工具层跳过了，于是走了普通聊天，
      模型只好从**对话历史**里翻，答出"我这儿没有明信片的记录哦，你之前只跟我说过钥匙…"，
      而库里明明除了钥匙什么都没有。用户看到的就是"我明明记了，它说没有"。
    ★根因不是阈值，是**类别**：疑问句的形态太多（"X呢""X在哪""X哪儿去了""X是什么"），
      靠枚举触发词永远追不上。而"是不是在问我要东西"这件事，模型判得比词表准。
      所以：**疑问句一律交给模型判断**。代价是寒暄类疑问（"你好吗"）多花约 1 秒，
      换来"查记忆永不漏"，这个交换是值的。
    """
    if not text:
        return False
    t = text.strip()
    # ★纯寒暄白名单：这几个词不值得为它多花 0.7s（它们是"最短的句子"和"最高频的句子"
    #   的交集，砍掉它们不会漏任何工具意图）。★只在整句归一后 ≤3 字时生效，
    #   所以"好的，帮我把钥匙记一下"不会被误放。
    core = re.sub(r"[，,。、！!？?…~〜\s]|呀|啊|呢|吧|啦|哦|嘛", "", t)
    if core and len(core) <= 3 and core in ("你好", "您好", "谢谢", "再见", "拜拜",
                                            "嗯", "嗯嗯", "好的", "好", "没事",
                                            "在吗", "在么", "在吗在吗", "在么在么"):
        return False
    # ★"XX在吗"带称呼就超过 3 字了（"小潘在吗"=4 字）——单独立一条，工具层对
    #   这句话毫无用处，实测白花 1.12s 工具决策。
    if "在吗" in core and len(core) <= 6:
        return False
    if any(w in t for w in _PREFILTER_WORDS):
        return True
    # ★★2026-12-22【内容创作类直接跳过】（实测浪费 1.5s：用户说"给我讲个笑话"
    #   ——6 个字命中下面的短句闸门 → 花一次 LLM 调用问"要不要用工具"，
    #   模型说不用，才开始正常聊天 → 说完→首音凭空多 1.5s 且日志毫无显示。
    #   笑话/谜语/故事/古诗/唱歌是纯内容生成，记忆库和搜索对这些【毫无用处】，
    #   不需要问模型，直接放行到聊天。
    # ★★必须放在 _Q_RE **之前**："你会干啥/能做什么"这类能力问答里恰好有
    #   "啥/什么"，先被疑问句形态放行就轮不到这里了（冒烟测试抓到的）。
    if _TOOL_SKIP_RE.search(t):
        if os.environ.get("MEM_VERBOSE") == "1":
            print(f"[MEM ] 内容创作类，跳过工具：{t[:30]}")
        return False
    if _Q_RE.search(t):
        return True
    # ★短句闸门（2026-12-04 补）：语音里"我的明信片""明信片"这种**省略句**极常见，
    #   它既没有疑问词也不是关键词 —— 但只要短，就一定是"在对机器人下指令"，
    #   闲聊不会这么短。**用长度当特征，比枚举词表可靠**。
    if len(_norm(t)) <= 8:
        return True
    if os.environ.get("MEM_VERBOSE") == "1":
        print(f"[MEM ] 预筛未命中（不查工具）：{t[:30]}")
    return False


def decide(text, nudge=False):
    """返回 (工具名, 参数dict) 或 None。**不执行**，只决策。
    nudge=True 时在系统提示里加一句"这句明确要求记住/提醒"，用于漏判后的二次机会。"""
    if not _client or not text:
        return None
    now = _now()
    week = "一二三四五六日"[now.weekday()]
    sysmsg = _TOOL_SYS.format(now=now.strftime("%Y-%m-%d %H:%M"), week="周" + week)
    if nudge:
        sysmsg += "\n" + _NUDGE
    msgs = [
        {"role": "system", "content": sysmsg},
        {"role": "user", "content": text},
    ]
    try:
        r = _client.chat.completions.create(
            model=LLM_MODEL_TOOL, messages=msgs,
            tools=TOOL_SPECS, tool_choice="auto",
            temperature=0, max_tokens=TOOL_MAX_TOKENS,
            # ★★必须关掉思考（2026-12-04 实测）：不写这一行，模型每次先吐 37~48 字
            #   `reasoning_content` 再决定调不调工具，实测 2.3s 起；关掉之后稳定在
            #   0.5~1.3s。判断工具这件事不需要推理链 —— 它只需要读一句话。
            #   这和聊天那条调用（call_llm_stream）用的 `reasoning_effort="none"` 是同一个道理。
            reasoning_effort="none",
            # ★★`max_retries` 不在这里（SDK 2.x 只在构造器上），写了就是每轮 TypeError。
            timeout=TOOL_TIMEOUT,
        )
        choice = r.choices[0]
        tc = choice.message.tool_calls
        if not tc:
            return None
        fn = tc[0].function
        try:
            args = json.loads(fn.arguments or "{}")
        except json.JSONDecodeError:
            args = {}
        return fn.name, args
    except Exception as e:
        # ★工具层故障必须静默降级成"没识别到" —— 后面还有正常聊天兜着，
        #   绝不能让一次失败的决策把这一轮对话吃掉。
        print(f"[MEM ] 工具决策失败（降级为普通对话）: {type(e).__name__}: {str(e)[:100]}")
        return None


# ===================== 执行 + 生成"要说的话" =====================
def _say_saved(rec):
    if rec.get("expired"):
        # ★不能只说"好，我记住了" —— 用户以为有提醒，结果到点没响，比不提醒更糟。
        return "这个时间已经过去了，我先记下来，你要提醒的话再说一次时间。"
    if rec["type"] == "reminder":
        dt = _parse_dt(rec.get("remind_at"))
        adv = int(rec.get("advance_min") or 0)
        s = f"好，{_fmt_human(dt)} "
        if adv:
            s += f"提前 {adv} 分钟"
        s += "提醒你。"
        return s
    return "好，我记住了。"


def _say_recall(hits, query):
    if not hits:
        return "我这儿没有关于这个的记录。"
    best = hits[0]
    txt = best.get("text", "").strip().rstrip("。")
    if best.get("type") == "reminder" and best.get("remind_at"):
        dt = _parse_dt(best.get("remind_at"))
        return f"你让我记的是：{txt}，时间是{_fmt_human(dt)}。"
    return f"你记过：{txt}。"


def handle(text):
    """工具入口：预筛 → 决策 → 执行 → 返回要说的话（None = 不是工具指令，走正常聊天）。
    ★返回的字符串由调用方负责念出来（网关的 speak_direct），本函数不碰音频。"""
    if not text or not prefilter(text):
        return None
    got = decide(text)
    if not got and any(w in text for w in _STRONG_MARKERS):
        print("[MEM ] 模型漏判（这句明显要记东西）→ 带提示再问一次")
        got = decide(text, nudge=True)
    if not got:
        return None
    name, args = got
    t0 = time.perf_counter()
    try:
        if name == "save_memory":
            rec = add_memory(args.get("text"), args.get("remind_at"), args.get("advance_min") or 0)
            if not rec:
                return None
            print(f"[MEM ] 存入 {rec['type']} #{rec['id']}: {rec['text'][:40]}"
                  f" | 关键词: {rec.get('kw')}"
                  + (f" @ {rec.get('remind_at')} 提前{rec.get('advance_min')}分" if rec["type"] == "reminder" else ""))
            return _say_saved(rec)

        if name == "recall_memory":
            q = args.get("query") or text
            hits = search_memory(q)
            if not hits:
                # ★★2026-12-21 第二次机会（用户报"要求记录的东西有些查不到"）：
                #   ① 口语核心短语：剥掉"我上次说的""是多少"这些壳再查 ——
                #      整句会被 bigram 稀释到阈值以下（实测「我上次说的网课是几点」0.2 分）。
                #   ② 关键词通道：query 里抽出的关键词逐个重查（"宽度"在"长度是20"里
                #      是 kw 通道的精确命中，不怕稀释）。
                #   ★判断权仍在模型（它决定查什么），这里只是换个更短的问法再试。
                for k in ([_query_core(q)] if _query_core(q) else []) + keywords(q)[:3]:
                    hits = search_memory(k)
                    if hits:
                        print(f"[MEM ] 整句「{q}」未命中 → 「{k}」命中")
                        break
            print(f"[MEM ] 查询「{q}」→ {len(hits)} 条命中"
                  f"（库存 {_store_size()} 条，最高分 {_best_score(q):.2f}，阈值 0.22）")
            if hits:
                print(f"      命中：{[(round(score(q, h['text']), 2), h['text'][:18]) for h in hits]}")
            else:
                # ★未命中时把候选摆出来：用户才知道自己是"没记上"还是"记成了别的说法"
                print(f"      最接近：{top_candidates(q, 3)}")
            return _say_recall(hits, q)

        if name == "web_search":
            q = args.get("query") or text
            res = web_search(q)
            print(f"[SRCH] 「{q}」→ {len(res)} 条  ({time.perf_counter()-t0:.1f}s)")
            if res and res[0].get("direct"):
                return res[0]["snippet"]     # 天气：现成的一句话，直接念
            if not res:
                return "网上没搜到，可能是网络或搜索源的问题。"
            # ★★2026-12-21：搜索不再由本层直接念摘要 —— 返回 dict 让网关把
            #   资料交给正常聊天管线（call_llm_stream），由模型整理成口语回答。
            return {"search": {"query": q, "results": res}}

        print(f"[MEM ] 未知工具 {name} → 忽略")
        return None
    except Exception as e:
        print(f"[MEM ] 工具执行失败 {name}: {type(e).__name__}: {str(e)[:100]}")
        return None


def render_pending(rec):
    """补播用：这条提醒当时没能开口（机器人站着 / 正在说话），
    所以不能再说"还有 10 分钟"，要说"刚才的事"。"""
    txt = _strip_remind_prefix((rec.get("text") or "").strip().rstrip("。"))
    dt = _parse_dt(rec.get("remind_at"))
    if dt:
        return f"对了，{_fmt_human(dt)}的提醒：{txt}。"
    return f"对了，提醒你：{txt}。"


def render_reminder(rec):
    """把一条到点提醒说成人话。
    ★句式是照着"耳朵听"排的：先说"还有几分钟/到点了"，再说事由。
      反过来说（"今天19:00要…，还有10分钟"）会把两个时间点挤在一起，听着很乱。"""
    txt = _strip_remind_prefix((rec.get("text") or "").strip().rstrip("。"))
    dt = _parse_dt(rec.get("remind_at"))
    adv = int(rec.get("advance_min") or 0)
    if dt and adv:
        return f"提醒一下，还有 {adv} 分钟：{txt}。"
    if dt:
        return f"到点了，{_fmt_human(dt)}：{txt}。"
    return f"提醒你：{txt}。"


def _strip_remind_prefix(txt):
    """模型有时会把"提醒用户"写进 text 里（实测出现过 "提醒用户明天早上8点吃药"），
    念出来会变成"要提醒用户明天…"，很怪。这里剥掉。"""
    return re.sub(r"^(提醒用户|提醒我|提醒你|记得)", "", txt).strip("，,。 ")
