# -*- coding: utf-8 -*-
"""
小派 v2 记忆库（2026-12-23）：**LLM 决定存什么，条目全部注入上下文，上限 50 条。**

为什么把旧的 memory_tools.py（预筛 + function calling + 提醒 + 联网搜索）整个换掉：
  工具决策每句要白花 0.7~2.4s（用户："不让他耽误时间了"），而且提醒/闹钟功能多余。
  新设计零额外延迟：
    · 存 —— LLM 在回复末尾输出 <MEM>内容</MEM>，网关摘掉标签、原样入库存档；
      用户看到的只有 LLM 的自然确认（不朗读标签本身）。
    · 读 —— 所有条目随 system prompt 注入（见 prompt_block），LLM 想用就引用，
      不需要"查询"这一步。
  满了（50 条）丢最旧的。原子写（先 .tmp 再 replace），断电不留半个文件。

标签协议（写在网关 system prompt 里）：
  <MEM>内容</MEM>        存一条
  <MEMCLEAR>             清空全部
  <MEMDEL>关键词</MEMDEL> 删掉含关键词的条目
"""

import os
import json
import threading

MEM_PATH = os.environ.get("MEMSTORE_PATH") or os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "memories.json")

MAX_ITEMS = 50

_lock = threading.Lock()
_items = []          # list[str]，旧的在前


def load():
    global _items
    if not os.path.isfile(MEM_PATH):
        _items = []
        return
    try:
        with open(MEM_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, list):
            _items = [str(x) for x in data if str(x).strip()]
        elif isinstance(data, dict) and isinstance(data.get("items"), list):
            _items = [str(x) for x in data["items"] if str(x).strip()]
        else:
            _items = []
    except Exception as e:
        print(f"[MEM ] ★记忆库读取失败（{e}）→ 以空库运行，**不会覆盖原文件**")
        _items = []


def _save():
    tmp = MEM_PATH + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(_items, f, ensure_ascii=False, indent=1)
        os.replace(tmp, MEM_PATH)
        return True
    except Exception as e:
        print(f"[MEM ] ★记忆库写入失败: {e}")
        return False


def all_items():
    with _lock:
        return list(_items)


def add(text):
    """存一条（去重；满了丢最旧的）。返回 True=真的存了新条目。"""
    text = (text or "").strip()
    if not text:
        return False
    with _lock:
        if text in _items:                 # 原样重复 → 刷新位置不算新增
            _items.remove(text)
            _items.append(text)
            _save()
            return False
        _items.append(text)
        while len(_items) > MAX_ITEMS:     # 满 50：丢最旧的
            dropped = _items.pop(0)
            print(f"[MEM ] 记忆已满 {MAX_ITEMS} 条 → 丢弃最旧：{dropped[:30]}…")
        _save()
    return True


def remove_like(keyword):
    """删掉所有【含】关键词的条目。返回删了几条。"""
    global _items
    kw = (keyword or "").strip()
    if not kw:
        return 0
    with _lock:
        before = len(_items)
        _items = [x for x in _items if kw not in x]
        n = before - len(_items)
        if n:
            _save()
    return n


def clear():
    global _items
    with _lock:
        _items = []
        _save()


def apply(items, do_clear=False):
    """一条龙：<MEMCLEAR> 先清空，再逐条 add（一批 <MEM> 标签一起到时用）。"""
    if do_clear:
        clear()
        print("[MEM ] ★LLM 要求清空全部记忆 → 已清空")
    n_new = 0
    for it in items or []:
        if add(it):
            n_new += 1
    if n_new:
        print(f"[MEM ] LLM 存入 {n_new} 条（现 {len(all_items())}/{MAX_ITEMS}）")


def prompt_block():
    """注入 system prompt 的记忆块。没有记忆返回空串（零 token 开销）。"""
    with _lock:
        if not _items:
            return ""
        lines = "\n".join(f"{i+1}. {x}" for i, x in enumerate(_items))
    return ("\n【长期记忆】用户让你记的事，共 "
            f"{len(_items)} 条（回答可直接引用；用户问\"记了什么\"就照着念）：\n"
            + lines + "\n")
