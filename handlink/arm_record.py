"""组动作录制：把「手动摆 + 存点」的示教过程攒成一条可回放的组动作。

和现有的三样东西各差一点，所以单独一个模块
--------------------------------------------
* ``arm_poses.PoseStore``：存的是**单个绝对姿态**，回填要人点一下；
* ``arm_actions``：写的是**相对增量的程序动作**，得先会写 Python；
* 手绘轨迹：走的是**笛卡尔直线**，但录不了「先抬起来、停一下、再横过去」。

真机示教时最顺手的其实是第三种之外的那种：用手把臂掰到 A → 记下 → 掰到 B → 记下 →
回放时按 A、B 依次走一遍，中间还可以停几百毫秒。所以这里只做这件事：
**一串绝对关节角 + 每段的停顿**，落盘成 JSON，能命名、能覆盖、能回放、能删。

数据形状
--------
::

    {"version": 1, "actions": {
        "打个招呼": {
            "name": "打个招呼",
            "steps": [{"joints": [...6...], "hold_ms": 300, "label": "抬起"}, ...],
            "speed": 20.0,
            "created": "...", "updated": "..."
        }}}

为什么 step 存绝对角而不是增量：录制的语义就是「我当时把臂摆成这样」。
存增量的话，回放起点一变整条动作就变了，和「录下来还原」的预期不符。
（``arm_actions`` 的增量是给**程序动作**用的，两者目的不同，所以不合并。）
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

from . import kin
from .config_scope import scoped_path

#: 默认存档位置（包内 ``config/``，和 arm_poses.json 放一起）
DEFAULT_PATH = Path(__file__).resolve().parent / "config" / "arm_actions.json"
#: 换存档位置的环境变量
ENV_PATH = "HANDLINK_ARM_ACTIONS"

MAX_NAME = 40
MAX_STEPS = 60
MAX_HOLD_MS = 6000
#: 录制时两段之间至少差这么多度才算「换了个姿态」，否则是手抖
MIN_MOVE_DEG = 0.8


def _stamp() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S")


def clean_name(name: Any) -> str:
    """名字只当键用，不拼路径；空名由调用方决定自动编号。"""
    text = " ".join(str(name or "").split())
    if len(text) > MAX_NAME:
        raise ValueError(f"名字太长了（最多 {MAX_NAME} 个字）")
    if "/" in text or "\\" in text:
        raise ValueError("名字里不能有斜杠")
    return text


def clean_joints(value: Any) -> List[float]:
    try:
        joints = [float(v) for v in value]
    except (TypeError, ValueError):
        raise ValueError("关节角必须是数字") from None
    if len(joints) != 6:
        raise ValueError(f"需要 6 个关节角，收到 {len(joints)} 个")
    if any(not math.isfinite(v) for v in joints):
        raise ValueError("关节角里有 nan / inf")
    return [round(v, 3) for v in kin.clamp(joints)]


def clean_step(raw: Any) -> Optional[Dict[str, Any]]:
    """收拾一段；坏段返回 ``None``（一条坏记录不该拖垮整份存档）。"""
    if not isinstance(raw, dict):
        return None
    try:
        joints = clean_joints(raw.get("joints") or [])
    except ValueError:
        return None
    hold = raw.get("hold_ms", 0)
    try:
        hold = int(max(0, min(MAX_HOLD_MS, int(hold or 0))))
    except (TypeError, ValueError):
        hold = 0
    return {"joints": joints, "hold_ms": hold,
            "label": str(raw.get("label") or "")[:40]}


class ActionStore:
    """一组「录制的组动作」，落盘成一个 JSON。HTTP 是多线程的，所以加锁。"""

    def __init__(self, path: Optional[Path] = None) -> None:
        self.path = (scoped_path("arm_actions.json", atomic=True)
                     or Path(path or os.environ.get(ENV_PATH) or DEFAULT_PATH))
        self._lock = threading.RLock()
        self._actions: Dict[str, Dict[str, Any]] = {}
        self._load()

    # -- 文件 -------------------------------------------------------------
    def _load(self) -> None:
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return
        items = raw.get("actions") if isinstance(raw, dict) else raw
        if isinstance(items, list):
            items = {str(rec.get("name") or ""): rec
                     for rec in items if isinstance(rec, dict)}
        if not isinstance(items, dict):
            return
        for key, rec in items.items():
            good = self._normalize({**rec, "name": rec.get("name") or key}
                                   if isinstance(rec, dict) else None)
            if good is not None:
                self._actions[good["name"]] = good

    @staticmethod
    def _normalize(item: Any) -> Optional[Dict[str, Any]]:
        if not isinstance(item, dict):
            return None
        try:
            name = clean_name(item.get("name"))
        except ValueError:
            return None
        if not name:
            return None
        steps = [s for s in (clean_step(r) for r in (item.get("steps") or []))]
        if not steps:
            return None
        steps = steps[:MAX_STEPS]
        try:
            speed = float(item.get("speed", 20.0) or 20.0)
        except (TypeError, ValueError):
            speed = 20.0
        return {"name": name, "steps": steps,
                "speed": max(1.0, min(100.0, speed)),
                "created": str(item.get("created") or ""),
                "updated": str(item.get("updated") or "")}

    def _flush(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        data = {"version": 1, "saved": _stamp(), "actions": self._actions}
        tmp = self.path.with_name(self.path.name + ".tmp")
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n",
                       encoding="utf-8")
        os.replace(tmp, self.path)

    # -- 查询 -------------------------------------------------------------
    @staticmethod
    def _public(rec: Dict[str, Any]) -> Dict[str, Any]:
        return {**rec, "steps": [dict(s) for s in rec["steps"]]}

    def _listing(self) -> List[Dict[str, Any]]:
        return [self._public(rec) for rec in self._actions.values()]

    def state(self) -> Dict[str, Any]:
        with self._lock:
            return {"ok": True, "path": str(self.path), "count": len(self._actions),
                    "max_steps": MAX_STEPS, "max_hold_ms": MAX_HOLD_MS,
                    "actions": self._listing()}

    def get(self, name: str) -> Optional[Dict[str, Any]]:
        name = clean_name(name)
        with self._lock:
            rec = self._actions.get(name)
            return self._public(rec) if rec is not None else None

    # -- 写 ---------------------------------------------------------------
    def save(self, name: Any, steps: Sequence[Any], speed: Any = 20.0,
             note: Any = "") -> Dict[str, Any]:
        clean = clean_name(name)
        cleaned = [s for s in (clean_step(r) for r in steps)]
        if not cleaned:
            raise ValueError("至少要有一段")
        if len(cleaned) > MAX_STEPS:
            raise ValueError(f"最多 {MAX_STEPS} 段，收到 {len(cleaned)} 段")
        try:
            pct = max(1.0, min(100.0, float(speed if speed not in (None, "") else 20.0)))
        except (TypeError, ValueError):
            pct = 20.0
        with self._lock:
            if not clean:
                clean = self._auto_name()
            replaced = clean in self._actions
            now = _stamp()
            rec = {"name": clean, "steps": cleaned, "speed": pct,
                   "created": self._actions[clean]["created"] if replaced else now,
                   "updated": now}
            self._actions[clean] = rec
            self._flush()
            return {"ok": True, "replaced": replaced, "action": self._public(rec),
                    "count": len(self._actions), "path": str(self.path),
                    "actions": self._listing()}

    def _auto_name(self) -> str:
        for i in range(1, 1000):
            cand = f"录制 {i}"
            if cand not in self._actions:
                return cand
        return f"录制 {int(time.time())}"

    def delete(self, name: Any) -> Dict[str, Any]:
        clean = clean_name(name)
        with self._lock:
            if not clean or clean not in self._actions:
                raise KeyError(f"没有这个动作：{clean or '(空)'}")
            removed = self._public(self._actions.pop(clean))
            self._flush()
            return {"ok": True, "deleted": removed["name"], "action": removed,
                    "count": len(self._actions), "path": str(self.path),
                    "actions": self._listing()}

    def rename(self, old: Any, new: Any) -> Dict[str, Any]:
        src, dst = clean_name(old), clean_name(new)
        with self._lock:
            if src not in self._actions:
                raise KeyError(f"没有这个动作：{src or '(空)'}")
            if not dst:
                raise ValueError("新名字不能为空")
            if dst in self._actions and dst != src:
                raise ValueError(f"已经有「{dst}」了")
            rec = self._actions.pop(src)
            rec["name"] = dst
            rec["updated"] = _stamp()
            self._actions[dst] = rec
            self._flush()
            return {"ok": True, "action": self._public(rec),
                    "count": len(self._actions), "path": str(self.path),
                    "actions": self._listing()}


# ---------------------------------------------------------------- 录制中的草稿


class Recorder:
    """正在录的那一条：一串路点，随时可以存成 :class:`ActionStore` 里的动作。

    单独一个类是因为「录制中」是**有状态**的：网页点一下记一段，服务端得攒着。
    同一时刻只允许一条在录（多线程下用锁，第二次 ``start`` 直接覆盖）。
    """

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._steps: List[Dict[str, Any]] = []
        self._recording = False
        self._started = ""
        self._speed = 20.0

    def state(self) -> Dict[str, Any]:
        with self._lock:
            return {"ok": True, "recording": self._recording,
                    "steps": [dict(s) for s in self._steps],
                    "count": len(self._steps), "started": self._started,
                    "speed": self._speed, "max_steps": MAX_STEPS}

    def start(self, speed: Any = 20.0) -> Dict[str, Any]:
        with self._lock:
            self._steps = []
            self._recording = True
            self._started = _stamp()
            try:
                self._speed = max(1.0, min(100.0, float(speed if speed not in (None, "")
                                                       else 20.0)))
            except (TypeError, ValueError):
                self._speed = 20.0
            return self.state()

    def stop(self) -> Dict[str, Any]:
        with self._lock:
            self._recording = False
            return self.state()

    def clear(self) -> Dict[str, Any]:
        with self._lock:
            self._steps = []
            self._started = ""
            return self.state()

    def capture(self, joints: Sequence[float], hold_ms: Any = 0,
                label: Any = "") -> Dict[str, Any]:
        """记一段。和上一段几乎一样就不记（``skipped`` 说明原因）。"""
        row = clean_step({"joints": joints, "hold_ms": hold_ms, "label": label})
        if row is None:
            raise ValueError("关节角不对")
        with self._lock:
            if len(self._steps) >= MAX_STEPS:
                raise ValueError(f"最多录 {MAX_STEPS} 段")
            if self._steps:
                prev = self._steps[-1]["joints"]
                gap = max(abs(a - b) for a, b in zip(prev, row["joints"]))
                if gap < MIN_MOVE_DEG:
                    return {**self.state(), "skipped": True,
                            "reason": f"和上一段只差 {gap:.2f}°（门槛 {MIN_MOVE_DEG}°）"}
            self._steps.append(row)
            return {**self.state(), "skipped": False}

    def undo(self) -> Dict[str, Any]:
        with self._lock:
            if self._steps:
                self._steps.pop()
            return self.state()


def plan_steps(steps: Sequence[Dict[str, Any]],
               start: Sequence[float]) -> List[Dict[str, Any]]:
    """给每段补上「从上一段走多远」，回放前先看一眼合不合理。"""
    prev = [float(v) for v in start]
    rows = []
    for i, step in enumerate(steps, 1):
        joints = [float(v) for v in step["joints"]]
        travel = max(abs(a - b) for a, b in zip(joints, prev))
        rows.append({"step": i, "label": step.get("label") or "",
                     "joints": [round(v, 1) for v in joints],
                     "travel_deg": round(travel, 1),
                     "hold_ms": int(step.get("hold_ms") or 0)})
        prev = joints
    return rows


def validate_steps(steps: Sequence[Dict[str, Any]],
                   start: Optional[Sequence[float]] = None,
                   max_step_deg: float = 45.0) -> List[Dict[str, Any]]:
    """硬错误 + 软警告。回放前服务端照这个拦一遍。"""
    issues: List[Dict[str, Any]] = []
    if not steps:
        return [{"level": "error", "message": "一段都没有"}]
    if len(steps) > MAX_STEPS:
        issues.append({"level": "error",
                       "message": f"段数过多（{len(steps)} > {MAX_STEPS}）"})
    total_hold = sum(int(s.get("hold_ms") or 0) for s in steps)
    if total_hold > MAX_HOLD_MS * 4:
        issues.append({"level": "warning",
                       "message": f"停顿总量 {total_hold} ms 偏长"})
    prev = [float(v) for v in start] if start is not None else None
    for i, step in enumerate(steps, 1):
        joints = step["joints"]
        bad = kin.within_limits(joints)
        if bad:
            issues.append({"level": "error",
                           "message": f"第 {i} 段关节越界: "
                                      + "、".join(f"J{b}" for b in bad)})
        if prev is not None:
            gap = max(abs(a - b) for a, b in zip(joints, prev))
            if gap > max_step_deg:
                issues.append({"level": "warning",
                               "message": f"第 {i} 段跨度 {gap:.0f}° "
                                          f"超过 {max_step_deg:.0f}°，中间建议加一段"})
        prev = joints
    return issues
