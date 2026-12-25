"""握笔：笔的几何模型、标定（算法微调）与握姿（手势）搜索。

这个模块解决三个**互相独立**的问题，接真机时是按这个顺序做的：

1. **手势**：手怎么捏住笔。灵巧手有 6 个电机，硬编码一组角度是碰运气——
   笔的粗细、捏的位置每次都不同。所以用 tune_grasp：让每根手指慢慢合，
   **看它自己在哪一度被挡住**（角度停在目标之前、速度归零、电流顶到限幅），
   那个角度就是"贴住笔"的位置；再往里多压 overlap 度就是"捏住"。
   全程只读手自己的反馈，不需要额外传感器。

2. **笔在手里的位置**：法兰 → 笔尖的偏移 tip_tool。这是**没法从图纸算出来**的，
   取决于笔夹在哪一档、手指合到什么程度。用触纸法标定：换几个不同姿态让笔尖
   落到纸面上，每个姿态给出一条方程 (p_i + R_i · t)_z = z_纸，三个未知数解三个
   以上方程（最小二乘）。solve_tip_plane 就是这个，返回残差——残差大说明某次
   点击时笔尖其实没落在纸上，这是判读"标定靠不靠谱"的唯一依据。

3. **书写姿态**：毛笔/铅笔不是竖直拿的，笔杆和纸面有夹角。定了夹角，法兰姿态
   就被约束死了一条：R · a_tool = d_world（a_tool 是笔杆方向、d_world 是想要
   的朝向）。剩一个绕笔杆自转的自由度，用 rpy_for_tilt 按 spin_deg 补。

坐标系约定（和 handlink.cell 一致）：工具系 **+Z 从法兰指向指尖**，写字时法兰
在上、+Z 朝下。所以笔尖在工具系里是 **+Z 方向** 的正值：

    tip_tool = (侧向 x, 侧向 y, 指尖长度 + 笔尖伸出量)

默认指尖长 247 mm（cell.py 实测），笔尖伸出量 DEFAULT_EXTEND_MM 只是个占位，
**必须标定**。
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from . import kin, spec
from .config_scope import scoped_path

# ---------------------------------------------------------------- 常量

#: 指尖到法兰的距离（毫米，cell.py 实测：中指指尖最低点在法兰下方 247 mm）
FINGER_LEN_MM = 247.0

#: 笔尖伸出指尖外的长度（毫米）——**占位值，必须标定**。
#: 毛笔一般露 40~70 mm，硬笔 20~40 mm。
DEFAULT_EXTEND_MM = 50.0

#: 默认笔尖（工具系，毫米）。x/y 是笔相对指尖的侧向偏移。
DEFAULT_TIP_TOOL: Tuple[float, float, float] = (0.0, 0.0, FINGER_LEN_MM + DEFAULT_EXTEND_MM)

#: 标定时"笔尖正好碰到纸面"的判据容差（毫米）
TOUCH_TOL_MM = 1.0

#: 笔杆偏离竖直多少度还算「竖握」（度）。直写算法靠这个前提。
UPRIGHT_TOL_DEG = 5.0

#: 环境变量：笔模型文件
ENV_PATH = "HANDLINK_PEN"


def grip_path(path: Optional[Path] = None) -> Path:
    """笔模型文件：拟真隔离目录，或 HANDLINK_PEN / 包内配置。"""
    import os

    isolated = scoped_path("pen.json", atomic=True)
    if isolated is not None:
        return isolated
    if path is not None:
        return Path(path)
    env = os.environ.get(ENV_PATH)
    if env:
        return Path(env)
    return Path(__file__).resolve().parent / "config" / "pen.json"


# ---------------------------------------------------------------- 数据模型


@dataclass(frozen=True)
class PenGrip:
    """一支笔在手里的固定几何关系（全部在**工具系**，毫米）。

    两个量必须分开：**笔尖在哪** 和 **笔杆朝哪**。

    以前只有一个 ``tip_tool``，笔杆方向是从它反推的（``-tip_tool`` 归一化）。
    那在「笔尖正好在工具轴上」时碰巧对，但竖直握笔时笔通常侧偏十几毫米，
    反推会把侧偏当成倾斜——一支竖直的笔会被算成偏了 5.7 度，
    ``rpy_for_tilt(0)`` 于是给一个歪的法兰姿态。

    ``axis_tool`` 是**标定出来的独立量**：从笔尖指向笔尾的单位向量。
    竖直握笔时它恒等于工具系的 (0, 0, -1)，与笔尖侧偏多少无关。
    """

    tip_tool: Tuple[float, float, float] = DEFAULT_TIP_TOOL
    #: 笔杆方向（工具系，从笔尖指向笔尾，单位向量）。竖直握笔 = (0, 0, -1)。
    #: None = 老数据 / 没标过，退化成从 tip_tool 反推。
    axis: Optional[Tuple[float, float, float]] = None
    name: str = "default"
    note: str = ""
    #: 标定来源："default" / "calibrated" / "manual"
    source: str = "default"
    #: 标定残差（毫米）。None = 没标定过
    residual_mm: Optional[float] = None
    #: 标定用了几个触点
    samples: int = 0
    stamp: str = ""

    # -- 派生量 ---------------------------------------------------------
    @property
    def extend_mm(self) -> float:
        """笔尖伸出指尖之外的量（毫米）。负值 = 笔尖比指尖还短，握不住。"""
        return float(self.tip_tool[2]) - FINGER_LEN_MM

    @property
    def axis_tool(self) -> Tuple[float, float, float]:
        """笔杆方向（工具系，从**笔尖指向笔尾**的单位向量）。

        标过就用标定值；没标过（老数据）才退化成从 tip_tool 反推——
        那种退化只对「笔尖正好在工具轴上」的笔成立，竖直握笔时会偏。
        """
        if self.axis is not None:
            v = [float(c) for c in self.axis]
            n = math.sqrt(sum(c * c for c in v))
            if n > 1e-9:
                return (v[0] / n, v[1] / n, v[2] / n)
        v = [-float(c) for c in self.tip_tool]
        n = math.sqrt(sum(c * c for c in v))
        if n < 1e-9:
            return (0.0, 0.0, -1.0)
        return (v[0] / n, v[1] / n, v[2] / n)

    @property
    def tilt_deg(self) -> float:
        """笔杆偏离竖直（工具 Z 轴）多少度。竖直握笔 = 0。"""
        c = max(-1.0, min(1.0, -self.axis_tool[2]))
        return math.degrees(math.acos(c))

    @property
    def is_upright(self) -> bool:
        """是不是竖直握笔。直写算法要求这个。"""
        return self.tilt_deg <= UPRIGHT_TOL_DEG

    def as_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "note": self.note,
            "source": self.source,
            "tip_tool": [round(float(v), 3) for v in self.tip_tool],
            "extend_mm": round(self.extend_mm, 1),
            "axis_tool": [round(v, 4) for v in self.axis_tool],
            "axis_calibrated": self.axis is not None,
            "tilt_deg": round(self.tilt_deg, 2),
            "upright": bool(self.is_upright),
            "residual_mm": (None if self.residual_mm is None
                            else round(float(self.residual_mm), 3)),
            "samples": int(self.samples),
            "stamp": self.stamp,
        }


DEFAULT_GRIP = PenGrip()


def _stamp() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S")


def load(path: Optional[Path] = None) -> PenGrip:
    """读笔模型；文件不在 / 坏了就返回 DEFAULT_GRIP。"""
    target = grip_path(path)
    try:
        raw = json.loads(target.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return DEFAULT_GRIP
    if not isinstance(raw, dict):
        return DEFAULT_GRIP
    tip = raw.get("tip_tool")
    try:
        if not (isinstance(tip, list) and len(tip) == 3):
            tip = list(DEFAULT_TIP_TOOL)
        raw_axis = raw.get("axis")
        axis = None
        if isinstance(raw_axis, list) and len(raw_axis) == 3:
            axis = (float(raw_axis[0]), float(raw_axis[1]), float(raw_axis[2]))                 if raw.get("axis_calibrated", True) else None
        return PenGrip(
            tip_tool=(float(tip[0]), float(tip[1]), float(tip[2])),
            axis=axis,
            name=str(raw.get("name") or "default"),
            note=str(raw.get("note") or ""),
            source=str(raw.get("source") or "manual"),
            residual_mm=(None if raw.get("residual_mm") is None
                         else float(raw["residual_mm"])),
            samples=int(raw.get("samples") or 0),
            stamp=str(raw.get("stamp") or ""),
        )
    except (TypeError, ValueError):
        return DEFAULT_GRIP


def save(grip: PenGrip, path: Optional[Path] = None) -> Path:
    """写笔模型。写盘失败**不抛**——标定结果仍然在返回值里，用户能先看再做决定。"""
    target = grip_path(path)
    payload = {
        "tip_tool": [round(float(v), 3) for v in grip.tip_tool],
        "axis": ([round(float(v), 6) for v in grip.axis]
                 if grip.axis is not None else None),
        "axis_calibrated": grip.axis is not None,
        "name": grip.name,
        "note": grip.note,
        "source": grip.source,
        "residual_mm": (None if grip.residual_mm is None
                        else round(float(grip.residual_mm), 3)),
        "samples": int(grip.samples),
        "stamp": grip.stamp or _stamp(),
        "_comment": "笔尖在工具系的位置（毫米）。+Z 沿工具轴朝下。改完要重新验一次触纸。",
    }
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        tmp = target.with_name(target.name + ".tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                       encoding="utf-8")
        import os as _os
        _os.replace(tmp, target)
    except OSError:
        pass
    return target


# ---------------------------------------------------------------- 位姿数学


def _mm(pose: Sequence[float]) -> Tuple[List[float], List[List[float]]]:
    """[x,y,z,rx,ry,rz]（毫米/度）→ (位置毫米, 旋转矩阵)。"""
    p = [float(v) for v in pose[:3]]
    R = kin.rpy_to_matrix(math.radians(float(pose[3])),
                          math.radians(float(pose[4])),
                          math.radians(float(pose[5])))
    return p, R


def _matvec(R: Sequence[Sequence[float]], v: Sequence[float]) -> List[float]:
    return [sum(R[i][j] * float(v[j]) for j in range(3)) for i in range(3)]


def tip_world(pose: Sequence[float],
              tip_tool: Sequence[float] = DEFAULT_TIP_TOOL) -> List[float]:
    """法兰位姿 → 笔尖在基座系的位置（毫米）。"""
    p, R = _mm(pose)
    off = _matvec(R, tip_tool)
    return [p[0] + off[0], p[1] + off[1], p[2] + off[2]]


def flange_for_tip(tip: Sequence[float], rpy: Sequence[float],
                   tip_tool: Sequence[float] = DEFAULT_TIP_TOOL) -> List[float]:
    """tip_world 的逆：笔尖要在 tip，法兰应该在哪个位姿。"""
    R = kin.rpy_to_matrix(math.radians(float(rpy[0])),
                          math.radians(float(rpy[1])),
                          math.radians(float(rpy[2])))
    off = _matvec(R, tip_tool)
    return [float(tip[0]) - off[0], float(tip[1]) - off[1], float(tip[2]) - off[2],
            float(rpy[0]), float(rpy[1]), float(rpy[2])]


# ---------------------------------------------------------------- 最小二乘


def _lstsq(A: Sequence[Sequence[float]], b: Sequence[float],
           reg: float = 0.0) -> Tuple[Optional[List[float]], Dict[str, Any]]:
    """法方程 + 全主元高斯消元。纯 Python，没有 numpy 依赖。

    reg 是给 AᵀA 对角线加的微小正则，防止完全退化时除零；正常数据下它不影响
    结果（1e-9 对毫米量级可以忽略）。返回 (x, info)；info["rank"] 不足说明
    姿态变化不够，标不准。
    """
    n = len(A[0]) if A else 0
    if n == 0 or len(A) < n:
        return None, {"rank": 0, "pivots": [], "reason": "方程数少于未知数"}
    AtA = [[sum(float(A[k][i]) * float(A[k][j]) for k in range(len(A)))
            + (reg if i == j else 0.0) for j in range(n)] for i in range(n)]
    Atb = [sum(float(A[k][i]) * float(b[k]) for k in range(len(A))) for i in range(n)]

    # 增广矩阵，按行归一化：R 的元素是 ±1，量级和毫米差几个数量级，不归一化
    # 主元会退化。
    M = [row[:] + [Atb[i]] for i, row in enumerate(AtA)]
    for row in M:
        s = max(abs(v) for v in row[:-1]) or 1.0
        for j in range(len(row)):
            row[j] /= s

    pivots: List[float] = []
    rank = 0
    for col in range(n):
        best, bi = 0.0, -1
        for r in range(col, n):
            if abs(M[r][col]) > best:
                best, bi = abs(M[r][col]), r
        # 秩判据必须是**相对**的：行已经归一化，退化方向剩下的主元是浮点噪声
        # （1e-16 量级）。用绝对阈值会把"同一个姿态点 5 次"误判成可解，
        # 于是解出一支长度乱飞的笔——这是这个算法最容易骗过自己的地方。
        if bi < 0 or best < 1e-9 * (pivots[0] if pivots else 1.0):
            continue
        M[col], M[bi] = M[bi], M[col]
        pivots.append(best)
        rank += 1
        for r in range(n):
            if r == col:
                continue
            f = M[r][col] / M[col][col]
            if f:
                for j in range(col, n + 1):
                    M[r][j] -= f * M[col][j]
    if rank < n:
        return None, {"rank": rank, "pivots": pivots,
                      "reason": ("姿态变化不够（矩阵秩 %d < %d）。至少要有 3 个姿态，"
                                 "而且 roll 和 pitch 都要变：只改 yaw 不给新信息；"
                                 "roll 固定 180° 时解不出笔尖的 y 偏移"
                                 % (rank, n))}
    x = [M[i][n] / M[i][i] for i in range(n)]
    cond = (max(pivots) / min(pivots)) if pivots else float("inf")
    return x, {"rank": rank, "pivots": pivots, "cond": cond}

# ---------------------------------------------------------------- 标定


def _touches_to_arrays(touches: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    for t in touches:
        pose = t.get("pose")
        if not (isinstance(pose, (list, tuple)) and len(pose) == 6):
            raise ValueError("每个触点都要有 pose=[x,y,z,rx,ry,rz]")
        z = t.get("z")
        out.append({"pose": [float(v) for v in pose],
                    "z": None if z is None else float(z),
                    "label": str(t.get("label") or "")})
    return out


def solve_tip_plane(touches: Sequence[Dict[str, Any]],
                    table_z: Optional[float] = None) -> Dict[str, Any]:
    """触纸法标定笔尖：笔尖落在纸面（z 已知）时记一条法兰位姿。

    每个触点给出一个方程::

        (p_i + R_i · t)_z = z_纸        →        row3(R_i) · t = z_纸 − p_i.z

    t 是笔尖在**工具系**的坐标（三个未知数）。不同姿态 = 不同的 row3(R)，
    所以至少要 3 个姿态。有三个坑，都会让矩阵秩不足（本模块会明确报出来，
    不会给一支长度乱飞的笔）：

    * 只在一个姿态上下点 100 次 —— 秩 1；
    * **只改 yaw** —— 绕竖直轴转根本不改变笔尖 z，秩不增加；
    * **roll 固定 180°、只改 pitch** —— row3(R) = (−sin p, 0, −cos p)，
      第三个分量恒为 0，于是「笔尖在 y 方向偏了多少」永远解不出来（秩 2）。

    所以标定时要**同时变 roll 和 pitch**：roll 给出 y 分量，pitch 给出 x 分量。

    返回 tip_tool 与残差；残差 > TOUCH_TOL_MM 说明有点没点准（笔尖悬空或压进去了）。
    """
    items = _touches_to_arrays(touches)
    if len(items) < 3:
        return {"ok": False, "error": "至少要 3 个触点（而且倾角要不一样）",
                "n": len(items)}

    A: List[List[float]] = []
    b: List[float] = []
    used: List[Dict[str, Any]] = []
    for it in items:
        p, R = _mm(it["pose"])
        z = it["z"] if it["z"] is not None else (
            float(table_z) if table_z is not None else None)
        if z is None:
            return {"ok": False, "error": "没说纸面高度：给 table_z 或每个带 z"}
        A.append([R[2][0], R[2][1], R[2][2]])
        b.append(z - p[2])
        used.append({"label": it["label"], "pose": it["pose"], "z": z})

    x, info = _lstsq(A, b)
    if x is None:
        return {"ok": False, "error": info.get("reason", "解不出来"),
                "rank": info.get("rank"), "n": len(items)}

    # 残差：每个触点"按这支笔算出来的笔尖 z"和实测纸面的差
    residuals: List[float] = []
    tilts: List[float] = []
    for it, row in zip(used, A):
        p, R = _mm(it["pose"])
        pred = p[2] + row[0] * x[0] + row[1] * x[1] + row[2] * x[2]
        residuals.append(pred - it["z"])
        tilts.append(math.degrees(math.acos(max(-1.0, min(1.0, R[2][2])))))
    worst = max(abs(r) for r in residuals) if residuals else 0.0
    tilt_spread = (max(tilts) - min(tilts)) if tilts else 0.0

    # 留一影响：把某个点去掉重新解，看参数挪多少。
    #
    # 为什么必须有这一步：4 个方程解 3 个未知数时，一个 5 mm 的离群点会被**摊进
    # 参数里**（解出的笔尖偏了 10 mm，残差却只有 0.3 mm），只看残差抓不住。
    # 留一影响大 = 这个点换掉了整支笔，它就是那个错点。
    influence: List[float] = []
    worst_idx = -1
    if len(items) > 3:
        for k in range(len(items)):
            Ak = [row for i, row in enumerate(A) if i != k]
            bk = [v for i, v in enumerate(b) if i != k]
            xk, _ = _lstsq(Ak, bk)
            influence.append(1e9 if xk is None else math.dist(xk, x))
        worst_idx = max(range(len(influence)), key=lambda i: influence[i])
    influence_max = max(influence) if influence else 0.0

    tip = (x[0], x[1], x[2])
    warn: List[str] = []
    if influence_max > 3.0 * TOUCH_TOL_MM:
        warn.append("第 %d 个点（%s）明显不对劲：去掉它重新标定，笔尖会挪 %.1f mm。"
                    "这一次多半笔尖没真的落在纸上"
                    % (worst_idx + 1,
                       used[worst_idx].get("label") or "未命名",
                       influence_max))
    if worst > TOUCH_TOL_MM:
        warn.append("最大残差 %.1f mm 超过 %.0f mm：有点没点准（笔尖悬空或压进去了）"
                    % (worst, TOUCH_TOL_MM))
    if tip[2] < FINGER_LEN_MM - 5.0:
        warn.append("笔尖 z=%.1f mm 比指尖（%.0f mm）还短：笔可能没夹住，或者夹反了"
                    % (tip[2], FINGER_LEN_MM))
    if tip[2] > FINGER_LEN_MM + 200.0:
        warn.append("笔尖伸出 %.0f mm，太长了：多半是某次点击时笔尖根本没在纸上"
                    % (tip[2] - FINGER_LEN_MM))
    if abs(tip[0]) > 60.0 or abs(tip[1]) > 60.0:
        warn.append("笔尖侧向偏了 (%.0f, %.0f) mm：笔杆明显是斜着夹的，书写姿态要一起改"
                    % (tip[0], tip[1]))

    return {"ok": True, "tip_tool": [round(v, 3) for v in tip],
            "extend_mm": round(tip[2] - FINGER_LEN_MM, 1),
            "n": len(items), "residual_mm": [round(r, 3) for r in residuals],
            "max_residual_mm": round(worst, 3),
            "influence_mm": [round(v, 3) for v in influence],
            "max_influence_mm": round(influence_max, 3),
            "worst_index": (None if worst_idx < 0 else worst_idx + 1),
            "tilt_spread_deg": round(tilt_spread, 1),
            "cond": round(info.get("cond", 0.0), 1),
            "warnings": warn,
            "grip": PenGrip(tip_tool=tip, name="calibrated", source="calibrated",
                            residual_mm=worst, samples=len(items),
                            stamp=_stamp()).as_dict()}


def solve_tip_point(touches: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    """定点法（pivot）：笔尖每次都点在**同一个物理点**上。

    未知数 6 个（笔尖 t 三个 + 那个点 q 三个），每个触点给 3 条方程::

        p_i + R_i · t = q        →        [R_i  −I] · [t; q] = −p_i

    好处是**不依赖纸面高度**（纸不平也行）；坏处是要点得准，手点同一个点差
    2 mm，标出来的 t 就差 2 mm。
    """
    items = _touches_to_arrays(touches)
    if len(items) < 3:
        return {"ok": False, "error": "至少要 3 个触点（从 3 个不同姿态点同一个点）",
                "n": len(items)}
    A: List[List[float]] = []
    b: List[float] = []
    for it in items:
        p, R = _mm(it["pose"])
        for r in range(3):
            row = [R[r][0], R[r][1], R[r][2], -1.0 if r == 0 else 0.0,
                   -1.0 if r == 1 else 0.0, -1.0 if r == 2 else 0.0]
            A.append(row)
            b.append(-p[r])
    x, info = _lstsq(A, b)
    if x is None:
        return {"ok": False, "error": info.get("reason", "解不出来"),
                "rank": info.get("rank"), "n": len(items)}
    t = x[0:3]
    q = x[3:6]
    residuals: List[float] = []
    for it in items:
        pred = tip_world(it["pose"], t)
        residuals.append(math.dist(pred, q))
    worst = max(residuals) if residuals else 0.0
    warn: List[str] = []
    if worst > 2.0 * TOUCH_TOL_MM:
        warn.append("最大残差 %.1f mm：几次没点到同一个点上" % worst)
    return {"ok": True, "tip_tool": [round(v, 3) for v in t],
            "point": [round(v, 3) for v in q],
            "extend_mm": round(t[2] - FINGER_LEN_MM, 1),
            "n": len(items), "residual_mm": [round(r, 3) for r in residuals],
            "max_residual_mm": round(worst, 3), "warnings": warn,
            "grip": PenGrip(tip_tool=tuple(t), name="calibrated",
                            source="calibrated", residual_mm=worst,
                            samples=len(items), stamp=_stamp()).as_dict()}


def verify(grip: PenGrip, pose: Sequence[float],
           expect_tip_z: float) -> Dict[str, Any]:
    """验一次：拿着当前法兰位姿，看算出来的笔尖和预期差多少。

    用来回答"这支笔的模型还准不准"——换笔、重新夹一次之后都要验。
    """
    tip = tip_world(pose, grip.tip_tool)
    dz = tip[2] - float(expect_tip_z)
    ok = abs(dz) <= TOUCH_TOL_MM
    if dz < -TOUCH_TOL_MM:
        hint = "笔尖比预期低 %.1f mm：把纸面高度加这么多，或者竖直抬起来" % -dz
    elif dz > TOUCH_TOL_MM:
        hint = "笔尖比预期高 %.1f mm：把纸面高度减这么多" % dz
    else:
        hint = "对上了"
    return {"ok": ok, "tip": [round(v, 3) for v in tip],
            "expect_tip_z": round(float(expect_tip_z), 3),
            "dz_mm": round(dz, 3), "hint": hint}

# ---------------------------------------------------------------- 书写姿态


def _skew(v: Sequence[float]) -> List[List[float]]:
    return [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]


def _matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def _rot_between(u: Sequence[float], v: Sequence[float]) -> List[List[float]]:
    """把单位向量 u 转到 v 的最小旋转矩阵（Rodrigues）。"""
    uu = [float(c) for c in u]
    vv = [float(c) for c in v]
    nu = math.sqrt(sum(c * c for c in uu)) or 1.0
    nv = math.sqrt(sum(c * c for c in vv)) or 1.0
    uu = [c / nu for c in uu]
    vv = [c / nv for c in vv]
    axis = [uu[1] * vv[2] - uu[2] * vv[1],
            uu[2] * vv[0] - uu[0] * vv[2],
            uu[0] * vv[1] - uu[1] * vv[0]]
    s = math.sqrt(sum(c * c for c in axis))
    c = sum(uu[i] * vv[i] for i in range(3))
    if s < 1e-9:
        if c > 0:
            return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        # 反向：绕任意垂直轴转 180°
        perp = [1.0, 0.0, 0.0] if abs(uu[0]) < 0.9 else [0.0, 1.0, 0.0]
        axis = [uu[1] * perp[2] - uu[2] * perp[1],
                uu[2] * perp[0] - uu[0] * perp[2],
                uu[0] * perp[1] - uu[1] * perp[0]]
        n = math.sqrt(sum(a * a for a in axis)) or 1.0
        axis = [a / n for a in axis]
        return [[2 * axis[i] * axis[j] - (1.0 if i == j else 0.0)
                 for j in range(3)] for i in range(3)]
    axis = [a / s for a in axis]
    K = _skew(axis)
    K2 = _matmul(K, K)
    return [[(1.0 if i == j else 0.0) + s * K[i][j] + (1.0 - c) * K2[i][j]
             for j in range(3)] for i in range(3)]


def _rot_about(axis: Sequence[float], angle: float) -> List[List[float]]:
    n = math.sqrt(sum(float(c) ** 2 for c in axis)) or 1.0
    a = [float(c) / n for c in axis]
    K = _skew(a)
    K2 = _matmul(K, K)
    s, c = math.sin(angle), math.cos(angle)
    return [[(1.0 if i == j else 0.0) + s * K[i][j] + (1.0 - c) * K2[i][j]
             for j in range(3)] for i in range(3)]


def _rpy_deg(R: Sequence[Sequence[float]]) -> Tuple[float, float, float]:
    r, p, y = kin.matrix_to_rpy(R)
    return (math.degrees(r), math.degrees(p), math.degrees(y))


def tilt_direction(tilt_deg: float, azimuth_deg: float = 0.0) -> List[float]:
    """书写的笔杆朝向（基座系单位向量，从笔尖指向笔尾）。

    tilt_deg    = 笔杆和竖直方向的夹角：0 = 笔杆竖直向上，60 = 斜着压下去。
    azimuth_deg = 往哪边倒（0 = 朝 +x 倒，90 = 朝 +y 倒）。
    """
    t = math.radians(max(0.0, min(89.0, float(tilt_deg))))
    a = math.radians(float(azimuth_deg))
    return [math.sin(t) * math.cos(a), math.sin(t) * math.sin(a), math.cos(t)]


def rpy_for_tilt(grip: PenGrip, tilt_deg: float, azimuth_deg: float = 0.0,
                 spin_deg: float = 0.0) -> Tuple[float, float, float]:
    """笔杆要倒成 tilt/azimuth 时，法兰的 rpy（度）。

    约束只有一条：R · a_tool = d（a_tool 见 PenGrip.axis_tool）。这一条只定住
    两个自由度，剩下的绕笔杆自转用 spin_deg 补——控制的是"手指朝哪边"，
    影响 J6 累计扭转和会不会撞到已写好的字。
    """
    a = grip.axis_tool
    d = tilt_direction(tilt_deg, azimuth_deg)
    R0 = _rot_between(a, d)
    if spin_deg:
        R = _matmul(_rot_about(d, math.radians(float(spin_deg))), R0)
    else:
        R = R0
    return _rpy_deg(R)


def upright_grip(tip_tool: Optional[Sequence[float]] = None,
                 name: str = "upright") -> PenGrip:
    """竖直握笔的笔模型：笔杆和工具 +Z 轴重合，笔尖可以侧偏。

    这才是直写该用的那个。以前从 tip_tool 反推笔杆方向，笔尖一侧偏就算倾斜，
    竖直握笔时根本对不上——一支侧偏 30 mm 的竖直笔会被算成斜了 5.7 度。

    注意：**直写根本不需要这个函数**。直写只要「法兰 z = 教点的 z」，
    笔尖偏移完全不参与。这里留着是为了让 tilt/姿态相关的老接口有个明确的
    竖握取值，避免它们继续从 tip_tool 乱推。
    """
    return PenGrip(tip_tool=tuple(tip_tool) if tip_tool else DEFAULT_TIP_TOOL,
                   axis=UPRIGHT_AXIS, name=name, source="upright")


def plan_writing_pose(grip: PenGrip, tip: Sequence[float], tilt_deg: float,
                      azimuth_deg: float = 0.0,
                      spin_deg: float = 0.0) -> List[float]:
    """笔尖要在 tip、笔杆倒成 tilt/azimuth：给出法兰位姿（mm/度）。"""
    rpy = rpy_for_tilt(grip, tilt_deg, azimuth_deg, spin_deg)
    return flange_for_tip(tip, rpy, grip.tip_tool)

# ---------------------------------------------------------------- 手势（握姿）

#: **竖直握笔**的起点姿态（还没微调）。
#:
#: 握拳式（拳握）握笔：四指全蜷把笔抱在拳心里，拇指压过来锁住。
#: 与对掌式（指尖捏笔）完全不同——笔被埋在拳头里，靠的是整只手的
#: 圆柱面包络卡住笔杆。直写（笔杆竖直）下这姿势最稳：笔轴 ∥ 工具 +Z，
#: 高度照旧由第 2 步教的法兰 z 决定，笔尖不参与。
#:
#: ⚠ 这组只是「从哪开始找」，不是最终值——真实值必须用 tune_grasp
#: 按接触位置测出来。笔的粗细、夹的档位每次都不一样。
PEN_POSE_SEED: Dict[int, float] = {
    102: 55.0,   # 拇指1：压过来锁住笔杆（压在食指外侧）
    107: 35.0,   # 拇指2：跟着包过来，拳形闭合
    103: 118.0,  # 食指：深蜷钩住笔杆（拳握核心，比对掌式蜷得多）
    104: 122.0,  # 中指：蜷住托笔
    105: 128.0,  # 无名指：蜷满，撑住拳型
    106: 132.0,  # 小指：蜷满收口
}

#: 合手顺序：拇指先让开，再合其余手指——和 poses.CLOSE_SEQ 同一个理由
#: （五指同时合会互相顶住）。
PEN_CLOSE_SEQ: Tuple[str, ...] = ("thumb_low", "pen")

#: 竖握时笔杆在工具系的方向：和工具 +Z 轴一条线（竖直）。
UPRIGHT_AXIS: Tuple[float, float, float] = (0.0, 0.0, -1.0)


@dataclass
class Contact:
    """（内部）单指接触探测的结论。"""
    motor_id: int
    name: str
    contact_angle: Optional[float]
    target_at_contact: Optional[float]
    current_at_contact: float
    reason: str


def _as_pose(angles: Dict[int, float], speed: float, current: float) -> spec.Pose:
    from . import screw

    return {int(mid): spec.Joint(float(ang), speed, screw.clamp_current(int(mid), current))
            for mid, ang in angles.items()}


def tune_grasp(hand, *, fingers: Optional[Sequence[int]] = None,
               start_angle: float = 0.0, step_deg: float = 6.0,
               speed: float = 120.0, current: float = 1.2,
               settle_s: float = 0.30, hold_s: float = 0.45,
               overlap_deg: float = 4.0,
               on_log=None) -> Dict[str, Any]:
    """逐指慢合，**用接触位置反推**握笔角度（这就是"算法微调"）。

    判据（只看手自己的反馈，不需要额外传感器）：

    * 目标角一路加，实测角**停在某处不动**（离目标还差 > step_deg/2）；
    * 同时速度掉到接近 0；
    * 电流升到接近限幅。

    三条同时成立 → 这根手指贴住了笔，记下这个角度。

    overlap_deg 是"再往里压多少"：贴住之后多压一点才有夹持力，压太多会顶死
    （实测 2026-11-19：五指同时合、1.0 A 会把手指顶在中间）。

    返回每根手指的接触角 + 推荐的握姿。**没接触**的手指会明确标出来——
    那通常不是算法问题，是笔根本没在手指之间。
    """
    ids = [int(i) for i in (fingers if fingers else spec.MOTOR_IDS)]

    def log(msg: str) -> None:
        if on_log is not None:
            try:
                on_log(msg)
            except Exception:
                pass

    # ① 先全张开，确认起点是已知的
    try:
        hand.apply(_as_pose({i: start_angle for i in ids}, speed, min(current, 0.8)),
                   reason="pen:tune-open")
        time.sleep(settle_s)
    except Exception as exc:  # pragma: no cover - 硬件异常
        return {"ok": False, "error": "手打不开：%s" % exc}

    results: List[Contact] = []
    for mid in ids:
        motor = spec.MOTOR_BY_ID[mid]
        limit = float(motor.pos_max)
        contact: Optional[float] = None
        target_at: Optional[float] = None
        cur_at = 0.0
        reason = "在限位内一直没被挡住（没捏到东西）"
        target = float(start_angle)
        while target < limit - 1e-6:
            target = min(limit, target + float(step_deg))
            try:
                hand.apply(_as_pose({mid: target}, speed, current),
                           reason="pen:tune:%d" % mid)
            except Exception as exc:
                reason = "下发失败：%s" % exc
                break
            deadline = time.time() + float(hold_s)
            stalled = 0
            last_angle = None
            observed: Optional[float] = None
            speed_now = 0.0
            current_now = 0.0
            while time.time() < deadline:
                time.sleep(0.02)
                try:
                    st = hand.state()[mid]
                except Exception:
                    break
                speed_now = float(getattr(st, "speed", 0.0) or 0.0)
                current_now = float(getattr(st, "current", 0.0) or 0.0)
                observed = float(getattr(st, "angle", 0.0) or 0.0)
                if last_angle is not None and abs(observed - last_angle) < 0.15:
                    stalled += 1
                else:
                    stalled = 0
                last_angle = observed
                if observed >= target - 0.5:
                    break
            if observed is None:
                reason = "读不到状态"
                break
            if observed >= target - 0.5:
                continue          # 到位了，继续往下一档推
            gap = target - observed
            if gap > float(step_deg) * 0.5 and speed_now < 3.0:
                if stalled >= 2 or current_now >= 0.6 * float(current):
                    contact = observed
                    target_at = target
                    cur_at = current_now
                    reason = "贴住（目标 %.0f° 时停在 %.1f°，电流 %.2f A）" % (
                        target, observed, current_now)
                    break
        results.append(Contact(mid, motor.name, contact, target_at, cur_at, reason))
        log("%s(%d): %s" % (motor.name, mid, reason))

    pose: Dict[int, float] = {}
    missed: List[int] = []
    for c in results:
        if c.contact_angle is None:
            missed.append(c.motor_id)
            pose[c.motor_id] = float(PEN_POSE_SEED.get(c.motor_id, 60.0))
            continue
        val = c.contact_angle + float(overlap_deg)
        pose[c.motor_id] = round(min(float(spec.MOTOR_BY_ID[c.motor_id].pos_max), val), 1)

    out: Dict[str, Any] = {
        "ok": not missed,
        "pose": {str(k): v for k, v in sorted(pose.items())},
        "overlap_deg": float(overlap_deg),
        "missed": missed,
        "fingers": [{"motor_id": c.motor_id, "name": c.name,
                     "contact_angle": (None if c.contact_angle is None
                                       else round(c.contact_angle, 1)),
                     "target_at_contact": (None if c.target_at_contact is None
                                           else round(c.target_at_contact, 1)),
                     "current_a": round(c.current_at_contact, 2),
                     "reason": c.reason} for c in results],
    }
    if missed:
        out["error"] = ("有 %d 根手指没碰到笔（%s）：先把笔放到手指之间，"
                        "或者把臂挪到笔上面一点再试"
                        % (len(missed), ", ".join(spec.MOTOR_BY_ID[m].name
                                                  for m in missed)))
    if 102 in missed and len(missed) < len(ids):
        out.setdefault("warnings", []).append(
            "拇指没碰到笔：笔要往里放一点，让拇指的对掌正好压上去")
    return out


def apply_pose(hand, pose: Dict[int, float], speed: float = 120.0,
               current: float = 1.0) -> Dict[str, Any]:
    """把调好的握姿下发一次（先拇指让开，再合其余手指）。"""
    try:
        low = _as_pose({102: min(50.0, float(pose.get(102, 50.0)))}, speed, current)
        hand.apply(low, reason="pen:thumb-low")
        time.sleep(0.35)
        hand.apply(_as_pose({int(k): float(v) for k, v in pose.items()},
                            speed, current), reason="pen:grasp")
        return {"ok": True,
                "pose": {str(k): round(float(v), 1) for k, v in pose.items()}}
    except Exception as exc:
        return {"ok": False, "error": str(exc)}


def state() -> Dict[str, Any]:
    """给网页/命令行用的一览。"""
    grip = load()
    return {"ok": True, "grip": grip.as_dict(),
            "seed_pose": {str(k): v for k, v in sorted(PEN_POSE_SEED.items())},
            "close_seq": list(PEN_CLOSE_SEQ),
            "finger_len_mm": FINGER_LEN_MM,
            "tolerance_mm": TOUCH_TOL_MM,
            "path": str(grip_path())}
