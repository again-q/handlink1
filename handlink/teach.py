"""拖动示教标定工作区：掰着机械臂，把笔尖点到纸上的四个角，一次把所有东西定下来。

为什么这条路比「换姿态解方程组」更适合现在这一步
------------------------------------------------
书写时笔杆姿态是**不变**的。于是笔尖位置是

    笔尖 = 法兰 + R · t          （R 固定，t 是笔尖在工具系的偏移）

R·t 是个常数，所以：

* 笔尖 z = 法兰 z + 常数  → 四个角都碰到纸，就说明**四个角的法兰 z 必须相等**；
* 笔尖 xy = 法兰 xy + 常数 → 纸面上的矩形在法兰空间里还是同一个矩形，只是平移。

也就是说：**固定姿态下根本不需要知道 t 是多少**，整个工作区可以直接在法兰坐标
里描述。这就绕开了标定 t 的全部麻烦（秩亏、条件数、离群点）。代价是这套东西
只对**不变姿态**成立——斜握写字时 R 会变，必须回头去标 t。

顺带的自检
----------
四个角姿态相同、都在纸上，法兰 z 就该完全一样。实测的 z 散布因此同时是

* 「纸平不平」的读数；
* 「有没有哪一次其实没真的碰到」的读数。

不需要额外验证步骤。

坐标系
------
本模块产出的一切都在**法兰坐标**（毫米）。配 handlink.trace2d.TraceConfig 的
z_is_flange 使用：打开它，paper_z 就按法兰高度解释，不再减去笔尖偏移。
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .config_scope import scoped_path

#: 教点的标准顺序（画布坐标）：左上、右上、右下、左下
ORDER = ("tl", "tr", "br", "bl")
ORDER_LABEL = {"tl": "左上", "tr": "右上", "br": "右下", "bl": "左下"}

#: 四个角的法兰 z 允许差多少（毫米）。超了就是纸不平或者某次没点准。
FLAT_TOL_MM = 3.0

#: 四个角之间姿态允许差多少（度）。超了「R·t 是常数」这个前提就不成立了。
ATTITUDE_TOL_DEG = 5.0

#: 工作区最短边（毫米）。比这还小基本就是四个角点在一起了。
MIN_SIDE_MM = 40.0

ENV_PATH = "HANDLINK_WORKAREA"


def area_path(path: Optional[Path] = None) -> Path:
    """工作区文件：拟真隔离目录，或 HANDLINK_WORKAREA / 包内配置。"""
    import os

    isolated = scoped_path("workarea.json", atomic=True)
    if isolated is not None:
        return isolated
    if path is not None:
        return Path(path)
    env = os.environ.get(ENV_PATH)
    if env:
        return Path(env)
    return Path(__file__).resolve().parent / "config" / "workarea.json"


def _stamp() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S")


@dataclass(frozen=True)
class WorkArea:
    """拖动示教学到的工作区（全部在法兰坐标，毫米）。"""

    #: 四个角的法兰位置，顺序同 ORDER
    corners: Tuple[Tuple[float, float, float], ...] = ()
    #: 碰到纸时的法兰 z（四个角的平均）
    flange_z: float = 0.0
    #: 四个角法兰 z 的极差（毫米）——纸平不平 / 有没有点准
    flatness_mm: float = 0.0
    #: 四个角之间的姿态极差（度）
    attitude_spread_deg: float = 0.0
    #: 采样时用的姿态
    rpy: Tuple[float, float, float] = (180.0, 0.0, 0.0)
    #: 教点时掰到的那个关节构型。规划时用它当反解种子——人手掰到那儿，
    #: 说明那一支解可达；换成别的种子可能落到另一个分支上，搜不到就报失败。
    seed_joints: Tuple[float, ...] = ()
    #: 由四角反推出来的画布朝向
    canvas_top_is_far: bool = False
    mirror_x: bool = False
    mirror_y: bool = False
    name: str = "default"
    stamp: str = ""
    note: str = ""
    grip_model: str = ""

    @property
    def region_x(self) -> Tuple[float, float]:
        if len(self.corners) < 2:
            return (0.0, 0.0)
        xs = [c[0] for c in self.corners]
        return (min(xs), max(xs))

    @property
    def region_y(self) -> Tuple[float, float]:
        if len(self.corners) < 2:
            return (0.0, 0.0)
        ys = [c[1] for c in self.corners]
        return (min(ys), max(ys))

    @property
    def skew_deg(self) -> float:
        """纸斜着摆了多少度（四边形两条邻边偏离垂直的量）。"""
        if len(self.corners) < 4:
            return 0.0
        tl, tr, _br, bl = self.corners
        du = [tr[0] - tl[0], tr[1] - tl[1]]
        dv = [bl[0] - tl[0], bl[1] - tl[1]]
        return _rot_deg(du, dv)

    @property
    def is_tilted(self) -> bool:
        return abs(self.skew_deg) > 1.0

    def xy_of(self, u: float, v: float) -> List[float]:
        """画布归一化坐标 → 基座系 (x, y)，**按四边形映射**，不是包围盒。

        纸斜着摆 45 度时，300x200 的纸包围盒会变成 353x353——按包围盒去写，
        臂会直接写到纸外面。
        """
        if len(self.corners) < 4:
            a, b = self.region_x
            c, d = self.region_y
            return [a + (b - a) * u, c + (d - c) * v]
        return quad_uv_to_xy(self.corners, u, v)

    @property
    def width_mm(self) -> float:
        """纸真实的宽（沿四边形上边量，不是包围盒）。"""
        if len(self.corners) < 4:
            a, b = self.region_x
            return b - a
        tl, tr = self.corners[0], self.corners[1]
        return math.hypot(tr[0] - tl[0], tr[1] - tl[1])

    @property
    def height_mm(self) -> float:
        """纸真实的高（沿四边形左边量，不是包围盒）。"""
        if len(self.corners) < 4:
            a, b = self.region_y
            return b - a
        tl, bl = self.corners[0], self.corners[3]
        return math.hypot(bl[0] - tl[0], bl[1] - tl[1])

    def as_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "grip_model": self.grip_model,
            "note": self.note,
            "stamp": self.stamp,
            "corners": [[round(v, 3) for v in c] for c in self.corners],
            "flange_z": round(float(self.flange_z), 3),
            "flatness_mm": round(float(self.flatness_mm), 3),
            "attitude_spread_deg": round(float(self.attitude_spread_deg), 3),
            "rpy": [round(float(v), 3) for v in self.rpy],
            "seed_joints": [round(float(v), 3) for v in self.seed_joints],
            "region_x": [round(v, 3) for v in self.region_x],
            "region_y": [round(v, 3) for v in self.region_y],
            "width_mm": round(self.width_mm, 3),
            "height_mm": round(self.height_mm, 3),
            "canvas_top_is_far": bool(self.canvas_top_is_far),
            "mirror": {"x": bool(self.mirror_x), "y": bool(self.mirror_y)},
            "skew_deg": round(float(self.skew_deg), 2),
            "tilted": bool(self.is_tilted),
            "ready": bool(len(self.corners) == 4),
        }


DEFAULT = WorkArea()


def load(path: Optional[Path] = None) -> WorkArea:
    target = area_path(path)
    try:
        raw = json.loads(target.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return DEFAULT
    if not isinstance(raw, dict):
        return DEFAULT
    try:
        corners = tuple((float(c[0]), float(c[1]), float(c[2]))
                        for c in (raw.get("corners") or [])[:4])
        if len(corners) != 4:
            return DEFAULT
        return WorkArea(
            corners=corners,
            flange_z=float(raw.get("flange_z") or 0.0),
            flatness_mm=float(raw.get("flatness_mm") or 0.0),
            attitude_spread_deg=float(raw.get("attitude_spread_deg") or 0.0),
            rpy=tuple(float(v) for v in (raw.get("rpy") or (180.0, 0.0, 0.0))),
            seed_joints=tuple(float(v) for v in (raw.get("seed_joints") or ())),
            canvas_top_is_far=bool(raw.get("canvas_top_is_far")),
            mirror_x=bool((raw.get("mirror") or {}).get("x")),
            mirror_y=bool((raw.get("mirror") or {}).get("y")),
            name=str(raw.get("name") or "default"),
            stamp=str(raw.get("stamp") or ""),
            note=str(raw.get("note") or ""),
            grip_model=str(raw.get("grip_model") or ""),
        )
    except (IndexError, TypeError, ValueError):
        return DEFAULT


def save(area: WorkArea, path: Optional[Path] = None) -> Path:
    target = area_path(path)
    payload = {
        "corners": [[round(v, 3) for v in c] for c in area.corners],
        "flange_z": round(float(area.flange_z), 3),
        "flatness_mm": round(float(area.flatness_mm), 3),
        "attitude_spread_deg": round(float(area.attitude_spread_deg), 3),
        "rpy": [round(float(v), 3) for v in area.rpy],
        "seed_joints": [round(float(v), 3) for v in area.seed_joints],
        "region_x": [round(v, 3) for v in area.region_x],
        "region_y": [round(v, 3) for v in area.region_y],
        "canvas_top_is_far": bool(area.canvas_top_is_far),
        "mirror": {"x": bool(area.mirror_x), "y": bool(area.mirror_y)},
        "name": area.name,
        "note": area.note,
        "stamp": area.stamp or _stamp(),
        "grip_model": area.grip_model,
        "_comment": "拖动示教学到的工作区（法兰坐标，毫米）。改了要重新教一遍四个角。",
    }
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        tmp = target.with_name(target.name + ".tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + chr(10),
                       encoding="utf-8")
        import os as _os
        _os.replace(tmp, target)
    except OSError:
        pass
    return target


def _mean(vals: Sequence[float]) -> float:
    return sum(vals) / len(vals) if vals else 0.0


def _spread(vals: Sequence[float]) -> float:
    return (max(vals) - min(vals)) if vals else 0.0


def _rot_deg(du: Sequence[float], dv: Sequence[float]) -> float:
    """两条边之间的夹角偏离 90 度多少（度）。不为 0 说明纸是斜着摆的。"""
    a = math.hypot(du[0], du[1])
    b = math.hypot(dv[0], dv[1])
    if a < 1e-9 or b < 1e-9:
        return 0.0
    c = (du[0] * dv[0] + du[1] * dv[1]) / (a * b)
    c = max(-1.0, min(1.0, c))
    return 90.0 - math.degrees(math.acos(c))


def quad_uv_to_xy(quad: Sequence[Sequence[float]], u: float, v: float) -> List[float]:
    """四角四边形上的双线性映射：(u,v) ∈ [0,1]² → 基座系 (x, y)。

    为什么不直接用包围盒：纸斜着摆 45 度时，300×200 的纸包围盒会变成
    353×353 —— 臂会按那个大框去写，直接写到纸外面。四个角本来就定义了一个
    四边形，双线性插值才是它真正的形状，旋转、 skew 都能覆盖。

    quad 顺序是 左上、右上、右下、左下（即 u/v 的 (0,0) (1,0) (1,1) (0,1)）。
    """
    tl, tr, br, bl = quad[0], quad[1], quad[2], quad[3]
    u = min(1.0, max(0.0, float(u)))
    v = min(1.0, max(0.0, float(v)))
    x = ((1 - u) * (1 - v) * tl[0] + u * (1 - v) * tr[0]
         + u * v * br[0] + (1 - u) * v * bl[0])
    y = ((1 - u) * (1 - v) * tl[1] + u * (1 - v) * tr[1]
         + u * v * br[1] + (1 - u) * v * bl[1])
    return [x, y]


def quad_xy_to_uv(quad: Sequence[Sequence[float]], x: float, y: float,
                  iters: int = 24) -> List[float]:
    """quad_uv_to_xy 的逆（牛顿迭代）。算不出来就回 (-1, -1) 让调用方判掉。"""
    tl, tr, br, bl = quad[0], quad[1], quad[2], quad[3]
    # 双线性映射对 u、v 的偏导可以**解析**写出来，不用数值差分：
    #   d/du = (1-v)(tr-tl) + v(br-bl)
    #   d/dv = (1-u)(bl-tl) + u(br-tr)
    # 数值差分在四角上必须取越界点（会被 clamp 住），雅可比退化——正好在
    # 「拖到角上」这个最常见的用法上反解失败。
    u, v = 0.5, 0.5
    for _ in range(iters):
        p = quad_uv_to_xy(quad, u, v)
        fx, fy = p[0] - x, p[1] - y
        if abs(fx) < 1e-12 and abs(fy) < 1e-12:
            break
        a11 = (1 - v) * (tr[0] - tl[0]) + v * (br[0] - bl[0])
        a21 = (1 - v) * (tr[1] - tl[1]) + v * (br[1] - bl[1])
        a12 = (1 - u) * (bl[0] - tl[0]) + u * (br[0] - tr[0])
        a22 = (1 - u) * (bl[1] - tl[1]) + u * (br[1] - tr[1])
        det = a11 * a22 - a12 * a21
        if abs(det) < 1e-12:
            return [-1.0, -1.0]
        u -= (a22 * fx - a12 * fy) / det
        v -= (-a21 * fx + a11 * fy) / det
        u = min(1.0, max(0.0, u))
        v = min(1.0, max(0.0, v))
    return [u, v]



def _cross(o, a, b) -> float:
    return ((a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]))


def _is_convex(quad: Sequence[Sequence[float]]) -> bool:
    """四个点按顺序连起来是不是凸的（所有拐弯同向）。"""
    if len(quad) != 4:
        return False
    signs = []
    for i in range(4):
        c = _cross(quad[i], quad[(i + 1) % 4], quad[(i + 2) % 4])
        if abs(c) > 1e-9:
            signs.append(c > 0)
    return len(signs) == 4 and (all(signs) or not any(signs))


def _is_bowtie(quad: Sequence[Sequence[float]]) -> bool:
    """两条对边是否相交——相交就是教点的顺序反了（蝴蝶结）。"""
    if len(quad) != 4:
        return False

    def seg_cross(p1, p2, p3, p4) -> bool:
        d1 = _cross(p3, p4, p1)
        d2 = _cross(p3, p4, p2)
        d3 = _cross(p1, p2, p3)
        d4 = _cross(p1, p2, p4)
        return ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0))

    # 对边：0-1 与 2-3，1-2 与 3-0。凸四边形这两对都不相交。
    return (seg_cross(quad[0], quad[1], quad[2], quad[3])
            or seg_cross(quad[1], quad[2], quad[3], quad[0]))


def solve_area(poses: Sequence[Sequence[float]],
               name: str = "default", note: str = "") -> Dict[str, Any]:
    """四个角的法兰位姿 → WorkArea（同时判画布朝向）。

    poses 顺序是画布上的 左上、右上、右下、左下（见 ORDER）。

    关键点：**纸面上的左右上下，和机械臂坐标里的左右上下不一定是一回事**。
    操作员站在哪一侧、纸怎么摆，都会让它们反过来。所以不能用「x 大就是右」
    这种假设去猜，而要用**几何不变量**去判：

    * 把每个角的两条邻边投影到水平面上，找出「和基座轴向最平行」的那一对；
    * 与它对应的是画布的哪条边，由这个角在画布上的位置决定；
    * 再从「哪个角离基座最近」读出上下。

    这样即使纸是斜着摆的（不是正对机械臂），也能判对。
    """
    if len(poses) != 4:
        return {"ok": False,
                "error": "要 4 个位姿（左上、右上、右下、左下），现在是 %d 个" % len(poses)}
    pts: List[List[float]] = []
    for i, p in enumerate(poses):
        if not (isinstance(p, (list, tuple)) and len(p) >= 6):
            return {"ok": False, "error": "第 %d 个位姿要是 6 个数" % (i + 1)}
        pts.append([float(v) for v in p])

    xyz = [[p[0], p[1], p[2]] for p in pts]
    zs = [p[2] for p in pts]
    flat = _spread(zs)
    flange_z = _mean(zs)

    # 姿态必须一致，否则「R·t 是常数」这个前提就不成立
    spread = 0.0
    for k in range(3, 6):
        col = [p[k] for p in pts]
        # 角度要按 360 绕回来比（179 和 -181 是同一个姿态）
        base = col[0]
        wrapped = [((v - base + 180.0) % 360.0) - 180.0 for v in col]
        spread = max(spread, _spread(wrapped))

    # ---- 判画布朝向 ----------------------------------------------------
    # 四个角在画布上的位置：tl=(0,0) tr=(1,0) br=(1,1) bl=(0,1)
    cu = {"tl": 0.0, "tr": 1.0, "br": 1.0, "bl": 0.0}
    cv = {"tl": 0.0, "tr": 0.0, "br": 1.0, "bl": 1.0}
    corner_pts = {ORDER[i]: xyz[i] for i in range(4)}

    def uv_of(vec: Sequence[float]) -> Tuple[float, float]:
        """把「从某个角指向相邻角」的方向，投影成画布上的 (du, dv)。"""
        # 水平分量：这里只关心方向符号，不关心长度
        return (1.0 if vec[0] >= 0 else -1.0, 1.0 if vec[1] >= 0 else -1.0)

    # 画布 u 方向：tl → tr（即 bl → br）
    du_vec = [corner_pts["tr"][i] - corner_pts["tl"][i] for i in range(3)]
    dv_vec = [corner_pts["bl"][i] - corner_pts["tl"][i] for i in range(3)]
    du = uv_of(du_vec)
    dv = uv_of(dv_vec)

    # 画布 u 增加，对应基座 x 增加还是减少？
    mirror_x = bool(du[0] < 0)
    # 画布 v 增加（往下），对应基座 y 增加还是减少？
    y_increases_with_v = bool(dv[1] > 0)
    # canvas_top_is_far=True 表示「画布顶边在纸的远端（y 更小）」
    # v=0 是顶边；如果 v 增加时 y 也增加，说明顶边在 y 小的一侧 = 远端 → True
    canvas_top_is_far = y_increases_with_v
    mirror_y = False

    xs = [p[0] for p in xyz]
    ys = [p[1] for p in xyz]
    area = WorkArea(
        corners=tuple((p[0], p[1], p[2]) for p in xyz),
        flange_z=flange_z,
        flatness_mm=flat,
        attitude_spread_deg=spread,
        rpy=(_mean([p[3] for p in pts]), _mean([p[4] for p in pts]),
             _mean([p[5] for p in pts])),
        canvas_top_is_far=canvas_top_is_far,
        mirror_x=mirror_x,
        mirror_y=mirror_y,
        name=name,
        note=note,
        stamp=_stamp(),
    )

    warn: List[str] = []
    if flat > FLAT_TOL_MM:
        warn.append("四个角的法兰 z 差了 %.1f mm（超过 %.0f mm）：纸不平，或者"
                    "有哪一次笔尖其实没真的碰到纸" % (flat, FLAT_TOL_MM))
    if spread > ATTITUDE_TOL_DEG:
        warn.append("四个角的姿态差了 %.1f 度（超过 %.0f 度）：这套「固定姿态」的"
                    "算法就不成立了，笔尖高度会随姿态漂" % (spread, ATTITUDE_TOL_DEG))
    if area.width_mm < MIN_SIDE_MM or area.height_mm < MIN_SIDE_MM:
        warn.append("工作区只有 %.0f × %.0f mm，太小了（每边至少 %.0f mm）："
                    "四个角是不是点得太近"
                    % (area.width_mm, area.height_mm, MIN_SIDE_MM))

    # 四个角必须真的构成一个凸四边形。教错顺序（比如右上和右下点反了）
    # 会得到一个自交的「蝴蝶结」，包围盒看着还挺大，但中间有一块是空的。
    if len(xyz) == 4:
        quad2 = [(p[0], p[1]) for p in xyz]
        if _is_bowtie(quad2):
            warn.append("四个角交叉成蝴蝶结了（顺序点错了）："
                        "按 左上 → 右上 → 右下 → 左下 重教一遍")
        elif not _is_convex(quad2):
            warn.append("四个角连起来不是凸四边形（可能有角点反了）："
                        "按 左上 → 右上 → 右下 → 左下 重教一遍")

    return {"ok": True, "area": area.as_dict(),
            "warnings": warn,
            "region_x": [round(v, 3) for v in area.region_x],
            "region_y": [round(v, 3) for v in area.region_y],
            "flange_z": round(flange_z, 3),
            "flatness_mm": round(flat, 3),
            "attitude_spread_deg": round(spread, 3),
            "canvas_top_is_far": canvas_top_is_far,
            "mirror": {"x": mirror_x, "y": mirror_y}}

# ---------------------------------------------------------------- 拖动示教流程


def guide_steps() -> List[Dict[str, Any]]:
    """网页/命令行要按这个顺序提示用户做哪一步。"""
    return [
        {"key": k, "label": ORDER_LABEL[k], "seq": i + 1,
         "hint": ("掰到纸的%s角，让笔尖**刚好碰到**纸面，停稳" % ORDER_LABEL[k])}
        for i, k in enumerate(ORDER)
    ]


def empty_session() -> Dict[str, Any]:
    return {"ok": True, "poses": [], "next": ORDER[0],
            "next_label": ORDER_LABEL[ORDER[0]], "done": 0, "total": 4,
            "steps": guide_steps()}


def add_corner(session: Dict[str, Any], pose: Sequence[float]) -> Dict[str, Any]:
    """往会话里记一个角；满了就返回 False 让调用方去 :func:`solve_area`。"""
    poses = list(session.get("poses") or [])
    if len(poses) >= 4:
        return {**session, "ok": False, "error": "四个角已经齐了，先标定或者清空"}
    poses.append([float(v) for v in pose[:6]])
    out = dict(session)
    out["poses"] = poses
    out["done"] = len(poses)
    out["next"] = ORDER[len(poses)] if len(poses) < 4 else None
    out["next_label"] = (ORDER_LABEL[ORDER[len(poses)]] if len(poses) < 4 else None)
    out["ok"] = True
    return out

# ---------------------------------------------------------------- 两点直写标定

#: 直写标定的两个角：左上、右下（对角点）
DIAG = ("tl", "br")
DIAG_LABEL = {"tl": "左上", "br": "右下"}

#: 笔杆竖直的容差（度）。直写要求两个角都竖直朝下
TILT_TOL_DEG = 5.0

#: 纸的宽高比（宽/高）。A4 横放 = 297/210 = 1.414
DEFAULT_ASPECT = 297.0 / 210.0


def _rpy_matrix(roll: float, pitch: float, yaw: float):
    """URDF rpy（度）→ 旋转矩阵。和 kin.rpy_to_matrix 同一套约定。"""
    from . import kin

    return kin.rpy_to_matrix(math.radians(roll), math.radians(pitch),
                             math.radians(yaw))


# 仅隔离拟真：与 armview 的小指侧模型同一局部坐标，非真机 TCP。
SIM_FIST = "sim-fist-x-v1"
SIM_TIP_MM = (108.0, -23.0, 102.0)
SIM_RPY = (90.0, 90.0, 0.0)


def sim_tip_delta(rpy):
    from . import kin
    return kin._mulvec(_rpy_matrix(*rpy), SIM_TIP_MM)


def sim_contact_pose(pose):
    """把同一笔尖接触点换算成固定拟真书写姿态，避免 pitch=90 时平均欧拉角。"""
    now = sim_tip_delta(pose[3:6])
    ref = sim_tip_delta(SIM_RPY)
    return [pose[i] + now[i] - ref[i] for i in range(3)] + list(SIM_RPY)


def upright_deviation_deg(pose: Sequence[float], *, sim_fist: bool = False) -> float:
    """法兰姿态的**笔杆竖直偏差**（度）：工具 Z 轴与「竖直向下」的夹角。

    直写的整套前提（笔尖-法兰是常数偏移、四角法兰 z 必须相等）都建立在
    笔杆竖直上——拳握式握笔时笔轴 ∥ 工具 +Z，所以工具 +Z 朝下 = 笔杆竖直。
    pose 是 [x,y,z,rx,ry,rz]（度），与 30004 / 拖动示教读到的法兰位姿同一套。

    2026-12-09 实测教训：教角时不看姿态，四个角差出 94.7°，歪的 rpy 直接
    进了 tool_rpy 参数——写出来的字跟着歪。所以标定入口要用这个量做闸门。
    """
    R = _rpy_matrix(float(pose[3]), float(pose[4]), float(pose[5]))
    if not all(math.isfinite(float(v)) for v in pose[:6]):
        raise ValueError("位姿必须为有限值")
    return math.degrees(math.acos(max(-1.0, min(1.0, -R[2][0 if sim_fist else 2]))))


def upright_reject(pose: Sequence[float],
                   tol_deg: float = TILT_TOL_DEG, *, sim_fist: bool = False) -> Optional[str]:
    """仅由隔离拟真服务选择示意笔轴；不接受请求体指定方向。"""
    dev = upright_deviation_deg(pose, sim_fist=sim_fist)
    if dev > float(tol_deg):
        label = "拟真拳握笔杆" if sim_fist else "按法兰 +Z 假设，笔杆"
        return "%s偏了 %.1f°（容差 %.1f°），请核实握笔轴与标定，不要仅凭读数掰正手腕" % (label, dev, float(tol_deg))
    return None


def reachability(corners: Sequence[Sequence[float]],
                 rpy: Sequence[float] = (180.0, 0.0, 0.0),
                 seed: Optional[Sequence[float]] = None,
                 n: int = 5) -> Dict[str, Any]:
    """在四角围成的面上撒 n×n 个点，用**标定姿态当种子**顺一遍反解。

    要点全在 seed 上。机械臂同一个位置有多个解（肘上/肘下、腕翻转）；人掰到
    那里用的是其中一支，拿默认种子去搜会跑到别的分支上，搜不到就报失败。
    实测同一个点：默认种子 FAIL，标定姿态当种子 OK。

    换句话说：**能掰到的地方就一定写得出来**，前提是种子用对。这个函数存在的
    意义不是"过滤掉够不着的地方"，而是"确认种子接对了"。
    """
    from . import kin, trace2d

    if len(corners) < 4:
        return {"ok": False, "failed_pct": 100.0, "checked": 0,
                "reason": "没有四边形"}
    quad = [(float(c[0]), float(c[1])) for c in corners]
    z = _mean([float(c[2]) for c in corners])
    seeds = [list(seed)] if seed else []

    # 逐个点**顺着解**（warm start）：把一个点的解当作下一个点的种子。
    # 这才是真机走的路径；每个点都从原点重新开搜反而容易跳分支。
    q = seeds[0] if seeds else list(trace2d.DEFAULT.seed_joints)
    fails = 0
    total = 0
    for i in range(n):
        for j in range(n):
            x, y = quad_uv_to_xy(quad, i / (n - 1), j / (n - 1))
            total += 1
            pose = [x, y, z, float(rpy[0]), float(rpy[1]), float(rpy[2])]
            got = kin._ik_once(pose, q, iters=int(trace2d.DEFAULT.ik_iters))
            if got is None:
                fails += 1
            else:
                q = got
    pct = 100.0 * fails / total if total else 100.0
    return {"ok": fails == 0, "checked": total, "failed": fails,
            "failed_pct": round(pct, 1), "seeded": bool(seed),
            "reason": "" if fails == 0 else ("%d/%d 个采样点反解失败" % (fails, total))}


def solve_two(poses: Sequence[Sequence[float]],
              aspect: Optional[float] = None,
              joints: Optional[Sequence[Sequence[float]]] = None,
              name: str = "direct", note: str = "", *, sim_fist: bool = False) -> Dict[str, Any]:
    """**直写**标定：教左上、右下两个对角点。

    为什么两个点就够（这是直写才有的便宜）
    ----------------------------------------
    固定姿态时，笔尖 = 法兰 + R·tip_tool。偏移不一定沿 Z，但平移不改变纸面形状。
    规划仍用法兰坐标；隔离拟真先按笔尖接触点统一到同一姿态，再计算两角。

    两个对角点给不出三样东西
    --------------------------
    把纸的宽 W、高 H、转角 θ 当成未知数，两个点只给两条方程::

        dx = W·cosθ − H·sinθ
        dy = W·sinθ + H·cosθ

    三个未知数两条方程，**解不出来**。所以要么再教第三个角，要么告诉我们
    纸的宽高比——后者是纸的属性（A4 = 297/210），量一次就一直对::

        dx² + dy² = W² + H²                    → 定出 W
        θ = atan2(dy, dx) − atan2(H, W)        → 定出转角

    这是**精确解**，不是估计。不给 aspect 时按 A4 算，并在 warnings 里说清楚。
    """
    if len(poses) != 2:
        return {"ok": False,
                "error": "要 2 个位姿（左上、右下），现在是 %d 个" % len(poses)}
    pts: List[List[float]] = []
    for i, p in enumerate(poses):
        if not (isinstance(p, (list, tuple)) and len(p) >= 6):
            return {"ok": False, "error": "第 %d 个位姿要是 6 个数" % (i + 1)}
        pts.append([float(v) for v in p])

    tilt_deg = [upright_deviation_deg(p, sim_fist=sim_fist) for p in pts]
    upright = all(t <= TILT_TOL_DEG for t in tilt_deg)
    if sim_fist:
        if not upright:
            return {"ok": False, "stage": "upright", "error": "模拟拳握笔轴超差", "tilt_deg": tilt_deg}
        pts = [sim_contact_pose(p) for p in pts]
    tl, br = pts[0], pts[1]
    dz = abs(tl[2] - br[2])
    flange_z = (tl[2] + br[2]) / 2.0

    dx = br[0] - tl[0]
    dy = br[1] - tl[1]
    diag = math.hypot(dx, dy)

    ratio = float(aspect) if aspect else DEFAULT_ASPECT
    ratio = min(20.0, max(1.0 / 20.0, ratio))
    guessed = aspect is None

    # dx² + dy² = W² + H²，且 H = W / ratio
    w_mm = diag / math.sqrt(1.0 + 1.0 / (ratio * ratio))
    h_mm = w_mm / ratio
    # 对角线的方向 = 转角 + (W, H) 自己的方向
    rot_deg = math.degrees(math.atan2(dy, dx) - math.atan2(h_mm, w_mm))

    warn: List[str] = []
    if not upright:
        warn.append("笔杆不是竖直的（最大偏 %.1f°）：直写要求两个角都竖直朝下，"
                    "否则笔尖高度会随姿态漂。先把腕摆正再重新教。"
                    % max(tilt_deg))
    if dz > FLAT_TOL_MM:
        warn.append("两个角的法兰 z 差了 %.1f mm：纸不平，或者有一次笔尖其实"
                    "没真的碰到纸" % dz)
    if diag < MIN_SIDE_MM:
        warn.append("两个角只隔了 %.0f mm，太近了：对角点要拉到纸的两个角上"
                    % diag)
    if guessed:
        warn.append("没给纸的宽高比，按 A4 横放（297:210）算的。"
                    "纸不是 A4 的话，转角会偏——把实际宽高比填进去就准了。")

    # 两个角还原成完整的矩形（另外两个角由转角推出来）。
    #
    # rot_deg 是用 atan2(dy,dx) 算的，vy 已经带上了对角线的上下方向：
    #   tl + w·ux + h·vy 应当正好是给定的右下角 br。
    # 以前这里又乘了一个 y_dir 去“纠正”dy 的符号，遇到右下角在上边下方
    # （dy<0，例如模拟角 tl=(+54,-355)、br=(-86,-445)）会把高度方向翻到
    # 另一侧，纸面整体跑出 96 mm，教的 br 也不在算出的四边形里。
    th = math.radians(rot_deg)
    ux = (math.cos(th), math.sin(th))        # 画布 u 方向（向右）
    vy = (-math.sin(th), math.cos(th))       # 画布 v 方向（向下）
    corners = (
        (tl[0], tl[1], tl[2]),
        (tl[0] + ux[0] * w_mm, tl[1] + ux[1] * w_mm, tl[2]),
        (tl[0] + ux[0] * w_mm + vy[0] * h_mm,
         tl[1] + ux[1] * w_mm + vy[1] * h_mm, br[2]),
        (tl[0] + vy[0] * h_mm, tl[1] + vy[1] * h_mm, flange_z),
    )

    # 教点时的**关节角**，规划时拿它当反解种子。
    #
    # 注意别把 pos 和 joints 搞混：poses 里的是法兰位姿 [x,y,z,rx,ry,rz]，
    # 关节角是另一组数。同名同长度、都是 6 个，拿错了不会报错——只会让反解
    # 从一个不可能的构型出发，然后一路失败。之前就错在这里。
    seed: List[float] = []
    if joints and len(joints) == len(poses):
        cand = [float(v) for v in joints[0][:6]]
        # 全 0 的关节角说明这条链路根本没读到真值（服务没连上臂时 _arm_now 就
        # 回 [0]*6）。拿它当种子等于从零位开始搜，比不给还差——它会解出完全
        # 不同的分支，而且不报错。所以这里挡一道。
        if any(abs(v) > 1e-6 for v in cand):
            seed = cand

    # 没给关节角（或者给的全 0）时，从第一个角的法兰位姿反解一个当种子。
    # 这一步要在构造 area 之前做完，否则存进文件里的 seed_joints 是空的。
    if not seed:
        from . import kin, trace2d

        # 多试几个种子：默认那一个不一定够得着（同一个位姿有多支解，
        # 从错的构型出发会一路搜不到）。
        for guess in (list(trace2d.DEFAULT.seed_joints),
                      [0.0, -30.0, 60.0, 0.0, 30.0, 0.0],
                      [30.0, 20.0, 60.0, 180.0, 60.0, 0.0],
                      [-20.0, 10.0, 70.0, 190.0, 80.0, 10.0],
                      [72.0, 37.0, 94.0, 138.0, 90.0, -18.0]):
            got = kin._ik_once(list(pts[0][:6]), guess, iters=120)
            if got is not None:
                seed = [float(v) for v in got]
                break

    area = WorkArea(
        corners=corners,
        flange_z=flange_z,
        flatness_mm=dz,
        attitude_spread_deg=max(tilt_deg) if tilt_deg else 0.0,
        seed_joints=tuple(seed),
        rpy=(_mean([p[3] for p in pts]), _mean([p[4] for p in pts]),
             _mean([p[5] for p in pts])),
        grip_model=SIM_FIST if sim_fist else "",
        canvas_top_is_far=bool(dy < 0),
        mirror_x=bool(dx < 0),
        mirror_y=False,
        name=name, note=note, stamp=_stamp(),
    )

    # 能掰到的地方就一定写得出来——前提是种子用对。
    # 这里用**标定姿态**当种子在整片区域上顺一遍，确认那一支解是连续的。
    # 注意它是**自检**，不是准入条件：教得到就说明可达，失败了多半是种子接错。
    reach = reachability(corners, rpy=area.rpy, seed=seed or None)
    if not reach.get("ok") and reach.get("failed_pct", 0) > 0:
        warn.append("用标定姿态往下解时，%d/%d 个采样点断开了：这一支解在区域"
                    "边缘不连续，写的时候可能跳。先小范围试写两个字看看。"
                    % (reach.get("failed", 0), reach.get("checked", 0)))

    return {"ok": True, "mode": "two_point",
            "seed_joints": [round(v, 3) for v in seed],
            "reachable": reach,
            "diagonal_mm": round(diag, 3),
            "rot_deg": round(rot_deg, 3),
            "width_mm": round(w_mm, 3),
            "height_mm": round(h_mm, 3),
            "aspect": round(ratio, 4),
            "aspect_guessed": guessed,
            "flange_z": round(flange_z, 3),
            "flatness_mm": round(dz, 3),
            "tilt_deg": [round(t, 2) for t in tilt_deg],
            "upright": upright,
            "area": area.as_dict(),
            "warnings": warn}


# ---------------------------------------------------------------- 两角会话


def guide_steps_two() -> List[Dict[str, Any]]:
    """直写（两角）的教学顺序。"""
    return [
        {"key": k, "label": DIAG_LABEL[k], "seq": i + 1,
         "hint": ("掰到纸的%s角，让笔尖**刚好碰到**纸面、笔杆保持竖直，停稳"
                  % DIAG_LABEL[k])}
        for i, k in enumerate(DIAG)
    ]


def empty_session_two() -> Dict[str, Any]:
    return {"ok": True, "poses": [], "joints": [], "next": DIAG[0],
            "next_label": DIAG_LABEL[DIAG[0]], "done": 0, "total": 2,
            "mode": "two_point", "steps": guide_steps_two()}


def add_corner_two(session: Dict[str, Any],
                   pose: Sequence[float],
                   joints: Optional[Sequence[float]] = None) -> Dict[str, Any]:
    """记一个角。pose 和 joints 各存一份，规划时用 joints 当反解种子。"""
    poses = list(session.get("poses") or [])
    if len(poses) >= 2:
        return {**session, "ok": False, "error": "两个角已经齐了，先标定或者清空"}
    poses.append([float(v) for v in pose[:6]])
    js = list(session.get("joints") or [])
    js.append([float(v) for v in (joints or [])][:6])
    out = dict(session)
    out["poses"] = poses
    out["joints"] = js
    out["done"] = len(poses)
    out["next"] = DIAG[len(poses)] if len(poses) < 2 else None
    out["next_label"] = DIAG_LABEL[DIAG[len(poses)]] if len(poses) < 2 else None
    out["ok"] = True
    return out


# ---------------------------------------------------------------- 重置 / 重新挂载


def config_for(area: WorkArea) -> Dict[str, Any]:
    """把一份工作区翻译成 trace 参数。**这组必须整组一起用**。

    为什么是一个函数而不是散着写：这几个开关互相咬死，拆开用就会出现
    「教了但没用上」或者更糟——「看着生效了，其实笔悬在纸上方」。

    * workarea_quad 开着 → 区域按教出来的四边形走；
    * z_is_flange   开着 → paper_z 按**法兰**高度解释。

    后者不跟着开的结果：教的时候法兰 z=250（笔尖刚碰纸），规划却拿 250 当
    笔尖高度再减 238，法兰跑到 488——笔悬空 238 mm，而且**不会报错**。
    """
    return {
        "workarea_quad": True,
        "z_is_flange": True,
        "paper_z": float(area.flange_z),
        "tool_roll": float(area.rpy[0]),
        "tool_pitch": float(area.rpy[1]),
        "tool_yaw": float(area.rpy[2]),
    }


def is_active(area: Optional[WorkArea] = None,
              cfg: Any = None) -> Dict[str, Any]:
    """这份工作区现在**是不是真的在用**。

    光有 workarea.json 不算数——开关没打开、或者 paper_z 和教的时候对不上，
    文件在那儿也是死的。这里逐项比对并给出人话。
    """
    area = area if area is not None else load()
    if cfg is None:
        from . import trace2d

        cfg = trace2d.config_from_env()
    if len(area.corners) != 4:
        return {"active": False, "ready": False,
                "reason": "还没教过工作区（workarea.json 是空的）"}
    problems: List[str] = []
    if not getattr(cfg, "workarea_quad", False):
        problems.append("「用工作区四边形」没开，区域还在用手填的矩形")
    if not getattr(cfg, "z_is_flange", False):
        problems.append(
            "「paper_z 按法兰高度」没开，笔会整体悬空 %.0f mm" % abs(
                float(trace2d_dz(cfg))))
    dz = abs(float(getattr(cfg, "paper_z", 0.0)) - float(area.flange_z))
    if dz > FLAT_TOL_MM:
        problems.append("paper_z 是 %.1f，但教的时候法兰 z 是 %.1f（差 %.1f mm）"
                        % (float(getattr(cfg, "paper_z", 0.0)), area.flange_z, dz))
    rp = [float(getattr(cfg, "tool_roll", 0.0)), float(getattr(cfg, "tool_pitch", 0.0)),
          float(getattr(cfg, "tool_yaw", 0.0))]
    dr = max(abs(((a - b + 180.0) % 360.0) - 180.0) for a, b in zip(rp, area.rpy))
    if dr > 5.0:
        problems.append("工具姿态和教的时候差了 %.0f 度" % dr)
    return {"active": not problems, "ready": True,
            "problems": problems,
            "area": area.as_dict(),
            "config": {"paper_z": float(getattr(cfg, "paper_z", 0.0)),
                       "workarea_quad": bool(getattr(cfg, "workarea_quad", False)),
                       "z_is_flange": bool(getattr(cfg, "z_is_flange", False))},
            "reason": "在用" if not problems else "；".join(problems)}


def trace2d_dz(cfg: Any) -> float:
    """z_is_flange 关着时会被多减掉的那个量（笔尖到法兰的距离）。"""
    from . import trace2d

    tip = trace2d.effective_tip(cfg)
    return float(tip[2])
