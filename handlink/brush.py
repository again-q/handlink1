"""笔毫滞后 + 洇墨的离线模拟与标定（纯数学，不碰臂、不依赖第三方库）。

这是 docs/毛笔笔法技术验证报告-2026-12-04.md 里四个验证脚本的**正式版**：
当时的原型在 ``.tmp/brushlab/``（一次性脚本，已被清理），这里按同一批模型
重建为可复用模块，供规划参数取舍和真机标定时套用。

两个模型
--------
1. **笔毫滞后**：一阶系统 ``dTip/dt = (Flange − Tip)/τ``。法兰沿轨迹走、
   笔尖追不上——稳态滞后 = τ·v（V1 数值验证偏差 ≤0.06%），瞬态长度
   3~4·τ·v，拐角被笔毫拖钝。这是「起笔藏锋 lead = k×v」的物理依据。
2. **洇墨**：Lucas-Washburn 相对式 ``线宽 = w_base + 2K·√(湿接触时间)``。
   渗透深度/扩散半径 ∝ √t；生宣扩散系数按熟宣 ×3 取（相对设定，非实测）。

诚实声明（重要）
----------------
这里的所有常数（τ、K、w_base、湿区长度）都是**相对设定或假设值**——
真机半小时标定（圆珠笔定性对照 → 毛笔扫档 → 滴墨校 K）之前，本模块算出的
表格只回答「哪个方向可行、量级多大」，**不回答**「你那支笔写出来到底多宽」。
``fit_k`` 是标定数据进来之后的落点：滴墨实验给出（宽度, 湿时间）对，
一次最小二乘就把 K 钉下来，其余表格结构原样复用。

命令行
------
::

    python -m handlink.brush envelope        # 顿笔 × 速度 × 纸种 的洇墨包络表
    python -m handlink.brush hidden          # 各速度档的「隐形顿笔」（瞬态等效停顿）
    python -m handlink.brush fit 1.30 0.05 1.55 0.20   # (宽度, 湿时间) 对 → K
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------- 常数（全部未标定）

#: 笔毫时间常数（秒）。V1 用 0.1s 假设；真笔真纸的 τ 要标定。
DEFAULT_TAU_S = 0.1
#: 纸面本底线宽（毫米）。
DEFAULT_W_BASE_MM = 1.0
#: 生宣扩散系数 K（毫米/√秒，相对设定）。熟宣按 D_RATIO 缩小——
#: 倍率方向对照 V3 报告的包络表反推：K_生宣=0.8 时各速度档的最大允许顿笔
#: （0.78 / 0.48 / 0.30 / 0.20 / 0.18 s）与报告的（0.60/0.44/0.34/0.28/0.25）
#: 同族同向，K_生宣=2.4 则差 4 倍以上。
DEFAULT_K_MM_ROOT_S = 0.8
#: 纸种 → 相对生宣的扩散系数倍率。生宣洇得快是实践共识（×3 是 V3 的设定）。
PAPER_RATIO: Dict[str, float] = {"sheng": 1.0, "shu": 1.0 / 3.0}
#: 「湿区」行进长度（毫米）：行笔中一个纸面点被笔覆盖的等效长度，
#: 决定恒速段的湿接触时间 = walk_mm / v。与重采样步长同量级。
DEFAULT_WALK_MM = 15.0
#: 洇墨宽度增量的容许上限（相对本底线宽）。V3 推荐 25%。
DEFAULT_LIMIT_PCT = 0.25


# ---------------------------------------------------------------- 笔毫滞后

def lag_path(points: Sequence[Sequence[float]], v: float, tau: float,
             dt: Optional[float] = None) -> List[Dict[str, float]]:
    """法兰沿折线匀速 ``v``（毫米/秒）走，笔尖按一阶滞后追踪。

    返回逐步采样 ``[{"t", "s", "fx", "fy", "tipx", "tipy", "lag"}]``：
    ``lag`` 是法兰与笔尖的间距（毫米），稳态应逼近 ``τ·v``。
    积分步长默认 ``τ/100``（再小对结果没影响，白费时间）。
    """
    if len(points) < 2:
        return []
    if dt is None:
        dt = max(1e-4, float(tau) / 100.0)
    # 按弧长参数化折线
    cum = [0.0]
    for i in range(1, len(points)):
        cum.append(cum[-1] + math.dist(points[i - 1][:2], points[i][:2]))
    total = cum[-1]
    tip_x, tip_y = float(points[0][0]), float(points[0][1])
    out: List[Dict[str, float]] = []
    t = 0.0
    n_steps = int(math.ceil(total / max(v * dt, 1e-12)))
    for k in range(n_steps + 1):
        s = min(v * t, total)
        # 法兰位置：s 落在哪一段
        j = 0
        while j < len(cum) - 2 and cum[j + 1] < s:
            j += 1
        seg = cum[j + 1] - cum[j]
        r = 0.0 if seg <= 1e-12 else (s - cum[j]) / seg
        a, b = points[j], points[j + 1]
        fx = a[0] + (b[0] - a[0]) * r
        fy = a[1] + (b[1] - a[1]) * r
        out.append({"t": round(t, 6), "s": round(s, 4),
                    "fx": fx, "fy": fy,
                    "tipx": tip_x, "tipy": tip_y,
                    "lag": round(math.hypot(fx - tip_x, fy - tip_y), 4)})
        # 一阶滞后积分（显式欧拉，dt ≪ τ 时足够）
        tip_x += (fx - tip_x) * dt / tau
        tip_y += (fy - tip_y) * dt / tau
        t += dt
    return out


def steady_lag(v: float, tau: float, length: float = 200.0) -> float:
    """恒速直线末端的滞后（毫米）。一阶模型下应 ≈ τ·v。"""
    steps = lag_path([(0.0, 0.0), (length, 0.0)], v, tau)
    return steps[-1]["lag"] if steps else 0.0


def transient_len_mm(v: float, tau: float, reach: float = 0.95) -> float:
    """起步瞬态长度（毫米）：滞后涨到稳态 ``reach`` 份额所走的距离。

    一阶模型下 = −τ·v·ln(1 − reach)，95% ≈ 3·τ·v（V1 的「3~4 个 τv」）。
    """
    return -float(tau) * float(v) * math.log(max(1e-9, 1.0 - reach))


def transient_time_s(tau: float, reach: float = 0.95) -> float:
    """起步瞬态的**时间**（秒）＝「隐形顿笔」的等效停顿。

    起笔时笔毫还没被拉起来，笔尖速度低于行笔速度，纸面起点相当于多湿了
    一段时间——V3 发现的「隐形顿笔」（31~84 ms 量级，随速度档变化）。
    一阶模型下 = −τ·ln(1 − reach)，95% ≈ 3τ。
    """
    return -float(tau) * math.log(max(1e-9, 1.0 - reach))


def corner_blunt_mm(v: float, tau: float, turn_deg: float = 90.0,
                    leg: float = 60.0) -> float:
    """拐角钝化量（毫米）：笔尖实际轨迹对理想尖角的**最近逼近距离**。

    滞后让笔尖在拐角前就拐弯（削掉尖角）。V1 报告的钝化半径 ≈ 0.9·τ·v；
    本函数用「最近逼近距离」度量，数值约 0.5~1·τ·v——同一现象、同量级，
    具体系数随度量定义变，以扫档实测为准。
    """
    rad = math.radians(turn_deg)
    corner = (0.0, 0.0)
    a = (-leg, 0.0)
    b = (leg * math.cos(math.pi - rad), leg * math.sin(math.pi - rad))
    path = lag_path([a, corner, b], v, tau)
    best = min(math.hypot(p["tipx"] - corner[0], p["tipy"] - corner[1])
               for p in path) if path else 0.0
    return round(best, 4)


# ---------------------------------------------------------------- 洇墨

def ink_width_mm(t_wet: float, k: float = DEFAULT_K_MM_ROOT_S,
                 w_base: float = DEFAULT_W_BASE_MM) -> float:
    """Lucas-Washburn 相对式：线宽 = w_base + 2K·√(湿接触时间)。"""
    return float(w_base) + 2.0 * float(k) * math.sqrt(max(0.0, float(t_wet)))


def wet_time_s(v: float, dwell: float = 0.0,
               walk_mm: float = DEFAULT_WALK_MM) -> float:
    """一个纸面点的湿接触时间（秒）＝行笔覆盖 + 顿笔驻留。

    恒速段的覆盖时间 = 湿区长度 / 速度；顿笔把驻留时间整个加上
    （√t 的意义上：停 0.2s 相当于慢速行笔走一段，见调研文档第 3 节）。
    """
    return float(dwell) + float(walk_mm) / max(float(v), 1e-9)


def start_increment_pct(v: float, dwell: float, k: float = DEFAULT_K_MM_ROOT_S,
                        w_base: float = DEFAULT_W_BASE_MM,
                        walk_mm: float = DEFAULT_WALK_MM) -> float:
    """顿笔造成的起/收笔宽度增量（相对无顿笔的本底线宽，百分数）。"""
    w0 = ink_width_mm(wet_time_s(v, 0.0, walk_mm), k, w_base)
    w1 = ink_width_mm(wet_time_s(v, dwell, walk_mm), k, w_base)
    if w0 <= 1e-9:
        return 0.0
    return (w1 - w0) / w0 * 100.0


def max_dwell_s(v: float, limit_pct: float = DEFAULT_LIMIT_PCT,
                k: float = DEFAULT_K_MM_ROOT_S, w_base: float = DEFAULT_W_BASE_MM,
                walk_mm: float = DEFAULT_WALK_MM) -> float:
    """在宽度增量 ≤ ``limit_pct``（如 0.25 = 25%）约束下允许的最大顿笔（秒）。

    增量随 dwell 单调增，二分求解。这就是「顿笔治起笔弯 vs 洇墨」
    这对拉扯约束里的**洇墨上限**（V3 的包络表）。
    注意 ``start_increment_pct`` 返回的是百分数，这里的约束是分数。
    """
    lo, hi = 0.0, 30.0
    if start_increment_pct(v, hi, k, w_base, walk_mm) <= limit_pct * 100.0:
        return hi
    for _ in range(60):
        mid = (lo + hi) / 2.0
        if start_increment_pct(v, mid, k, w_base, walk_mm) <= limit_pct * 100.0:
            lo = mid
        else:
            hi = mid
    # 不四舍五入：返回值必须仍然满足约束（round 到 3 位可能把 dwell 抬过限）。
    return lo


def envelope_table(v_list: Sequence[float] = (20.0, 40.0, 80.0, 160.0, 320.0),
                   papers: Sequence[str] = ("sheng", "shu"),
                   limit_pct: float = DEFAULT_LIMIT_PCT,
                   dwell_s: float = 0.15,
                   k_rice: float = DEFAULT_K_MM_ROOT_S,
                   w_base: float = DEFAULT_W_BASE_MM,
                   walk_mm: float = DEFAULT_WALK_MM) -> List[Dict[str, object]]:
    """（速度 × 纸种）→ 最大允许顿笔 / 推荐顿笔下的洇增。

    返回行字典列表，一页看懂「哪一档安全、哪一档没有裕度」。
    数值依赖上面的相对常数——**未标定前只看方向和量级**。
    """
    rows: List[Dict[str, object]] = []
    for paper in papers:
        ratio = PAPER_RATIO.get(paper, 1.0)
        k = k_rice * ratio
        for v in v_list:
            rows.append({
                "paper": paper, "v_mm_s": v,
                "max_dwell_s": max_dwell_s(v, limit_pct, k, w_base, walk_mm),
                "increment_pct_at_dwell": round(
                    start_increment_pct(v, dwell_s, k, w_base, walk_mm), 1),
                "dwell_s": dwell_s, "limit_pct": limit_pct,
            })
    return rows


def recommend(k_sheng: float = DEFAULT_K_MM_ROOT_S,
              w_base: float = DEFAULT_W_BASE_MM,
              walk_mm: float = DEFAULT_WALK_MM,
              limit_pct: float = DEFAULT_LIMIT_PCT,
              ref_speed_mm_s: float = 167.0) -> Dict[str, float]:
    """综合 V1/V3 的推荐组合：顿笔压瞬态、lead 只补稳态残差。

    * ``dwell_s``：生宣**全速度档**（20~320 mm/s）都满足洇增 ≤ limit 的
      公共顿笔上限（V3 的结论形态：0.15s 全档安全）；
    * ``min_speed_mm_s``：行笔**本体宽度**（无顿笔）相对实测书写均速
      ``ref_speed``（2026-11-25 真机 167 mm/s）的增宽 ≤ limit 的最慢速度
      （V3 的「≥47 mm/s」档）——慢速行笔的洇墨管的是本底线宽，
      顿笔的洇墨管的是起收笔，两个约束分开算。
    """
    k = k_sheng * PAPER_RATIO["sheng"]
    speeds = [20.0 + 0.5 * i for i in range(601)]        # 20 ~ 320
    dwell = min(max_dwell_s(v, limit_pct, k, w_base, walk_mm) for v in speeds)
    w_ref = ink_width_mm(wet_time_s(ref_speed_mm_s, 0.0, walk_mm), k, w_base)
    cap = w_ref * (1.0 + limit_pct)
    min_speed = float("nan")
    for v in speeds:
        if ink_width_mm(wet_time_s(v, 0.0, walk_mm), k, w_base) <= cap:
            min_speed = v
            break
    return {"dwell_s": round(dwell, 3), "min_speed_mm_s": round(min_speed, 1),
            "ref_speed_mm_s": ref_speed_mm_s}


# ---------------------------------------------------------------- 标定

#: 真机半小时标定流程（V3/调研文档第 4 节；顺序不能颠倒）。
CALIBRATION_STEPS: Tuple[str, ...] = (
    "① 圆珠笔对照（~10 分钟）：同一批轨迹分别用圆珠笔和毛笔写在坐标纸上。"
    "圆珠笔不弯 → 起笔偏差实锤是笔毫滞后；圆珠笔也弯 → 先查算法圆角/吸附，别调 τ。",
    "② 毛笔扫档（~15 分钟）：扫 lead（0/1/2/4mm）× 顿笔（0/0.1/0.2s）档位，"
    "人眼/手机照片记录起笔形态，选「起笔直且洇墨可接受」的最小组合。",
    "③ 滴墨标定 K（~5 分钟）：纸上滴墨并记录已知湿接触时间，量出宽度 → "
    "python -m handlink.brush fit 宽度 时间 ... 得到 K；τ 用扫档里起笔弯的"
    "残差反推。参数写进 TraceConfig（lag_k 跟笔走，见 pengrip 的笔档案思路）。",
)


def fit_k(widths_mm: Sequence[float], wet_times_s: Sequence[float],
          w_base: float = DEFAULT_W_BASE_MM) -> float:
    """由（线宽, 湿时间）实测对最小二乘拟合扩散系数 K。

    模型 ``w = w_base + 2K√t`` 是线性的：``K = Σ(w−w_base)·√t / (2·Σt)``。
    滴墨标定（已知湿接触时间）得两三对数据即可钉下 K；之后
    :func:`envelope_table` / :func:`max_dwell_s` 的全部表格结构原样复用。
    """
    if len(widths_mm) != len(wet_times_s) or not widths_mm:
        raise ValueError("widths 与 times 数量必须一致且非空")
    num = sum((float(w) - float(w_base)) * math.sqrt(max(0.0, float(t)))
              for w, t in zip(widths_mm, wet_times_s))
    den = 2.0 * sum(max(0.0, float(t)) for t in wet_times_s)
    if den <= 1e-12:
        raise ValueError("湿时间全为 0，K 不可辨识")
    return round(num / den, 4)


# ---------------------------------------------------------------- 命令行

def main(argv: Optional[Sequence[str]] = None) -> int:
    import sys

    args = list(sys.argv[1:] if argv is None else argv)
    cmd = args.pop(0) if args else "envelope"
    if cmd == "envelope":
        rows = envelope_table()
        print("洇墨包络（常数未标定，只看方向与量级）：")
        print("%-6s %8s %12s %14s" % ("纸种", "v mm/s", "最大顿笔 s", f"顿笔0.15s洇增%"))
        for r in rows:
            print("%-6s %8.0f %12.3f %14.1f" % (
                r["paper"], r["v_mm_s"], r["max_dwell_s"],
                r["increment_pct_at_dwell"]))
        rec = recommend()
        print("\n推荐组合（按当前未标定常数重算）：顿笔 ≤%.2f s（生宣全档公共上限）"
              % rec["dwell_s"])
        print("        + 最低行笔 ≥%.0f mm/s（本体宽度相对 167 mm/s 参考档增宽 ≤25%%）"
              % rec["min_speed_mm_s"])
        print("约束来源：顿笔/慢速治起笔弯，但加大洇墨——两者必须一起定。")
        return 0
    if cmd == "hidden":
        tau = DEFAULT_TAU_S
        print("隐形顿笔（τ=%.2fs 假设，未标定）：加减速瞬态等效于一段停顿" % tau)
        for v in (20.0, 40.0, 80.0, 160.0, 320.0):
            print("  v=%6.0f mm/s → 瞬态长度 %6.1f mm，等效停顿 %5.0f ms"
                  % (v, transient_len_mm(v, tau), transient_time_s(tau) * 1000.0))
        return 0
    if cmd == "fit":
        if len(args) < 2 or len(args) % 2 != 0:
            print("用法: python -m handlink.brush fit 宽度mm 湿时间s [宽度 时间 ...]")
            return 2
        widths = [float(x) for x in args[0::2]]
        times = [float(x) for x in args[1::2]]
        k = fit_k(widths, times)
        print("拟合 K = %.4f mm/√s（w_base=%.1f）" % (k, DEFAULT_W_BASE_MM))
        print("下一步：把 K 写进 TraceConfig/笔档案，重跑 envelope 看包络变化。")
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
