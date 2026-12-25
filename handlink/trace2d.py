"""二维手绘轨迹 → 机械臂关节序列（仿真优先，参数全部可调）。

这一层只回答一个问题：在纸面上画一条线，六个关节该怎么动。

四个转换
--------
1. 画布归一化坐标 (u, v) → 纸面毫米 (x, y)：canvas_to_paper
2. 指尖点 → 法兰位姿：减去 tip_offset，姿态恒为 (180, 0, rz)
   （工具轴竖直朝下，rz=0 时手指朝向固定）
3. 位姿 → 关节角：warm start 的数值反解（solve_path）
4. 画布上的折线 → 等弧长重采样（resample）

为什么不用 kin.ik()
-------------------
kin.ik() 一次会试 7 个种子再挑最优，单点约 300 ms；一条 200 点的线要一分钟。
轨迹的相邻点只差 1 mm，用上一点的解当种子一次迭代就收敛（实测 1.1 ms/点，
指尖误差 0.15 mm）。所以这里直接调 kin._ik_once。

参数为什么这么多
----------------
现在全套是仿真，纸面的真实位置、笔长、纸高都还没量过。所以 TraceConfig 里
凡是接真机后一定会改的量都单独列出来，改配置即可，不用动算法。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from . import kin
from .config_scope import scoped_path

Point = Tuple[float, float]


@dataclass(frozen=True)
class TraceConfig:
    """一整套可调参数。默认值按可达性实测挑，接真机时逐项改。"""

    # ---- 指尖（工具系，毫米）------------------------------------------
    #: 中指指尖相对法兰的位置。工具朝下时基座系就是 (dx, dy, -238)。
    #: 来源：handlink/cell.py 的手部包络 [0.016, 0, 0.238]。
    tip_offset: Tuple[float, float, float] = (16.0, 0.0, -238.0)

    # ---- 工具姿态 ------------------------------------------------------
    #: 法兰 rpy 的 roll / pitch。实测 (180, 0) 时工具 Z 轴 = (0, 0, -1)，正朝下。
    tool_roll: float = 180.0
    tool_pitch: float = 0.0
    #: 绕竖直轴的朝向（度）。只转手指、不动指尖；0 最省 J6。
    tool_yaw: float = 0.0

    # ---- 纸面 ----------------------------------------------------------
    #: 指尖平面高度（毫米，基座系 z）。仿真先用 250，接真机后改成纸面高度。
    paper_z: float = 250.0

    # ---- 可达区域（毫米，基座系）--------------------------------------
    #: 实测「全部可解」的矩形：820x380 是极限，内收 40 mm 得到 740x300。
    region_x: Tuple[float, float] = (-320.0, 420.0)
    region_y: Tuple[float, float] = (-480.0, -180.0)
    #: 画布顶边对应纸面的哪一边。
    #: False（默认）= 顶边是**近端**（y 较大）。这是按 /arm3d 默认相机实测的：
    #: 把纸面四角投影到屏幕，y0=-480 落在屏幕下方、y1=-180 落在上方，
    #: 所以画布顶边必须对 y1，否则画布和三维视图上下相反。
    #: 站在桌子另一侧看纸面的话，这个值和 mirror_y 都可能要翻。
    canvas_top_is_far: bool = False
    #: 镜像。站在臂的哪一侧看纸面，左右上下会反过来；对不上就翻这里，
    #: 不用改任何算法。改的是"画布 → 纸面"这一步，轨迹和关节流不变。
    mirror_x: bool = False
    mirror_y: bool = False

    # ---- 采样与速度 ----------------------------------------------------
    #: 重采样步长（毫米）。原来的 5 mm 会把一条 300 mm 的线切成 60 段，每段都很短，
    #: 控制器的加减速来不及跑完就进了下一段，现场就是「又慢又卡」。
    #: 2026-11-25 真机对照（corner 轨迹，速度 40%）：
    #:
    #: * 10 mm + r=3：25~37 点，书写段仍有 2~6 次掉到 0，均速 137 mm/s
    #: * **15 mm + r=5：25 点，掉速 0 次，均速 167 mm/s**（当前默认）
    #:
    #: 关节跳变在 15 mm 下约 2.7°（红线 12°），几何余量仍然充足。
    max_step_mm: float = 15.0
    #: 指尖名义速度（毫米/秒），只用来估时长。
    tip_speed_mm_s: float = 40.0
    #: 单段关节跳变上限（度）：超了说明重采样太稀或过了奇异点。
    max_joint_step_deg: float = 12.0
    #: 拐角判定角（度）：输入折线里方向突变超过这个量的点，重采样后会**吸附**回去，
    #: 免得手绘的直角被等距采样斜切成一段弧。0 = 不吸附。
    #:
    #: 为什么要有：等距重采样会把采样点放在离拐角最多半个步长的地方，直角就被
    #: 削掉一个角（15 mm 步长时最多削 7.5 mm）。吸附只挪纵向位置、不改点数，
    #: 段长仍落在 [0.6, 1.5]×步长 内。
    corner_deg: float = 50.0
    #: 真机下发时的**队列窗口**：控制器里最多积压多少条 MovL 没走完。
    #: 一口气推几百条会塞满队列、机械臂在起点附近卡住（实测）；窗口就是「边执行
    #: 边下发」的节流上限。用算法队列 ID 判断（GetCurrentCommandID），不能用分批。
    batch_size: int = 40
    #: 中间点的平滑过渡比例 cp（0~100，手册「平滑过渡参数」）。0 = 每点停车（一抖一
    #: 抖）；30~50 一般够让臂带速穿过。最后一个点永远强制 cp=0，收笔才停得稳。
    smooth_cp: int = 30
    #: 拐角平滑半径（毫米，手册 MovL 的 ``r``，与 cp 互斥且 r 优先）。0 = 不用 r，
    #: 按 smooth_cp 走。
    #:
    #: 2026-11-25 用 30004 速度曲线实测（同一台机器、同一条 296 mm 直线、31 点）：
    #:
    #: * ``cp=30``：速度曲线是**等幅锯齿**——每个点都掉到 0 再爬起来，就是「一卡一卡」；
    #:   整段 12.1 s，运动中均速 69 mm/s。
    #: * ``r=3``：速度曲线是**一条连续曲线**，点与点之间没有掉速；整段 8.4 s，
    #:   运动中均速 106 mm/s。
    #:
    #: 也就是说这台固件对 ``cp`` 基本不做混合，``r`` 才是真正生效的那个。
    #: 配上 15 mm 点距时用 r=5：corner 轨迹实测掉速 0 次、均速 167 mm/s。
    #: 注意控制器只认**整数** r（``r=3`` 可以，``r=3.0`` 回 -50001），arm.movl_r 会取整。
    blend_r_mm: float = 5.0
    #: 每条 MovL 的加速度比例 ``a``（1~100，手册「加速度比例」）。0 = 不下发，用控制器
    #: 默认值。默认加速度偏低时，5 mm 的小段几乎全程在加减速，看起来又慢又卡。
    accel_pct: int = 0

    # ---- 归位（执行前的安全高位）--------------------------------------
    #: 执行轨迹前先走到这个关节角。选它是因为实测：法兰 z=927 mm，
    #: 自身最小间距 123 mm，从这里到任何起点的路径最小 41 mm（红线 30 mm）。
    home_joints: Tuple[float, ...] = (0.0, -15.0, -25.0, 0.0, 50.0, 0.0)
    #: 关掉就不归位，直接从当前姿态去起点。
    home_enabled: bool = False
    #: 「安全地走到起点」的抬升高度（毫米）：先竖直抬到「纸面 + 这个高度」，平移到起点
    #: 正上方，再竖直落下去。不绕固定归位位姿，省一次大动作，竖直段也不会横扫桌面。
    approach_lift_mm: float = 80.0

    # ---- 多段（抬笔）---------------------------------------------------
    #: 抬笔高度（毫米，相对纸面）。一笔写完先竖直抬到「纸面 + 这个高度」，再在
    #: 空中横移到下一笔起点上方，然后竖直落下去。**和 approach_lift_mm 是两回事**：
    #: 后者是「从远处走到第一笔起点」的一次性接近抬升（80 mm），这个是笔画之间的
    #: 抬笔间隙（默认 25 mm），只求把笔尖提离纸面、不蹭到刚写好的笔画。
    #:
    #: 太小的后果：笔尖（不是法兰）离纸只有这么多，纸面有起伏就会拖笔；
    #: 太大的后果：每笔之间多走一次完整升降，总时长按「笔数 × 2 × lift」涨。
    pen_lift_mm: float = 25.0
    #: 空中横移的重采样步长（毫米）。空中不写字，点密了纯属多几条指令、多几次
    #: 减速；30 mm 时相邻关节跳变约 5°，离 12° 的红线还远。
    travel_step_mm: float = 30.0

    #: 腕部预归中：下发前若 |J6| 超过 ``wrist_limit_deg``，先把它绕回 ±180° 内的等价角度。
    #: 不带这一步，J6 会一轮一轮累积到限位（2026-11-25 实测 -357.9° 报警）。
    #:
    #: **代价要说清楚**：等价角度差 360°，所以「绕回」本身是一次整圈腕部自转（实测约
    #: 15 s），并不是想象中零点几度的小动作。因此阈值必须卡在限位附近（300°，即离
    #: 限位 60° 才动手），把它当成「快撞限位了才做一次的大复位」，而不是每次都做。
    #: J6 每写一条 300 mm 的线约漂 50°，所以大约每 5~6 条笔画才触发一次。
    wrist_unwind: bool = True
    wrist_limit_deg: float = 300.0
    #: 灵巧手也归位到某个预设姿态（见 handlink/poses.py 的 POSES）。
    #: 手是夹着笔的，**整段书写过程中必须保持不变**，否则笔会被带偏，
    #: 指尖偏移也就对不上了。所以只在这里定一次，执行中不再动它。
    #: **默认关闭**（2026-12-09 改）：现场握笔是 tune_grasp 调出来的角度，
    #: 不是预设姿态——执行前再摆一遍 fist 会把调好的握姿冲掉（用户实测撞上）。
    #: 笔先握好再写字；要系统代摆就在参数里显式打开这个开关。
    hand_home_enabled: bool = False
    hand_home_pose: str = "fist"

    #: 用握笔标定出来的笔尖代替手填的 tip_offset（见 handlink/pengrip.py）。
    #:
    #: 打开之后 tip_offset 这一项就**不再生效**——笔尖是量出来的，不是填的。
    #: 这个开关的意义是：paper_z 从此指的是**笔尖**的高度，而不是指尖的高度，
    #: 于是「抬笔 25 mm」也就是笔尖离纸 25 mm，而不是指尖离纸 25 mm（笔比指尖
    #: 长出一截，按指尖算会直接戳进纸里）。
    pen_calibrated: bool = False

    #: 用**拖动示教学到的四边形**代替 region_x / region_y / canvas_top_is_far /
    #: mirror_x / mirror_y 这一组手填参数（见 handlink/teach.py）。
    #:
    #: 为什么这组要一起换掉：四个角教出来的是一个可能**斜着摆**的四边形，
    #: 用手填的矩形 + 两个镜像开关去逼近它，最多只能做到轴对齐的包围盒——
    #: 纸斜 45 度时包围盒大出 70%，臂会写到纸外面。四边形本身才是真形状。
    workarea_quad: bool = True

    #: paper_z 是**法兰**高度而不是笔尖高度。
    #:
    #: 拖动示教时操作员是拿笔尖去点纸的，读回来的是法兰位姿；四个角的法兰 z
    #: 就是「法兰要多高笔尖才碰到纸」。配合 workarea_quad 用，整条链路都不必
    #: 知道笔尖偏移是多少（固定姿态下它是个常数）。
    z_is_flange: bool = False

    # ---- 毛笔笔法（起笔藏锋 / 顿笔深按 / 收笔回锋）---------------------
    #:
    #: 依据 docs/毛笔笔法技术验证报告-2026-12-04.md 的四项离线验证
    #: （滞后仿真 V1 / 结构兼容 V2 / 洇墨包络 V3 / z 轮廓 V4）。
    #: **默认全部关闭**：打开即启用，参数是验证建议值——
    #: **真机半小时标定（圆珠笔对照 + 毛笔扫档 + 滴墨校 K）之前一律视为未标定**。
    brush_enabled: bool = False
    #: 起笔预段长度（毫米）：落笔点沿行笔**反方向**外移这么多，落笔后先画到
    #: 纸面起点，起笔墨迹落在真正的起笔点之前（藏锋）。
    #: 物理依据：一阶滞后下稳态滞后 = τ·v，lead 补的是稳态残差；2.0 是 τ=0.1s
    #: 假设下的建议值，τ 要真机标定。
    brush_lead_mm: float = 2.0
    #: 起笔深按量（毫米，相对纸面向下）。V4 实测 −2mm 全解（0 失败）、关节跳变
    #: 与基准完全相同，−20mm 依旧安全；顿笔用 z 深按表达，不用重复点
    #: （重复点会被 resample 静默删掉，下发层还有零长度 MovL 风险）。
    brush_press_mm: float = 2.0
    #: 深按影响的弧长（毫米，从每笔纸面起点算起）：这段内 z 从「纸面 − press」
    #: 线性回到纸面，之外维持纸面高度。默认 8mm 在 15mm 步长下只罩住起点，
    #: 配合下面的局部加密才能看出「按→提」的形状。
    brush_press_len_mm: float = 8.0
    #: 收笔回锋长度（毫米）：收笔点沿行笔反方向原路回缩一小段再抬笔
    #: （DobotCalligraphy 对横画用 0.6mm）。
    brush_retract_mm: float = 0.6
    #: 起笔区局部重采样步长（毫米）。默认 15mm 步长下深按只落在 1 个点上，
    #: 笔迹是粗台阶（V4 局限）；加密到 4mm 才有可分辨的按-提轮廓。
    #: 只在笔法开启时生效，0 = 不加密。
    brush_refine_step_mm: float = 4.0

    # ---- 反解 ----------------------------------------------------------
    #: 首次反解的种子关节角（腕部大致朝下的构型）。
    seed_joints: Tuple[float, ...] = (68.0, 24.76, 69.88, 175.27, 89.98, -22.0)
    #: 单点 warm start 最大迭代次数。
    ik_iters: int = 60

    def as_dict(self) -> Dict[str, Any]:
        return {
            "tip_offset": [round(v, 3) for v in self.tip_offset],
            "tool_rpy": [self.tool_roll, self.tool_pitch, self.tool_yaw],
            "paper_z": self.paper_z,
            "region": {"x": list(self.region_x), "y": list(self.region_y)},
            "canvas_top_is_far": self.canvas_top_is_far,
            "mirror": {"x": bool(self.mirror_x), "y": bool(self.mirror_y)},
            "home": {"enabled": bool(self.home_enabled),
                     "joints": [round(v, 3) for v in self.home_joints]},
            "hand": {"enabled": bool(self.hand_home_enabled),
                     "pose": self.hand_home_pose},
            "pen_calibrated": bool(self.pen_calibrated),
            "workarea_quad": bool(self.workarea_quad),
            "z_is_flange": bool(self.z_is_flange),
            "tip_effective": [round(v, 2) for v in effective_tip(self)],
            "max_step_mm": self.max_step_mm,
            "corner_deg": float(self.corner_deg),
            "tip_speed_mm_s": self.tip_speed_mm_s,
            "max_joint_step_deg": self.max_joint_step_deg,
            "batch_size": int(self.batch_size),
            "smooth_cp": int(self.smooth_cp),
            "blend_r_mm": float(self.blend_r_mm),
            "approach_lift_mm": float(self.approach_lift_mm),
            "pen_lift_mm": float(self.pen_lift_mm),
            "travel_step_mm": float(self.travel_step_mm),
            "wrist": {"unwind": bool(self.wrist_unwind),
                      "limit_deg": float(self.wrist_limit_deg)},
            "accel_pct": int(self.accel_pct),
            "brush": {"enabled": bool(self.brush_enabled),
                      "lead_mm": float(self.brush_lead_mm),
                      "press_mm": float(self.brush_press_mm),
                      "press_len_mm": float(self.brush_press_len_mm),
                      "retract_mm": float(self.brush_retract_mm),
                      "refine_step_mm": float(self.brush_refine_step_mm)},
            "region_width_mm": round(self.region_x[1] - self.region_x[0], 1),
            "region_depth_mm": round(self.region_y[1] - self.region_y[0], 1),
        }


DEFAULT = TraceConfig()

#: 环境变量，指向一份 JSON 覆盖默认配置（接真机时不用改代码）
ENV_CONFIG = "HANDLINK_TRACE_CONFIG"

#: 网页参数表的元数据：**一张表就是一套参数**，顺序即显示顺序。
#:
#: ``kind`` 决定控件：``num`` 数字框、``bool`` 开关、``choice`` 下拉、``read`` 只读。
#: ``group`` 是表里的小标题。``unit`` 只用于显示。
PARAM_SPECS: Tuple[Dict[str, Any], ...] = (
    # ---- 采样与平滑（最容易调、也最容易调坏的一组）----------------------
    {"key": "max_step_mm", "label": "步长", "unit": "mm", "group": "采样与平滑",
     "kind": "num", "min": 2.0, "max": 50.0, "step": 0.5,
     "note": "重采样间距。段太短控制器来不及加减速，现场就是又慢又卡。"},
    {"key": "corner_deg", "label": "拐角吸附", "unit": "°", "group": "采样与平滑",
     "kind": "num", "min": 0.0, "max": 150.0, "step": 5.0,
     "note": "方向突变超过它就吸附回原拐点，保住直角。0 = 不吸附。"},
    {"key": "blend_r_mm", "label": "圆角 r", "unit": "mm", "group": "采样与平滑",
     "kind": "num", "min": 0.0, "max": 30.0, "step": 0.5,
     "note": "MovL 的 r（绝对毫米，只认整数）。0 = 改用 cp。受 r ≤ 0.45×段长 约束。"},
    {"key": "smooth_cp", "label": "过渡 cp", "group": "采样与平滑",
     "kind": "num", "min": 0, "max": 100, "step": 5,
     "note": "MovL 的 cp（百分比）。本固件基本不混合，r>0 时被 r 顶替。"},
    {"key": "accel_pct", "label": "加速度", "group": "采样与平滑",
     "kind": "num", "min": 0, "max": 100, "step": 5,
     "note": "每条 MovL 的 a（1~100）。0 = 不下发，用控制器默认值。"},
    {"key": "batch_size", "label": "队列窗口", "group": "采样与平滑",
     "kind": "num", "min": 5, "max": 200, "step": 5,
     "note": "控制器里最多积压多少条 MovL。边执行边下发的节流上限。"},
    {"key": "max_joint_step_deg", "label": "关节跳变上限", "unit": "°", "group": "采样与平滑",
     "kind": "num", "min": 2.0, "max": 30.0, "step": 0.5,
     "note": "单段允许的最大关节变化，超了说明采样太稀或过了奇异点。"},
    {"key": "tip_speed_mm_s", "label": "指尖速度", "unit": "mm/s", "group": "采样与平滑",
     "kind": "num", "min": 5.0, "max": 300.0, "step": 5.0,
     "note": "只用来估时长，不影响实际下发速度。"},

    # ---- 纸面 ----------------------------------------------------------
    {"key": "paper_z", "label": "纸面高度", "unit": "mm", "group": "纸面",
     "kind": "num", "min": 50.0, "max": 600.0, "step": 1.0,
     "note": "书写时**笔尖**在基座系的 z。开「用标定的笔尖」时量的是笔尖，"
             "关着时量的是指尖，两者差着一截笔杆。"},
    {"key": "pen_calibrated", "label": "用标定的笔尖", "group": "纸面", "kind": "bool",
     "note": "打开后忽略「指尖偏移」，改用握笔标定出来的笔尖（/pen/calibrate）。"},
    {"key": "workarea_quad", "label": "用教出来的工作区", "group": "纸面", "kind": "bool",
     "note": "按拖动示教学到的四边形走（纸可能斜着摆）。关掉就退回下面手填的矩形。"},
    {"key": "z_is_flange", "label": "纸面高度按法兰算", "group": "纸面", "kind": "bool",
     "note": "拖动示教读的是法兰位姿，所以直写时这一项必须和上一项一起开，"
             "否则笔整体悬空一个笔长的距离（而且不报错）。"},
    {"key": "region_x", "label": "可达区 x", "unit": "mm", "group": "纸面",
     "kind": "pair", "min": -800.0, "max": 800.0, "step": 5.0},
    {"key": "region_y", "label": "可达区 y", "unit": "mm", "group": "纸面",
     "kind": "pair", "min": -800.0, "max": 800.0, "step": 5.0},
    {"key": "canvas_top_is_far", "label": "画布顶边为远端", "group": "纸面", "kind": "bool"},
    {"key": "mirror_x", "label": "左右镜像", "group": "纸面", "kind": "bool"},
    {"key": "mirror_y", "label": "上下镜像", "group": "纸面", "kind": "bool"},

    # ---- 接近与归位 ----------------------------------------------------
    {"key": "approach_lift_mm", "label": "接近抬升", "unit": "mm", "group": "接近与归位",
     "kind": "num", "min": 10.0, "max": 250.0, "step": 5.0,
     "note": "竖直抬这么高 → 平移到起点上方 → 竖直落笔。不横扫桌面。"},
    {"key": "pen_lift_mm", "label": "抬笔高度", "unit": "mm", "group": "接近与归位",
     "kind": "num", "min": 1.0, "max": 120.0, "step": 1.0,
     "note": "一笔写完**笔尖**抬离纸面这么多再横移过去。竖直抬、竖直落，不走圆角。"},
    {"key": "travel_step_mm", "label": "空中步长", "unit": "mm", "group": "接近与归位",
     "kind": "num", "min": 5.0, "max": 120.0, "step": 5.0,
     "note": "空中横移的重采样间距。不写字，稀一点更顺。"},
    {"key": "home_enabled", "label": "执行前回固定高位", "group": "接近与归位", "kind": "bool"},
    {"key": "home_joints", "label": "归位关节角", "unit": "°", "group": "接近与归位",
     "kind": "joints"},

    # ---- 手腕走线 ------------------------------------------------------
    {"key": "wrist_unwind", "label": "允许等效角回缠", "group": "手腕走线", "kind": "bool"},
    {"key": "wrist_limit_deg", "label": "累计扭转阈值", "unit": "°", "group": "手腕走线",
     "kind": "num", "min": 90.0, "max": 360.0, "step": 10.0,
     "note": "|J4/J6| 超过它就做一次整圈复位（约 15 s），所以卡在限位附近。"},

    # ---- 工具与手 ------------------------------------------------------
    {"key": "tip_offset", "label": "指尖偏移", "unit": "mm", "group": "工具与手",
     "kind": "joints", "count": 3,
     "note": "中指指尖相对法兰。近真机时换成实测的笔尖。"},
    {"key": "tool_roll", "label": "工具 roll", "unit": "°", "group": "工具与手", "kind": "num",
     "min": -180.0, "max": 360.0, "step": 1.0},
    {"key": "tool_pitch", "label": "工具 pitch", "unit": "°", "group": "工具与手", "kind": "num",
     "min": -180.0, "max": 180.0, "step": 1.0},
    {"key": "tool_yaw", "label": "工具 yaw", "unit": "°", "group": "工具与手", "kind": "num",
     "min": -180.0, "max": 180.0, "step": 1.0},
    {"key": "hand_home_enabled", "label": "执行前摆好手型", "group": "工具与手", "kind": "bool"},
    {"key": "hand_home_pose", "label": "手型", "group": "工具与手", "kind": "choice",
     "choices": ("fist", "open", "pinch", "point")},

    # ---- 毛笔笔法（依据 2026-12-04 验证报告；真机标定前视为未标定）--------
    {"key": "brush_enabled", "label": "启用毛笔笔法", "group": "毛笔笔法", "kind": "bool",
     "note": "起笔藏锋（预段）+ 顿笔（z 深按）+ 收笔回锋。默认关闭，打开才生效。"},
    {"key": "brush_lead_mm", "label": "起笔预段", "unit": "mm", "group": "毛笔笔法",
     "kind": "num", "min": 0.0, "max": 10.0, "step": 0.5,
     "note": "落笔点沿行笔反方向外移这么多，落笔后先画到纸面起点。"
             "稳态滞后 = τ·v，τ 要真机标定；2.0 是 τ=0.1s 假设下的建议值。"},
    {"key": "brush_press_mm", "label": "起笔深按", "unit": "mm", "group": "毛笔笔法",
     "kind": "num", "min": 0.0, "max": 5.0, "step": 0.5,
     "note": "落笔瞬间向下多压这么多再回到纸面（顿笔的 z 表达）。"
             "V4 实测 2mm 全解安全，不用重复点表达。"},
    {"key": "brush_press_len_mm", "label": "深按弧长", "unit": "mm", "group": "毛笔笔法",
     "kind": "num", "min": 0.0, "max": 30.0, "step": 1.0,
     "note": "从每笔纸面起点算起，这段内深按线性回到纸面。"},
    {"key": "brush_retract_mm", "label": "收笔回锋", "unit": "mm", "group": "毛笔笔法",
     "kind": "num", "min": 0.0, "max": 5.0, "step": 0.1,
     "note": "收笔后原路回缩一小段再抬笔（DobotCalligraphy 横画用 0.6mm）。"},
    {"key": "brush_refine_step_mm", "label": "起笔区加密", "unit": "mm", "group": "毛笔笔法",
     "kind": "num", "min": 0.0, "max": 15.0, "step": 1.0,
     "note": "深按区局部重采样步长；0 = 不加密（15mm 步长下深按只有 1 个点，"
             "笔迹是粗台阶）。"},

    # ---- 反解 ----------------------------------------------------------
    {"key": "ik_iters", "label": "反解迭代", "group": "反解", "kind": "num",
     "min": 10, "max": 200, "step": 5},
    {"key": "seed_joints", "label": "反解种子", "unit": "°", "group": "反解", "kind": "joints"},
)

#: key -> spec，供服务端校验
PARAM_BY_KEY: Dict[str, Dict[str, Any]] = {s["key"]: s for s in PARAM_SPECS}

#: 只读参数（表里照列出，但不给输入框）
READONLY_KEYS = ("region_width_mm", "region_depth_mm")


def config_path(path: Optional[Union[str, Path]] = None) -> Path:
    """参数文件：拟真隔离目录，或 HANDLINK_TRACE_CONFIG / 包内配置。"""
    import os

    isolated = scoped_path("trace.json", atomic=True)
    if isolated is not None:
        return isolated
    if path is not None:
        return Path(path)
    env = os.environ.get(ENV_CONFIG)
    if env:
        return Path(env)
    return Path(__file__).resolve().parent / "config" / "trace.json"


def editable_keys() -> Tuple[str, ...]:
    return tuple(s["key"] for s in PARAM_SPECS if s["kind"] != "read")


def save_config(updates: Dict[str, Any], path: Optional[Path] = None) -> TraceConfig:
    """把 ``updates`` 并进当前配置、落盘，返回新配置。

    只认 :data:`PARAM_BY_KEY` 里的键（未知键直接忽略，比默默写坏文件强）；
    ``kind == "num"`` 的按 ``min``/``max`` 夹一遍，免得手抖输个 9999 把控制器试崩。
    """
    import json

    target = config_path(path)
    current = config_from_env(str(target) if path is not None else None)
    merged: Dict[str, Any] = {}
    for key, value in (updates or {}).items():
        spec = PARAM_BY_KEY.get(key)
        if spec is None:
            continue
        coerced = _coerce(key, value)
        if spec["kind"] == "num":
            lo, hi = spec.get("min"), spec.get("max")
            if isinstance(coerced, (int, float)):
                if lo is not None:
                    coerced = max(lo, coerced)
                if hi is not None:
                    coerced = min(hi, coerced)
        if spec["kind"] == "bool":
            coerced = bool(coerced)
        merged[key] = coerced
    if not merged:
        return current
    new = replace(current, **merged)
    # 整份写回（而不是只写 diff）：文件就是「当前这一套参数」，看得懂也改得动。
    target.parent.mkdir(parents=True, exist_ok=True)
    payload = {k: _jsonable(getattr(new, k))
               for k in TraceConfig.__dataclass_fields__}
    tmp = target.with_name(target.name + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    import os as _os
    _os.replace(tmp, target)
    return new


def _jsonable(value: Any) -> Any:
    if isinstance(value, tuple):
        return [_jsonable(v) for v in value]
    if isinstance(value, (list,)):
        return [_jsonable(v) for v in value]
    return value


def config_from_env(path: Optional[str] = None) -> TraceConfig:
    """读 JSON 覆盖 DEFAULT；文件不在或字段不认识就保持默认。

    拟真 scope 优先；否则没给 path 时读 config_path()（环境变量或包内配置）。
    这里以前是「只有设了环境变量才读文件」，于是界面上点「保存」、返回里显示的
    也是新值，但**规划用的还是 DEFAULT**——参数根本没生效。教完工作区却写不出
    纸上是这个原因之一。
    """
    import json

    target = config_path(path or None)
    if not target:
        return DEFAULT
    try:
        with open(target, encoding="utf-8") as fh:
            raw = json.load(fh)
    except (OSError, ValueError):
        return DEFAULT
    if not isinstance(raw, dict):
        return DEFAULT
    known = {k: v for k, v in raw.items() if k in TraceConfig.__dataclass_fields__}
    try:
        return replace(DEFAULT, **{k: _coerce(k, v) for k, v in known.items()})
    except (TypeError, ValueError):
        return DEFAULT


def _coerce(key: str, value: Any) -> Any:
    """JSON 里的 list 要还原成 tuple，数值统一成 float。"""
    if key in ("region_x", "region_y"):
        return tuple(float(v) for v in value)
    if key in ("tip_offset", "seed_joints", "home_joints"):
        return tuple(float(v) for v in value)
    if key in ("canvas_top_is_far", "mirror_x", "mirror_y", "home_enabled",
               "hand_home_enabled", "wrist_unwind", "pen_calibrated",
               "workarea_quad", "z_is_flange", "brush_enabled"):
        return bool(value)
    if key == "hand_home_pose":
        return str(value)
    if key in ("ik_iters", "batch_size", "smooth_cp", "accel_pct"):
        return int(value)
    if key in ("tool_roll", "tool_pitch", "tool_yaw", "paper_z", "max_step_mm",
               "tip_speed_mm_s", "max_joint_step_deg", "blend_r_mm",
               "approach_lift_mm", "wrist_limit_deg", "corner_deg",
               "pen_lift_mm", "travel_step_mm", "brush_lead_mm",
               "brush_press_mm", "brush_press_len_mm", "brush_retract_mm",
               "brush_refine_step_mm"):
        return float(value)
    return value


# ---------------------------------------------------------------- 坐标映射

def canvas_to_paper(u: float, v: float, cfg: TraceConfig = DEFAULT) -> Point:
    """画布归一化坐标 (0~1) → 纸面毫米。

    u 从左到右，v 从上到下（浏览器画布的坐标系）。
    canvas_top_is_far=True 时，画布顶边是纸的远处。
    """
    u = min(1.0, max(0.0, float(u)))
    v = min(1.0, max(0.0, float(v)))

    # 拖动示教学过工作区时，直接在那个四边形里映射：纸可能是斜着摆的，
    # 用「矩形 + 两个镜像开关」最多只能逼近它的轴对齐包围盒。
    if getattr(cfg, "workarea_quad", True):
        from . import teach

        area = teach.load()
        if len(area.corners) == 4:
            # 教的顺序就是画布的 左上/右上/右下/左下，手上画的 (u,v) 一一对应，
            # 不需要再猜朝向、也不需要镜像开关。
            xy = area.xy_of(u, v)
            return (xy[0], xy[1])

    x0, x1 = cfg.region_x
    y0, y1 = cfg.region_y
    if cfg.mirror_x:
        u = 1.0 - u
    if cfg.mirror_y:
        v = 1.0 - v
    x = x0 + (x1 - x0) * u
    # 画布顶边（v=0）对应 region_y 的远端：臂底座在 y=0，所以 y0（更负）才是远处。
    y = (y0 + (y1 - y0) * v) if cfg.canvas_top_is_far else (y1 - (y1 - y0) * v)
    return (x, y)


def paper_to_canvas(x: float, y: float, cfg: TraceConfig = DEFAULT) -> Point:
    """canvas_to_paper 的逆，用来把算出来的轨迹画回画布。"""
    if getattr(cfg, "workarea_quad", True):
        from . import teach

        area = teach.load()
        if len(area.corners) == 4:
            uv = teach.quad_xy_to_uv(area.corners, float(x), float(y))
            return (uv[0], uv[1])

    x0, x1 = cfg.region_x
    y0, y1 = cfg.region_y
    u = (float(x) - x0) / (x1 - x0) if x1 != x0 else 0.0
    if cfg.canvas_top_is_far:
        v = (float(y) - y0) / (y1 - y0) if y1 != y0 else 0.0
    else:
        v = (y1 - float(y)) / (y1 - y0) if y1 != y0 else 0.0
    if cfg.mirror_x:
        u = 1.0 - u
    if cfg.mirror_y:
        v = 1.0 - v
    return (u, v)


def effective_tip(cfg: TraceConfig = DEFAULT) -> Tuple[float, float, float]:
    """实际用到的那支笔尖（工具系毫米）。

    pen_calibrated 关着就用手填的 tip_offset（指尖模型那一套）；开着就用握笔
    标定出来的笔尖。**两者不能混用**：前者是"手指尖在哪"，后者是"笔尖在哪"，
    差着一截笔杆，混着用会让抬笔高度整体错位——笔比指尖长，按指尖算抬 25 mm
    时笔尖其实还在纸里。
    """
    if not getattr(cfg, "pen_calibrated", False):
        # 手填的 tip_offset 本来就是**基座系**里的偏移（工具朝下时的样子），
        # 直接拿去减，不用再转。
        return (float(cfg.tip_offset[0]), float(cfg.tip_offset[1]),
                float(cfg.tip_offset[2]))

    from . import pengrip

    # 标定出来的笔尖是**工具系**的（+Z 沿工具轴指向指尖）。工具朝下时
    # 世界偏移正好反号——直接拿它去 tip_to_flange 里减，笔尖会跑到纸下面
    # 一整个笔长的位置。所以这里按当前工具姿态转一次基座系。
    R = kin.rpy_to_matrix(math.radians(cfg.tool_roll),
                          math.radians(cfg.tool_pitch),
                          math.radians(cfg.tool_yaw))
    tip = pengrip.load().tip_tool
    return (float(sum(R[0][j] * tip[j] for j in range(3))),
            float(sum(R[1][j] * tip[j] for j in range(3))),
            float(sum(R[2][j] * tip[j] for j in range(3))))


def tip_to_flange(x: float, y: float, z: float,
                  cfg: TraceConfig = DEFAULT) -> List[float]:
    """笔尖目标点（基座系毫米）→ 法兰位姿 [x, y, z, rx, ry, rz]。

    工具朝下时，笔尖相对法兰的偏移在基座系里就是 effective_tip 原样。
    """
    if getattr(cfg, "z_is_flange", False):
        # 拖动示教模式下 z 本来就是法兰高度（操作员拿笔尖碰纸、读回的是法兰），
        # 再减一次笔尖偏移就会把笔尖埋进纸里。
        return [float(x), float(y), float(z),
                cfg.tool_roll, cfg.tool_pitch, cfg.tool_yaw]
    dx, dy, dz = effective_tip(cfg)
    return [float(x) - dx, float(y) - dy, float(z) - dz,
            cfg.tool_roll, cfg.tool_pitch, cfg.tool_yaw]


def tip_of_joints(joints: Sequence[float], cfg: TraceConfig = DEFAULT) -> List[float]:
    """关节角 → 笔尖在基座系里的位置（毫米）。仿真回放和校验都用它。"""
    p, _R = kin.flange(joints)
    if getattr(cfg, "z_is_flange", False):
        return [p[0] * 1000.0, p[1] * 1000.0, p[2] * 1000.0]
    dx, dy, dz = effective_tip(cfg)
    return [p[0] * 1000.0 + dx, p[1] * 1000.0 + dy, p[2] * 1000.0 + dz]


# ---------------------------------------------------------------- 重采样

def resample(points: Sequence[Sequence[float]], step_mm: float,
             corner_deg: float = 0.0) -> List[Point]:
    """按弧长**等距**重采样，相邻点间距尽量等于 step_mm（且永不超过它）。

    旧版只保证「不超过 step」：手绘时鼠标点本身就比 step 密（拖慢一点就 3~4 mm
    一个点），于是输出全是 3~4 mm 的小段。段长一小，``r``（圆角半径）就放不下——
    控制器要求 ``r ≤ 段长/2``，放不下就回 ``-1``，服务把那个点退回 ``cp=0`` 停车。
    一条 48 点的圆因此变成 48 次急停，现场就是「画个圆直接卡住」。

    现在按总弧长 ``L`` 取 ``n = ceil(L / step)``，输出 ``n + 1`` 个严格等距的点，
    间距 ``L / n`` 落在 ``(约 0.9·step, step]``，圆角才有地方落。

    ``corner_deg > 0`` 时还会把「方向突变超过这个角度」的原始拐点**吸附**回来，
    免得手绘的直角被等距采样斜切成一小段弧（15 mm 步长最多削掉 7.5 mm 的角）。
    """
    pts = [(float(p[0]), float(p[1])) for p in points]
    if len(pts) < 2 or step_mm <= 0:
        return pts

    # 去掉零长度段，否则后面按弧长插值会除零
    clean: List[Point] = [pts[0]]
    for p in pts[1:]:
        if math.dist(p, clean[-1]) > 1e-9:
            clean.append(p)
    if len(clean) < 2:
        return clean

    cum: List[float] = [0.0]
    for i in range(1, len(clean)):
        cum.append(cum[-1] + math.dist(clean[i - 1], clean[i]))
    total = cum[-1]
    if total <= 1e-9:
        return [clean[0]]

    n = max(1, int(math.ceil(total / float(step_mm) - 1e-9)))
    out: List[Point] = []
    j = 0
    for k in range(n + 1):
        s = total * k / n
        while j < len(cum) - 2 and cum[j + 1] < s:
            j += 1
        seg = cum[j + 1] - cum[j]
        t = 0.0 if seg <= 1e-9 else (s - cum[j]) / seg
        t = min(1.0, max(0.0, t))
        a, b = clean[j], clean[j + 1]
        out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))

    if corner_deg and corner_deg > 0:
        out = _snap_corners(out, clean, cum, total, n, step_mm, corner_deg)
    return out


def _turn_deg(a: Point, b: Point, c: Point) -> float:
    """在 b 点的方向突变角（度）：0 = 一条直线，90 = 直角，180 = 原路折返。"""
    v1 = (b[0] - a[0], b[1] - a[1])
    v2 = (c[0] - b[0], c[1] - b[1])
    n1 = math.hypot(*v1)
    n2 = math.hypot(*v2)
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0
    dot = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
    return math.degrees(math.acos(max(-1.0, min(1.0, dot))))


def _unit(a: Point, b: Point) -> Point:
    """a → b 的单位方向向量；两点重合就返回 (0, 0)（调用方自行兜底）。"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    if n < 1e-9:
        return (0.0, 0.0)
    return (dx / n, dy / n)


def _snap_corners(out: List[Point], clean: Sequence[Point], cum: Sequence[float],
                  total: float, n: int, step_mm: float,
                  corner_deg: float) -> List[Point]:
    """把原始折线上的拐点吸附到最近的等距采样点，保住直角。

    只挪采样点的位置、不增删点，而且挪完必须仍然「离前后邻居不太近也不太远」，
    否则宁可不吸附（保持均匀比保住一个角更重要）。
    """
    res = list(out)
    # 只挡住「会产生退化段」的情况。下限刻意放得比半个采样间隔还松：吸附必然让
    # 一段变长、一段变短（角被拉回来就是这么回事），短的那段如果容不下大圆角，
    # 下发的 radius_at() 会按实际段长自动降半径。**保住角**比保住均匀更重要——
    # 均匀只是速度好看，角削掉了写出来的字就是圆的、而且补不回来。
    lo = 0.45 * step_mm
    hi = 1.55 * step_mm
    for i in range(1, len(clean) - 1):
        if _turn_deg(clean[i - 1], clean[i], clean[i + 1]) < corner_deg:
            continue
        k = int(round(cum[i] / total * n))
        if k <= 0 or k >= n:
            continue
        p = clean[i]
        prev_p = res[k - 1]
        next_p = res[k + 1] if k + 1 < len(res) else clean[-1]
        if math.dist(p, prev_p) < lo or math.dist(p, next_p) < lo:
            continue
        if math.dist(p, prev_p) > hi or math.dist(p, next_p) > hi:
            continue
        res[k] = (p[0], p[1])
    return res


def path_length(points: Sequence[Sequence[float]]) -> float:
    return sum(math.dist(points[i], points[i + 1]) for i in range(len(points) - 1))


# ---------------------------------------------------------------- 反解

def solve_path(paper_points: Sequence[Sequence[float]], cfg: TraceConfig = DEFAULT,
               seed: Optional[Sequence[float]] = None,
               zs: Optional[Sequence[float]] = None) -> Dict[str, Any]:
    """指尖平面点串 → 关节序列（warm start 逐点递推）。

    解不出的点跳过但记序号，不会中断整条轨迹。

    ``zs`` 给每个点单独的高度（多段轨迹：书写点在纸面，抬笔与横移点在高处），
    不给就全部用 ``cfg.paper_z``。返回里的 ``kept`` 是被解出来的点在输入里的
    下标，用来和 kind 对齐。
    """
    if seed is not None:
        start = [float(v) for v in seed]
    elif getattr(cfg, "workarea_quad", True):
        # 教过的那个构型永远比手填的种子靠谱：人手掰到那儿说明那一支可达，
        # 而手填的种子经常落到别的解分支上（肘上/肘下），搜不到就报失败。
        from . import teach

        taught = teach.load().seed_joints
        start = list(taught) if taught else list(cfg.seed_joints)
    else:
        start = list(cfg.seed_joints)
    q = kin.clamp(start)
    joints: List[List[float]] = []
    failed: List[int] = []
    kept: List[int] = []
    max_step = 0.0
    for i, p in enumerate(paper_points):
        z = cfg.paper_z if zs is None else float(zs[i])
        pose = tip_to_flange(p[0], p[1], z, cfg)
        sol = kin._ik_once(pose, q, iters=cfg.ik_iters)
        if sol is None:
            failed.append(i)
            continue
        if joints:
            max_step = max(max_step, max(abs(sol[k] - q[k]) for k in range(6)))
        q = sol
        joints.append(list(q))
        kept.append(i)

    spans: Dict[str, float] = {}
    for k in range(6):
        col = [j[k] for j in joints]
        spans["J%d" % (k + 1)] = round(max(col) - min(col), 2) if col else 0.0
    j6_net = round(joints[-1][5] - joints[0][5], 2) if len(joints) > 1 else 0.0
    return {"joints": joints, "failed": failed, "kept": kept,
            "max_step": round(max_step, 3), "spans": spans, "j6_net": j6_net}


# ---------------------------------------------------------------- 多段轨迹

#: 每个点的类型：``write`` 落在纸面上（书写），其余三种在空中（笔抬起来）。
#:
#: 为什么整条计划是一维的而不是「若干笔」，见 :func:`trace_strokes_to_joints`。
KIND_WRITE = "write"
KIND_LIFT = "lift"      # 从上一笔终点竖直抬到高处
KIND_TRAVEL = "travel"  # 在空中横移到下一笔起点正上方
KIND_DOWN = "down"      # 从高处竖直落到下一笔起点

#: 毛笔笔法的两个**纸面**类型（开启 :attr:`TraceConfig.brush_enabled` 才会出现）：
#: 都不参与 ``n_write`` 统计、也永远拿不到圆角——下发层的 ``radius_at`` 只认
#: ``write``，所以这两个 kind 天然按「站稳再走」处理，service.py 无需改动。
KIND_LEAD = "lead"      # 起笔预段：第一笔落笔点（纸面起点后方），落笔后画向起点
KIND_RETRACT = "retract"  # 收笔回锋：收笔点沿行笔反方向的原路回缩段

#: 笔画之间必须「竖直」的那几类点：它们不许带圆角（r>0 / cp>0）。
#: 一条斜着蹭下去的指令等于笔在下降过程中一边横移，落笔点和笔迹都对不上。
KIND_AIR = (KIND_LIFT, KIND_TRAVEL, KIND_DOWN)


def _clean_stroke(stroke: Sequence[Sequence[float]]) -> List[List[float]]:
    """把一笔的 [u, v] 洗成 ``[[u, v], ...]``；点不够、格式不对就返回空。"""
    out: List[List[float]] = []
    for p in stroke or []:
        if isinstance(p, (list, tuple)) and len(p) >= 2:
            out.append([float(p[0]), float(p[1])])
    return out if len(out) >= 2 else []


def _densify_head(paper: List[Point], zone_len: float, step: float) -> List[Point]:
    """在纸面点串头部（从 paper[0] 起弧长 ``zone_len`` 以内）按 ``step`` 加密。

    为什么要加密：默认 15mm 步长下，起笔深按只落在 1 个采样点上，笔迹是一个
    粗台阶（V4 验证的局限）；加密到 4mm 才有可分辨的「按 → 提」轮廓。

    只插点、不删点：区内的原始采样点全部保留（等距网格目标点和原有点合并后
    按弧长排序），所以拐角吸附的结果不会被破坏；所有点都在原折线上，几何形状
    不变，代价只是该区段变短——下发层的 ``radius_at`` 会按实际段长自动缩小
    圆角，不会因此回 -1。
    """
    if zone_len <= 0 or step <= 0 or len(paper) < 2:
        return list(paper)
    cum = [0.0]
    for i in range(1, len(paper)):
        cum.append(cum[-1] + math.dist(paper[i - 1], paper[i]))
    total = cum[-1]
    zone = min(float(zone_len), total)
    if zone <= 1e-9:
        return list(paper)

    # 区内目标弧长：等距网格（含边界）∪ 区内原有点；区界上的原有点也要保留
    # （吸附过的拐点不能丢），和网格目标去重后按弧长排序。
    targets = sorted({round(t, 9) for t in
                      [k * float(step) for k in range(1, int(zone / float(step)) + 2)
                       if k * float(step) <= zone]
                      + [c for c in cum if 0.0 < c < zone]})
    merged: Dict[float, Point] = {}
    j = 0
    for t in targets:
        while j < len(cum) - 2 and cum[j + 1] < t:
            j += 1
        seg = cum[j + 1] - cum[j]
        r = 0.0 if seg <= 1e-12 else (t - cum[j]) / seg
        a, b = paper[j], paper[j + 1]
        merged[round(t, 9)] = (a[0] + (b[0] - a[0]) * r, a[1] + (b[1] - a[1]) * r)
    for i in range(1, len(paper)):
        if cum[i] >= zone - 1e-9:
            merged.setdefault(round(cum[i], 9), paper[i])
    out: List[Point] = [paper[0]]
    for key in sorted(merged):
        p = merged[key]
        if math.dist(p, out[-1]) > 1e-6:      # 去掉合并产生的重合点
            out.append(p)
    return out


def trace_strokes_to_joints(strokes: Sequence[Sequence[Sequence[float]]],
                            cfg: TraceConfig = DEFAULT,
                            seed: Optional[Sequence[float]] = None,
                            closed: bool = False) -> Dict[str, Any]:
    """画布**多段**折线 → 一条完整计划（关节序列 + 每点类型 + 两个高度）。

    和 :func:`trace_to_joints` 的关系：那个是「单笔」的薄包装，这个是真身。
    一笔一个数组，``closed`` 只作用于最后一笔（画圆时闭合最后那一笔）。

    两个高度
    --------
    * **书写高度** ``cfg.paper_z``：指尖贴纸，笔在纸上；
    * **抬笔高度** ``cfg.paper_z + cfg.pen_lift_mm``：两笔之间的空中高度。

    每一笔之间的连接固定是三段，而且全部是**竖直/水平**的：

    ```
    写 ... → 抬(lift, 竖直上升) → 移(travel, 空中横移) → 落(down, 竖直下降) → 写 ...
    ```

    为什么不斜着直线连过去：斜线段会让笔在横移途中一边下降一边擦过纸面，先写的
    笔画正好在下面；竖直抬 → 水平移 → 竖直落是我们能**确保证明**不蹭纸的唯一走法。

    为什么整条计划是一维的：下发时必须是一条连续的指令流，中间不能「跑一段、停、
    再连接回第一笔」。所以这里把每一笔、每一段连接都摊平进同一个列表，用 ``kind``
    和 ``stroke`` 标记归属；服务层按 kind 决定圆角，按 stroke 做校验和回报。
    """
    lifts = float(getattr(cfg, "pen_lift_mm", 25.0) or 0.0)
    travel_step = float(getattr(cfg, "travel_step_mm", 30.0) or 30.0)
    z_write = float(cfg.paper_z)
    z_travel = z_write + lifts

    # ---- 毛笔笔法参数（关闭时全部为 0，几何与原版逐点一致）----------------
    brush_on = bool(getattr(cfg, "brush_enabled", False))
    lead = float(getattr(cfg, "brush_lead_mm", 0.0) or 0.0) if brush_on else 0.0
    press = float(getattr(cfg, "brush_press_mm", 0.0) or 0.0) if brush_on else 0.0
    press_len = float(getattr(cfg, "brush_press_len_mm", 0.0) or 0.0) if brush_on else 0.0
    retract = float(getattr(cfg, "brush_retract_mm", 0.0) or 0.0) if brush_on else 0.0
    refine = float(getattr(cfg, "brush_refine_step_mm", 0.0) or 0.0) if brush_on else 0.0

    def z_at(s: float) -> float:
        """书写点的 z：s 是相对**每笔纸面起点**的弧长（预段为负）。

        顿笔不用重复点表达（resample 会把零长度段静默删掉，下发层还有零长度
        MovL 风险，见 V2/V4），改用 z 深按：预段与落笔点按到底，深按弧长内
        线性回到纸面——起笔就是「按下去 → 边走边提」。
        """
        if press <= 0.0:
            return z_write
        if s <= 0.0:
            return z_write - press
        if s < press_len:
            return z_write - press * (1.0 - s / press_len)
        return z_write

    # ---- 1) 逐笔：画布 → 纸面 → 等弧长重采样 ------------------------------
    # 一笔一笔单独重采样。跨笔重采样会把两笔的间隙当成折线的一部分，笔与笔之间
    # 会在纸面上连出一条线——那是「写字」和「连笔」的区别，不是参数问题。
    shots: List[Dict[str, Any]] = []
    for idx, stroke in enumerate(strokes or []):
        raw = _clean_stroke(stroke)
        if not raw:
            continue
        if closed and idx == len(strokes) - 1 and len(raw) > 2:
            raw.append(list(raw[0]))
        paper = [canvas_to_paper(u, v, cfg) for u, v in raw]
        sampled = resample(paper, cfg.max_step_mm, corner_deg=cfg.corner_deg)
        if len(sampled) < 2:
            continue
        entry: Dict[str, Any] = {"index": idx, "paper": sampled}
        if brush_on:
            # 起笔区局部加密：深按要落在多个点上才有「按→提」的形状（V4 局限）。
            head = _densify_head(sampled, press_len, refine)
            entry["paper"] = head
            # 每点的弧长（相对纸面起点），供深按 z 轮廓取值。
            cum = [0.0]
            for i in range(1, len(head)):
                cum.append(cum[-1] + math.dist(head[i - 1], head[i]))
            entry["s"] = cum
            u0 = _unit(head[0], head[1])
            if u0 == (0.0, 0.0):
                u0 = (1.0, 0.0)
            # 起笔预段：落笔点外移到纸面起点后方 lead 处（V2 替代设计——
            # 「在第一个 write 点前插 lead」对非首笔是语义错位，必须动落笔点）。
            entry["lead_pt"] = ((head[0][0] - lead * u0[0],
                                 head[0][1] - lead * u0[1]) if lead > 0 else None)
            # 收笔回锋：收笔点沿行笔**反方向**原路回缩（DobotCalligraphy 的
            # 回锋 0.6mm；向前延伸是「出锋」，另一种技法，暂不做）。
            u1 = _unit(head[-2], head[-1])
            entry["retract_pt"] = ((head[-1][0] - retract * u1[0],
                                    head[-1][1] - retract * u1[1])
                                   if retract > 0 and u1 != (0.0, 0.0) else None)
        else:
            entry["s"] = None
            entry["lead_pt"] = None
            entry["retract_pt"] = None
        shots.append(entry)

    if not shots:
        return {"ok": False, "error": "至少要两个点才能连成线"}

    # ---- 2) 把每一笔和它前面那段「抬 → 移 → 落」摊平成一条点串 --------------
    pts: List[Tuple[float, float]] = []
    zs: List[float] = []
    kinds: List[str] = []
    stroke_of: List[int] = []       # 这段点属于第几笔（空中段算「下一笔」的）

    for n, shot in enumerate(shots):
        paper = shot["paper"]
        idx = shot["index"]
        first = paper[0]
        s_arr = shot["s"] or [0.0] * len(paper)
        lead_pt = shot["lead_pt"]
        retract_pt = shot["retract_pt"]
        # 落笔点 = 预段外移点（笔法开）或纸面起点（原版）。s 取负 → 深按到底。
        touch = lead_pt if lead_pt is not None else first
        touch_s = -lead if lead_pt is not None else 0.0
        if n > 0:
            tail = pts[-1]
            # 行走路径：横移的几段端点最多隔一个 travel_step，保证离任何凹角都不远
            dist = math.dist(tail, touch)
            steps = max(1, int(math.ceil(dist / travel_step - 1e-9))) if travel_step > 0 else 1
            mid = [(tail[0] + (touch[0] - tail[0]) * k / steps,
                    tail[1] + (touch[1] - tail[1]) * k / steps)
                   for k in range(1, steps)]
            # 上一笔的终点已经在 (x, y, z_write)：第 0 步就是竖直抬笔
            if lifts > 0:
                pts.append(tail); zs.append(z_travel)
                kinds.append(KIND_LIFT); stroke_of.append(idx)
            for m in mid:
                pts.append(m); zs.append(z_travel)
                kinds.append(KIND_TRAVEL); stroke_of.append(idx)
            # 最后一小段横移落在落笔点正上方，然后竖直落笔
            pts.append(touch); zs.append(z_travel)
            kinds.append(KIND_TRAVEL); stroke_of.append(idx)
            if lifts > 0:
                pts.append(touch); zs.append(z_at(touch_s))
                kinds.append(KIND_DOWN); stroke_of.append(idx)
        else:
            # 第一笔：预段本身就是计划起点，安全接近段直接落到落笔点。
            if lead_pt is not None:
                pts.append(lead_pt); zs.append(z_at(touch_s))
                kinds.append(KIND_LEAD); stroke_of.append(idx)
        # With a lead-in, touchdown is outside the stroke. Keep the original
        # start as the next target instead of jumping straight to sample 1.
        # Without a lift, there was no touchdown sample at writing height.
        if n == 0 or lead_pt is not None or lifts <= 0:
            pts.append(first); zs.append(z_at(0.0))
            kinds.append(KIND_WRITE); stroke_of.append(idx)
        for i in range(1, len(paper)):
            pts.append(paper[i]); zs.append(z_at(s_arr[i]))
            kinds.append(KIND_WRITE); stroke_of.append(idx)
        if retract_pt is not None:
            pts.append(retract_pt); zs.append(z_write)
            kinds.append(KIND_RETRACT); stroke_of.append(idx)

    # ---- 3) 逐点反解（warm start 一路接续，跨笔也不重置）--------------------
    solved = solve_path(pts, cfg, seed=seed, zs=zs)
    joints = solved["joints"]
    if not joints:
        return {"ok": False, "error": "整条轨迹都反解失败：检查纸面高度和可达区域",
                "config": cfg.as_dict()}

    kept = solved["kept"]
    keep_kinds = [kinds[i] for i in kept]
    keep_stroke = [stroke_of[i] for i in kept]
    keep_z = [zs[i] for i in kept]
    kept_pts = [pts[i] for i in kept]

    n_write = keep_kinds.count(KIND_WRITE)
    # 纸面上的点（含预段/回锋）之间走过的弧长都算「书写长度」；注意非首笔
    # 「落笔点 → 第一个 write 点」那段虽然也在纸上画，但落笔点算空中段
    # （原版就是这样），这里保持原语义，只把回锋并进来。
    on_paper = (KIND_WRITE, KIND_LEAD, KIND_RETRACT)
    write_len = 0.0
    air_len = 0.0
    for a in range(1, len(kept_pts)):
        seg = math.dist(kept_pts[a - 1], kept_pts[a])
        if keep_kinds[a] in on_paper and keep_kinds[a - 1] in on_paper:
            write_len += seg
        else:
            air_len += seg

    x0, x1 = cfg.region_x
    y0, y1 = cfg.region_y
    outside = sum(1 for x, y in pts if not (x0 <= x <= x1 and y0 <= y <= y1))

    tips = [tip_of_joints(q, cfg) for q in joints]
    kind_label = {KIND_WRITE: "书写", KIND_LIFT: "抬笔",
                  KIND_LEAD: "藏锋", KIND_RETRACT: "回锋"}
    labels = [("%s %d/%d" % (kind_label.get(k, "抬笔"), i + 1, len(joints)))
              for i, k in enumerate(keep_kinds)]
    steps = [{"label": labels[i], "joints": [round(v, 3) for v in q],
              "kind": keep_kinds[i], "stroke": keep_stroke[i], "z": round(keep_z[i], 2)}
             for i, q in enumerate(joints)]

    duration = ((write_len / cfg.tip_speed_mm_s if cfg.tip_speed_mm_s > 0 else 0.0)
                + (air_len / max(1.0, cfg.tip_speed_mm_s * 2.0)))
    warnings: List[str] = []
    if outside:
        warnings.append("%d 个采样点在可达区外" % outside)
    if solved["failed"]:
        warnings.append("%d 个点反解失败，已跳过" % len(solved["failed"]))
    if solved["max_step"] > cfg.max_joint_step_deg:
        warnings.append("相邻点最大关节跳变 %.1f°，超过 %.0f°"
                        % (solved["max_step"], cfg.max_joint_step_deg))
    if abs(solved["j6_net"]) > 180:
        warnings.append("J6 净转 %.0f°，注意手腕线缆" % solved["j6_net"])

    return {
        "ok": True,
        "config": cfg.as_dict(),
        "n_strokes": len(shots),
        "z_write": round(z_write, 2),
        "z_travel": round(z_travel, 2),
        "paper_points": [[round(x, 2), round(y, 2)] for x, y in kept_pts],
        "canvas_points": [[round(u, 5), round(v, 5)]
                          for u, v in (paper_to_canvas(x, y, cfg) for x, y in kept_pts)],
        "kinds": keep_kinds,
        "stroke_of": keep_stroke,
        "steps": steps,
        "tip_path": [[round(v, 2) for v in p] for p in tips],
        "report": {
            "n_strokes": len(shots),
            "n_points": len(pts),
            "n_joints": len(joints),
            "n_write": n_write,
            "n_air": len(joints) - n_write,
            "failed": len(solved["failed"]),
            "length_mm": round(write_len, 1),
            "travel_mm": round(air_len, 1),
            "duration_s": round(duration, 2),
            "spans_deg": solved["spans"],
            "j6_net_deg": solved["j6_net"],
            "max_joint_step_deg": solved["max_step"],
            "outside_region": outside,
            "brush": {"enabled": brush_on, "lead_mm": lead, "press_mm": press,
                      "retract_mm": retract,
                      "n_lead": keep_kinds.count(KIND_LEAD),
                      "n_retract": keep_kinds.count(KIND_RETRACT)},
        },
        "warnings": warnings,
    }


# ---------------------------------------------------------------- 主入口

def trace_to_joints(points_uv: Sequence[Sequence[float]],
                    cfg: TraceConfig = DEFAULT,
                    seed: Optional[Sequence[float]] = None,
                    closed: bool = False) -> Dict[str, Any]:
    """单笔：画布点串（归一化 0~1）→ 完整计划。

    points_uv 是浏览器里画的**一笔**折线，每项 [u, v]，取值 0~1；
    多笔请用 :func:`trace_strokes_to_joints`（这里就是它的单笔包装，
    所以单笔的返回结构里也会多出 kind/stroke/z 三个字段）。
    closed=True 时首尾相连（画圆圈用）。
    """
    return trace_strokes_to_joints([points_uv], cfg, seed=seed, closed=closed)
