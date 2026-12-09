"""物理仿真（第六层拟真）：在 MuJoCo 里真把一笔写出来，量接触力与夹持滑移。

为什么要有这一层
----------------
前五层（`kin` / `armview` / `armsim` / `cell` / `trace2d` / `brush`）全是
**几何 + 代数**：算得出笔尖该在哪、关节该转到几度、笔毫该多宽，但算不出
「笔杆夹得住吗」「压到纸上多大力」「拖起来会不会滑」。这三个量只能靠刚体
动力学给，所以把 Nova5 + Robotiq 2F85 的原厂 URDF 丢进 MuJoCo，把 trace2d
规划出来的关节流当位置伺服目标回放，顺手量出来。

回放流程（`replay_stroke`）
---------------------------
1. `trace2d` 规划一笔（默认 200 mm 水平线）→ 关节流 `plan["steps"]`；
2. 让臂先在起点**自由落体式站住**（有重力，伺服会下沉一点点），
   再按站住之后的真实位姿放笔和纸——顺序不能反，否则纸的高度是按
   「刚体没受重力」的名义位姿算的，换算下来差 2 mm 量级，力就全错了；
3. 夹爪合拢夹住笔（闭拢动作摊在几百步里，不是一步跳过去）；
4. 逐点追关节目标跑完整笔，每步读笔-纸接触力和笔相对法兰的位姿漂移。

三个数
------
* `peak_contact_n`  峰值接触力：整笔里笔-纸**法向**力的最大值（N）
* `steady_force_n`  稳态拖笔力：书写段法向力的中位数（N）
* `slip_mm`         夹持滑移：笔相对法兰的**平移**漂移最大值（mm）

这三个数怎么用（重要，别读错）
--------------------------------
绝对力值是**软接触参数（未标定）的产物**：接触力由 `PAPER_SOLREF`/`SOLIMP`
（刚度、阻尼、等效质量）和指垫柔度决定，**不是**由压深（几何过盈）决定的——
实测压深扫 −1.0~+2.0 mm，峰值力在 1.80~1.89 N 之间晃（唯 +2.0 mm 深压例外：
0.95 N，笔被顶得抬起来接触断续）、稳态力 0.413~0.420 N（跨度 1.7%）。
它和真实书写笔压（0.2~2 N）量级相符是**巧合**，不能当标定依据。
这三个数的用途是**相对比较**（夹持方案、参数改动的方向性对比）。
另外接触是**间歇**的：默认那一笔 3750 个书写步里只有 2115 步（56%）有接触，
所以 `steady_force_n` 是"有接触那些步"的中位数，不是全程平均。

边界（写死，别越界）
--------------------
* **笔毫和墨不进引擎**。笔毫形变、提按、墨扩散是 `brush.py` 的数学抽象在管，
  那边算得又快又准；拿 MuJoCo 去解毛笔的软体，精度和算力都不划算。
* 这一层只做「笔杆（刚体）↔ 纸（平面）↔ 两指（primitive 占位）」。
* 手是 **Robotiq 2F85 两指夹爪**，不是这台机器上装的 LG-603 五指手——
  2F85 的网格本地没有（见 `static/nova/README.md`），用 primitive 占位。
  所以「握持」结论的分量受此限制：量一次真手几何，比在引擎里猜十次有用。
* MuJoCo 的位置伺服 ≠ Dobot 固件控制律。物理仿真回答「力和稳定性」，
  `armsim.py` 回答「固件会怎么走」，两件事都要过。

没有 mujoco 也能 import
-----------------------
模块顶部只做一次 `try: import mujoco`，失败就把 `AVAILABLE` 置 False，
**模块本身不报错**；所有用到 mujoco 的代码都在函数里，调用时才炸。
系统 python3（x86_64、无 mujoco）下 `from handlink import physsim` 照常成功，
`physsim.AVAILABLE is False`，CLI 打印一行安装指引并以退出码 2 结束。
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

try:                                    # 只有这一处 import 会因缺依赖而失败
    import mujoco
    import numpy as np                  # mujoco 自己就依赖 numpy，跟着一起拿
    AVAILABLE = True
except Exception:                       # noqa: BLE001 —— 缺包/ABI 不符都算"不可用"
    mujoco = None                       # type: ignore[assignment]
    np = None                           # type: ignore[assignment]
    AVAILABLE = False


# ---------------------------------------------------------------- 路径
PACKAGE_DIR = Path(__file__).resolve().parent
ROOT_DIR = PACKAGE_DIR.parent
NOVA_DIR = PACKAGE_DIR / "static" / "nova"
URDF_SRC = NOVA_DIR / "nova5_2f85.urdf"
#: 改写后的本地 URDF 落这里。`.tmp/` 已在 .gitignore 里，生成物不进库。
SCRATCH_DIR = ROOT_DIR / ".tmp" / "physsim"
URDF_LOCAL = SCRATCH_DIR / "nova5_local.urdf"


# ---------------------------------------------------------------- 占位常数
# 下面这一整块**全是占位值，没有一项标定过**。物理仿真的数字可信到什么程度，
# 完全取决于这些数；接真机之前必须逐项量（弹簧秤量夹持力、称重笔杆、量纸的
# 摩擦），量一项就把注释里的"占位"划掉一项。

#: 笔杆总长（米，含两端半球）。一支普通中性笔 14~15 cm。
PEN_LENGTH_M = 0.150
#: 笔杆半径（米）。中性笔外径 7~9 mm，取中。
PEN_RADIUS_M = 0.004
#: 笔杆质量（千克）。一支中性笔 15~25 g。
PEN_MASS_KG = 0.020
#: 笔尖到法兰的距离（米）。这个数必须和 `trace2d.DEFAULT.tip_offset` 的
#: -238 mm 对上，否则纸面高度和规划里的 `paper_z=250` 会错开一截。
TIP_FROM_FLANGE_M = 0.238
#: 压纸深度（米）：纸面放在"笔尖名义高度减这个量"，让笔**真压进纸里一点点**，
#: 接触才起得来。**注意：这只是纸面摆位，不是接触力的来源。**
#: 实测（2026-12-06）压深扫 −1.0~+2.0 mm，峰值力在 1.80~1.89 N 之间晃（唯 +2.0 mm
#: 深压例外：0.95 N）、稳态力 0.413~0.420 N——力由下面 PAPER_SOLREF/SOLIMP 那套
#: 软接触参数（未标定）决定；扫描范围内压深连接触状态都几乎不改（−1.0 mm 仍有接触）。
#: 别把这个数当调力的旋钮，也别以为调大它就更像真机压笔。
PRESS_DEPTH_M = 2.0e-4

#: 摩擦系数（滑动, 扭转, 滚动）。前一项是通常意义的 μ，后两项只在 condim=6
#: 的接触里起作用，单位是长度（米）：扭转/滚动阻力矩 = 系数 × 法向力。
#: 指尖垫用硅胶，对塑料笔杆 μ≈1 量级；扭转/滚动那两项纯粹是为了让"被两根
#: 平垫夹住的圆柱"别打滑自转（不加的话笔会绕自身轴转，转着转着就歪了，
#: 实测滑移从 1 mm 级涨到 7 mm 级）。全部未标定。
PAD_FRICTION = (1.2, 0.05, 0.02)
PEN_FRICTION = (1.0, 0.05, 0.02)
#: 纸对笔尖：纸面摩擦 0.6（普通打印纸对塑料尖端，占位）。
PAPER_FRICTION = (0.6, 0.005, 0.0001)

#: 位置伺服增益（MuJoCo position actuator 的 kp / kv），**未标定**：
#: 臂按"6 kg 负载级别也压得住 0.3° 以内"倒推的 2500 N·m/rad；kv 取临界阻尼一半。
SERVO_ARM_KP = 2500.0
SERVO_ARM_KV = 80.0
#: 夹爪伺服：kp 换算到指面的夹持力约 15 N（2F85 上限约 35 N），够夹住 20 g 的笔。
SERVO_GRIP_KP = 12.0
SERVO_GRIP_KV = 0.9
#: 夹爪闭拢目标（rad）。2F85 的指关节限位就是 [0, 0.8]，0.8 = 全闭。
GRIP_CLOSE_RAD = 0.80

#: 仿真步长（秒）。1 ms：接触刚度 ~1e4 N/m 时隐式积分器还稳。
TIMESTEP_S = 0.001
#: 起始"站住"步数（重力下沉）。0.8 s 足够收敛。
STEPS_SETTLE = 800
#: 夹爪闭拢步数（0.7 s，慢到不产生冲击）。
STEPS_CLOSE = 700
#: 闭拢后夹紧保持步数。
STEPS_HOLD = 200
#: 每个航点（trace2d 的采样点）用多少步走过去。250 步/15 mm ≈ 60 mm/s 的笔速，
#: 比 trace2d 名义的 40 mm/s 略快，但比"一个航点一步跳过去"真实得多。
STEPS_PER_WAYPOINT = 250

#: 接触柔性：纸-笔用软接触（时间常数 20 ms），否则笔被刚性臂顶着，0.2 mm
#: 的压深就能顶出几十牛；指尖垫稍硬一点（6 ms）。
#: **这一对参数（连同下面的 SOLIMP）才是接触力绝对值的真来源**：solref 的
#: 时间常数 + 阻尼比、solimp 的力区间一起决定了接触刚度与等效质量，笔杆 20 g
#: 压上去得到的就是这个量级的力，和"压多深"基本无关（实测见 PRESS_DEPTH_M 注释）。
#: 三项都未标定，所以绝对力值只能做相对比较，不能当真实笔压。
PAPER_SOLREF = (0.02, 1.0)
PAD_SOLREF = (0.006, 1.0)
#: 默认 solimp（宽度 0.9，中间力 0.95，最窄 0.001，力区间 0.5~2）。
SOLIMP = (0.9, 0.95, 0.001, 0.5, 2.0)

#: 滑移告警阈值（毫米）。超过就写进 warnings——不是断言，是"这一笔夹得不牢"。
SLIP_WARN_MM = 5.0

#: 接触分组位掩码。只让"笔 ↔ 指尖"和"笔 ↔ 纸"成对，其余一概不碰（见 _base_spec）。
CONTYPE_ARM = 1
CONTYPE_GRIP = 2
CONTYPE_PEN = 4
CONTYPE_PAPER = 8

#: 默认那一笔：画布归一化坐标。region_x 宽 740 mm，所以 0.27 ≈ 200 mm。
DEFAULT_STROKE_UV: Tuple[Tuple[float, float], ...] = (
    (0.365, 0.5), (0.635, 0.5),
)

#: 2F85 里被 URDF 用 `<mimic>` 挂到主动关节上的那几个，值是倍率。
#: （左 knuckle 是唯一主动关节，其余 1:1 跟它走，正负号按 URDF 抄。）
MIMIC_SIGNS: Dict[str, float] = {
    "robotiq_85_right_knuckle_joint": -1.0,
    "robotiq_85_left_inner_knuckle_joint": 1.0,
    "robotiq_85_right_inner_knuckle_joint": -1.0,
    "robotiq_85_left_finger_tip_joint": -1.0,
    "robotiq_85_right_finger_tip_joint": 1.0,
}
KNUCKLE_JOINT = "robotiq_85_left_knuckle_joint"

#: 2F85 缺网格的 link → (primitive, URDF 属性, 相对原点的 xyz 偏移)。
#: **尺寸全部按 link 名和 2F85 实测外形粗估，不是原厂网格**。取向说明：
#: 夹爪局部系里 +z 是指尖伸出的方向，±x 是张合方向。指尖垫的内表面因此
#: 落在 x = ∓0.025 上——两侧内表面间距 0 = 全闭，和 2F85 的 85 mm 开口对得上。
#: URDF 的 box 用**全长**（MuJoCo 用半长），cylinder 用 radius/length。
PRIMITIVE_PLACEHOLDERS: Dict[str, Tuple[str, Dict[str, str], str]] = {
    "nova5_to_robotiq_link": ("cylinder", {"radius": "0.030", "length": "0.010"}, "0 0 0"),
    "robotiq_85_base_link": ("box", {"size": "0.110 0.075 0.052"}, "0 0 0.026"),
    "robotiq_85_left_knuckle_link": ("box", {"size": "0.0315 0.016 0.016"}, "0.0158 0 0"),
    "robotiq_85_right_knuckle_link": ("box", {"size": "0.0315 0.016 0.016"}, "-0.0158 0 0"),
    "robotiq_85_left_finger_link": ("box", {"size": "0.014 0.016 0.0472"}, "0 0 0.0236"),
    "robotiq_85_right_finger_link": ("box", {"size": "0.014 0.016 0.0472"}, "0 0 0.0236"),
    "robotiq_85_left_inner_knuckle_link": ("box", {"size": "0.030 0.012 0.012"}, "0.015 0 0"),
    "robotiq_85_right_inner_knuckle_link": ("box", {"size": "0.030 0.012 0.012"}, "-0.015 0 0"),
    "robotiq_85_left_finger_tip_link": ("box", {"size": "0.025 0.020 0.036"}, "-0.0125 0 0"),
    "robotiq_85_right_finger_tip_link": ("box", {"size": "0.025 0.020 0.036"}, "0.0125 0 0"),
}
#: 指尖垫内表面到指尖 link 原点的距离（米），配合上面的 0.025 全长 → 0.025。
PAD_INWARD_M = 0.025


# ---------------------------------------------------------------- URDF 预处理
def _prepare_urdf(force: bool = False) -> Path:
    """把原厂 URDF 改写成 MuJoCo 能吃的本地版本，返回改写后的路径。

    原文件 `static/nova/nova5_2f85.urdf` **一个字都不改**（它只作参考，kin.py 的
    关节原点就是从它抄的）。改写只发生在内存里的 XML 树上，落盘到 `.tmp/`。
    已经生成过就直接用（`force=True` 重做）——原厂 URDF 不会变，没必要每次重写：

    1. `<mesh filename="file:///home/cpslab/.../base_link.STL">` —— 原厂写的是
       作者机器上的绝对路径。本地 7 个 STL 都在同目录，**只留文件名**，
       由 `spec.meshdir` 指到 `static/nova` 解析。
    2. 2F85 那 10 个 link 的网格（`robotiq_base.dae`、`left_knuckle.stl` ……）
       本仓库**一个都没有**（见 `static/nova/README.md`：这台机器末端装的是
       LG-603，夹爪网格没进库）。缺网格的 geom 换成 box/cylinder 占位，
       `<origin>` 用估出来的偏移。不换的话 MjSpec 直接报"文件找不到"，
       整个模型建不起来。
    """
    if not URDF_SRC.exists():
        raise FileNotFoundError("缺少原厂 URDF：%s" % URDF_SRC)
    if URDF_LOCAL.exists() and not force:
        return URDF_LOCAL

    local_stl = {p.name for p in NOVA_DIR.glob("*.STL")}
    tree = ET.parse(URDF_SRC)
    root = tree.getroot()
    for link in root.findall("link"):
        name = link.get("name", "")
        for tag in ("visual", "collision"):
            for element in link.findall(tag):
                geometry = element.find("geometry")
                if geometry is None:
                    continue
                mesh = geometry.find("mesh")
                if mesh is None:
                    continue
                base = Path(mesh.get("filename", "").replace("\\", "/")).name
                if base in local_stl:
                    mesh.set("filename", base)          # 7 个 STL：只留文件名
                    continue
                # 缺网格 → primitive 占位
                geometry.remove(mesh)
                kind, attrs, xyz = PRIMITIVE_PLACEHOLDERS.get(
                    name, ("box", {"size": "0.02 0.02 0.02"}, "0 0 0"))
                shape = ET.SubElement(geometry, kind)
                for key, value in attrs.items():
                    shape.set(key, value)
                origin = element.find("origin")
                if origin is None:
                    origin = ET.SubElement(element, "origin")
                origin.set("xyz", xyz)
                origin.set("rpy", "0 0 0")

    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    tree.write(URDF_LOCAL)
    return URDF_LOCAL


# ---------------------------------------------------------------- 模型搭建
def _joint_qadr(model, name: str) -> int:
    """关节名 → qpos 下标。名字写错时 MuJoCo 给 -1，这里显式抛出来。"""
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid < 0:
        raise KeyError("模型里没有关节 %r" % name)
    return int(model.jnt_qposadr[jid])


def _body_id(model, name: str) -> int:
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    if bid < 0:
        raise KeyError("模型里没有刚体 %r" % name)
    return int(bid)


def _base_spec():
    """URDF → MjSpec，并补上这一层需要的东西（执行器、接触分组、接触参数）。

    接触分组是**故意关掉臂自身的碰撞**的：
    * 自碰撞（连杆之间撞不撞）是 `faults.py` 那一层的活，不是这一层的题；
    * 更要紧的是原厂 7 个 STL 的凸包之间本来就有初始穿插（装配体），
      不关掉的话仿真第一帧就弹开、数字全废。
    只留两组：笔 ↔ 指尖垫、笔 ↔ 纸。
    """
    spec = mujoco.MjSpec.from_file(str(_prepare_urdf()))
    spec.meshdir = str(NOVA_DIR)        # STL 文件名相对这个目录解析
    spec.option.timestep = TIMESTEP_S
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.gravity = [0.0, 0.0, -9.81]

    for geom in spec.geoms:
        owner = geom.parent.name if geom.parent is not None else ""
        if "finger" in owner or "knuckle" in owner:
            geom.contype, geom.conaffinity = CONTYPE_GRIP, CONTYPE_PEN
        else:
            geom.contype, geom.conaffinity = CONTYPE_ARM, 0
        if "finger_tip" in owner:       # 只有指尖垫参与夹持
            geom.condim = 6             # 6 维：滑动 + 扭转 + 滚动摩擦
            geom.friction = list(PAD_FRICTION)
            geom.solref = list(PAD_SOLREF)
            geom.solimp = list(SOLIMP)

    # 臂：6 个关节位置伺服
    for i in range(1, 7):
        act = spec.add_actuator(name="act_j%d" % i)
        act.set_to_position(SERVO_ARM_KP, SERVO_ARM_KV)
        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
        act.target = "joint%d" % i
        act.ctrlrange = [-6.28, 6.28]
        act.ctrllimited = True
        act.forcerange = [-300.0, 300.0]
        act.forcelimited = True

    # 夹爪：左 knuckle 是 URDF 里唯一的主动关节，其余 5 个靠 `<mimic>` 等值约束跟它走。
    # 这里给 knuckle / inner_knuckle 各配一个位置伺服（4 个），ctrl 按倍率给正负号——
    # 相当于"把一个电机的作用摊到四杆机构的关节上"，等价于真实夹爪的单个电机，
    # 但省掉了等值约束在重载下被拉软的那点误差。
    for name in (KNUCKLE_JOINT, "robotiq_85_left_inner_knuckle_joint",
                 "robotiq_85_right_knuckle_joint",
                 "robotiq_85_right_inner_knuckle_joint"):
        act = spec.add_actuator(name="act_" + name)
        act.set_to_position(SERVO_GRIP_KP, SERVO_GRIP_KV)
        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
        act.target = name
        act.ctrlrange = [-GRIP_CLOSE_RAD, GRIP_CLOSE_RAD]
        act.ctrllimited = True
    return spec


def _set_gripper_qpos(model, data, angle: float) -> None:
    """把夹爪 6 个关节按 `<mimic>` 关系一次性摆到位（等价约束在 t=0 就是满足的）。"""
    data.qpos[_joint_qadr(model, KNUCKLE_JOINT)] = angle
    for name, sign in MIMIC_SIGNS.items():
        data.qpos[_joint_qadr(model, name)] = sign * angle


def _set_gripper_ctrl(model, data, angle: float) -> None:
    """把 4 个夹爪伺服目标设成同一个"指角"，倍率按关节走。"""
    data.ctrl[_act_id(model, "act_" + KNUCKLE_JOINT)] = angle
    data.ctrl[_act_id(model, "act_robotiq_85_left_inner_knuckle_joint")] = angle
    data.ctrl[_act_id(model, "act_robotiq_85_right_knuckle_joint")] = -angle
    data.ctrl[_act_id(model, "act_robotiq_85_right_inner_knuckle_joint")] = -angle


def _act_id(model, name: str) -> int:
    aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
    if aid < 0:
        raise KeyError("模型里没有执行器 %r" % name)
    return int(aid)


def _pad_geometry(model, data, joints_rad: Sequence[float], angle: float) -> Tuple[float, float]:
    """给定臂的位姿和夹爪指角，返回 ``(两指尖内表面间距, 指尖中心到法兰的距离)``，单位米。

    间距沿夹爪的局部 x 轴量（张合方向），距离沿局部 z 轴量（指尖伸出方向）。
    两个量都是从**模型本身**量出来的，没有写死常数——改了 primitive 尺寸、
    改了 URDF，这里跟着变。
    """
    for i in range(6):
        data.qpos[_joint_qadr(model, "joint%d" % (i + 1))] = joints_rad[i]
    _set_gripper_qpos(model, data, angle)
    mujoco.mj_forward(model, data)
    left = data.body("robotiq_85_left_finger_tip_link").xpos
    right = data.body("robotiq_85_right_finger_tip_link").xpos
    rot = data.body("Link6").xmat.reshape(3, 3)
    gap = float((left - right) @ rot[:, 0]) - 2.0 * PAD_INWARD_M
    pad_z = float(((left + right) / 2.0 - data.body("Link6").xpos) @ rot[:, 2])
    return gap, pad_z


def _load_model(joints_deg: Sequence[float]) -> Dict[str, Any]:
    """建模型：URDF + primitive 占位 + 伺服 + 笔杆刚体 + 纸平面。

    参数是**起点那一组关节角**（度）：笔和纸的位置是从"臂在起点站住之后"
    的真实位姿量出来的，所以必须知道起点。

    干的活：
    1. `_prepare_urdf()` 改写 URDF；
    2. 先编一个"没有笔"的模型，让臂带着重力站住（伺服会下沉 0.27° 量级，
       本次实测 0.265°；笔尖跟着往下 2.07 mm，纸的高度必须按**站住之后**的位姿算。
       这 2 mm 量级的高度差本身就是当前未标定占位的一部分，不是真机行为）；
    3. 二分求"指垫内表面间距刚好等于笔杆直径"的指角——夹爪从这里起闭合，
       所以笔一放进去就是被两指夹住的，不会掉；
    4. 按 `TIP_FROM_FLANGE_M` 反推笔杆该夹在离尾端多远处，把笔杆摆到两指之间；
       纸平面放在笔尖名义高度减 `PRESS_DEPTH_M`；
    5. 编第二个模型（带笔和纸），把初始状态摆好。

    返回一个 bundle dict：模型、数据、常用 id、以及量出来的几何量（都留了痕，
    台面上能复算）。
    """
    joints0 = [math.radians(float(v)) for v in joints_deg]

    # ---- 1) 先编"无笔"模型，让臂站住
    spec_dry = _base_spec()
    model_dry = spec_dry.compile()
    data_dry = mujoco.MjData(model_dry)
    for i in range(6):
        data_dry.qpos[_joint_qadr(model_dry, "joint%d" % (i + 1))] = joints0[i]
        data_dry.ctrl[_act_id(model_dry, "act_j%d" % (i + 1))] = joints0[i]
    _set_gripper_qpos(model_dry, data_dry, 0.0)
    _set_gripper_ctrl(model_dry, data_dry, 0.0)
    mujoco.mj_forward(model_dry, data_dry)
    for _ in range(STEPS_SETTLE):
        mujoco.mj_step(model_dry, data_dry)
    settled = [float(data_dry.qpos[_joint_qadr(model_dry, "joint%d" % (i + 1))])
               for i in range(6)]
    sag_deg = max(abs(math.degrees(a - b)) for a, b in zip(settled, joints0))
    rot6 = data_dry.body("Link6").xmat.reshape(3, 3).copy()
    pos6 = data_dry.body("Link6").xpos.copy()

    # ---- 2) 二分"刚好夹住"的指角
    low, high = 0.0, GRIP_CLOSE_RAD
    for _ in range(40):
        mid = 0.5 * (low + high)
        gap, _ = _pad_geometry(model_dry, data_dry, settled, mid)
        if gap > 2.0 * PEN_RADIUS_M:
            low = mid
        else:
            high = mid
    angle_open = low
    gap_open, pad_z = _pad_geometry(model_dry, data_dry, settled, angle_open)

    # ---- 3) 笔杆摆位：夹在离尾端 grip_from_top 处，让笔尖落在 238 mm 上
    axis = rot6[:, 2] / max(1e-9, float((rot6[:, 2] ** 2).sum() ** 0.5))
    grip_from_top = PEN_LENGTH_M - (TIP_FROM_FLANGE_M - pad_z)
    # 夹到笔杆最尾端会夹不牢，留 20 mm 余量；夹到笔尖那头会把笔"吞"进夹爪。
    grip_from_top = max(0.005, min(grip_from_top, PEN_LENGTH_M - 0.020))
    pad_center = pos6 + pad_z * axis
    pen_center = pad_center + (0.5 * PEN_LENGTH_M - grip_from_top) * axis
    quat = np.zeros(4)                  # mju_mat2Quat 只吃 ndarray
    mujoco.mju_mat2Quat(quat, rot6.flatten())
    z_tip = float((pen_center + 0.5 * PEN_LENGTH_M * axis)[2])
    z_paper = z_tip - PRESS_DEPTH_M

    # ---- 4) 带笔 + 纸的正式模型
    spec = _base_spec()

    paper = spec.worldbody.add_geom(name="paper", type=mujoco.mjtGeom.mjGEOM_PLANE)
    paper.size = [0.5, 0.5, 0.05]
    paper.pos = [0.0, 0.0, z_paper]
    paper.contype, paper.conaffinity = CONTYPE_PAPER, CONTYPE_PEN
    paper.friction = list(PAPER_FRICTION)
    paper.solref = list(PAPER_SOLREF)
    paper.solimp = list(SOLIMP)
    paper.rgba = [0.92, 0.92, 0.88, 1.0]

    pen = spec.worldbody.add_body(name="pen", pos=[float(v) for v in pen_center],
                                  quat=[float(v) for v in quat])
    pen.add_joint(name="pen_free", type=mujoco.mjtJoint.mjJNT_FREE)
    geom = pen.add_geom(name="pen", type=mujoco.mjtGeom.mjGEOM_CAPSULE)
    # fromto 给的是两个半球的球心，所以各缩进一个半径，总长才是 PEN_LENGTH_M。
    geom.fromto = [0.0, 0.0, -(0.5 * PEN_LENGTH_M - PEN_RADIUS_M),
                   0.0, 0.0, (0.5 * PEN_LENGTH_M - PEN_RADIUS_M)]
    geom.size = [PEN_RADIUS_M, 0.0, 0.0]
    geom.mass = PEN_MASS_KG
    geom.contype, geom.conaffinity = CONTYPE_PEN, (CONTYPE_GRIP | CONTYPE_PAPER)
    geom.condim = 6
    geom.friction = list(PEN_FRICTION)
    geom.solref = list(PAPER_SOLREF)
    geom.solimp = list(SOLIMP)
    geom.rgba = [0.15, 0.15, 0.18, 1.0]

    model = spec.compile()
    data = mujoco.MjData(model)

    for i in range(6):
        data.qpos[_joint_qadr(model, "joint%d" % (i + 1))] = settled[i]
        data.ctrl[_act_id(model, "act_j%d" % (i + 1))] = joints0[i]
    _set_gripper_qpos(model, data, angle_open)
    _set_gripper_ctrl(model, data, angle_open)
    pen_qadr = _joint_qadr(model, "pen_free")
    data.qpos[pen_qadr:pen_qadr + 3] = pen_center
    data.qpos[pen_qadr + 3:pen_qadr + 7] = quat
    mujoco.mj_forward(model, data)

    return {
        "spec": spec,
        "model": model,
        "data": data,
        "ids": {
            "pen_body": _body_id(model, "pen"),
            "flange_body": _body_id(model, "Link6"),
            "pen_geom": mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pen"),
            "paper_geom": mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "paper"),
        },
        "geometry": {
            "angle_open_rad": angle_open,
            "gap_open_m": gap_open,
            "pad_z_m": pad_z,
            "grip_from_top_m": grip_from_top,
            "z_tip_m": z_tip,
            "z_paper_m": z_paper,
            "sag_deg": sag_deg,
            "settled_joints_rad": settled,
            "start_joints_deg": [math.degrees(v) for v in settled],
        },
    }


# ---------------------------------------------------------------- 回放
def _pen_tip(bundle) -> List[float]:
    """笔尖在世界系里的位置（米）。笔杆 body 的 +z 指向笔尖。"""
    model = bundle["model"]
    data = bundle["data"]
    body = bundle["ids"]["pen_body"]
    rot = data.xmat[body].reshape(3, 3)
    return [float(v) for v in (data.xpos[body] + rot @ [0.0, 0.0, 0.5 * PEN_LENGTH_M])]


def _pen_in_flange(bundle) -> Tuple[Any, Any]:
    """笔杆相对法兰的位姿：(位置 3 维, 旋转矩阵)，都在法兰系里。"""
    data = bundle["data"]
    pen = bundle["ids"]["pen_body"]
    flange = bundle["ids"]["flange_body"]
    rot_f = data.xmat[flange].reshape(3, 3)
    rot_p = data.xmat[pen].reshape(3, 3)
    return rot_f.T @ (data.xpos[pen] - data.xpos[flange]), rot_f.T @ rot_p


def _contact_forces(bundle) -> Tuple[float, float]:
    """当前步的 (笔-纸法向力合计, 笔-指尖法向力合计)，单位 N。"""
    model = bundle["model"]
    data = bundle["data"]
    pen_geom = bundle["ids"]["pen_geom"]
    paper_geom = bundle["ids"]["paper_geom"]
    buffer = np.zeros(6)
    on_paper = 0.0
    in_grip = 0.0
    for i in range(data.ncon):
        contact = data.contact[i]
        pair = (contact.geom1, contact.geom2)
        if pen_geom not in pair:
            continue
        mujoco.mj_contactForce(model, data, i, buffer)
        force = abs(float(buffer[0]))         # buffer[0] 是接触系法向分量
        if paper_geom in pair:
            on_paper += force
        else:
            in_grip += force
    return on_paper, in_grip


def replay_stroke(cfg: Any = None, strokes: Any = None,
                  plan: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """回放一笔，量出三个数（峰值接触力 / 稳态拖笔力 / 夹持滑移）。

    :param cfg: `trace2d.TraceConfig`。给 None 就用默认配置。
        **`workarea_quad` 一律强制关掉**——开着它 `canvas_to_paper` 会去读这台
        机器上教出来的工作区（`teach.load()`），测试和仿真会跟着真机状态变，
        而且这一层不该依赖真机。要改纸面高度请改 `paper_z`，别去动工作区。
    :param strokes: 画布归一化坐标（0~1）的折线列表，每个元素是一笔。
        给 None 就画默认那一条 200 mm 水平线。
    :param plan: **已规划好的** trace2d 计划（`trace_strokes_to_joints` 的返回）。
        给了就直接回放**这一条**，内部不再重新规划——调用方（service 的
        物理仿真模式）预览的是哪条线，这里量的就是哪条线，两条必须同一条；
        2026-12-06 之前 service 预览一条、引擎内部重规划另一条，力/滑移
        描述的根本不是用户画的那条线（监工实测差 3.3 倍），就是这个原因。
        不给 plan（CLI 演示）才走内部重规划，`workarea_quad` 强制关掉。

    返回 dict（`ok` 为 False 时也带齐同样的键，调用方不用分支）::

        {"ok", "peak_contact_n", "steady_force_n", "slip_mm",
         "n_contact_steps", "tip_path_mm", "warnings",
         # 下面这些是附赠的，方便排查
         "slip_rot_deg", "grip_force_n", "grip_peak_n", "z_paper_mm",
         "pen_tip_from_flange_mm", "n_waypoints", ...}
    """
    empty: Dict[str, Any] = {
        "ok": False, "peak_contact_n": 0.0, "steady_force_n": 0.0,
        "slip_mm": 0.0, "n_contact_steps": 0, "tip_path_mm": [],
        "warnings": [], "error": "",
        "slip_rot_deg": 0.0, "grip_force_n": 0.0, "grip_peak_n": 0.0,
        "z_paper_mm": 0.0, "pen_tip_from_flange_mm": 0.0, "n_waypoints": 0,
    }
    if not AVAILABLE:
        empty["error"] = "没有 mujoco，物理仿真不可用（见模块顶部安装指引）"
        empty["warnings"] = [empty["error"]]
        return empty

    from . import trace2d                 # 懒 import：没 mujoco 时连它也碰不到

    warnings: List[str] = [
        "占位：2F85 的 10 个 link 网格本地没有，用 box/cylinder 代替（尺寸按外形粗估）",
        "占位：摩擦系数与伺服 kp 全部未标定（见模块顶部常数表）",
    ]

    # ---- 1) 规划一笔（外部给了 plan 就用外部的，保证与预览同一条）
    if plan is None:
        config = replace(cfg or trace2d.DEFAULT, workarea_quad=False)
        if strokes is None:
            strokes = [list(DEFAULT_STROKE_UV)]
        strokes = [[list(map(float, point)) for point in stroke]
                   for stroke in strokes if stroke]
        if not strokes:
            empty["error"] = "没有笔画：至少给一笔两个点"
            empty["warnings"] = warnings + [empty["error"]]
            return empty
        plan = trace2d.trace_strokes_to_joints(strokes, cfg=config)
    if not plan.get("ok"):
        empty["error"] = "trace2d 规划失败：%s" % plan.get("error", "未知")
        empty["warnings"] = warnings + [empty["error"]]
        return empty
    steps = plan["steps"]
    if not steps:
        empty["error"] = "规划结果没有关节序列"
        empty["warnings"] = warnings + [empty["error"]]
        return empty
    warnings.extend(plan.get("warnings") or [])

    # ---- 2) 建模型（笔在起点、纸在笔尖下方一点点）
    bundle = _load_model(steps[0]["joints"])
    model, data = bundle["model"], bundle["data"]
    geo = bundle["geometry"]
    tip_vec = np.array(_pen_tip(bundle)) - data.xpos[bundle["ids"]["flange_body"]]
    pen_tip_from_flange_mm = 1000.0 * float((tip_vec ** 2).sum() ** 0.5)
    if abs(pen_tip_from_flange_mm - 1000.0 * TIP_FROM_FLANGE_M) > 5.0:
        warnings.append("笔尖到法兰 %.1f mm，与 trace2d 的名义 %.0f mm 差得有点多"
                        % (pen_tip_from_flange_mm, 1000.0 * TIP_FROM_FLANGE_M))

    # ---- 3) 闭拢夹住笔（控制目标从"刚接触"平滑推到全闭）
    grip_peak = 0.0
    for k in range(STEPS_CLOSE):
        frac = (k + 1) / float(STEPS_CLOSE)
        _set_gripper_ctrl(model, data, geo["angle_open_rad"]
                          + (GRIP_CLOSE_RAD - geo["angle_open_rad"]) * frac)
        mujoco.mj_step(model, data)
        grip_peak = max(grip_peak, _contact_forces(bundle)[1])
    for _ in range(STEPS_HOLD):
        mujoco.mj_step(model, data)
    grip_hold = _contact_forces(bundle)[1]
    if grip_hold <= 1e-9:
        warnings.append("夹爪合拢后没有碰到笔杆：笔可能一开始就不在指垫之间")

    ref_pos, ref_rot = _pen_in_flange(bundle)     # 滑移的参考位姿（夹紧之后）

    # ---- 4) 走轨迹
    n_write_kinds = ("write", "lead", "retract")   # 写在纸上的那几类
    peak = 0.0
    n_contact_steps = 0
    steady_samples: List[float] = []
    slip_mm = 0.0
    slip_rot_deg = 0.0
    tip_path: List[List[float]] = []
    q_prev = [float(data.qpos[_joint_qadr(model, "joint%d" % (i + 1))]) for i in range(6)]
    for step_index, step in enumerate(steps):
        target = [math.radians(float(v)) for v in step["joints"]]
        writing = step.get("kind") in n_write_kinds
        for k in range(STEPS_PER_WAYPOINT):
            # 余弦插值：一个航点不是"刷"地跳过去，而是加速—匀速—减速走完。
            u = (k + 1) / float(STEPS_PER_WAYPOINT)
            frac = 0.5 - 0.5 * math.cos(math.pi * u)
            for i in range(6):
                data.ctrl[_act_id(model, "act_j%d" % (i + 1))] = \
                    q_prev[i] + (target[i] - q_prev[i]) * frac
            mujoco.mj_step(model, data)
            paper_force, _ = _contact_forces(bundle)
            if paper_force > 0.0:
                n_contact_steps += 1
                peak = max(peak, paper_force)
                if writing:
                    steady_samples.append(paper_force)
            pos, rot = _pen_in_flange(bundle)
            drift = float((((pos - ref_pos) ** 2).sum()) ** 0.5)
            slip_mm = max(slip_mm, drift * 1000.0)
            trace = float(rot[0][0] + rot[1][1] + rot[2][2])
            cos_angle = max(-1.0, min(1.0, (trace - 1.0) / 2.0))
            slip_rot_deg = max(slip_rot_deg, math.degrees(math.acos(cos_angle)))
            tip_path.append(_pen_tip(bundle))
        q_prev = target
        if step_index == 0 and step.get("kind") not in n_write_kinds:
            warnings.append("第一笔不是书写段，纸面高度可能对不上")

    # 轨迹点太多，抽稀到 400 点以内（够画一条线，又不会把返回撑爆）
    stride = max(1, len(tip_path) // 400)
    tip_path_mm = [[round(1000.0 * c, 3) for c in p] for p in tip_path[::stride]]

    if n_contact_steps == 0:
        warnings.append("整笔没有一次笔-纸接触：纸放低了或笔没夹住（三个数都不作数）")
    if slip_mm > SLIP_WARN_MM:
        warnings.append("夹持滑移 %.2f mm 超过 %.1f mm：这一笔夹得不牢，"
                        "接触力数字只能当量级看" % (slip_mm, SLIP_WARN_MM))
    if slip_rot_deg > 20.0:
        warnings.append("笔杆绕自身轴转了 %.1f°（不影响笔尖位置，说明指垫夹得偏滑）"
                        % slip_rot_deg)
    if geo["sag_deg"] > 1.0:
        warnings.append("起点伺服下沉 %.2f°，纸面高度按下沉后的位姿算的" % geo["sag_deg"])

    steady = sorted(steady_samples)
    steady_force = (steady[len(steady) // 2] if steady else 0.0)
    return {
        "ok": True,
        "peak_contact_n": round(peak, 4),
        "steady_force_n": round(steady_force, 4),
        "slip_mm": round(slip_mm, 4),
        "n_contact_steps": int(n_contact_steps),
        "tip_path_mm": tip_path_mm,
        "warnings": warnings,
        "error": "",
        # ---- 附赠
        "slip_rot_deg": round(slip_rot_deg, 3),
        "grip_force_n": round(grip_hold, 3),
        "grip_peak_n": round(grip_peak, 3),
        "z_paper_mm": round(1000.0 * geo["z_paper_m"], 3),
        "pen_tip_from_flange_mm": round(pen_tip_from_flange_mm, 2),
        "n_waypoints": len(steps),
        "n_sim_steps": STEPS_CLOSE + STEPS_HOLD + len(steps) * STEPS_PER_WAYPOINT,
        "stroke_length_mm": plan.get("report", {}).get("length_mm", 0.0),
        "grip_gap_open_mm": round(1000.0 * geo["gap_open_m"], 3),
    }


# ---------------------------------------------------------------- 握持测试
def grip_test(pull_max_n: float = 12.0, n_pull_steps: int = 2400) -> Dict[str, Any]:
    """夹爪**握住笔杆（圆柱）**的握持测试：合爪 → 保持 → 逐渐向下拉。

    回放一笔回答的是"写字时夹不夹得住"；这条回答的是更基础的
    "夹爪夹住一根竖直圆柱，到底握得多牢"：

    1. 臂摆到默认笔画起点（和回放同一位姿，笔竖直朝下）；
    2. 夹爪合拢夹住笔杆（与 ``replay_stroke`` 同一套两段式合拢）；
    3. 保持一段，量夹持力和保持期滑移；
    4. 对笔杆逐渐施加**沿笔轴向下的拉力**（模拟笔的重力/拖拽负载），
       从 0 线性加到 ``pull_max_n``，看拉到多少牛笔相对法兰的滑移
       越过告警线（``SLIP_WARN_MM``）——那就是"握不住了"的临界。

    拉力通过 ``xfrc_applied`` 加在笔杆刚体上（世界系 -z）。臂的伺服会一起
    抗拉，但滑移量的是**笔相对法兰**的位姿漂移，臂的整体下沉会抵消掉，
    剩下的就是夹持打滑本身。

    :param pull_max_n: 拉力上限（N）。2F85 标称夹持约 35 N、指面夹持力
        实测 14.6 N（未标定），12 N 的拉链已经够分辨"夹得住/夹不住"。
    :param n_pull_steps: 加力分多少步。2400 步 × 1 ms = 2.4 s 的慢拉，
        不是冲击。

    返回 dict::

        {"ok", "grip_force_n", "grip_peak_n", "slip_hold_mm",
         "pull_max_n", "max_held_pull_n", "slip_at_pull_n", "warnings", ...}
        ``slip_at_pull_n`` 为 None = 拉满 ``pull_max_n`` 也没滑过告警线。
    """
    empty: Dict[str, Any] = {
        "ok": False, "grip_force_n": 0.0, "grip_peak_n": 0.0,
        "slip_hold_mm": 0.0, "pull_max_n": 0.0, "max_held_pull_n": 0.0,
        "slip_at_pull_n": None, "warnings": [], "error": "",
        "grip_gap_open_mm": 0.0, "n_sim_steps": 0,
    }
    if not AVAILABLE:
        empty["error"] = "没有 mujoco，物理仿真不可用（见模块顶部安装指引）"
        empty["warnings"] = [empty["error"]]
        return empty

    from . import trace2d                 # 懒 import：没 mujoco 时连它也碰不到

    warnings: List[str] = [
        "占位：2F85 指 primitive、摩擦与伺服 kp 全部未标定（见模块顶部常数表）",
        "手是 2F85 两指夹爪占位，不是 LG-603 五指手——握持结论的分量受此限制",
    ]

    config = replace(trace2d.DEFAULT, workarea_quad=False)
    plan = trace2d.trace_strokes_to_joints(
        [[list(map(float, p)) for p in DEFAULT_STROKE_UV]], cfg=config)
    if not plan.get("ok"):
        empty["error"] = "trace2d 规划失败：%s" % plan.get("error", "未知")
        empty["warnings"] = warnings + [empty["error"]]
        return empty

    bundle = _load_model(plan["steps"][0]["joints"])
    model, data = bundle["model"], bundle["data"]
    geo = bundle["geometry"]
    pen_bid = bundle["ids"]["pen_body"]

    # ---- 1) 合爪夹住笔杆（与 replay_stroke 相同的两段式）
    grip_peak = 0.0
    for k in range(STEPS_CLOSE):
        frac = (k + 1) / float(STEPS_CLOSE)
        _set_gripper_ctrl(model, data, geo["angle_open_rad"]
                          + (GRIP_CLOSE_RAD - geo["angle_open_rad"]) * frac)
        mujoco.mj_step(model, data)
        grip_peak = max(grip_peak, _contact_forces(bundle)[1])
    for _ in range(STEPS_HOLD):
        mujoco.mj_step(model, data)
    grip_hold = _contact_forces(bundle)[1]
    if grip_hold <= 1e-9:
        warnings.append("合爪后没有碰到笔杆：笔一开始就不在指垫之间，后面全不作数")

    ref_pos, _ = _pen_in_flange(bundle)
    hold_slip = 0.0
    for _ in range(STEPS_HOLD):
        mujoco.mj_step(model, data)
        pos, _ = _pen_in_flange(bundle)
        hold_slip = max(hold_slip, float((((pos - ref_pos) ** 2).sum()) ** 0.5) * 1000.0)
    ref_pos, _ = _pen_in_flange(bundle)   # 拉力段的参考以保持期末为准

    # ---- 2) 慢加拉力，找打滑临界
    per_step = float(pull_max_n) / max(1, int(n_pull_steps))
    max_held = 0.0
    slip_at: Optional[float] = None
    final_slip = 0.0
    for k in range(int(n_pull_steps)):
        data.xfrc_applied[pen_bid, :] = 0.0
        data.xfrc_applied[pen_bid, 2] = -per_step * (k + 1)   # 世界系 -z，沿笔轴向下
        mujoco.mj_step(model, data)
        pos, _ = _pen_in_flange(bundle)
        drift = float((((pos - ref_pos) ** 2).sum()) ** 0.5) * 1000.0
        final_slip = max(final_slip, drift)
        if slip_at is None:
            if drift > SLIP_WARN_MM:
                slip_at = per_step * (k + 1)
            else:
                max_held = per_step * (k + 1)
    data.xfrc_applied[pen_bid, :] = 0.0    # 收尾：把外力清掉，别污染下一次建模

    if slip_at is None:
        warnings.append("拉满 %.1f N 也没滑过 %.1f mm：这条链路里夹持不是短板"
                        % (float(pull_max_n), SLIP_WARN_MM))
    if hold_slip > SLIP_WARN_MM:
        warnings.append("保持期滑移 %.2f mm 就超了告警线：还没加拉力笔就在往外爬"
                        % hold_slip)

    return {
        "ok": True,
        "grip_force_n": round(grip_hold, 3),
        "grip_peak_n": round(grip_peak, 3),
        "slip_hold_mm": round(hold_slip, 3),
        "pull_max_n": round(float(pull_max_n), 3),
        "max_held_pull_n": round(max_held, 3),
        "slip_at_pull_n": (None if slip_at is None else round(slip_at, 3)),
        "slip_final_mm": round(final_slip, 3),
        "warnings": warnings,
        "error": "",
        "grip_gap_open_mm": round(1000.0 * geo["gap_open_m"], 3),
        "n_sim_steps": STEPS_CLOSE + 2 * STEPS_HOLD + int(n_pull_steps),
    }


# ---------------------------------------------------------------- CLI
INSTALL_HINT = (
    "装物理引擎：uv python install 3.12 → uv venv → "
    "uv pip install numpy opencv-python-headless mujoco"
)


def main(argv: Optional[Sequence[str]] = None) -> int:
    """`python -m handlink.physsim stroke`：跑一笔，打印三个数。

    没有 mujoco 时**只打印一行安装指引**、退出码 2——降级路径不能抛栈。
    """
    import json

    args = list(sys.argv[1:] if argv is None else argv)
    command = args[0] if args else "stroke"
    if command in ("-h", "--help", "help"):
        print(__doc__.split("\n")[0])
        print("用法: python -m handlink.physsim stroke [--brush] [--json]")
        print("      python -m handlink.physsim grip [--json]")
        print("  stroke   回放一笔，量峰值接触力/稳态拖笔力/滑移")
        print("  --brush  开毛笔笔法（起笔藏锋预段 + 顿笔 z 深按 + 收笔回锋）")
        print("  grip     握持测试：夹爪夹住笔杆（圆柱），合爪→保持→慢加拉力找打滑临界")
        return 0
    if command not in ("stroke", "grip"):
        print("不认识的子命令 %r；只支持 stroke / grip" % command, file=sys.stderr)
        return 2

    if not AVAILABLE:
        print(INSTALL_HINT)
        return 2

    if command == "grip":
        result = grip_test()
        if not result.get("ok"):
            print("握持测试失败：%s" % result.get("error", "未知"), file=sys.stderr)
            for note in result.get("warnings") or []:
                print("  · %s" % note, file=sys.stderr)
            return 1
        if "--json" in args:
            print(json.dumps(result, ensure_ascii=False, indent=1))
            return 0
        print("握持测试：合爪夹住笔杆（圆柱），仿真 %d 步" % result["n_sim_steps"])
        print("夹持力 %.2f N（合拢峰值 %.2f N），保持期滑移 %.2f mm"
              % (result["grip_force_n"], result["grip_peak_n"], result["slip_hold_mm"]))
        if result["slip_at_pull_n"] is None:
            print("慢拉：拉满 %.1f N 没滑过 %.1f mm 告警线（最大无滑拉力 %.1f N）"
                  % (result["pull_max_n"], SLIP_WARN_MM, result["max_held_pull_n"]))
        else:
            print("慢拉：拉到 %.2f N 笔开始滑（告警线 %.1f mm，此前最大无滑拉力 %.2f N）"
                  % (result["slip_at_pull_n"], SLIP_WARN_MM, result["max_held_pull_n"]))
        for note in result.get("warnings") or []:
            print("  · %s" % note)
        return 0

    cfg = None
    if "--brush" in args:
        from dataclasses import replace as _replace
        from . import trace2d as _trace2d

        cfg = _replace(_trace2d.DEFAULT, brush_enabled=True)
    result = replay_stroke(cfg=cfg)
    if not result.get("ok"):
        print("回放失败：%s" % result.get("error", "未知"), file=sys.stderr)
        for note in result.get("warnings") or []:
            print("  · %s" % note, file=sys.stderr)
        return 1

    if "--json" in args:
        print(json.dumps(result, ensure_ascii=False, indent=1))
        return 0

    print("回放：%s，%.0f mm 的线，%d 个航点，仿真 %d 步"
          % ("毛笔笔法开" if cfg is not None else "无笔法（基准）",
             result["stroke_length_mm"], result["n_waypoints"], result["n_sim_steps"]))
    print("峰值接触力 / 稳态拖笔力 / 滑移: %.2f N / %.2f N / %.2f mm"
          % (result["peak_contact_n"], result["steady_force_n"], result["slip_mm"]))
    print("（笔尖到法兰 %.1f mm，纸面 z=%.1f mm，夹持力 %.1f N，笔杆转 %.1f°）"
          % (result["pen_tip_from_flange_mm"], result["z_paper_mm"],
             result["grip_force_n"], result["slip_rot_deg"]))
    for note in result.get("warnings") or []:
        print("  · %s" % note)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
