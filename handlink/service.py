"""本地 HTTP 服务：把机械手变成一组可调用的 JSON 接口。

设计目标是让「我」（或任何脚本、Notebook、MCP 客户端）不用关心底下是仿真还是
真机，只用 HTTP 就能看状态、下发姿态、跑动作、录制与分析。

默认只监听 127.0.0.1，不对外暴露。
"""
from __future__ import annotations

import argparse
import copy
import dataclasses
import hashlib
import hmac
import json
import math
import os
import re
import shutil
import tempfile
import threading
import time
import uuid
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from . import ai as ai_mod
from . import arm as arm_mod
from . import arm_actions
from . import arm_feed
from . import arm_poses
from . import arm_record
from . import armview
from . import audio as audio_mod
from . import boxcv
from . import bus as bus_mod
from . import camera as cam_mod
from . import camui
from . import cable as cable_mod
from . import cell as cell_mod
from . import cubecv
from . import cubeui
from . import experiment
from .config_scope import config_scope
from . import glove as glove_mod
from . import kin
from . import poses as poses_mod
from . import recorder as rec_mod
from . import scene as scene_mod
from . import simview
from . import hanzi, pengrip, skills, spec, store, tablescan, teach as teach_mod, trace2d, webui

# 物理仿真（Tier 2）：handlink/physsim.py 是**可选**模块——没有 arm64 Python +
# mujoco 时它自己会把 AVAILABLE 置 False；「模块文件都还不存在」也一起兜住，
# service 在任何 Python 下都能正常 import。测试靠 monkeypatch 这里引用的
# ``physsim_mod`` 来模拟「没装 / 装了」两种环境，所以别在函数里 from-import 布尔值。
try:
    from . import physsim as physsim_mod
except Exception:                      # pragma: no cover - 取决于环境
    physsim_mod = None

#: 物理仿真缺依赖时给用户的一行安装指引（与 physsim CLI 的 INSTALL_HINT 同一句，
#: 模块在时优先用它自己的，保证两处文案不会各说各的）
PHYSSIM_INSTALL_HINT = (
    "装物理引擎：uv python install 3.12 → uv venv → "
    "uv pip install numpy opencv-python-headless mujoco"
)


class _SimDirectory:
    """Private random directory; on Windows inherit the per-user temp ACL."""

    def __init__(self, prefix: str) -> None:
        self.path = Path(tempfile.gettempdir()) / (prefix + uuid.uuid4().hex)
        # Python 3.13's special Windows 0700 ACL can exclude restricted tokens.
        self.path.mkdir(mode=0o777 if os.name == "nt" else 0o700)
        self.name = str(self.path)

    def __enter__(self) -> str:
        return self.name

    def __exit__(self, *_exc: object) -> None:
        self.cleanup()

    def cleanup(self) -> None:
        shutil.rmtree(self.path)


def physsim_install_hint() -> str:
    """缺 mujoco 时那一行指引：physsim 模块自带的优先，没有就用本文件的兜底。"""
    return str(getattr(physsim_mod, "INSTALL_HINT", "") or PHYSSIM_INSTALL_HINT)


# 网页 / JSON 接口的默认端口。新版统一用 8766（旧版是 8765），
# 两个端口可以同时各起一个服务，互不抢占。
DEFAULT_PORT = 8766


@dataclasses.dataclass
class _TraceJob:
    id: str
    feed: Any
    endpoint: Tuple[Optional[str], int]
    cancelled: threading.Event = dataclasses.field(default_factory=threading.Event)


class App:
    """服务状态与业务动作。"""

    def __init__(self, hand_bus: bus_mod.HandBus, root: Optional[Path] = None,
                 points_dir: Optional[Path] = None, workdir: Optional[Path] = None,
                 physics_sim: bool = False, sim_only: bool = False) -> None:
        if sim_only and type(hand_bus) is not bus_mod.SimBus:
            raise ValueError("独立拟真实例只接受模拟手")
        self.sim_only = sim_only
        self._sim_guard = threading.RLock()
        self._sim_child: Optional[App] = None
        self._sim_tmp: Optional[_SimDirectory] = None
        self._sim_epoch: Optional[str] = None
        self._sim_active = 0
        self.bus = hand_bus
        #: --sim-physics：允许 /arm/trace 的 sim=physics（只做物理回放，不下发真机）
        self.physics_sim = bool(physics_sim)
        self.dirs = store.dirs(root)
        self.dirs.points = Path(points_dir) if points_dir else self.dirs.points
        self.workdir = Path(workdir) if workdir else Path.cwd()
        self.lock = threading.RLock()
        self.camera = cam_mod.Camera()
        # 拟真不访问实体识别器；它的 HTTP 白名单也不开放采集接口。
        self.cube = None if sim_only else cubecv.shared()
        # 相机实时环境：桌面平面标定 + 物体表（见 scene.py）。后台线程懒启动，
        # 只有真的开过相机/读过 /scene/state 才跑，测试里不会凭空起线程。
        self.scene = scene_mod.Scene()
        # 整桌扫描：一个摄像头把桌上所有东西分割出来（见 tablescan.py）。
        # 背景图/开关存在 config/scan.json，服务重启不会自己开始扫。
        self.scan = tablescan.TableScan(self.scene)
        self.scene_hub: Optional[scene_mod.VisionHub] = None
        self.audio = audio_mod.MicRecorder()
        self.audio_dir = self.dirs.root / "recordings"
        self.sampler: Optional[rec_mod.Sampler] = None
        self.player_thread: Optional[threading.Thread] = None
        self.stop_event = threading.Event()
        self._hand_generation = 0
        self.last_reason = ""
        self.last_action_error = ""
        self.started_at = time.time()
        # 协作臂：真机走 30004 反馈，没接就退回仿真关节
        self.arm_ip: Optional[str] = None
        self.arm_port: int = arm_feed.FEEDBACK_PORT
        self.arm_feed: Optional[arm_feed.Feed] = None
        #: --sim-arm：进程内虚拟 Nova 5（armsim.py），跑真 29999/30004 协议
        self.arm_sim: Optional[Any] = None
        self.arm_error = ""
        # 拟真环境**常驻**（2026-12-11）：一个常驻 VirtualDobot，懒启动、
        # 起一次在整个服务生命周期里都活着。它平时不碰主臂通路；进「拟真页」
        # 才把它接到主臂通路上调试，退出时主臂通路还给真机。
        self.resident_sim: Optional[Any] = None
        #: 进拟真前连过的真机 IP：退出拟真时自动接回这个
        self.real_arm_ip: Optional[str] = None
        self.arm_sim_joints: List[float] = [0.0] * 6
        # 使能/下使能要开 29999 的短连接，串行化，避免两个请求同时抢控制权
        self._arm_lock = threading.Lock()
        # 手势/笔尖/工作区：这三个是**标定**出来的，不是配出来的（见 pengrip.py、teach.py）
        self._teach: Dict[str, Any] = teach_mod.empty_session_two()
        self._sim_corner_target: Optional[Tuple[Any, str, List[float]]] = None
        self._arm_dragging = False
        # 手腕走线防缠：J4/J6 的累计扭转和等效角选择（见 cable.py）
        self.cable = cable_mod.TwistGuard()
        # 示教时存下来的绝对姿态（见 arm_poses.py），和防缠/组动作都无关
        self.arm_poses = arm_poses.PoseStore()
        # 录制的组动作（见 arm_record.py）：一串绝对关节角 + 停顿，能回放
        self.arm_record = arm_record.ActionStore()
        # 正在录的那一条：有状态，所以放服务上
        self.draft = arm_record.Recorder()
        # 数据录制（JSONL，见 recorder.py）；和上面的草稿不是一回事，别共用一个名字。
        self.data_rec: Optional[rec_mod.Recorder] = None
        # 数据手套（MotionVenus，UDP）直接收在服务里：见 glove.py。
        # 这里只建对象不占端口，真开监听要 /glove/start（插件加载后会自动开）。
        self.glove = glove_mod.GloveReceiver(apply=self.apply_glove)
        # 手到底连上没有：看 CAN 帧最近还在不在涨（见 hand_status / attach_hand）
        self._hand_frames: Optional[int] = None
        # 停止标记：/arm/stop 置位，分段落的下发在每段之间检查，避免「停了一段
        # 又自己接着走下一段」。
        self._arm_stop = threading.Event()
        self._dispatch_lock = threading.RLock()
        self._trace_job: Optional[_TraceJob] = None
        self._trace_signing_key = os.urandom(32)
        self._stopping_arm = False
        self._device_request_active = False
        self._device_job: Optional[_TraceJob] = None
        self._request_motion = threading.local()
        self._hand_seen_at: Optional[float] = None
        self.experiment = experiment.Recorder(self.workdir / experiment.ROOT,
                                              self._experiment_config, self._experiment_devices)

    def _experiment_config(self):
        result = dict(sim_only=self.sim_only, arm_ip=self.arm_ip, arm_attached=self.arm_feed is not None,
                      arm_sim=self.arm_sim is not None, hand=self.bus.name, teaching=copy.deepcopy(self._teach))
        for key, load in [('trace', trace2d.config_from_env), ('area', teach_mod.load), ('grip', pengrip.load)]:
            try:
                result[key] = dataclasses.asdict(load())
            except Exception as exc:
                result[key] = {'error': str(exc)}
        return result

    def _experiment_devices(self):
        # Only cached observations. No device opening, additional connection or camera frames.
        feed = self.arm_feed
        return dict(hand=self.bus.snapshot(), glove=self.glove.state() if self.glove.running else None,
                    camera_running=self.camera.running, arm_age_s=feed.age() if feed else None,
                    arm_bad_frames=feed.bad_frames if feed else None,
                    arm_ip=self.arm_ip, arm_sim=self.arm_sim is not None)

    # -- 指令 -------------------------------------------------------------
    def apply(self, pose: spec.Pose, reason: str = "",
              held: Optional[list] = None,
              only: Optional[list] = None) -> Dict[str, Any]:
        """``only`` 给了就只往总线写这几路（其余保持原位）。

        安全检查仍然按完整姿态算；写的时候只写动过的那几路，是为了让拖单根
        手指只花一帧的时间（6 路各 10 ms 的 sleep 会拖到 60 ms，手就"跟不上"）。
        """
        current = self.bus.pose()
        issues = spec.check(pose, reference=current)
        if spec.has_errors(issues):
            return {"ok": False, "error": "安全检查未通过", "issues": issues}
        with self.lock:
            if self.stop_event.is_set():
                return {"ok": False, "error": "手部动作已停止，请先明确恢复控制"}
            subset = {mid: pose[mid] for mid in only if mid in pose} if only else pose
            self.experiment.event('hand.command', pose=subset, reason=reason, bus=self.bus.name)
            result = self.bus.apply(subset, reason=reason)
            self.experiment.event('hand.result', result=result)
            self.last_reason = reason
            if self.data_rec and self.data_rec.open:
                self.data_rec.cmd(pose, reason)
        return {"ok": True, "issues": issues, "held": held or [], **result}

    def apply_point(self, name: str, reason: Optional[str] = None) -> Dict[str, Any]:
        path = store.resolve_point(name, self.dirs.points)
        pose = store.load_point(path)
        return self.apply(pose, reason=reason or f"point:{name}")

    def _start_hand_player(self, run, name: str, generation: int) -> Optional[Dict[str, Any]]:
        with self.lock:
            if self.stop_event.is_set() or generation != self._hand_generation:
                return {"ok": False, "error": "手部任务已取消，请重新选择动作"}
            if self.player_thread and self.player_thread.is_alive():
                return {"ok": False, "error": "已有动作在播放，先停止手部动作"}
            self.player_thread = threading.Thread(target=self.experiment.bind_worker(run), name=name, daemon=True)
            self.player_thread.start()
        return None

    def play_track(self, name: str, scale: float = 1.0, dry_run: bool = False) -> Dict[str, Any]:
        generation = self._hand_generation
        path = self.dirs.tracks / f"{name}.txt"
        if not path.is_file():
            return {"ok": False, "error": f"动作不存在: {path}"}
        track = store.load_track(path)
        player = bus_mod.Player(self.bus, self.dirs.points)
        if dry_run:
            return {"ok": True, "dry_run": True, "track": track.as_dict(),
                    "timeline": player.preview(track), "duration_ms": track.duration_ms}
        app = self
        class GuardedTrackBus:
            def apply(self, pose: spec.Pose, reason: str = "") -> Dict[str, Any]:
                result = app.apply(pose, reason=reason)
                if not result.get("ok"):
                    raise RuntimeError(result.get("error") or "手部动作被拒绝")
                return result
        player = bus_mod.Player(GuardedTrackBus(), self.dirs.points)
        if self.player_thread and self.player_thread.is_alive():
            return {"ok": False, "error": "已有动作在播放，先 /stop"}
        if self.stop_event.is_set():
            return {"ok": False, "error": "手部动作已停止，请先明确恢复控制"}
        if self.data_rec and self.data_rec.open:
            self.data_rec.event("track_start", name=name, scale=scale)

        def run() -> None:
            try:
                result = player.play(track, speed_scale=scale, stop_event=self.stop_event,
                                     on_step=lambda s: self.data_rec and self.data_rec.open
                                     and self.data_rec.event("track_step", **s))
                if self.data_rec and self.data_rec.open:
                    self.data_rec.event("track_done", name=name, **result)
            except RuntimeError as exc:
                self.last_action_error = str(exc)

        denied = self._start_hand_player(run, "track-player", generation)
        if denied:
            return denied
        return {"ok": True, "started": True, "track": track.as_dict(),
                "duration_ms": track.duration_ms}

    def stop(self) -> Dict[str, Any]:
        with self.lock:
            self._hand_generation += 1
            self.stop_event.set()
            self.experiment.event('hand.stop', bus=self.bus.name)
            self.bus.stop()
        return {"ok": True, "stop_requested": True, "stopped_confirmed": False}

    def guarded_hand(self) -> Any:
        """Expose the bus to multi-step hand helpers without bypassing stop."""
        app = self
        with self.lock:
            generation, hand = self._hand_generation, self.bus

        class GuardedHand:
            def state(self) -> Any:
                return hand.state()

            def apply(self, pose: spec.Pose, reason: str = "") -> Any:
                with app.lock:
                    if app.stop_event.is_set() or generation != app._hand_generation or app.bus is not hand:
                        raise RuntimeError("手部任务已停止或设备已改变")
                    app.experiment.event('hand.command', pose=pose, reason=reason, bus=hand.name)
                    result = hand.apply(pose, reason=reason)
                    app.experiment.event('hand.result', result=result)
                    return result

        return GuardedHand()

    def resume_hand(self) -> Dict[str, Any]:
        with self.lock:
            if self.player_thread and self.player_thread.is_alive():
                return {"ok": False, "error": "旧动作仍在退出，请稍后重试"}
            self.stop_event.clear()
        return {"ok": True, "note": "已恢复手部控制，请重新选择动作"}

    # -- 数据手套 ---------------------------------------------------------
    def apply_glove(self, motors: Dict[int, float], speed: float, torque: float) -> Dict[str, Any]:
        """手套线程每帧调一次：六指角度 → Pose → 和 /pose 走同一条安全检查。"""
        pose: spec.Pose = {
            int(mid): spec.Joint(float(angle), float(speed), float(torque))
            for mid, angle in motors.items()
        }
        return self.apply(pose, reason="glove")

    # -- 预设动作组 -------------------------------------------------------
    def action_list(self) -> Dict[str, Any]:
        return {"ok": True, "actions": poses_mod.catalogue()}

    def _settle_seconds(self, pose: spec.Pose) -> float:
        """按角度差估一个等待时间：实测 speed=200 约 55°/s。"""
        current = self.bus.pose()
        delta = max((abs(j.angle - current[mid].angle) for mid, j in pose.items()), default=0.0)
        return min(4.0, delta / 50.0 + 0.35)

    def run_action(self, name: str) -> Dict[str, Any]:
        generation = self._hand_generation
        meta = poses_mod.ACTIONS.get(name)
        if meta is None:
            return {"ok": False, "error": f"没有这个动作组: {name}"}
        if self.player_thread and self.player_thread.is_alive():
            return {"ok": False, "error": "已有动作在播放，先 /stop"}
        if self.stop_event.is_set():
            return {"ok": False, "error": "手部动作已停止，请先明确恢复控制"}
        self.last_action_error = ""

        def run() -> None:
            try:
                for pose_name in meta["poses"]:
                    if self.stop_event.is_set():
                        break
                    pose = poses_mod.pose_of(pose_name)
                    wait = self._settle_seconds(pose)
                    result = self.apply(pose, reason=f"action:{name}/{pose_name}")
                    if not result.get("ok"):
                        self.last_action_error = str(result.get("error") or "未知错误")
                        break
                    if self.data_rec and self.data_rec.open:
                        self.data_rec.event("action_step", name=name,
                                            pose=pose_name, ok=result.get("ok"))
                    if self.stop_event.wait(wait):
                        break
                    # 真到位再走下一段：拇指1 没停稳就合五指会互相顶住
                    poses_mod.wait_pose(self.bus, pose, timeout=max(0.5, wait),
                                        stop=self.stop_event)
                    if self.stop_event.wait(float(meta.get("hold", 0.0))):
                        break
            finally:
                pass

        denied = self._start_hand_player(run, "action", generation)
        if denied:
            return denied
        return {"ok": True, "started": True, "action": name,
                "label": meta["label"], "poses": meta["poses"]}

    # -- AI 控制 ----------------------------------------------------------
    def ai_plan(self, text: str, prefer_llm: bool = False) -> ai_mod.Plan:
        return ai_mod.make_plan(text, prefer_llm=prefer_llm)

    def ai_run(self, text: str, dry_run: bool = False, prefer_llm: bool = False,
               speed_scale: float = 1.0) -> Dict[str, Any]:
        generation = self._hand_generation
        plan = self.ai_plan(text, prefer_llm=prefer_llm)
        base = {"plan": plan.as_dict(), "explain": ai_mod.explain(plan)}
        if dry_run:
            return {"ok": True, "dry_run": True, **base}
        if self.player_thread and self.player_thread.is_alive():
            return {"ok": False, "error": "已有动作在播放，先 /stop", **base}
        with self.lock:
            if self.stop_event.is_set() or generation != self._hand_generation:
                return {"ok": False, "error": "规划期间手部控制已停止，请重新规划", **base}
        def apply_current(pose: spec.Pose, reason: str = "") -> Dict[str, Any]:
            with self.lock:
                if generation != self._hand_generation:
                    return {"ok": False, "error": "旧手部任务已取消"}
                return self.apply(pose, reason=reason)

        executor = ai_mod.Executor(apply_current, stop_event=self.stop_event)
        result = executor.run(plan, speed_scale=speed_scale)
        if self.data_rec and self.data_rec.open:
            self.data_rec.event("ai", text=text, ok=result.get("ok"), steps=len(plan.steps))
        return {**base, **result}

    # -- 录制 -------------------------------------------------------------
    def start_recording(self, path: Optional[str] = None, hz: float = 20.0) -> Dict[str, Any]:
        if self.data_rec and self.data_rec.open:
            return {"ok": False, "error": "已经在录制", "path": str(self.data_rec.path)}
        out = Path(path) if path else (Path("recordings") / time.strftime("%Y%m%d-%H%M%S.jsonl"))
        if not out.is_absolute():
            out = (self.workdir if path else self.dirs.root) / out
        self.data_rec = rec_mod.Recorder(out, meta={"bus": self.bus.name, "host": "handlink"})
        self.sampler = rec_mod.Sampler(self.bus, self.data_rec, hz=hz).start()
        return {"ok": True, "path": str(out), "hz": hz}

    def stop_recording(self) -> Dict[str, Any]:
        if not (self.data_rec and self.data_rec.open):
            return {"ok": False, "error": "当前没有录制"}
        path = self.data_rec.path
        if self.sampler:
            self.sampler.stop()
            self.sampler = None
        self.data_rec.close()
        self.data_rec = None
        return {"ok": True, "path": str(path), "stats": rec_mod.analyze(path)}

    def recording_stats(self) -> Dict[str, Any]:
        if not (self.data_rec and self.data_rec.open):
            return {"ok": False, "error": "当前没有录制"}
        return {"ok": True, "path": str(self.data_rec.path), "stats": rec_mod.analyze(self.data_rec.path)}

    # -- 麦克风 -----------------------------------------------------------
    def audio_devices(self) -> Dict[str, Any]:
        return {"ok": True, "windows": audio_mod.IS_WINDOWS,
                "devices": [d.as_dict() for d in audio_mod.list_inputs()]}

    def audio_start(self, data: Dict[str, Any]) -> Dict[str, Any]:
        raw = data.get("path")
        out = Path(raw) if raw else (self.audio_dir / time.strftime("audio-%Y%m%d-%H%M%S.wav"))
        if not out.is_absolute():
            out = (self.workdir if raw else self.audio_dir) / out
        try:
            return self.audio.start(
                index=int(data.get("index", 0)),
                rate=int(data.get("rate", audio_mod.DEFAULT_RATE)),
                channels=int(data.get("channels", audio_mod.DEFAULT_CHANNELS)),
                out=out,
                max_seconds=float(data.get("seconds", 30)),
            )
        except (RuntimeError, OSError) as exc:
            return {"ok": False, "error": str(exc)}

    def audio_test(self, data: Dict[str, Any]) -> Dict[str, Any]:
        raw = data.get("path")
        out = Path(raw) if raw else (self.audio_dir / time.strftime("audio-test-%Y%m%d-%H%M%S.wav"))
        if not out.is_absolute():
            out = (self.workdir if raw else self.audio_dir) / out
        try:
            return self.audio.test(index=int(data.get("index", 0)),
                                   seconds=float(data.get("seconds", 2)), out=out)
        except (RuntimeError, OSError) as exc:
            return {"ok": False, "error": str(exc)}

    # -- 信息 -------------------------------------------------------------
    def health(self) -> Dict[str, Any]:
        cam = self.camera.state()
        mic = self.audio.state()
        return {
            "ok": True,
            "bus": self.bus.name,
            "uptime_s": round(time.time() - self.started_at, 1),
            "motors": len(spec.MOTORS),
            "root": str(self.dirs.root),
            "recording": bool(self.data_rec and self.data_rec.open),
            "playing": bool(self.player_thread and self.player_thread.is_alive()),
            "camera": {"running": cam["running"], "fps": cam["fps"],
                       "size": [cam["width"], cam["height"]],
                       "recognition": cam["recognizer"]["enabled"]},
            "audio": {"running": mic["running"], "device": mic["device"],
                      "seconds": mic["seconds"]},
            "hand": self.hand_status(),
            "glove": self.glove.summary(),
        }

    # -- 手（连接 / 确认是否连上） ------------------------------------------
    def hand_status(self) -> Dict[str, Any]:
        """手到底连上没有：真手看 CAN 帧，仿真就明确说「没接」。

        判断依据不是「适配器打开过」，而是**最近 3 秒内还收到过帧**：线松了、
        手断电了，帧就停了，这里立刻变成未连接。
        """
        now = time.time()
        status: Dict[str, Any] = {"bus": self.bus.name, "connected": False}
        try:
            snap = self.bus.snapshot()
        except Exception as exc:                       # noqa: BLE001
            status["error"] = str(exc)
            status["detail"] = f"读总线失败：{exc}"
            return {"ok": False, **status}

        status["motors"] = len(snap.get("motors") or {})
        if self.bus.name != "can":
            status["detail"] = "仿真总线：还没有接真手"
            return {"ok": True, **status}

        frames = int(snap.get("frames") or 0)
        hand_id = snap.get("hand_id")
        calibrated = bool(snap.get("calibrated"))
        if frames > (self._hand_frames or 0):
            self._hand_frames = frames
            self._hand_seen_at = now
        silent = now - (self._hand_seen_at or now)
        status.update({
            "hand_id": hand_id,
            "frames": frames,
            "calibrated": calibrated,
            "silent_s": round(silent, 2),
            "connected": bool(frames) and silent < 3.0,
        })
        who = f"CAN 0x{hand_id:02X}" if hand_id else "CAN（没认出 ID）"
        if status["connected"]:
            status["detail"] = (f"{who} · {frames} 帧 · 校准"
                                f"{'正常' if calibrated else '未完成'}")
        else:
            status["detail"] = f"{who} · 最近 {silent:.1f}s 没收到帧（线松了或手断电）"
        return {"ok": True, **status}

    def attach_hand(self, bus_name: str = "can", dll: Optional[str] = None,
                    hand_id: Optional[int] = None) -> Dict[str, Any]:
        """运行时连手：仿真换成真手，或者掉线后重连。

        同一时刻只有一个进程能打开 CAN 适配器，所以顺序必须是「先关旧的、再开新的」。
        新总线起不来就退回仿真——一次连接失败不能把整个服务弄死。
        """
        if self.player_thread is not None and self.player_thread.is_alive():
            self.stop_event.set()
            self.player_thread.join(timeout=2.0)
        with self.lock:
            try:
                self.bus.close()
            except Exception:                          # noqa: BLE001
                pass
            self._hand_frames = None
            self._hand_seen_at = None
            if bus_name != "can":
                self.bus = bus_mod.open_sim()
                return {"ok": True, "bus": "sim", "connected": False,
                        "detail": "已切回仿真总线"}

            from .canbus import DEFAULT_DLL, CanBus

            try:
                new_bus = CanBus(dll=dll or DEFAULT_DLL, hand_id=hand_id)
                new_bus.open()
                snap = new_bus.snapshot()
                frames = int(snap.get("frames") or 0)
                if frames <= 0:
                    raise RuntimeError("CAN 适配器打开了，但一帧都没收到（手通电了吗？线插好了吗？）")
                self.bus = new_bus
                self._hand_frames = frames
                self._hand_seen_at = time.time()
            except Exception as exc:                   # noqa: BLE001
                self.bus = bus_mod.open_sim()
                self._hand_frames = None
                self._hand_seen_at = None
                return {"ok": False, "bus": "sim", "connected": False,
                        "error": str(exc),
                        "detail": f"连不上真手：{exc}（已退回仿真）"}
        status = self.hand_status()
        status["detail"] = "已连上真手 · " + str(status.get("detail", ""))
        return status

    # -- 臂（三维视图的数据源） -------------------------------------------
    def attach_arm(self, ip: str, attempts: int = 3, port: Optional[int] = None) -> bool:
        """接上 30004 反馈口。连不上不算错误——视图退回仿真。

        控制柜对 30004 的并发连接很敏感：上一个客户端被强杀后，会有一小段时间连不上，
        所以这里重试几次，别一次失败就放弃（实测确实遇到过）。

        ``port`` 是给仿真/测试用的：``--sim-arm`` 会起一个 VirtualDobot 并把它的
        30004 端口传进来，这样三维视图的数据通路和真机**完全同一条**。
        """
        if self.sim_only and (self.resident_sim is None or ip != "127.0.0.1"
                              or port != self.resident_sim.feedback_port):
            self.arm_error = "拟真实例只允许接入自己的回环控制器"
            return False
        last = ""
        for i in range(max(1, attempts)):
            feed = arm_feed.Feed(ip, port=port or arm_feed.FEEDBACK_PORT)
            feed.observer = experiment.FeedObserver(self.experiment, 2 if ip == '127.0.0.1' else 1)
            try:
                feed.open()
                feed.wait_frame(timeout=3.0)
            except arm_feed.FeedbackError as exc:
                feed.close()
                last = str(exc)
                time.sleep(1.0)
                continue
            if self.arm_feed is not None:
                self.arm_feed.close()
            self.arm_feed = feed
            self.arm_ip = ip
            self.arm_port = int(port or arm_feed.FEEDBACK_PORT)
            self.arm_error = ""
            # 记住最近一次真正接过的**真机** IP（127.0.0.1 是拟真，不算）：
            # 退出拟真模式时自动接回这里。
            if ip and ip != "127.0.0.1":
                self.real_arm_ip = ip
            return True
        self.arm_error = last
        return False

    @classmethod
    def pure_sim(cls, hand_bus: bus_mod.SimBus, *, physics_sim: bool = False) -> App:
        tmp = _SimDirectory(prefix="handlink-pure-sim-")
        root = Path(tmp.name)
        try:
            with config_scope(root / "config"):
                app = cls(hand_bus, root=root / "data", workdir=root,
                          physics_sim=physics_sim, sim_only=True)
        except BaseException:
            tmp.cleanup()
            raise
        app.experiment.root = Path.cwd() / experiment.ROOT
        app._sim_tmp = tmp
        return app

    def isolated_sim(self, *, create: bool = False) -> Optional[App]:
        """Called under _sim_guard; the child is never a fallback for the main App."""
        if self.sim_only:
            return self
        if not self._sim_child and create:
            tmp = _SimDirectory(prefix="handlink-sim-")
            root = Path(tmp.name)
            try:
                with config_scope(root / "config"):
                    child = App(bus_mod.open_sim(), root=root / "data", workdir=root,
                                physics_sim=self.physics_sim, sim_only=True)
            except BaseException:
                tmp.cleanup()
                raise
            child.experiment.root = self.experiment.root
            self._sim_tmp, self._sim_child = tmp, child
        return self._sim_child

    def sim_status(self) -> Dict[str, Any]:
        with self._sim_guard:
            child = self.isolated_sim()
            virtual = child.resident_sim if child else None
            out = {"ok": True, "resident": virtual is not None,
                   "attached": bool(child and child.arm_sim),
                   "feedback_fresh": bool(child and child.arm_sim and child._arm_live()),
                   "api_base": "/sim/api", "epoch": self._sim_epoch,
                   "debug_url": "/sim/debug"}
            if virtual:
                out.update(virtual.state(), ports={"control": virtual.port,
                                                   "feedback": virtual.feedback_port})
            else:
                out["hint"] = "拟真还未启动，可在本页进入。"
            return out

    def ensure_resident_sim(self, **kwargs: Any) -> Any:
        """常驻虚拟 Nova 5：懒启动，**整个服务生命周期只起这一个**。

        和 ``--sim-arm`` 的区别：那条路是把拟真接成主臂（服务一启动就接管）；
        这条只是把虚拟机备好、随时可用——进拟真页（``/sim``）时才接到主臂通路上。
        起过之后重复调用直接返回同一个实例。
        """
        if self.resident_sim is not None:
            return self.resident_sim
        from . import armsim

        virtual = armsim.VirtualDobot(**kwargs).start()
        self.resident_sim = virtual
        return virtual

    def attach_sim_arm(self, **kwargs: Any) -> bool:
        """把**常驻**虚拟 Nova 5（见 armsim.py）接到主臂通路上。

        为什么走真 socket 而不是直接塞一个 SimArm 对象：``/arm3d`` 的在线模式、
        ``arm_enable``、``arm_action`` 全靠 30004 的 EnableStatus/RobotMode 复核。
        绕过这些判据，仿真就测不出「发完指令状态没变」那类坑。

        2026-12-11 起：虚拟机是常驻的（:meth:`ensure_resident_sim`），这里只负责
        「接到主臂通路」，重复调用不重复起虚拟机。
        """
        if self.arm_sim is not None:
            return True
        virtual = self.ensure_resident_sim(**kwargs)
        # 起不来主臂通路时**留着常驻实例**：下次进拟真页直接重试，不用重启服务
        if not self.attach_arm("127.0.0.1", attempts=2, port=virtual.feedback_port):
            return False
        self.arm_sim = virtual
        self.arm_port = virtual.port
        return True

    def detach_arm(self) -> None:
        """把主臂通路拆掉（断 30004 反馈、脱离拟真），**但常驻拟真继续活着**。

        退出拟真模式、或者「重新连接真机」之前都用它——拟真是常驻的，
        不能每次换臂通路就把虚拟机杀掉重来。
        """
        if self.arm_feed is not None:
            self.experiment.event('arm.detach', ip=self.arm_ip)
            self.arm_feed.close()
            self.arm_feed = None
        self.arm_sim = None          # 常驻实例还在 resident_sim 里继续跑
        self.arm_ip = None
        self._arm_dragging = False   # 拖动示教跟着旧通路一起结束

    def close_arm(self) -> None:
        """彻底关掉臂通路：断反馈 + **停掉常驻拟真**（服务退出 / 测试收尾用）。"""
        if self.sim_only:
            with config_scope(self.workdir / 'config'):
                self.experiment.close()
        else:
            self.experiment.close()
        with self._sim_guard:
            if self._sim_child is not None:
                self._sim_child.close_arm()
                self._sim_child.bus.close()
                self._sim_child = None
            if self._sim_tmp is not None:
                self._sim_tmp.cleanup()
                self._sim_tmp = None
            self._sim_epoch = None
        self.detach_arm()
        if self.resident_sim is not None:
            self.resident_sim.stop()
            self.resident_sim = None

    def _observed_robot(self, **kwargs):
        robot = arm_mod.DobotArm(**kwargs)
        robot.observer = self.experiment
        return robot

    def _robot(self) -> Any:
        """造一个臂客户端。端口跟着 arm_port 走，所以仿真臂和真机是**同一套代码**。

        真机走 29999；``--sim-arm`` 时走 VirtualDobot 分配的那个临时端口。
        这样 arm_enable / arm_action / arm_trace 不用写两条分支。
        """
        job = getattr(self._request_motion, "job", None)
        if job is not None and job.endpoint[0]:
            return self._observed_robot(ip=job.endpoint[0], port=job.endpoint[1],
                                    dispatch_gate=lambda: self._trace_gate(job))
        if self.arm_sim is not None:
            return self._observed_robot(ip="127.0.0.1", port=int(self.arm_port))
        if self.sim_only:
            raise arm_mod.ArmError("拟真未接入，禁止回退到真机控制通路")
        return self._observed_robot(ip=self.arm_ip or arm_mod.DEFAULT_IP,
                                port=arm_mod.CONTROL_PORT)

    def _arm_live(self) -> bool:
        return self.arm_feed is not None and self.arm_feed.age() < 1.5

    def _wait_arm_enabled(self, on: bool, timeout: float = 6.0) -> bool:
        """等 30004 的 EnableStatus 真的变成 on，而不是发完指令就当成功。"""
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                snap = self.arm_feed.snapshot()
            except arm_feed.FeedbackError:
                return False
            if (int(snap["EnableStatus"]) == 1) == on:
                return True
            time.sleep(0.05)
        return False

    def arm_enable(self, on: bool = True, speed: Optional[float] = None) -> Dict[str, Any]:
        """网页上的「使能 / 下使能」。

        顺序照 scripts/arm_up.py：先读 30004 的真实状态，需要时 RequestControl()
        接管 TCP，设速度因子，再 EnableRobot() / DisableRobot()，最后用反馈复核
        EnableStatus——每一步都不靠 sleep 猜。

        * 真机不在线、有报警、急停未复位、正在运动时**不发指令**；
        * 使能时的速度因子默认 SAFE_SPEED_FACTOR（20%），可以用 speed 覆盖。
        """
        if not self._arm_live():
            return {"ok": False, "online": False, "enabled": False,
                    "error": "真机不在线（30004 没有数据）—— 先点「重连真机」"}
        with self._arm_lock:
            try:
                snap = self.arm_feed.snapshot()
            except arm_feed.FeedbackError as exc:
                return {"ok": False, "online": False, "enabled": False, "error": str(exc)}
            described = arm_feed.describe(snap)
            base = {"online": True, "mode": described["mode"],
                    "mode_name": described["mode_name"],
                    "speed_scaling": described["speed_scaling"]}
            live_enabled = bool(described["enabled"])

            if described["safety"]["estop"] or described["safety"]["protective_stop"]:
                return {**base, "ok": False, "enabled": live_enabled,
                        "error": "急停/安全输入未复位，先排除再操作使能"}
            if on and live_enabled:
                return {**base, "ok": True, "enabled": True, "on": True,
                        "already": True, "note": "已经处于使能状态"}
            if not on and not live_enabled:
                return {**base, "ok": True, "enabled": False, "on": False,
                        "already": True, "note": "已经是下使能状态"}
            if described["running"] or described["mode"] in (7, 8, 11):
                return {**base, "ok": False, "enabled": live_enabled,
                        "error": "臂正在运动，先停下再操作使能"}
            if on and described["error"]:
                return {**base, "ok": False, "enabled": live_enabled,
                        "error": (f"臂有报警 {described['error']}，先清报警"
                                  "（ClearError / 示教器）再使能")}
            if on and described["mode"] not in (3, 4, 5):
                return {**base, "ok": False, "enabled": live_enabled,
                        "error": f"当前模式「{described['mode_name']}」不允许使能"}

            robot = self._robot()
            try:
                robot.connect()
                if on:
                    if described["mode"] in arm_feed.CONTROLLABLE_MODES:
                        robot.take_control()
                        robot.pose()          # 复核：控制权真的到手了
                    pct = arm_mod.SAFE_SPEED_FACTOR if speed is None else float(speed)
                    pct = max(1.0, min(100.0, pct))
                    robot.speed_factor(pct)
                    robot.enable()
                else:
                    robot.disable()
            except (arm_mod.ArmError, ValueError) as exc:
                return {**base, "ok": False, "enabled": live_enabled, "error": str(exc)}
            finally:
                robot.close()

            want = bool(on)
            reached = self._wait_arm_enabled(want, timeout=6.0)
            try:
                raw = self.arm_feed.snapshot()
                after = arm_feed.describe(raw)
                feed_enable = int(raw.get("EnableStatus", -1))
                feed_mode = int(raw.get("RobotMode", -1))
                feed_error = int(raw.get("ErrorStatus", 0) or 0)
            except arm_feed.FeedbackError:
                after, feed_enable, feed_mode, feed_error = described, -1, -1, 0
            result: Dict[str, Any] = {
                "ok": reached, "online": True, "on": want,
                "enabled": bool(after["enabled"]),
                "mode": after["mode"], "mode_name": after["mode_name"],
                "speed_scaling": after["speed_scaling"],
                "feedback": {"EnableStatus": feed_enable, "RobotMode": feed_mode,
                             "ErrorStatus": feed_error},
            }
            if reached:
                result["note"] = "已使能" if want else "已下使能"
                return result
            result["before"] = {"enabled": live_enabled, "mode": described["mode"],
                                "mode_name": described["mode_name"]}
            if bool(after["enabled"]) == want:
                # 其实已经是目标状态，只是没在超时内捕捉到变化瞬间
                result["ok"] = True
                result["note"] = "状态已到位（指令发出时就已经是目标状态）"
            elif feed_enable < 0:
                result["error"] = ("30004 反馈里读不到 EnableStatus，无法确认；"
                                   "看示教器上的使能指示灯")
            else:
                result["error"] = (
                    "指令发出后状态没变：EnableStatus=%d，RobotMode=%d%s。"
                    "排查顺序：① 控制权是否被别的客户端占着 29999；"
                    "② 控制器是否在非 TCP 模式；③ 示教器上是否禁用了使能。"
                    % (feed_enable, feed_mode,
                       "，ErrorStatus=%d" % feed_error if feed_error else ""))
            return result

    def arm_drag(self, on: bool = True) -> Dict[str, Any]:
        """网页上的「拖动示教」：进 ``StartDrag()`` 后电机变柔顺，人直接用手掰。

        这条路不需要写任何动作指令——掰到哪就是哪，退出（``StopDrag()``）时
        保持掰到的姿态，之后可以用 ``/arm/state`` 读出来、再用 MovJ 复现。

        * 未使能 / 急停未复位 / 真机不在线时**不发指令**；
        * 进之前要求已经在「使能空闲」这类可控模式里。
        """
        if not self._arm_live():
            return {"ok": False, "online": False,
                    "error": "真机不在线（30004 没有数据）—— 先点「重连真机」"}
        with self._arm_lock:
            try:
                described = arm_feed.describe(self.arm_feed.snapshot())
            except arm_feed.FeedbackError as exc:
                return {"ok": False, "online": False, "error": str(exc)}
            base = {"online": True, "mode": described["mode"],
                    "mode_name": described["mode_name"],
                    "enabled": bool(described["enabled"])}
            if described["safety"]["estop"] or described["safety"]["protective_stop"]:
                return {**base, "ok": False,
                        "error": "急停/安全输入未复位，不能进拖动示教"}
            if on and not described["enabled"]:
                return {**base, "ok": False,
                        "error": "臂未使能——先点「使能」，再进拖动示教"}
            if on and described["error"]:
                return {**base, "ok": False,
                        "error": f"臂有报警 {described['error']}，先清报警再进拖动示教"}
            robot = self._robot()
            try:
                robot.connect()
                if on:
                    robot.start_drag()
                else:
                    robot.stop_drag()
            except (arm_mod.ArmError, ValueError) as exc:
                return {**base, "ok": False, "error": str(exc)}
            finally:
                robot.close()
            self._arm_dragging = bool(on)
            time.sleep(0.4)
            try:
                after = arm_feed.describe(self.arm_feed.snapshot())
            except arm_feed.FeedbackError:
                after = described
            return {"ok": True, "online": True, "on": bool(on),
                    "mode": after["mode"], "mode_name": after["mode_name"],
                    "enabled": bool(after["enabled"])}

    # -- 拟真自检：标定类流程的「先拟真后真机」闸门 --------------------------
    def sim_selfcheck(self) -> Dict[str, Any]:
        """竖直握笔标定全流程在常驻拟真里走一遍（2026-12-11 新规矩）。

        背景：标定类流程以前是做完直接上真机踩坑的（「标定位置时角度不能歪」
        那次，线上拟真模型根本没跑过它）。新规矩是**先拟真后真机**——这条自检
        把「使能 → 走到两个角 → 记角（含竖直闸门）→ 两点解工作区 → 参数咬合
        → 标定种子反解回环」整条链路在拟真里跑绿，真机上的标定才有底气。

        全程**不写盘**：workarea.json 和参数文件都不碰，结果只在内存里。
        """
        steps: List[Dict[str, Any]] = []
        started = time.time()

        def step(name: str, ok: bool, detail: str = "") -> None:
            steps.append({"step": name, "ok": bool(ok), "detail": detail})

        if self.arm_sim is None:
            return {"ok": False, "steps": steps,
                    "error": "拟真还没接到主臂通路：先在拟真页点「进入拟真调试」"}
        if not self._arm_live():
            return {"ok": False, "steps": steps,
                    "error": "拟真反馈口没数据（VirtualDobot 掉了？）"}

        # 1) 使能：走真协议（RequestControl → SpeedFactor → EnableRobot → 复核）
        out = self.arm_enable(True)
        step("使能（真协议 + 反馈复核）", bool(out.get("ok")),
             str(out.get("error") or out.get("note") or ""))
        if not out.get("ok"):
            return {"ok": False, "steps": steps, "error": "拟真使能未确认，未移动"}

        # 隔离自检与模拟纸角使用同一个拳握姿态。
        seed_ref = [float(v) for v in trace2d.DEFAULT.seed_joints]
        if self.sim_only:
            seed_ref = kin._ik_once(kin.fk(seed_ref)[:3] + list(teach_mod.SIM_RPY), seed_ref, iters=120)
            if seed_ref is None:
                return {"ok": False, "steps": steps, "error": "模拟拳握姿态不可达"}
        try:
            robot = self._robot()
            try:
                robot.connect()
                # 自检只验链路不验动力学，用 100% 速度因子少等几秒；
                # 动力学行为由 faults/拟真实测那批场景负责。
                robot.speed_factor(100.0)
                if robot.move_joints(seed_ref, wait=True, timeout=10.0).get("arrived") is not True:
                    raise arm_mod.ArmError("未确认到达写字姿态")
            finally:
                robot.close()
        except arm_mod.ArmError as exc:
            return {"ok": False, "steps": steps, "error": "走到写字姿态失败：%s" % exc}
        time.sleep(0.3)
        snap = self.arm_feed.snapshot()
        pose0 = [float(v) for v in snap["ToolVectorActual"]]
        joints0 = [float(v) for v in snap["QActual"]]
        tilt0 = teach_mod.upright_deviation_deg(pose0, sim_fist=self.sim_only)
        step("写字姿态就位（竖直偏差 %.2f°）" % tilt0,
             tilt0 <= teach_mod.TILT_TOL_DEG,
             "法兰 [%s]" % ", ".join("%.1f" % v for v in pose0))

        # 3) 走到两个「纸角」并记角。角的位置 = 写字姿态挪一个对角距离；
        #    反解失败就缩小对角半径再试（拟真里不逼自己把纸摆到极限位置）。
        session = teach_mod.empty_session_two()
        for dx, dy in ((70.0, 45.0), (-70.0, -45.0)):
            label = teach_mod.DIAG[len(session["poses"])]
            target = None
            for scale in (1.0, 0.6, 0.35):
                cand = [pose0[0] + dx * scale, pose0[1] + dy * scale, pose0[2],
                        pose0[3], pose0[4], pose0[5]]
                got = kin._ik_once(cand, joints0, iters=120)
                if got is not None:
                    target = (cand, got)
                    break
            if target is None:
                step("走到%s角" % label, False, "这个对角位置反解不出（对角太远？）")
                break
            cand, got = target
            try:
                robot = self._robot()
                try:
                    robot.connect()
                    if robot.move_joints(got, wait=True, timeout=10.0).get("arrived") is not True:
                        raise arm_mod.ArmError("未确认到达模拟纸角")
                finally:
                    robot.close()
            except arm_mod.ArmError as exc:
                step("走到%s角" % label, False, str(exc))
                break
            time.sleep(0.3)
            snap = self.arm_feed.snapshot()
            pose = [float(v) for v in snap["ToolVectorActual"]]
            joints = [float(v) for v in snap["QActual"]]
            # 和真机同款闸门：教角那一刻笔杆必须竖直，歪的超容差直接拒
            tilt_err = teach_mod.upright_reject(pose, sim_fist=self.sim_only)
            if tilt_err:
                step("记%s角（竖直闸门）" % label, False, tilt_err)
                break
            session = teach_mod.add_corner_two(session, pose, joints)
            step("记%s角（竖直偏差 %.2f°）" % (
                label, teach_mod.upright_deviation_deg(pose, sim_fist=self.sim_only)), True, "")

        # 4) 两点解工作区 + 参数咬合自检（内存里做，不写盘）
        solve: Dict[str, Any] = {}
        if len(session.get("poses") or []) == 2:
            solve = teach_mod.solve_two(session["poses"], joints=session["joints"],
                                        name="sim-selfcheck", note="拟真自检", sim_fist=self.sim_only)
            step("两点解工作区", bool(solve.get("ok")),
                 "对角 %.0f mm · 种子 %s" % (
                     solve.get("diagonal_mm", 0.0),
                     "有" if solve.get("seed_joints") else "**空（会退化成多点搜索）**"))
            if solve.get("ok"):
                raw = solve["area"]
                area = teach_mod.WorkArea(
                    corners=tuple(tuple(c) for c in raw["corners"]),
                    flange_z=raw["flange_z"],
                    flatness_mm=raw["flatness_mm"],
                    attitude_spread_deg=raw["attitude_spread_deg"],
                    rpy=tuple(raw["rpy"]),
                    seed_joints=tuple(solve.get("seed_joints") or ()),
                    canvas_top_is_far=raw["canvas_top_is_far"],
                    mirror_x=raw["mirror"]["x"], mirror_y=raw["mirror"]["y"],
                    name=raw["name"], note=raw["note"], stamp=raw["stamp"])
                # 参数咬合：config_for 给出的那组参数配上这个工作区必须「在用」
                cfg = trace2d.config_from_env()
                cfg = dataclasses.replace(cfg, **teach_mod.config_for(area))
                check = teach_mod.is_active(area, cfg)
                step("参数咬合（workarea_quad + z_is_flange + paper_z + 姿态）",
                     bool(check.get("active")), str(check.get("reason") or ""))
                # 反解回环：纸中心点用**标定种子**解一次，FK 回来对误差
                corners = [tuple(c) for c in raw["corners"]]
                cx = sum(c[0] for c in corners) / 4.0
                cy = sum(c[1] for c in corners) / 4.0
                seed = [float(v) for v in (solve.get("seed_joints") or ())]
                pose_c = [cx, cy, float(raw["flange_z"]), *raw["rpy"]]
                got = kin._ik_once(pose_c, seed, iters=120) if seed else None
                if got is None:
                    step("纸中心反解（标定种子）", False, "反解失败")
                else:
                    err_mm = max(abs(a - b) for a, b in zip(kin.fk(got)[:3], pose_c[:3]))
                    step("纸中心反解（标定种子）", err_mm < 1.0,
                         "FK 回环误差 %.2f mm" % err_mm)

        ok = all(s["ok"] for s in steps) and bool(solve.get("ok"))
        return {"ok": ok, "steps": steps,
                "solve": {k: solve.get(k) for k in (
                    "ok", "width_mm", "height_mm", "rot_deg", "flange_z",
                    "seed_joints", "warnings") if k in solve},
                "seconds": round(time.time() - started, 1),
                "note": "全程拟真（VirtualDobot），未写盘、未碰真机"}

    # -- 保存的姿态 -------------------------------------------------------
    def arm_pose_list(self) -> Dict[str, Any]:
        """``GET /arm/poses``：已存的姿态（含文件路径，页面直接显示）。"""
        return self.arm_poses.state()

    def arm_pose_save(self, name: str, joints: Optional[List[float]] = None,
                      note: str = "", source: str = "") -> Dict[str, Any]:
        """``POST /arm/poses``：把一组关节角存下来（重名覆盖）。

        ``joints`` 不给就用「现在这个姿态」：真机在线读 30004，否则用视图里的仿真角。
        存之前按手册限位夹一遍，并顺手算出末端位姿一起写进文件。
        """
        if joints is None:
            joints = self._arm_now()
            source = source or ("robot" if self._arm_live() else "model")
        return self.arm_poses.save(name, joints, note=note, source=source)

    def arm_pose_delete(self, name: str) -> Dict[str, Any]:
        """``POST /arm/poses/delete``：删一个保存的姿态。"""
        return self.arm_poses.delete(name)

    # -- 录制的组动作 -----------------------------------------------------
    def arm_rec_list(self) -> Dict[str, Any]:
        """``GET /arm/record``：已存的录制动作 + 正在录的那条。"""
        return {**self.arm_record.state(), "draft": self.draft.state()}

    def arm_rec_capture(self, joints: Optional[List[float]] = None,
                        hold_ms: Any = 0, label: Any = "") -> Dict[str, Any]:
        """``POST /arm/record/capture``：记一段（不给 joints 就取当前姿态）。"""
        value = self._arm_now() if joints is None else joints
        try:
            out = self.draft.capture(value, hold_ms=hold_ms, label=label)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        # 没在录就自动开始：网页上「记一段」是最常点的，不用先点开始
        if not out.get("recording"):
            self.draft.start(self.draft._speed)
            out = self.draft.capture(value, hold_ms=hold_ms, label=label)
        return {**out, "source": "robot" if self._arm_live() else "model"}

    def arm_rec_plan(self, steps: Optional[List[Any]] = None,
                     start: Optional[List[float]] = None) -> Dict[str, Any]:
        """把草稿（或传进来的 steps）展开成计划表 + 问题清单，不下发。"""
        rows = steps if steps is not None else self.draft.state()["steps"]
        seed = [float(v) for v in (start if start is not None else self._arm_now())]
        cleaned = [arm_record.clean_step(r) for r in rows]
        cleaned = [c for c in cleaned if c]
        issues = arm_record.validate_steps(
            cleaned, seed, arm_mod.MAX_STEP_DEG if hasattr(arm_mod, "MAX_STEP_DEG") else 45.0)
        return {"ok": not any(i["level"] == "error" for i in issues),
                "start": [round(v, 3) for v in seed],
                "steps": cleaned, "plan": arm_record.plan_steps(cleaned, seed),
                "issues": issues,
                "est_deg": round(sum(r["travel_deg"] for r in
                                     arm_record.plan_steps(cleaned, seed)), 1)}

    def arm_rec_save(self, name: Any, steps: Optional[List[Any]] = None,
                     speed: Any = None) -> Dict[str, Any]:
        """``POST /arm/record/save``：把草稿存成一条命名的动作。"""
        rows = steps if steps is not None else self.draft.state()["steps"]
        pct = speed if speed not in (None, "") else self.draft.state()["speed"]
        try:
            out = self.arm_record.save(name, rows, speed=pct)
        except (KeyError, ValueError) as exc:
            return {"ok": False, "error": str(exc)}
        self.draft.clear()
        return out

    def arm_rec_delete(self, name: Any) -> Dict[str, Any]:
        try:
            return self.arm_record.delete(name)
        except KeyError as exc:
            return {"ok": False, "error": str(exc)}

    def arm_rec_rename(self, old: Any, new: Any) -> Dict[str, Any]:
        try:
            return self.arm_record.rename(old, new)
        except (KeyError, ValueError) as exc:
            return {"ok": False, "error": str(exc)}

    def arm_rec_play(self, name: Any, apply: bool = False,
                     speed: Any = None, force: bool = False,
                     timeout: float = 20.0) -> Dict[str, Any]:
        """``POST /arm/record/play``：回放一条录制动作。

        和 :meth:`arm_action` 走**同一道闸门**（手腕防缠 + 碰撞间距 + 视觉时效），
        以免录制这条路绕开安全检查。区别只在于路点来自文件而不是程序。
        """
        rec = self.arm_record.get(name)
        if rec is None:
            return {"ok": False, "error": f"没有这个动作：{name}"}
        steps = rec["steps"]
        seed = self._arm_now()
        issues = arm_record.validate_steps(steps, seed, 45.0)
        errors = [i["message"] for i in issues if i["level"] == "error"]
        pct = float(speed) if speed not in (None, "") else float(rec.get("speed") or 20.0)
        pct = max(1.0, min(100.0, pct))
        out: Dict[str, Any] = {
            "ok": not errors, "action": rec["name"], "label": rec["name"],
            "start": [round(v, 3) for v in seed],
            "steps": steps, "plan": arm_record.plan_steps(steps, seed),
            "issues": issues, "moved": False, "speed_factor": pct,
        }
        if errors:
            out["error"] = "；".join(errors)
            return out
        if not apply:
            try:
                self.arm_sim_joints = [float(v) for v in steps[-1]["joints"]]
            except (IndexError, KeyError):
                pass
            out["reason"] = "preview（没下发）"
            return out
        self._arm_stop.clear()
        denied = self._arm_precheck()
        if denied:
            out.update(denied)
            return out
        robot = self._robot()
        done: List[Dict[str, Any]] = []
        min_mm: Optional[float] = None
        try:
            robot.connect()
            robot.speed_factor(pct)
            for i, step in enumerate(steps, 1):
                current = self._arm_now()
                planned, info = self._arm_gate(current, step["joints"], force=force)
                if planned is None:
                    out.update({"ok": False, "step": i,
                                "label_step": step.get("label") or "",
                                "error": f"第 {i} 段被拦下：{info.get('error', '未知')}",
                                "info": info, "steps_done": done})
                    try:
                        robot.stop()
                    except arm_mod.ArmError:
                        pass
                    return out
                if info.get("min_mm") is not None:
                    min_mm = (info["min_mm"] if min_mm is None
                              else min(min_mm, info["min_mm"]))
                movement = robot.move_joints(planned, wait=True, timeout=timeout)
                if movement is None or movement.get("arrived") is not True:
                    raise arm_mod.ArmError("未确认到达本段目标，停止后续动作")
                done.append({"step": i, "label": step.get("label") or "",
                             "joints": [round(v, 3) for v in planned],
                             "hold_ms": int(step.get("hold_ms") or 0)})
                hold = int(step.get("hold_ms") or 0)
                if hold > 0:
                    time.sleep(hold / 1000.0)
            self.arm_sim_joints = [float(v) for v in done[-1]["joints"]] if done else seed
            out.update({"ok": True, "moved": True, "complete": len(done) == len(steps),
                        "steps_done": done, "min_clearance_mm":
                            None if min_mm is None else round(min_mm * 1000, 1)})
            return out
        except arm_mod.ArmError as exc:
            try:
                robot.stop()
            except arm_mod.ArmError:
                pass
            out.update({"ok": False, "error": f"执行中断：{exc}", "steps_done": done})
            return out
        finally:
            try:
                robot.close()
            except Exception:
                pass

    def hand_enable(self, on: bool = True) -> Dict[str, Any]:
        """手部驱动器总开关。``on=False`` = 泄力，手指变软可以手掰。

        为什么单独做一条：``/pose`` 里把 ``torque`` 设成 0 **不够**——电流上限确实
        变 0 了，但驱动器仍使能、用内部闭环保持位置，手掰起来还是硬的。要真正
        变软必须把驱动器关掉（``enable(motor, False)``），这就是这条路。
        """
        bus = self.bus
        fn = getattr(bus, "enable_all", None)
        if fn is None:
            return {"ok": False, "bus": getattr(bus, "name", "?"),
                    "error": "当前是仿真总线，没有真手可泄力"}
        try:
            fn(bool(on))
        except Exception as exc:                       # noqa: BLE001
            return {"ok": False, "error": str(exc)}
        return {"ok": True, "on": bool(on), "bus": getattr(bus, "name", "?"),
                "note": ("已泄力：驱动器关闭，手指可用手掰" if not on
                         else "已恢复出力，可以下发 /pose")}

    def ensure_scene_hub(self) -> scene_mod.VisionHub:
        """懒启动视觉线程：只有开过相机 / 显式配置时才跑，离线测试不受影响。"""
        if self.scene_hub is None:
            self.scene_hub = scene_mod.VisionHub(self.camera, self.cube, self.scene,
                                                 scan=self.scan)
            self.scene_hub.start()
        return self.scene_hub

    def scene_summary(self) -> Dict[str, Any]:
        out = self.scene.summary()
        out["hub"] = (self.scene_hub.state() if self.scene_hub
                      else {"running": False, "hz": 0.0, "frames": 0, "reused": 0,
                            "errors": 0, "last_error": "", "mode": "idle",
                            "last_ms": 0.0})
        out["scan"] = self.scan.state()
        return out

    def hand_curl(self) -> Dict[str, Any]:
        """把六指角度折算成三维视图里五根手指的弯曲量 0~1。"""
        motors = self.bus.snapshot()["motors"]
        curl: List[float] = []
        for mid in (103, 104, 105, 106):
            m = spec.MOTOR_BY_ID[mid]
            angle = float(motors.get(str(mid), {}).get("angle") or 0.0)
            curl.append(max(0.0, min(1.0, angle / max(1.0, m.pos_max))))
        thumb = []
        for mid in (102, 107):
            m = spec.MOTOR_BY_ID[mid]
            angle = float(motors.get(str(mid), {}).get("angle") or 0.0)
            thumb.append(max(0.0, min(1.0, angle / max(1.0, m.pos_max))))
        curl.append(sum(thumb) / len(thumb))
        avg = sum(curl[:4]) / 4.0
        shape = "张开" if avg < 0.15 else ("握拳" if avg > 0.75 else "半握")
        return {"curl": [round(v, 3) for v in curl], "shape": shape,
                "source": f"总线 /state（{self.bus.name}）"}

    def arm_snapshot(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {
            "ok": True,
            "online": False,
            "ip": self.arm_ip,
            "error": self.arm_error,
            "mode_name": "仿真",
            "mode": 0,
            "enabled": False,
            # 主臂通路现在接的是不是拟真（VirtualDobot）。前端据此显示
            # 「虚拟机/拟真」而不是「真机」——2026-12-11 之前这条判据缺失，
            # --sim-arm 模式下三维视图会把拟真标成「真机」。
            "sim": bool(self.arm_sim is not None),
            "hand": self.hand_curl(),
        }
        if self._arm_live():
            try:
                snap = self.arm_feed.snapshot()
            except arm_feed.FeedbackError:
                snap = None
            if snap is not None:
                described = arm_feed.describe(snap)
                joints = [round(float(v), 3) for v in snap["QActual"]]
                tcp = snap.get("TCPSpeedActual") or [0.0, 0.0, 0.0]
                self.cable.observe(joints)
                out.update({
                    "online": True,
                    "joints": joints,
                    "pose": [round(float(v), 3) for v in snap["ToolVectorActual"]],
                    "pose_source": "robot",
                    "mode": described["mode"],
                    "mode_name": described["mode_name"],
                    "enabled": described["enabled"],
                    "error_id": described["error"],
                    "speed_scaling": described["speed_scaling"],
                    "tcp_speed_m_s": round(math.sqrt(sum(float(v) ** 2 for v in tcp[:3])) / 1000.0, 3),
                    "joint_speed_dps": [round(v, 1) for v in (snap.get("QDActual") or [0.0] * 6)],
                    "cable": self.cable.state(),
                })
                return out
        joints = [round(float(v), 3) for v in self.arm_sim_joints]
        out.update({
            "joints": joints,
            "pose": [round(v, 3) for v in kin.fk(joints)],
            "pose_source": "model",
            "speed_scaling": 0.0,
            "cable": self.cable.state(),
            # 真机没连上：这些 joints 只是视图里摆的模型，**不是**拟真也不是真机
            "offline_hint": "真机未连接。想随时调试进拟真页：/sim",
        })
        return out

    def _arm_gate(self, current: List[float], target: List[float],
                  force: bool = False,
                  unwind: bool = False) -> Tuple[Optional[List[float]], Dict[str, Any]]:
        """下发前的闸门：手腕防缠 + 碰撞间距 + 视觉物体是否过期。

        返回 ``(实际要下发的关节角 或 None, 说明)``；``None`` 表示拒绝，原因在
        ``说明["error"]``。抽出来的原因：单步下发（``arm_move``）和组动作
        （``arm_action``）的每一段走的必须是**同一道**闸门，规则只能有一份。
        """
        info: Dict[str, Any] = {}
        # 手腕防缠：J4/J6 换成「累计扭转更小」的等效角，必要时反方向转。
        tracker = getattr(self._request_motion, "cable_plan", None) or self.cable
        tracker.observe(current)
        planned, cable_notes, cable_blocked = tracker.choose(
            current, kin.clamp(target), unwind=unwind)
        info["cable"] = {**tracker.state(), "notes": cable_notes}
        if cable_blocked:
            info["error"] = "；".join(cable_notes) or "手腕扭转会超过上限"
            return None, info
        # 安全校验用「静态工位 + 相机现在看到的物体」，不是写死的 CELL。
        path = cell_mod.check_path(current, planned, cell=self.scene.cell())
        info["clearance"] = path
        scene_now = self.scene.summary()
        info["scene"] = {"count": scene_now["count"],
                         "calibrated": scene_now["calibrated"],
                         "vision_age": scene_now["vision_age"],
                         "vision_stale": scene_now["vision_stale"]}
        if self.scene.calibrated and not force:
            if scene_now["vision_age"] is None:
                info["error"] = ("已标定桌面平面，但相机视觉没在跑（服务端不知道桌上有什么）；"
                                 "先打开相机，或确认现场后加 force=true")
                return None, info
            if scene_now["vision_stale"]:
                info["error"] = (f"相机视觉已停 {scene_now['vision_age']:.1f} s，桌面物体状态未知；"
                                 "确认现场无新增障碍可加 force=true")
                return None, info
        if not path.get("ok"):
            info["error"] = f"安全校验没跑起来：{path.get('error', '')}"
            return None, info
        if not path["safe"] and not force:
            pair = path.get("pair") or ["", ""]
            info["error"] = (f"路径最小间距 {path['min_m'] * 1000:.0f} mm"
                             f"（{pair[0]} ↔ {pair[1]}），低于 {cell_mod.SAFE_MM:.0f} mm 红线；"
                             "确定安全可加 force=true")
            return None, info
        return list(planned), info

    def _pick_branch(self, pose: Sequence[float], seed: Sequence[float],
                     iters: int = 60) -> Optional[List[float]]:
        """位姿 → 关节角：在几个候选解里挑「和种子最近、而且不自碰撞」的那个。

        为什么要挑：同一个法兰位姿通常有 2~4 个解（肘上/肘下、腕翻转）。控制器自己
        会挑离当前姿态最近的那个——**它不看碰撞**。2026-12-01 在 VirtualDobot 上
        实测到的两次事故都是这个：

        * 从归位姿态（J1=0）发 MovL 去纸面起点，控制器选了 J1≈-49° 的那支，
          落地后 Link2 扫到桌面以下 268 mm；
        * 沿轨迹走时 IK 缓存冷启动，第一点直接跳到肘部外翻那支，自碰撞 -83 mm。

        闸门（:meth:`_arm_gate`）校验的是**关节路径**，所以必须保证「闸门验的这支」
        就是「真机要走的这支」。这里按「离种子最近」挑，与控制器行为一致；同时把
        已经自碰撞的候选剔掉。
        """
        seeds = [list(seed)] + [[0.0, -30.0, 60.0, 0.0, 30.0, 0.0],
                                [180.0, 10.0, 100.0, 150.0, 90.0, 120.0]]
        best: Optional[Tuple[float, List[float]]] = None
        for s in seeds:
            q = kin._ik_once(list(pose), s, iters=iters)
            if q is None:
                continue
            cost = sum(abs(q[i] - float(seed[i])) for i in range(6))
            if best is not None and cost >= best[0]:
                continue
            # 只拦「已经撞上」的；接近红线的留给闸门去判（那里有 force 开关）
            try:
                clear = cell_mod.clearance(q, cell=self.scene.cell())
            except Exception:
                clear = {"min_m": 1.0}
            if clear.get("min_m", 1.0) * 1000.0 < 0.0:
                continue
            best = (cost, q)
        return best[1] if best else None

    def _arm_precheck(self) -> Optional[Dict[str, Any]]:
        """真机能不能接指令：在线 / 使能 / 无报警 / 安全链正常 / 没在动。通过返回 ``None``。"""
        if not self._arm_live():
            return {"ok": False, "reason": "真机不在线（30004 没有数据）"}
        described = arm_feed.describe(self.arm_feed.snapshot())
        if not described["enabled"]:
            return {"ok": False, "reason": "臂未使能"}
        if described["error"]:
            return {"ok": False, "reason": f"臂有报警 {described['error']}"}
        # 急停 / 防护停止时 GetErrorID() 可能是全空的，不能把「没报警」当成
        # 「可以动」。 SafetyState 是低有效，describe() 已经取反成布尔值
        # （见 arm_feed.describe 的 safety 段）。
        safety = described.get("safety") or {}
        if safety.get("estop"):
            return {"ok": False,
                    "reason": "急停中：先人工排除安全回路再复位，"
                              "不要在急停状态下下发动作",
                    "safety": safety}
        if safety.get("protective_stop"):
            return {"ok": False,
                    "reason": "防护停止中：先人工排除安全回路再复位，"
                              "不要在防护停止状态下下发动作",
                    "safety": safety}
        if described["running"]:
            return {"ok": False, "reason": "臂正在运动"}
        return None

    def arm_move(self, joints: List[float], apply: bool = False,
                 timeout: float = 20.0, force: bool = False) -> Dict[str, Any]:
        """把视图里的姿态记下来；``apply`` 且真机在线时才真的动臂。

        ``apply`` 之前先走一遍 :func:`handlink.cell.check_path`：MovJ 是关节空间
        直线插值，所以整条路径都要扫，不能只看终点。低于安全间距就拒绝下发——
        这条闸门在服务端，前端绕不过去（``force=True`` 才会放行，留给现场调试）。
        """
        if len(joints) != 6:
            return {"ok": False, "error": "需要 6 个关节角"}
        clamped = kin.clamp(joints)
        self.arm_sim_joints = [float(v) for v in clamped]
        result: Dict[str, Any] = {"ok": True, "moved": False,
                                  "joints": self.arm_sim_joints,
                                  "clamped": clamped != [float(v) for v in joints]}
        if not apply:
            result["reason"] = "preview（没下发）"
            return result
        denied = self._arm_precheck()
        if denied:
            result.update(denied)
            return result

        current = [float(v) for v in arm_feed.describe(self.arm_feed.snapshot())["joints"]]
        planned, info = self._arm_gate(current, clamped, force=force)
        for key in ("cable", "clearance", "scene"):
            if key in info:
                result[key] = info[key]
        if planned is None:
            result.update({"ok": False, "reason": info.get("error", "安全闸门拒绝")})
            return result

        robot = self._robot()
        try:
            robot.connect()
            movement = robot.move_joints(planned, wait=True, timeout=timeout)
            if movement is None or movement.get("arrived") is not True:
                raise arm_mod.ArmError("未确认到达目标姿态")
            result["moved"] = True
            result["joints"] = [round(v, 3) for v in planned]
            result["pose"] = [round(v, 3) for v in robot.pose()]
        except arm_mod.ArmError as exc:
            result["ok"] = False
            result["error"] = str(exc)
        finally:
            robot.close()
        return result

    def home_stages(self, current: Sequence[float], cfg: Any = None) -> Dict[str, Any]:
        """算一条**不会撞**的归位路径。

        直接关节插值到高位，在臂还趴在纸面上的时候会扫过桌面；所以先试着走直线，
        不行就**先垂直抬起**再回高位（两段）。返回 ``{"stages": [...], "plan": ...}``，
        ``stages`` 是若干个关节角，最后一个就是归位姿态。
        """
        from . import cell as cell_mod

        conf = cfg if cfg is not None else trace2d.config_from_env()
        home = [float(v) for v in conf.home_joints]
        cur = [float(v) for v in current]

        # 0) 当前姿态本身就可能已经贴着东西（比如人站太近）。先看它自己安不安全。
        now = cell_mod.clearance(cur, cell=self.scene.cell())
        # min_m 是「米」，红线是「毫米」，先换算再比 —— 这里写错过一次，
        # 结果所有正常姿态都被判成"已经撞了"。
        if now.get("min_m", 1.0) * 1000.0 < cell_mod.SAFE_MM:
            pair = now.get("pair") or ["", ""]
            return {"stages": None, "plan": "blocked_now",
                    "error": ("当前姿态本身就已经越线：%s ↔ %s 只有 %.0f mm"
                              "（红线 %.0f mm）。先把人/障碍物挪开或手动挪臂，"
                              "之后才能自动归位。"
                              % (pair[0], pair[1], now["min_m"] * 1000,
                                 cell_mod.SAFE_MM))}

        direct = cell_mod.check_path(cur, home, cell=self.scene.cell())
        if direct.get("ok") and direct.get("safe"):
            return {"stages": [home], "plan": "direct",
                    "clearance_mm": round(direct["min_m"] * 1000, 1)}

        # 直接走不安全：先沿 +Z 垂直抬到桌面以上，再回高位
        p, R = kin.flange(cur)
        for lift_mm in (120.0, 200.0, 300.0, 400.0):
            target = [p[0] * 1000.0, p[1] * 1000.0, p[2] * 1000.0 + lift_mm,
                      *kin.fk(cur)[3:]]
            q_lift = kin.ik(target, cur)
            if q_lift is None:
                continue
            up = cell_mod.check_path(cur, q_lift, cell=self.scene.cell())
            over = cell_mod.check_path(q_lift, home, cell=self.scene.cell())
            if up.get("ok") and up.get("safe") and over.get("ok") and over.get("safe"):
                return {"stages": [q_lift, home], "plan": "lift_first",
                        "lift_mm": lift_mm,
                        "clearance_mm": round(min(up["min_m"], over["min_m"]) * 1000, 1)}

        return {"stages": None, "plan": "none",
                "error": "直接走会撞（最小间距 %.0f mm），垂直抬起也找不到安全路径"
                         % (direct.get("min_m", 0.0) * 1000)}

    def clamp_speed(self, percent: Optional[float]) -> float:
        """把请求的速度倍率夹进安全区间（1~``MOTION_SPEED_CAP``）。"""
        if percent in (None, ""):
            return arm_mod.SAFE_SPEED_FACTOR
        try:
            pct = float(percent)
        except (TypeError, ValueError):
            return arm_mod.SAFE_SPEED_FACTOR
        return max(1.0, min(pct, arm_mod.MOTION_SPEED_CAP))

    def _arm_log(self, text: str) -> None:
        """把臂的每条指令写进服务输出，桌面端会收到「日志」页里。"""
        self.experiment.event('arm.log', message=text)
        print(f"[arm] {text}", flush=True)


    def _wait_arm_cleared(self, timeout: float = 2.5) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                if not arm_feed.describe(self.arm_feed.snapshot())["error"]:
                    return True
            except arm_feed.FeedbackError:
                pass
            time.sleep(0.15)
        return False

    # -- 保存的姿态 -------------------------------------------------------

    def arm_speed(self, percent: Optional[float] = None) -> Dict[str, Any]:
        """``POST /arm/speed``：设置速度倍率（%）。

        自动动作另有硬上限 ``MOTION_SPEED_CAP``；这里更严格，超过就直接夹住并
        在回复里说明，免得用户以为设了 80 就真的是 80。
        """
        if not self._arm_live():
            return {"ok": False, "online": False,
                    "error": "真机不在线（30004 没有数据）"}
        want = None if percent in (None, "") else float(percent)
        pct = self.clamp_speed(want)
        robot = self._robot()
        try:
            robot.connect()
            applied = robot.speed_factor(pct)
        except (arm_mod.ArmError, ValueError) as exc:
            return {"ok": False, "online": True, "error": str(exc)}
        finally:
            robot.close()
        out: Dict[str, Any] = {"ok": True, "online": True, "speed": applied}
        if want is not None and abs(float(want) - applied) > 0.5:
            out["note"] = (f"已从 {float(want):.0f}% 夹到 {applied:.0f}%"
                           f"（安全上限 {arm_mod.MOTION_SPEED_CAP:.0f}%）")
        return out

    def arm_stop(self) -> Dict[str, Any]:
        """Cancel service dispatch and request controller Stop; not an E-stop."""
        with self._dispatch_lock:
            self._sim_corner_target = None
            job = self._trace_job or self._device_job
            if job is not None:
                job.cancelled.set()
            self._arm_stop.set()
            self._trace_signing_key = os.urandom(32)
            if self._stopping_arm:
                return {"ok": False, "fence_accepted": job is not None, "stop_ack": False,
                        "stopped_confirmed": False, "error": "停止请求正在处理"}
            self._stopping_arm = True
            feed = job.feed if job else self.arm_feed
            endpoint = job.endpoint if job else (("127.0.0.1", self.arm_port) if self.arm_sim
                                                  else (self.arm_ip, arm_mod.CONTROL_PORT))
        try:
            return self._stop_arm_controller(job, feed, endpoint)
        finally:
            with self._dispatch_lock:
                self._stopping_arm = False

    def _stop_arm_controller(self, job: Optional[_TraceJob], feed: Any,
                             endpoint: Tuple[Optional[str], int]) -> Dict[str, Any]:
        live = feed is not None and feed is self.arm_feed and self._arm_live()
        result = {"online": live, "job_id": job.id if job else None,
                  "fence_accepted": job is not None, "stop_ack": False,
                  "stopped_confirmed": False}
        if not endpoint[0] or (job is None and not live):
            return {**result, "ok": False, "error": "反馈不可用，无法确认控制器停止"}
        # 控制口同一时刻只允许一个客户端：运动线程每发完一小段就 close()，
        # 但仍有几毫秒的窗口。急停不能因为这个窗口失败，重试几次、连接超时压短。
        last: Optional[Exception] = None
        for attempt in range(3):
            robot = self._observed_robot(ip=endpoint[0], port=endpoint[1])
            try:
                if hasattr(robot, "timeout"):
                    robot.timeout = 1.2
                if hasattr(robot, "read_timeout"):
                    robot.read_timeout = 1.5
                robot.connect()
                robot.stop()
                robot.close()
                self._arm_log(f"控制器已应答 Stop()（第 {attempt + 1} 次连接）")
                confirmed = self._confirm_arm_stop(feed)
                return {**result, "ok": True, "stop_ack": True,
                        "stopped_confirmed": confirmed,
                        "note": ("同源反馈已确认机械臂空闲" if confirmed else
                                 "控制器已应答停止，尚未确认停稳")}
            except arm_mod.ArmError as exc:
                last = exc
                try:
                    robot.close()
                except Exception:
                    pass
                self._arm_log(f"停止第 {attempt + 1} 次失败：{exc}")
                time.sleep(0.2)
        return {**result, "ok": False,
                "error": f"控制器未确认停止：{last}"}

    def _confirm_arm_stop(self, feed: Any, timeout: float = 0.45) -> bool:
        if feed is None or not hasattr(feed, "frames"):
            return False
        seen = feed.frames
        idle_frames = 0
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and self.arm_feed is feed:
            newer = feed.frames
            if newer > seen and feed.age() < 1.5:
                seen = newer
                try:
                    frame = feed.snapshot()
                    idle = frame["RobotMode"] == 5 and frame["RunningStatus"] == 0
                except (KeyError, arm_feed.FeedbackError):
                    return False
                idle_frames = idle_frames + 1 if idle else 0
                if idle_frames >= 2:
                    return self.arm_feed is feed
            time.sleep(0.01)
        return False

    def arm_clear(self) -> Dict[str, Any]:
        """``POST /arm/clear``：清报警。

        ``ClearError()`` 在「不持有控制权」或「控制源不在 TCP」时会被控制器拒掉
        （回 -1）。所以第一次失败就补一次 ``RequestControl()`` 再清；两次都失败
        就把控制器的原话带回去，而不是让用户瞎猜。

        某些报警（碰撞/安全回路）必须人工排除后才会消失，这里会如实说清楚。
        """
        if not self._arm_live():
            return {"ok": False, "online": False,
                    "error": "真机不在线（30004 没有数据）"}
        with self._arm_lock:
            try:
                before = arm_feed.describe(self.arm_feed.snapshot())
            except arm_feed.FeedbackError as exc:
                return {"ok": False, "online": False, "error": str(exc)}
            if not before["error"]:
                self._arm_log("清报警：当前没有报警")
                return {"ok": True, "online": True, "already": True,
                        "mode_name": before["mode_name"],
                        "note": "当前没有报警"}
            self._arm_log(f"清报警：控制器报 {before['error']}（模式 {before['mode_name']}）")
            attempts: List[str] = []
            robot = self._robot()
            try:
                robot.connect()
                for label, prepare in (("ClearError", False), ("接手控制后 ClearError", True)):
                    try:
                        if prepare:
                            robot.take_control()
                        robot.clear_error()
                        attempts.append(f"{label}: 已发送")
                    except arm_mod.ArmError as exc:
                        attempts.append(f"{label}: {exc}")
                        continue
                    cleared = self._wait_arm_cleared(timeout=2.5)
                    if cleared:
                        try:
                            now = arm_feed.describe(self.arm_feed.snapshot())
                        except arm_feed.FeedbackError:
                            now = before
                        self._arm_log(f"清报警成功（{attempts[-1]}）")
                        return {"ok": True, "online": True, "cleared": True,
                                "before": before["error"], "attempts": attempts,
                                "mode_name": now["mode_name"]}
            except arm_mod.ArmError as exc:
                attempts.append(f"连接: {exc}")
            finally:
                robot.close()
            try:
                after = arm_feed.describe(self.arm_feed.snapshot())
            except arm_feed.FeedbackError:
                after = before
            hint = ("控制器仍报 %d。这类报警通常要人工排除（碰撞物挪开、"
                    "急停/安全门复位、示教器上确认）后才会消；"
                    "必要时在原厂软件里切到「在线模式」清一次日志再切回 TCP。"
                    % after["error"]) if after["error"] else ""
            return {"ok": False, "online": True, "before": before["error"],
                    "error": after["error"], "attempts": attempts,
                    "mode_name": after["mode_name"], "hint": hint}

    def arm_home(self, apply: bool = False, pose_name: Optional[str] = None,
                 force: bool = False, timeout: float = 20.0) -> Dict[str, Any]:
        """归位：机械臂抬到高位。**不动灵巧手**（除非显式给 pose_name）。

        2026-12-09 改：以前归位顺手把手也摆回预设姿态——现场 tune_grasp
        调好的握姿一下就被冲掉了（用户实测撞上）。手里那支笔是握好的，
        归位就只归臂；要连手一起摆走 ``arm_reset``，或显式传 ``pose_name``
        （老调用方兼容，测试也这么用）。

        会先算一条不撞的路径（必要的话先垂直抬起再回高位），
        并且允许手腕**反向解缠**——累计扭转超限时拒绝下发只会把臂卡住。
        """
        cfg = trace2d.config_from_env()
        home = [float(v) for v in cfg.home_joints]
        if pose_name:
            if pose_name not in poses_mod.POSES:
                return {"ok": False, "moved": False, "error": f"没有这个手部姿态: {pose_name}"}
            hand = {"ok": True, "skipped": True, "pose": pose_name}
        else:
            hand = {"ok": True, "skipped": True, "pose": None,
                    "note": "没要手型，手保持现状（调好的握姿不动）"}
        out: Dict[str, Any] = {"ok": True,
                               "arm_joints": [round(v, 3) for v in home],
                               "hand": hand, "moved": False}
        current = self._arm_now()
        plan = self.home_stages(current, cfg)
        out["plan"] = plan.get("plan")
        if plan.get("lift_mm"):
            out["lift_mm"] = plan["lift_mm"]
        if plan.get("clearance_mm") is not None:
            out["clearance_mm"] = plan["clearance_mm"]
        if plan.get("stages") is None:
            out.update({"ok": False, "reason": plan.get("error", "找不到安全归位路径")})
            return out
        out["stages"] = [[round(v, 3) for v in s] for s in plan["stages"]]

        if not apply:
            out["reason"] = "只预览归位计划：未移动机械臂或灵巧手"
            if plan.get("plan") != "direct":
                out["note"] = "真机下发时会走 %d 段（先垂直抬起再回高位）" % len(plan["stages"])
            return out

        denied = self._arm_precheck()
        if denied:
            out.update(denied)
            return out

        if pose_name:
            out["hand"] = self.hand_home(pose_name)
            if not out["hand"].get("ok"):
                return {**out, "ok": False, "error": out["hand"].get("error") or "手部未到位"}
        robot = self._robot()
        done = 0
        try:
            robot.connect()
            cursor = current
            for stage in plan["stages"]:
                planned, info = self._arm_gate(cursor, stage, force=force, unwind=True)
                out["cable"] = info.get("cable")
                if planned is None:
                    out.update({"ok": False,
                                "reason": info.get("error", "安全闸门拒绝"),
                                "stages_done": done})
                    break
                movement = robot.move_joints(planned, wait=True, timeout=timeout)
                if movement is None or movement.get("arrived") is not True:
                    raise arm_mod.ArmError("未确认到达本段目标，停止后续动作")
                cursor = planned
                done += 1
            else:
                out["moved"] = True
                out["stages_done"] = done
        except arm_mod.ArmError as exc:
            out.update({"ok": False, "error": str(exc), "stages_done": done})
        finally:
            robot.close()
        return out

    def arm_reset(self, apply: bool = False, pose_name: Optional[str] = None,
                  force: bool = False, timeout: float = 20.0) -> Dict[str, Any]:
        """重置 / 校准：把臂和「画布 → 纸面」那套假设一起拉回已知基准。

        和 arm_home（只是抬到高处）的区别：重置还要把**运行期攒下来的状态**
        一起清掉，否则下一轮书写会带着上一轮的偏差：

        ① 关节回 home_joints（基准位姿，航线先过安全闸门）；
        ② 手腕累计扭转清零（cable.mark）——不清的话下一轮开口就要绕整圈；
        ③ 手型归设定姿态（夹笔的那一下）；
        ④ 读回实测关节角，和基准逐个比，给出偏差 —— 这是「校准」里可判读的那一半。

        apply=False 时只算计划，不动设备，也不重置走线基准。
        """
        cfg = trace2d.config_from_env()
        home = [float(v) for v in cfg.home_joints]
        out: Dict[str, Any] = {"ok": False, "moved": False,
                               "arm_joints": [round(v, 3) for v in home]}
        base = self.arm_home(apply=apply,
                             pose_name=pose_name or cfg.hand_home_pose,
                             force=force, timeout=timeout)
        out["home"] = base
        out["ok"] = bool(base.get("ok"))
        out["moved"] = bool(base.get("moved"))
        if not out["ok"]:
            out["reason"] = base.get("reason") or base.get("error") or "归位失败，未重置"
            return out

        if not apply:
            out["reason"] = "只预览重置计划：未移动设备或改写走线基准"
            return out

        # ② 累计扭转清零：以当前姿态（真机读实测，离线读模型）作为新的「不缠」基准
        now = [float(v) for v in self._arm_now()]
        self.cable.mark(now)
        out["cable"] = self.cable.state()

        # ④ 实测 vs 基准：偏差小说明臂确实在基准位姿上，映射可以照用
        delta = [round(a - h, 3) for a, h in zip(now, home)]
        out["actual"] = [round(v, 3) for v in now]
        out["delta_deg"] = delta
        out["max_delta_deg"] = round(max(abs(d) for d in delta), 3) if delta else 0.0
        out["source"] = "robot" if self._arm_live() else "model"
        return out

    def hand_home(self, pose_name: Optional[str] = None, *,
                  stop: Optional[threading.Event] = None) -> Dict[str, Any]:
        """把灵巧手摆回某个预设姿态（poses.POSES 里的名字）。

        手夹着笔，执行轨迹期间**不能动**，所以这一步只在下发之前做一次。
        仿真总线同样能走：SimBus.apply 会记录目标角。
        """
        if pose_name in (None, ""):
            pose_name = trace2d.config_from_env().hand_home_pose
        name = str(pose_name)
        if name not in poses_mod.POSES:
            return {"ok": False, "error": "没有这个手部姿态: %s（可用: %s）"
                    % (name, ", ".join(sorted(poses_mod.POSES)))}
        pose = poses_mod.pose_of(name)
        if stop is not None and stop.is_set():
            return {"ok": False, "error": "任务已取消，未提交握姿"}
        result = self.apply(pose, reason="trace:hand-home")
        if result.get("ok") and not poses_mod.wait_pose(self.bus, pose, timeout=6.0, stop=stop):
            result = {"ok": False, "error": "手部姿态未确认到位或任务已取消"}
        return {"ok": bool(result.get("ok")), "pose": name,
                "angles": {int(k): round(float(v.angle), 1) for k, v in pose.items()},
                "error": result.get("error")}

    def arm_trace(self, points: List[Any] = None, cfg: Any = None,
                  apply: bool = False, seed: Optional[List[float]] = None,
                  closed: bool = False, speed: Optional[float] = None,
                  force: bool = False, strokes: Optional[List[Any]] = None,
                  hand_pose: Optional[str] = None,
                  sim: Optional[str] = None, *, preview_token: Optional[str] = None) -> Dict[str, Any]:
        sim = str(sim or "").strip().lower()
        if sim not in ("", "physics"):
            return {"ok": False, "moved": False, "error": "未知回放模式，未执行运动"}
        if apply and not sim and force:
            return {"ok": False, "moved": False, "error": "书写不允许跳过安全检查，请重新预览并正常执行"}
        args = (points, cfg, apply, seed, closed, speed, force, strokes, hand_pose, sim)
        if not apply or sim == "physics":
            return self._arm_trace(*args)
        with self._dispatch_lock:
            job = getattr(self._request_motion, "job", None)
            if job is not None and job.cancelled.is_set():
                return {"ok": False, "moved": False, "cancelled": True, "error": "书写任务已取消"}
            if self._trace_job is not None or self._stopping_arm or (job is None and self._device_request_active):
                return {"ok": False, "moved": False, "code": "arm_busy", "error": "机械臂正在处理另一项任务"}
            if job is None:
                endpoint = (("127.0.0.1", self.arm_port) if self.arm_sim else
                            (self.arm_ip, arm_mod.CONTROL_PORT))
                job = _TraceJob(uuid.uuid4().hex, self.arm_feed, endpoint)
            self._trace_job = job
        out = None
        previous_tracker = getattr(self._request_motion, "cable_plan", None)
        try:
            self._request_motion.cable_plan = copy.deepcopy(self.cable)
            if preview_token is None:
                out = self._arm_trace(*args, job=job)
            else:
                out = self._arm_trace(*args, job=job, preview_token=preview_token)
        finally:
            self._request_motion.cable_plan = previous_tracker
            with self._dispatch_lock:
                self._trace_job = None
                if out is not None:
                    out["job_id"] = job.id
                    if job.cancelled.is_set():
                        out.update(ok=False, cancelled=True, complete=False,
                                   error="书写任务已取消，停稳状态须另查")
        return out

    @contextmanager
    def _trace_gate(self, job: _TraceJob):
        with self._dispatch_lock:
            if (job.cancelled.is_set() or (self._trace_job is not job and self._device_job is not job)
                    or self.arm_feed is not job.feed):
                raise arm_mod.ArmError("书写任务已取消或设备通路已变化")
            if not self._arm_live():
                raise arm_mod.ArmError("机械臂反馈已过期，停止继续投递")
            yield

    def _arm_trace(self, points: List[Any] = None, cfg: Any = None,
                  apply: bool = False, seed: Optional[List[float]] = None,
                  closed: bool = False, speed: Optional[float] = None,
                  force: bool = False, strokes: Optional[List[Any]] = None,
                  hand_pose: Optional[str] = None,
                  sim: Optional[str] = None, *, job: Optional[_TraceJob] = None,
                  preview_token: Optional[str] = None) -> Dict[str, Any]:
        """二维手绘轨迹（单笔 points 或多笔 strokes）→ 关节序列；apply 才动臂。

        规划全部在 trace2d 里做完（画布 → 纸面 → 指尖 → 法兰 → 关节），
        所以「预览看到的关节流」和「下发下去的关节流」是同一份数据，
        不会出现预览一套、真机另一套。

        ``sim="physics"``：只把这条规划交给物理引擎（physsim）回放测力，
        **不连真机、不下发**；返回的 ``out["physics"]`` 里是峰值接触力 /
        稳态拖笔力 / 滑移。需要 ``--sim-physics`` 启动，且装了 mujoco。

        **多段**：每一笔自己重采样、自己反解，笔与笔之间插「竖直抬起 → 空中横移 →
        竖直落下」三段（两个高度：书写 paper_z、抬笔 paper_z + pen_lift_mm）。
        整条计划是**一条**连续指令流，所以真机只连接一次、只接近一次。

        圆角（r）只给**一笔内部**的点，而且不给每笔的收笔点：竖直的抬/落段落带
        圆角会被斜切成弧，落在纸面上的位置就偏了；收笔点带圆角则会冲过笔锋。
        """
        from . import trace2d

        with self._dispatch_lock:
            signing_key = getattr(self._request_motion, "preview_key", self._trace_signing_key)
            feed_identity = id(self.arm_feed)
        conf = cfg if cfg is not None else trace2d.config_from_env()
        if hand_pose:
            conf = dataclasses.replace(conf, hand_home_pose=str(hand_pose))
        fist_area = False
        if conf.workarea_quad:
            area = teach_mod.load()
            if area.corners:
                if area.grip_model != (teach_mod.SIM_FIST if self.sim_only else ""):
                    return {"ok": False, "moved": False, "error": "握笔模型不匹配，请重新示教两角"}
                fist_area = self.sim_only
                if fist_area and (not teach_mod.is_active(area, conf)["active"] or
                                  (conf.tool_roll, conf.tool_pitch, conf.tool_yaw) != teach_mod.SIM_RPY):
                    return {"ok": False, "moved": False, "error": "拳握工作区姿态已变化，请重新应用工作区"}
        shots = strokes if strokes else ([points] if points else [])
        physics_mode = str(sim or "").strip().lower() == "physics"
        if physics_mode:
            # 开关与依赖先拦：没开或没装就别白规划一遍，也省得让人以为在算力
            if not self.physics_sim:
                return {"ok": False,
                        "reason": "物理仿真未启用：用 --sim-physics 启动服务"}
            if physsim_mod is None or not getattr(physsim_mod, "AVAILABLE", False):
                return {"ok": False,
                        "reason": "物理仿真不可用（没装 mujoco）。" + physsim_install_hint()}
        plan = trace2d.trace_strokes_to_joints(shots, conf, seed=seed,
                                               closed=bool(closed))
        self.experiment.event('trace.plan', apply=apply, seed=seed, plan=plan)
        if not plan.get("ok"):
            return plan

        pct = float(speed) if speed not in (None, "") else arm_mod.SAFE_SPEED_FACTOR
        pct = max(1.0, min(100.0, pct))
        kinds = list(plan.get("kinds") or [])
        stroke_of = list(plan.get("stroke_of") or [])
        zs = [float(s.get("z", conf.paper_z)) for s in plan["steps"]]
        joints = [list(s["joints"]) for s in plan["steps"]]
        n_write = kinds.count(trace2d.KIND_WRITE)
        signed_plan = json.dumps({"steps": plan["steps"], "paper": plan["paper_points"],
                                  "config": dataclasses.asdict(conf), "feed": feed_identity,
                                  "speed": pct, "force": force},
                                 sort_keys=True, separators=(",", ":")).encode("utf-8")
        token = hmac.new(signing_key, signed_plan, hashlib.sha256).hexdigest()
        with self._dispatch_lock:
            if signing_key != self._trace_signing_key or feed_identity != id(self.arm_feed):
                return {"ok": False, "moved": False, "error": "规划期间设备或参数已改变，请重新预览"}
        if apply and not physics_mode and preview_token is not None and (
                not isinstance(preview_token, str) or not hmac.compare_digest(token, preview_token)):
            return {"ok": False, "moved": False, "error": "轨迹或设备通路已改变，请重新预览"}
        out: Dict[str, Any] = {
            "preview_token": token,
            "ok": True,
            "moved": False,
            "speed_factor": pct,
            "config": plan["config"],
            "report": plan["report"],
            "warnings": plan.get("warnings", []),
            "canvas_points": plan.get("canvas_points", []),
            "paper_points": plan.get("paper_points", []),
            "tip_path": plan.get("tip_path", []),
            "n_strokes": plan.get("n_strokes", 1),
            "z_write": plan.get("z_write"),
            "z_travel": plan.get("z_travel"),
            "kinds": kinds,
            "stroke_of": stroke_of,
            "steps": plan["steps"],
        }

        if fist_area:
            # 内部 IK 仍走法兰空间。只把输出给网页的路线还原为实际模型笔尖轨迹。
            offset = teach_mod.sim_tip_delta(teach_mod.SIM_RPY)
            out["tip_path"] = [[round(v, 3) for v in pengrip.tip_world(kin.fk(s["joints"]), teach_mod.SIM_TIP_MM)]
                               for s in out["steps"]]
            for key in ("z_write", "z_travel"):
                if out[key] is not None:
                    out[key] = round(out[key] + offset[2], 3)
            out["grip_model"] = teach_mod.SIM_FIST
            if physics_mode:
                return {"ok": False, "moved": False, "reason": "旧轴向物理模型不适用于拳握，请使用三维预览"}

        if physics_mode:
            # 同一条规划交给物理引擎回放：plan 是上面 preview 用的**同一份**
            # （replay_stroke 收到 plan 就不再内部重规划），力/滑移量的是
            # 用户看到的那条线。physsim 的接口见 handlink/physsim.py。
            try:
                physics = physsim_mod.replay_stroke(conf, shots, plan=plan)
            except Exception as exc:      # 引擎内部报错不该把服务打成 500
                return {"ok": False, "reason": "物理仿真失败：%s" % exc}
            out["physics"] = physics
            out["moved"] = False
            if not physics.get("ok"):
                # 引擎内部失败（规划/建模型等）不能冒充成功：带上原因，
                # 物理数据仍挂在 out["physics"] 里供排查。
                out["ok"] = False
                out["reason"] = ("物理仿真失败：%s"
                                 % (physics.get("error")
                                    or "；".join(physics.get("warnings") or [])[:200]
                                    or "未知"))
                return out
            out["reason"] = "物理仿真（未下发真机）"
            return out

        if not apply:
            self.arm_sim_joints = list(joints[-1])
            out["reason"] = "preview（没下发）"
            return out

        report = plan["report"]
        if report.get("failed") or report.get("outside_region"):
            out.update(ok=False, reason="轨迹含反解失败或越界的点，只能预览，未下发")
            return out
        if any(abs(a - b) > 30.0 for prev, nxt in zip(joints, joints[1:])
               for a, b in zip(prev, nxt)):
            out.update(ok=False, reason="轨迹关节角突变超过 30°，未下发；请缩小范围或重新标定")
            return out

        denied = self._arm_precheck()
        if denied:
            out.update(denied)
            return out

        described = arm_feed.describe(self.arm_feed.snapshot())
        current = [float(v) for v in described["joints"]]
        cur_pose = [float(v) for v in described["pose"]]
        unwind_target = None
        if getattr(conf, "wrist_unwind", True):
            j6 = current[5]
            limit = float(getattr(conf, "wrist_limit_deg", 170.0) or 170.0)
            wrapped = j6 - 360.0 * round(j6 / 360.0)
            if abs(j6) > limit and wrapped != j6:
                target = current[:5] + [wrapped]
                approved, info = self._arm_gate(current, target, force=False, unwind=True)
                if approved is None or any(abs(a - b) > 0.01 for a, b in zip(approved, target)):
                    out.update(ok=False, reason="手腕归中未获安全检查批准：" + (info.get("error") or "关节分支不一致"))
                    return out
                unwind_target = target
                out["wrist_unwind"] = {"before": round(j6, 3), "after": round(wrapped, 3)}
                current = target

        # MovL 收的是笛卡尔位姿，不是关节角：用同一份纸面点重新算法兰位姿，
        # 高度按每个点的 kind 取（书写点贴纸，抬笔/横移点在高处）。
        poses = [trace2d.tip_to_flange(p[0], p[1], zs[i], conf)
                 for i, p in enumerate(plan["paper_points"])]

        # 「安全地走到起点」，不绕去一个固定归位位姿：
        #   ① 竖直抬到安全高度（x/y 不动，只抬 z）
        #   ② 平移到起点正上方（保持安全高度）
        #   ③ 竖直落到起点
        # 竖直段比斜线安全：不会贴着桌面上方横扫过去；而且省掉一次多余的大动作。
        # 三段全都要过安全闸门，任何一段不过就压根不开连接。
        approach: List[Tuple[str, List[float]]] = []
        home = None
        if getattr(conf, "home_enabled", False):
            home = [float(v) for v in conf.home_joints]
            home_planned, home_info = self._arm_gate(current, home, force=force)
            out["home"] = {"joints": home_planned, "clearance": home_info.get("clearance")}
            if home_planned is None:
                out.update({"ok": False,
                            "reason": "归位被安全闸门拒绝：" + home_info.get("error", "")})
                return out
            home = home_planned
        elif poses:
            lift = float(getattr(conf, "approach_lift_mm", 80.0) or 0.0)
            safe_z = poses[0][2] + lift
            tail = list(poses[0][3:])          # 接近段就用起点的姿态，落下去时不带扭腕
            if cur_pose[2] < safe_z - 1.0:
                approach.append(("抬到安全高度",
                                 [cur_pose[0], cur_pose[1], safe_z] + tail))
            approach.append(("移到起点上方",
                             [poses[0][0], poses[0][1], safe_z] + tail))

        checked: List[Dict[str, Any]] = []
        prev_joints = home or current
        for label, pose in approach:
            solved = self._pick_branch(pose, prev_joints,
                                       iters=int(getattr(conf, "ik_iters", 60)))
            if solved is None:
                # 接近点解不出来（例如正好在基座正上方这种奇异位）：整段接近作废，
                # 退回「从当前位置直接走向起点」，那一段仍然要过闸门，不会盲动。
                out.setdefault("warnings", []).append(
                    "%s 反解失败，改为直接走向起点" % label)
                checked = []
                prev_joints = home or current
                break
            planned, info = self._arm_gate(prev_joints, solved, force=force)
            if planned is None:
                out.update({"ok": False,
                            "reason": "%s 被安全闸门拒绝：%s" % (label, info.get("error", ""))})
                return out
            checked.append({"label": label, "pose": [round(v, 3) for v in pose],
                            "joints": [round(v, 3) for v in planned],
                            "clearance": info.get("clearance")})
            prev_joints = planned
        out["approach"] = checked

        # 批准整条规划关节路径（含笔内、回锋和末点）。这是几何检查，
        # 不能替代控制器笛卡尔插补的分支与路径验证。
        gates: List[Dict[str, Any]] = []
        worst: Optional[float] = None
        for i, target in enumerate(joints):
            if job and job.cancelled.is_set():
                return {**out, "ok": False, "error": "轨迹检验期间已取消"}
            planned, info = self._arm_gate(prev_joints, target, force=force)
            clear = info.get("clearance") or {}
            if clear.get("min_m") is not None:
                worst = clear["min_m"] if worst is None else min(worst, clear["min_m"])
            stroke = stroke_of[i] if i < len(stroke_of) else None
            gates.append({"point": i, "kind": kinds[i], "stroke": stroke, "clearance": clear})
            if planned is None:
                which = stroke + 1 if stroke is not None else 1
                out.update(ok=False, reason="第 %d 笔（第 %d 点）被安全闸门拒绝：%s"
                           % (which, i, info.get("error", "")))
                return out
            if any(abs(a - b) > 0.01 for a, b in zip(planned, target)):
                out.update(ok=False, reason=f"第 {i} 点安全检查调整了关节分支，原计划未下发")
                return out
            prev_joints = planned
        out["gates"] = gates
        out["entry_clearance"] = ({"min_m": worst} if worst is not None else None)

        robot = self._robot()
        if job is not None:
            robot._dispatch_gate = lambda: self._trace_gate(job)
        done = 0
        marks: List[Tuple[str, float]] = []

        def mark(label: str) -> None:
            marks.append((label, round(time.time() - t_start, 2)))

        def check_job() -> None:
            if job is not None:
                with self._trace_gate(job):
                    pass

        def move_to(joints: Sequence[float], label: str, timeout: float) -> None:
            check_job()
            out["motion_attempted"] = True
            result = robot.move_joints(joints, wait=True, timeout=timeout)
            if not isinstance(result, dict) or result.get("arrived") is not True:
                raise arm_mod.ArmError(f"{label}：{timeout:g} 秒内未到位，已中止书写")

        t_start = time.time()
        try:
            check_job()
            robot.connect()
            mark("connect")
            robot.speed_factor(pct)
            if unwind_target is not None:
                move_to(unwind_target, "手腕归中", timeout=25.0)
            # ① 归位（只有显式打开 home_enabled 才走这条老路）
            if home is not None:
                move_to(home, "归位", timeout=20.0)
                out["homed"] = True
            else:
                # ② 安全接近：抬升 → 平移 → （手归位）→ 落到起点。
                #    **用关节角下发（MovJ）而不是位姿**：闸门校验的是关节路径，
                #    发位姿等于把「选哪一支解」交给控制器——控制器会挑离当前最近的
                #    那支，未必是闸门校验过的那支。2026-12-01 在 VirtualDobot 上实测：
                #    从归位姿态发 MovL 去起点，控制器选了另一支，落地后自碰撞
                #    -268 mm（Link2 ↔ 桌面），而闸门算的是 +59 mm。
                for step in checked:
                    move_to(step["joints"], step["label"], timeout=25.0)
            mark("approach")
            # ③ 手也归位到设定姿态（夹住笔的那一下）。之后整段书写不再动它。
            if getattr(conf, "hand_home_enabled", False):
                check_job()
                out["hand_home"] = self.hand_home(conf.hand_home_pose, stop=job.cancelled if job else None)
                if not out["hand_home"].get("ok"):
                    raise arm_mod.ArmError(out["hand_home"].get("error") or "握姿未确认，已中止书写")
            # ④ 起点：用**关节角**过去，不用位姿。
            #    MovL 收位姿、由控制器自己解 IK，它选的那一支可能和闸门校验的、
            #    也和后面逐点 MovL 延续的那一支不是同一个；一旦跳支管，后面整条
            #    轨迹都会在错误的支管上继续（实测就是撞桌子的那支）。
            #    MovJ 收关节角，走哪一支是我们说了算，和闸门完全一致。
            if joints:
                move_to(joints[0], "轨迹起点", timeout=25.0)
                done = 1
            mark("start")
            # ⑤ 逐点走笛卡尔直线。**不再分批**：老代码「发 20 条 → 等这一批走到位」
            #    每批尾点都是 cp=0，臂在每批末尾减速停住再重新加速，所以一抖一抖的。
            #    现在只允许单笔内部的书写点带速穿过，抬落笔和笔画边界不做平滑；
            #    同时「边执行边下发」，用算法队列 ID 节流：下发时记下 ResultID，当
            #    GetCurrentCommandID() 落后超过窗口就等着，队列里永远只有几十条。
            cp = max(0, min(int(getattr(conf, "smooth_cp", 30) or 0), 100))
            window = max(1, min(24, int(getattr(conf, "batch_size", 40) or 40)))
            # 圆角用 cp（百分比）还是 r（绝对毫米）。慢速书写时 cp 圆出来的角很小，
            # 一卡一卡的感觉多半来自这里；r 不随速度缩水，低速下更靠得住。
            blend_r = float(getattr(conf, "blend_r_mm", 0) or 0)
            # 几何上圆角半径不能超过相邻段长的一半，否则控制器直接 -1（命令执行失败）。
            # 关键是这是**逐点**的事：一条笔画的首尾段常常比中段短，拿整条轨迹的名义
            # 点距去算一个统一上限，会让短段上的点全被拒（退回 cp=0 停车）。
            last = len(poses) - 1
            seg_len = [math.dist(poses[i][:3], poses[i + 1][:3])
                       for i in range(len(poses) - 1)]
            def can_blend(pos: int) -> bool:
                # 两种平滑都只用于单笔内部；抬落笔、其他非书写点和笔端都不混合。
                return (0 < pos < last
                        and all(kinds[i] == trace2d.KIND_WRITE
                                and stroke_of[i] == stroke_of[pos]
                                for i in (pos - 1, pos, pos + 1)))

            def radius_at(pos: int) -> int:
                """线上的整数半径也不得超过相邻较短段的 45%。"""
                if blend_r <= 0 or not can_blend(pos):
                    return 0
                return math.floor(min(blend_r, 0.45 * min(seg_len[pos - 1], seg_len[pos])))

            # 汇报用：整条轨迹里实际用到的最小圆角（0 表示全部退回停车）
            used = [radius_at(i) for i in range(1, last)] if last > 1 else []
            blend_r_report = min(used) if used else 0.0
            accel = int(getattr(conf, "accel_pct", 0) or 0)
            cmd_id = 0
            throttle = "on"
            fallback = 0
            stops = 0
            # 规划关节连续不等于控制器选择同一 IK 分支。
            for i, pose in enumerate(poses[1:], start=1):
                check_job()
                if i == last:
                    # 尾点必须 cp=0：收笔时要在纸上停住，不能冲出去。
                    cmd_id = robot.movl_cp(pose, 0)
                    stops += 1
                elif radius_at(i) > 0:
                    try:
                        cmd_id = robot.movl_r(pose, radius_at(i), accel or None)
                    except arm_mod.ArmCommandRejected as exc:
                        # Never retry on communication ambiguity or cancellation.
                        if exc.code != -1:
                            raise
                        # 控制器回 -1（命令执行失败）：多半是这个点的几何吃不下这么
                        # 大的圆角。**一个点圆不了不该废掉整条笔画**，这一点退回停车走，
                        # 继续往下发；最后的 dispatch.blend_fallback 会报有几个点退了。
                        cmd_id = robot.movl_cp(pose, 0)
                        fallback += 1
                        stops += 1
                        if "blend_warning" not in out:
                            out["blend_warning"] = ("第 %d 点圆角被拒，已退回停车：%s"
                                                    % (i, str(exc)[:120]))
                else:
                    point_cp = cp if blend_r <= 0 and can_blend(i) else 0
                    cmd_id = robot.movl_cp(pose, point_cp)
                    if point_cp == 0:
                        stops += 1
                done += 1
                if cmd_id and done >= window:
                    # Confirm space before the next write; loss of queue visibility
                    # must not silently disable the dispatch limit.
                    deadline = time.monotonic() + 15.0
                    try:
                        while True:
                            check_job()
                            if robot.current_cmd_id() >= cmd_id - window + 1:
                                break
                            if time.monotonic() >= deadline:
                                raise arm_mod.ArmError("队列迟迟未推进，停止继续投递")
                            time.sleep(0.01)
                    except AttributeError as exc:
                        raise arm_mod.ArmError("无法确认队列状态，停止继续投递") from exc
            out["dispatch"] = {"cp": cp, "window": window, "points": done,
                               "throttle": throttle,
                               "blend": ("r=%.1fmm" % blend_r_report) if blend_r_report > 0
                                        else ("cp=%d" % cp),
                               "blend_fallback": fallback,
                               "accel": accel or None,
                               "strokes": plan.get("n_strokes", 1),
                               "write": n_write,
                               "air": len(joints) - n_write,
                               "stops": stops,
                               "branch_jumps": 0}
            mark("write")
            if done > 1:
                # 收笔：等最后一条执行完 *并且* 臂停稳（RobotMode()==5）。
                span = math.dist(poses[max(0, last - window)][:3], poses[last][:3])
                tail_s = max(15.0, span / 5.0 + 10.0)    # 5 mm/s 的保守估计
                if not robot.wait_cmd_id(cmd_id, timeout=tail_s):
                    raise arm_mod.ArmError(
                        "轨迹下发完但 %.0f s 内没收笔（已发 %d/%d 点）——"
                        "可能是速度因子太低、路径被挡或发生报警"
                        % (tail_s, done, len(poses)))
            final_joints = joints[-1]
            if self.sim_only:
                feed = job.feed if job else self.arm_feed
                seen = feed.frames
                deadline = time.monotonic() + 0.75
                while feed.frames <= seen:
                    check_job()
                    if time.monotonic() >= deadline:
                        raise arm_mod.ArmError("收笔后未收到新的拟真反馈")
                    time.sleep(0.01)
                check_job()
                frame = feed.snapshot()
                actual_pose = frame["ToolVectorActual"]
                error_mm = math.dist(actual_pose[:3], poses[-1][:3])
                if frame["RunningStatus"] != 0 or not math.isfinite(error_mm) or error_mm > 2.0:
                    raise arm_mod.ArmError("拟真末点未确认到位（位置误差 %.2f mm）" % error_mm)
                final_joints = list(frame["QActual"])
                out["final_feedback"] = {"position_error_mm": round(error_mm, 3),
                                         "source": "sim"}
            out["moved"] = True
            out["complete"] = "final_feedback" in out
            out["steps_done"] = done
            out["joints"] = [round(v, 3) for v in final_joints]
            self.arm_sim_joints = list(final_joints)
        except arm_mod.ArmError as exc:
            out["ok"] = False
            out["error"] = str(exc)
            out["steps_done"] = done
            out["complete"] = False
            if out.get("motion_attempted"):
                out["moved"] = None
                out["motion_status"] = "partial_or_unknown"
            if job is None or not job.cancelled.is_set():
                try:
                    robot.stop()
                except arm_mod.ArmError:
                    pass
        finally:
            mark("close")
            out["timings"] = {k: v for k, v in marks}
            robot.close()
        return out

    def _pen_state(self):
        body = pengrip.state()
        if self.sim_only:
            body["configured_grip"] = body["grip"]
            body["grip"] = {"name": teach_mod.SIM_FIST, "source": "sim_model",
                            "tip_tool": list(teach_mod.SIM_TIP_MM), "axis_tool": [-1, 0, 0],
                            "axis_calibrated": False, "samples": 0}
        try:
            pose = self._flange_pose([float(v) for v in self._arm_now()])
            body["current_pose"] = [round(v, 3) for v in pose]
            tip = teach_mod.SIM_TIP_MM if self.sim_only else pengrip.load().tip_tool
            body["current_tip_z"] = round(pengrip.tip_world(pose, tip)[2], 3)
        except (ValueError, TypeError, IndexError, arm_feed.FeedbackError):
            pass
        body["live"] = bool(self._arm_live())
        return body

    @staticmethod
    def _flange_pose(joints: Sequence[float]) -> List[float]:
        """关节角 → 法兰位姿 [x, y, z, rx, ry, rz]（毫米 / 度）。"""
        p, R = kin.flange(joints)
        r, pt, y = kin.matrix_to_rpy(R)
        return [p[0] * 1000.0, p[1] * 1000.0, p[2] * 1000.0,
                math.degrees(r), math.degrees(pt), math.degrees(y)]

    def _arm_now(self) -> List[float]:
        """当前关节角：真机在线读 30004，否则用视图里的仿真值。"""
        if self._arm_live():
            try:
                return [float(v) for v in self.arm_feed.snapshot()["QActual"]]
            except arm_feed.FeedbackError:
                pass
        return [float(v) for v in self.arm_sim_joints]

    def arm_action(self, name: str, apply: bool = False,
                   start: Optional[List[float]] = None,
                   speed: Optional[float] = None, force: bool = False,
                   timeout: float = 20.0, **params: Any) -> Dict[str, Any]:
        """跑一条组动作（``handlink/arm_actions.py``），一段一段地走。

        * ``apply=False``：只把计划算出来，并把视图挪到最后一帧（和 ``/arm/joints``
          的 preview 一样，方便网页先看动画），不发任何指令。
        * ``apply=True``：真机在线且已使能才会动。**每一段**都过
          :meth:`_arm_gate`（手腕防缠 + 安全间距 + 视觉时效），任一段不过就
          ``Stop()`` 停在原地，响应里带 ``steps_done`` 说明做到哪了。

        起点默认是「现在这个姿态」，所以挥手从哪开始都能做；``start`` 只给调试和
        测试用（比如指定从某个姿态复现）。
        """
        seed = self._arm_now() if start is None else [float(v) for v in start]
        if len(seed) != 6:
            return {"ok": False, "error": "start 需要 6 个关节角"}
        try:
            moves = arm_actions.build(name, seed, **params)
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        issues = arm_actions.validate(moves)
        errors = [i["message"] for i in issues if i["level"] == "error"]
        pct = float(speed) if speed not in (None, "") else arm_mod.SAFE_SPEED_FACTOR
        pct = max(1.0, min(100.0, pct))
        out: Dict[str, Any] = {
            "ok": not errors,
            "action": name,
            "label": arm_actions.ACTIONS.get(name, {}).get("label", name),
            "start": [round(v, 3) for v in seed],
            "steps": [m.as_dict() for m in moves],
            "plan": arm_actions.describe(moves, seed, pct),
            "estimate_s": arm_actions.estimate_seconds(moves, seed, pct),
            "issues": issues,
            "moved": False,
        }
        if errors:
            out["error"] = "；".join(errors)
            return out
        if not apply:
            self.arm_sim_joints = [float(v) for v in moves[-1].joints]
            out["reason"] = "preview（没下发）"
            return out
        denied = self._arm_precheck()
        if denied:
            out.update(denied)
            return out

        robot = self._robot()
        done: List[Dict[str, Any]] = []
        min_mm: Optional[float] = None
        out["speed_factor"] = pct
        # 新动作开始：把上一次 /arm/stop 的停止标记清掉，否则第一段就被自己拦住。
        self._arm_stop.clear()
        try:
            robot.connect()
            robot.speed_factor(pct)
            for i, move in enumerate(moves, 1):
                # 每段之间检查一次：/arm/stop 之后不许"停了一段又自己接着走下一段"。
                if self._arm_stop.is_set():
                    out.update({"ok": False, "stopped": True, "step": i,
                                "error": "收到停止指令，已停在当前段落",
                                "steps_done": done})
                    try:
                        robot.stop()
                    except arm_mod.ArmError:
                        pass
                    break
                current = self._arm_now()
                planned, info = self._arm_gate(current, move.joints, force=force)
                if planned is None:
                    out.update({"ok": False, "step": i, "label_step": move.label,
                                "error": info.get("error", "安全闸门拒绝"),
                                "steps_done": done})
                    try:
                        robot.stop()
                    except arm_mod.ArmError:
                        pass
                    break
                path = info.get("clearance") or {}
                if path.get("min_m") is not None:
                    mm = float(path["min_m"]) * 1000.0
                    min_mm = mm if min_mm is None else min(min_mm, mm)
                movement = robot.move_joints(planned, wait=True, timeout=timeout)
                if movement is None or movement.get("arrived") is not True:
                    raise arm_mod.ArmError("未确认到达本段目标，停止后续动作")
                done.append({"step": i, "label": move.label,
                             "joints": [round(v, 3) for v in planned],
                             "hold_ms": int(move.hold_ms)})
                # MovJ 的到位判据到得比 30004 的 RunningStatus 早，停一下再查下一段，
                # 不然下一段会被「臂正在运动」误挡。
                time.sleep(arm_actions.SETTLE_S + move.hold_ms / 1000.0)
            else:
                out.update({"ok": True, "steps_done": done})
        except arm_mod.ArmError as exc:
            out.update({"ok": False, "error": str(exc), "steps_done": done})
            try:
                robot.stop()
            except arm_mod.ArmError:
                pass
        finally:
            robot.close()
        out["moved"] = bool(done)
        out["complete"] = len(done) == len(moves)
        if min_mm is not None:
            out["min_clearance_mm"] = round(min_mm)
        last = done[-1]["joints"] if done else moves[-1].joints
        self.arm_sim_joints = [float(v) for v in last]
        return out


# ---------------------------------------------------------------- HTTP

class Handler(BaseHTTPRequestHandler):
    app: App
    server_version = "handlink/0.1"

    def log_message(self, fmt: str, *args: Any) -> None:  # 静音
        pass

    # -- 工具 -------------------------------------------------------------
    def _send(self, code: int, obj: Any) -> None:
        job = getattr(self.app._request_motion, "job", None)
        if job is not None and isinstance(obj, dict):
            with self.app._dispatch_lock:
                obj = {**obj, "job_id": job.id}
                if job.cancelled.is_set():
                    code = 409
                    obj.update(ok=False, complete=False, cancelled=True,
                               error="设备操作已取消，停稳状态须另查")
                # Linearize the result before writing it to the HTTP connection.
                self.app._device_job = None
        recorder = getattr(self, '_experiment', None)
        if recorder:
            recorder.http('http.response', obj, status=code)
        body = json.dumps(obj, ensure_ascii=False, indent=2).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_html(self, html: str) -> None:
        if self.path.split('?', 1)[0].rstrip('/') in ('/arm3d', '/trace', '/demo', '/camera', '/vision', '/sim/debug'):
            from .experiment_ui import SCRIPT
            charset = '<meta charset="utf-8">'
            html = html.replace(charset, charset + SCRIPT, 1)
        body = html.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_bytes(self, body: bytes, content_type: str, filename: str = "") -> None:
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if filename:
            self.send_header("Content-Disposition", f'inline; filename="{filename}"')
        self.end_headers()
        self.wfile.write(body)

    def _query(self) -> Dict[str, str]:
        raw = self.path.split("?", 1)
        if len(raw) < 2:
            return {}
        out: Dict[str, str] = {}
        for item in raw[1].split("&"):
            if "=" in item:
                k, v = item.split("=", 1)
                out[k] = v
        return out

    def _send_mjpeg(self) -> None:
        """multipart/x-mixed-replace 推流：浏览器 <img> 直接就能显示。"""
        cam = self.app.camera
        if not cam.running:
            return self._send(503, {"ok": False, "error": "摄像头没打开"})
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.end_headers()
        last = -1
        try:
            while True:
                seq, jpg = cam.wait_frame(last, timeout=1.0)
                if jpg is None:
                    if not cam.running:
                        break
                    time.sleep(0.02)      # 还没编出第一帧，别空转
                    continue
                if seq == last:
                    continue
                last = seq
                head = (f"--frame\r\nContent-Type: image/jpeg\r\n"
                        f"Content-Length: {len(jpg)}\r\n\r\n").encode()
                self.wfile.write(head)
                self.wfile.write(jpg)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
        except Exception:
            pass          # 客户端关页面了（BrokenPipe / 已关闭的 socket），正常收场
        self.close_connection = True

    def _body(self) -> Dict[str, Any]:
        length = int(self.headers.get("Content-Length") or 0)
        if not length:
            return {}
        raw = self.rfile.read(length)
        try:
            data = json.loads(raw.decode("utf-8"))
        except json.JSONDecodeError as exc:
            raise ValueError(f"请求体不是合法 JSON: {exc}") from exc
        if not isinstance(data, dict):
            raise ValueError("请求体必须是 JSON 对象")
        if getattr(self, '_experiment', None):
            self._experiment.http('http.input', data)
        return data

    def _experiment_api(self, path, post):
        # No external origins, including blind cross-site form submissions.
        origin = self.headers.get('Origin')
        if origin and origin not in ('http://' + self.headers.get('Host', ''), 'https://' + self.headers.get('Host', '')):
            return self._send(403, {'ok': False, 'error': '仅限同源页面'})
        app = self.app
        if path.startswith('/experiment/sim/'):
            path = path.replace('/experiment/sim/', '/experiment/', 1)
            with app._sim_guard:
                app = app.isolated_sim()
            if not app:
                return self._send(409, {'ok': False, 'active': False, 'error': '拟真尚未进入'})
        rec = app.experiment
        if not post and path == '/experiment/status':
            return self._send(200, rec.status())
        if not post or path not in ('/experiment/start', '/experiment/stop', '/experiment/events'):
            return self._send(404, {'ok': False, 'error': '无此记录接口'})
        if not 0 <= int(self.headers.get('Content-Length') or 0) <= 65536:
            return self._send(413, {'ok': False, 'error': '事件批次过大'})
        if self.headers.get_content_type() != 'application/json':
            return self._send(415, {'ok': False, 'error': '仅接受 JSON'})
        data = self._body()
        if path == '/experiment/events':
            return self._send(200, rec.browser(data.get('id'), data.get('events')))
        operation = rec.start if path.endswith('/start') else lambda: rec.stop(data.get('id'))
        try:
            if app.sim_only:
                with config_scope(app.workdir / 'config'):
                    result = operation()
            else:
                result = operation()
        except (ValueError, OSError) as exc:
            return self._send(409, {**rec.status(), 'ok': False, 'error': str(exc)})
        return self._send(200, result)

    def _observe_request(self, path):
        rec = self.app.experiment
        if rec.current and not rec.current.finished.is_set():
            self._experiment = rec
            rec.begin(path, self.headers.get('X-Experiment-Action', ''), self.command)

    # -- 路由 -------------------------------------------------------------
    def do_GET(self) -> None:
        try:
            if self.app.sim_only:
                with config_scope(self.app.workdir / "config"):
                    self._route_get()
            else:
                self._route_get()
        except Exception as exc:
            self._send(500, {"ok": False, "error": str(exc)})

    def do_POST(self) -> None:
        try:
            if self.app.sim_only:
                with config_scope(self.app.workdir / "config"):
                    self._route_post()
            else:
                self._route_post()
        except ValueError as exc:
            self._send(400, {"ok": False, "error": str(exc)})
        except Exception as exc:
            if getattr(self, '_experiment', None):
                import traceback
                self._experiment.http('http.exception', traceback.format_exc()[-2048:])
            self._send(500, {"ok": False, "error": str(exc)})

    _SIM_GET = frozenset(("/arm/model", "/arm/cell", "/arm/state", "/arm/poses",
                          "/arm/actions", "/arm/record", "/arm/trace/config",
                          "/scene/state", "/teach/state", "/pen/state"))
    _SIM_POST = frozenset(("/arm/poses", "/arm/poses/delete", "/arm/stop", "/arm/drag",
                           "/arm/enable", "/arm/check", "/arm/joints", "/arm/text",
                           "/arm/trace", "/arm/action", "/arm/home", "/arm/reset",
                           "/arm/trace/config", "/arm/cable/mark", "/arm/record/start",
                           "/arm/record/capture", "/arm/record/undo", "/arm/record/clear",
                           "/arm/record/save", "/arm/record/delete", "/arm/record/play",
                           "/teach/corner", "/teach/sim-corner", "/teach/solve", "/teach/apply", "/teach/forget",
                           "/teach/clear", "/teach/height", "/pen/upright", "/pen/grasp",
                           "/pen/tune", "/pen/calibrate", "/pen/verify", "/pen/state", "/action"))

    def _sim_conflict(self, error: str = "拟真会话已失效，请重新进入") -> None:
        return self._send(409, {"ok": False, "code": "sim_epoch_mismatch", "error": error})

    def _route_sim(self, *, post: bool) -> None:
        parent = self.app
        original = self.path
        local = original[len("/sim/api"):]
        allowed = self._SIM_POST if post else self._SIM_GET
        if local.split("?", 1)[0] not in allowed:
            if post:
                # Read the request body before replying so closing the socket does
                # not discard the response on Windows. Never dispatch this path.
                try:
                    self._body()
                except ValueError:
                    pass
            return self._send(404, {"ok": False, "error": "拟真接口不开放此操作"})
        with parent._sim_guard:
            child = parent.isolated_sim()
            epoch = self.headers.get("X-Handlink-Sim-Epoch")
            valid = bool(child and child.arm_sim and epoch and epoch == parent._sim_epoch)
            if valid:
                parent._sim_active += 1
        if not valid:
            if post:
                try:
                    self._body()
                except ValueError:
                    pass
            return self._sim_conflict()
        try:
            self.app, self.path = child, local
            with config_scope(child.workdir / "config"):
                if post:
                    return self._route_post()
                return self._route_get()
        finally:
            self.app, self.path = parent, original
            with parent._sim_guard:
                parent._sim_active -= 1

    def _route_get(self) -> None:
        app = self.app
        path = self.path.split("?", 1)[0]
        if path.startswith('/experiment/'):
            return self._experiment_api(path, False)
        if path.startswith("/sim/api/"):
            return self._route_sim(post=False)
        if self.headers.get('X-Experiment-Action'):
            self._observe_request(path)
        if app.sim_only and path.startswith(("/camera/", "/camera.mjpg", "/vision/",
                                             "/audio/", "/glove/", "/ai/")):
            return self._send(404, {"ok": False, "error": "纯拟真模式不访问实体采集或外部服务"})
        if path in ("/demo", "/demo/"):
            return self._send_html(webui.HTML)
        if path in ("/camera", "/camera/"):
            return self._send_html(camui.HTML)
        if path in ("/arm3d", "/arm3d/"):
            return self._send_html(armview.HTML)
        if path in ("/trace", "/trace/"):
            # 显式入口：/trace 就是"二维手绘轨迹"那一版 arm3d（同一个页面，
            # 打开时自动把轨迹卡片滚到眼前）。单独一条 URL 便于挂到菜单/扫码。
            return self._send_html(armview.HTML.replace(
                "<script type=\"module\">",
                "<script>history.replaceState(null,'','/arm3d?panel=trace');</script>"
                "<script type=\"module\">", 1))
        if path in ("/vision", "/vision/"):
            return self._send_html(cubeui.HTML)
        if path in ("/sim", "/sim/"):
            # 拟真环境独立入口：常驻虚拟 Nova 5 的状态页 + 进出拟真 + 自检
            return self._send_html(simview.HTML)
        if path in ("/sim/debug", "/sim/debug/"):
            # 拟真调试页 = arm3d 的拟真模式：所有按钮照旧，但驱动的是常驻拟真，
            # 顶栏显示「拟真」而不是「真机」，真机确认弹窗全部跳过
            return self._send_html(armview.HTML.replace(
                "<script type=\"module\">",
                "<script>window.SIM_MODE = true;</script>"
                "<script type=\"module\">", 1))
        if path == "/sim/state":
            return self._send(200, app.sim_status())
        if path == "/vision/state":
            return self._send(200, app.cube.state())
        if path == "/vision/snapshot.png":
            frame = app.camera.read_raw()
            if frame is None:
                return self._send(404, {"ok": False, "error": "没有画面（先打开摄像头）"})
            try:
                png = app.cube.annotated_png(frame)
            except Exception as exc:            # noqa: BLE001
                return self._send(500, {"ok": False, "error": str(exc)})
            return self._send_bytes(png, "image/png", "cube-vision.png")
        if path.startswith("/static/"):
            rel = path[len("/static/"):]
            base = Path(__file__).resolve().parent / "static"
            target = (base / rel).resolve()
            if (not rel or ".." in rel or not str(target).startswith(str(base))
                    or not target.is_file()):
                return self._send(404, {"ok": False, "error": f"没有这个静态文件: {rel}"})
            suffix = target.suffix.lower()
            ctype = {".js": "application/javascript", ".css": "text/css",
                     ".json": "application/json", ".stl": "model/stl",
                     ".png": "image/png", ".html": "text/html; charset=utf-8",
                     }.get(suffix, "application/octet-stream")
            return self._send_bytes(target.read_bytes(), ctype, target.name)
        if path == "/arm/model":
            return self._send(200, {"ok": True, **kin.model_dict()})
        if path == "/arm/cell":
            # ?live=1 返回「静态工位 + 相机看到的物体」，和下发闸门用的是同一份。
            live = self._query().get("live") in ("1", "true", "yes")
            return self._send(200, {"ok": True,
                                    **cell_mod.cell_dict(app.scene.cell() if live else None)})
        if path == "/scene/state":
            cam = app.camera.state()
            return self._send(200, {
                **app.scene.state(),
                "camera": {"running": bool(cam.get("running")), "fps": cam.get("fps", 0.0),
                           "size": [cam.get("width", 0), cam.get("height", 0)]},
                "hub": app.scene_summary()["hub"],
                "scan": app.scan.state(),
            })
        if path == "/scene/scan":
            return self._send(200, {**app.scan.state(),
                                    "summary": app.scene.summary(),
                                    "hub": app.scene_summary()["hub"]})
        if path == "/scene/scan/annotated.jpg":
            frame = app.camera.read_raw()
            jpg = app.scan.annotate(frame) if frame is not None else None
            if jpg is None:
                return self._send(404, {"ok": False, "error": "没有画面（先打开摄像头）"})
            return self._send_bytes(jpg, "image/jpeg", "scan-annotated.jpg")
        if path == "/scene/scan/map.jpg":
            frame = app.camera.read_raw()
            jpg = app.scan.map_image(frame) if frame is not None else None
            if jpg is None:
                return self._send(404, {"ok": False,
                                        "error": "没有画面或桌面没标定"})
            return self._send_bytes(jpg, "image/jpeg", "scan-map.jpg")
        if path == "/teach/state":
            # 拖动示教工作区：已教的角、下一个该教哪个、当前工作面
            area = teach_mod.load()
            poses = list(app._teach.get("poses") or [])
            active = teach_mod.is_active(area)
            if area.corners and area.grip_model != (teach_mod.SIM_FIST if app.sim_only else ""):
                active = {"active": False, "reason": "握笔模型不匹配，请重新示教两角"}
            body = {"ok": True, "area": area.as_dict(),
                    "steps": teach_mod.guide_steps_two(),
                    "next": (teach_mod.DIAG[len(poses)]
                             if len(poses) < 2 else None),
                    "done": len(poses),
                    "poses": [[round(v, 3) for v in p] for p in poses],
                    "path": str(teach_mod.area_path()),
                    # active = 教过**并且**现在的参数确实在用它。
                    # 文件在、开关没开，等于没激活，网页上要能看出来。
                    "active": bool(active.get("active")),
                    "active_reason": active.get("reason"),
                    "problems": active.get("problems") or [],
                    "live": bool(app._arm_live()),
                    "dragging": bool(app._arm_dragging)}
            if app.sim_only and area.grip_model == teach_mod.SIM_FIST:
                body["area"]["tip_delta_mm"] = teach_mod.sim_tip_delta(area.rpy)
            # 教角时的实时「笔杆正不正」标记：真机在线就量当前法兰姿态的
            # 竖直偏差，网页上绿了才能记角（闸门在 /teach/corner 那边执行）。
            if app._arm_live():
                try:
                    now = App._flange_pose([float(v) for v in app._arm_now()])
                    body["tilt_now_deg"] = round(teach_mod.upright_deviation_deg(now, sim_fist=app.sim_only), 2)
                    body["flange_tilt_deg"] = round(teach_mod.upright_deviation_deg(now), 2)
                    body["tilt_axis"] = "+X" if app.sim_only else "+Z"
                    body["tilt_tol_deg"] = teach_mod.TILT_TOL_DEG
                except (TypeError, ValueError, IndexError):
                    pass
            return self._send(200, body)
        if path == "/pen/state":
            return self._send(200, app._pen_state())
        if path == "/arm/state":
            return self._send(200, app.arm_snapshot())
        if path == "/arm/poses":
            return self._send(200, app.arm_pose_list())
        if path == "/arm/record":
            return self._send(200, app.arm_rec_list())
        if path == "/arm/actions":
            return self._send(200, {"ok": True, "actions": arm_actions.catalogue(),
                                    "max_step_deg": arm_actions.MAX_STEP_DEG,
                                    "max_hold_ms": arm_actions.MAX_HOLD_MS})
        if path == "/arm/cable":
            return self._send(200, {"ok": True, **app.cable.state()})
        if path == "/arm/trace/config":
            cfg = trace2d.config_from_env()
            return self._send(200, {"ok": True, **cfg.as_dict(),
                                    "params": list(trace2d.PARAM_SPECS),
                                    "config_path": str(trace2d.config_path()),
                                    "hand_poses": sorted(poses_mod.POSES)})
        if path == "/camera.mjpg":
            return self._send_mjpeg()
        if path == "/camera/state":
            return self._send(200, app.camera.state())
        if path == "/camera/devices":
            force = self._query().get("force") in ("1", "true", "yes")
            return self._send(200, {"ok": True, "cv2": cam_mod.HAS_CV2,
                                    "devices": cam_mod.list_devices(),
                                    "streams": cam_mod.probe_devices(force=force)})
        if path == "/camera/snapshot.png":
            png = app.camera.snapshot_png()
            if png is None:
                return self._send(404, {"ok": False, "error": "没有画面（先打开摄像头）"})
            return self._send_bytes(png, "image/png", "handlink.png")
        if path == "/camera/frame.jpg":
            # 给三维视图当桌面贴图用：小、快，不追求无损（PNG 一张 400 KB，
            # 2 Hz 叠加就吃掉 1 MB/s；JPEG q72 只有 30～50 KB）。
            frame = app.camera.read_raw()
            if frame is None or cam_mod.cv2 is None:
                return self._send(404, {"ok": False, "error": "没有画面（先打开摄像头）"})
            ok, buf = cam_mod.cv2.imencode(
                ".jpg", frame, [int(cam_mod.cv2.IMWRITE_JPEG_QUALITY), 72])
            if not ok:
                return self._send(500, {"ok": False, "error": "JPEG 编码失败"})
            return self._send_bytes(buf.tobytes(), "image/jpeg", "scene.jpg")
        if path == "/audio/devices":
            return self._send(200, app.audio_devices())
        if path == "/audio/state":
            return self._send(200, app.audio.state())
        if path == "/audio/clips":
            return self._send(200, {"ok": True, "dir": str(app.audio_dir),
                                    "clips": audio_mod.clips(app.audio_dir)})
        if path.startswith("/audio/file/"):
            name = path.rsplit("/", 1)[-1]
            target = app.audio_dir / name
            if ("/" in name or "\\" in name or not name.lower().endswith(".wav")
                    or not target.is_file()):
                return self._send(404, {"ok": False, "error": f"没有这段录音: {name}"})
            return self._send_bytes(target.read_bytes(), "audio/wav", name)
        if path in ("/plan", "/plan/"):
            page = Path(__file__).resolve().parent.parent / "docs" / "plan.html"
            if not page.is_file():
                page = Path(__file__).resolve().parent / "static" / "plan.html"
            if page.is_file():
                return self._send_html(page.read_text(encoding="utf-8"))
            return self._send(404, {"ok": False, "error": "上手清单未随服务安装"})
        if path in ("/health", "/"):
            return self._send(200, app.health())
        if path == "/limits":
            return self._send(200, {"ok": True, "motors": spec.describe_table()})
        if path == "/actions":
            return self._send(200, app.action_list())
        if path == "/ai/skills":
            return self._send(200, {"ok": True, "skills": skills.schema(),
                                    "max_steps": skills.MAX_STEPS,
                                    "max_total_ms": skills.MAX_TOTAL_MS})
        if path == "/hand/status":
            return self._send(200, app.hand_status())
        if path == "/glove/state":
            return self._send(200, {"ok": True, **app.glove.state()})
        if path == "/glove/limits":
            return self._send(200, {"ok": True, "fingers": glove_mod.finger_table()})
        if path == "/state":
            return self._send(200, {"ok": True, **app.bus.snapshot()})
        if path == "/points":
            return self._send(200, {"ok": True, "dir": str(app.dirs.points),
                                    "points": store.list_points(app.dirs.points)})
        if path.startswith("/points/"):
            name = path.rsplit("/", 1)[-1]
            pose = store.load_point(store.resolve_point(name, app.dirs.points))
            return self._send(200, {"ok": True, "name": name,
                                    "motors": spec.to_vendor(pose)})
        if path == "/tracks":
            return self._send(200, {"ok": True, "dir": str(app.dirs.tracks),
                                    "tracks": store.list_tracks(app.dirs.tracks)})
        if path.startswith("/tracks/"):
            name = path.rsplit("/", 1)[-1]
            track = store.load_track(app.dirs.tracks / f"{name}.txt")
            return self._send(200, {"ok": True, "name": name, **track.as_dict()})
        if path == "/record/stats":
            return self._send(200, app.recording_stats())
        return self._send(404, {"ok": False, "error": f"未知路径 {path}"})

    def _route_post(self) -> None:
        app = self.app
        path = self.path.split("?", 1)[0]
        if path.startswith('/experiment/'):
            return self._experiment_api(path, True)
        if path.startswith("/sim/api/"):
            return self._route_sim(post=True)
        if not path.startswith('/sim/'):
            self._observe_request(path)
        if app.sim_only and (path in ("/arm/attach", "/hand/attach", "/ai") or path.startswith(
                ("/camera/", "/vision/", "/audio/", "/glove/", "/scene/"))):
            return self._send(404, {"ok": False, "error": "纯拟真模式不开放此操作"})
        data = self._body()
        if path.startswith(("/arm/", "/teach/", "/pen/")):
            for flag in ("apply", "force"):
                if flag in data and type(data[flag]) is not bool:
                    return self._send(400, {"ok": False, "error": f"{flag} 必须是 JSON 布尔值"})

        mode = str(data.get("sim") or "").strip().lower()
        physics = mode == "physics"
        if (app.sim_only and path in ("/arm/trace", "/arm/text") and data.get("apply") is True
                and not physics and not isinstance(data.get("preview_token"), str)):
            return self._send(400, {"ok": False, "error": "请先预览并提交当前书写计划"})
        if mode and path.startswith("/arm/") and (not physics or path != "/arm/trace"):
            return self._send(400, {"ok": False, "error": "此接口不支持物理回放；未执行运动"})
        exclusive = (path in {"/arm/attach", "/arm/enable", "/arm/drag", "/arm/clear",
                              "/arm/speed", "/hand/attach", "/hand/enable", "/pen/grasp",
                              "/pen/tune", "/action", "/teach/sim-corner", "/arm/trace/config",
                              "/teach/solve", "/teach/apply", "/teach/forget", "/teach/height",
                              "/teach/clear", "/pen/calibrate", "/pen/upright"} or
                     (data.get("apply") is True and not (path == "/arm/trace" and physics) and
                      path in {"/arm/joints", "/arm/action", "/arm/home", "/arm/reset",
                               "/arm/record/play", "/arm/text", "/arm/trace"}))
        if not exclusive:
            if path not in ("/arm/text", "/arm/trace") or physics:
                return self._dispatch_post(app, path, data)
            with app._dispatch_lock:
                app._request_motion.preview_key = app._trace_signing_key
            try:
                return self._dispatch_post(app, path, data)
            finally:
                del app._request_motion.preview_key
        with app._dispatch_lock:
            busy = app._device_request_active or app._trace_job is not None or app._stopping_arm
            if not busy:
                app._device_request_active = True
                app._sim_corner_target = None
                if path == "/teach/sim-corner" or (path.startswith("/arm/") and path not in
                                                    ("/arm/attach", "/arm/trace/config")):
                    endpoint = (("127.0.0.1", app.arm_port) if app.arm_sim else
                                (app.arm_ip, arm_mod.CONTROL_PORT))
                    app._device_job = _TraceJob(uuid.uuid4().hex, app.arm_feed, endpoint)
        if busy:
            return self._send(409, {"ok": False, "code": "arm_busy", "error": "另一设备操作正在处理"})
        app._request_motion.job = app._device_job
        try:
            if path in ("/teach/solve", "/teach/apply", "/teach/forget", "/teach/height",
                        "/pen/calibrate", "/pen/upright"):
                with app._dispatch_lock:
                    app._trace_signing_key = os.urandom(32)
            return self._dispatch_post(app, path, data)
        finally:
            app._request_motion.job = None
            with app._dispatch_lock:
                app._device_job = None
                app._device_request_active = False

    def _dispatch_post(self, app: App, path: str, data: Dict[str, Any]) -> None:
        if path == "/hand/attach":
            raw_id = data.get("hand_id")
            if isinstance(raw_id, str):
                raw_id = int(raw_id, 0) if raw_id.strip() else None
            result = app.attach_hand(bus_name=str(data.get("bus", "can")),
                                     dll=data.get("dll") or None,
                                     hand_id=raw_id)
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/hand/enable":
            on = data.get("on", True)
            if isinstance(on, str):
                on = on.strip().lower() in ("1", "true", "yes", "on")
            result = app.hand_enable(bool(on))
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/glove/start":
            try:
                result = app.glove.start(
                    udp=int(data.get("udp", glove_mod.DEFAULT_UDP)),
                    bind=str(data.get("bind") or glove_mod.DEFAULT_BIND),
                    side=str(data.get("side") or "right"),
                    gain=float(data.get("gain", 1.0)),
                    rate=float(data.get("rate", glove_mod.DEFAULT_RATE)),
                    speed=float(data.get("speed", glove_mod.DEFAULT_SPEED)),
                    torque=float(data.get("torque", glove_mod.DEFAULT_TORQUE)),
                    full_scale=float(data.get("full_scale", glove_mod.FULL_SCALE_DEG)),
                    frame=str(data.get("frame") or glove_mod.DEFAULT_FRAME),
                    deadband=data.get("deadband") or None,
                    dry_run=bool(data.get("dry_run", False)),
                )
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/glove/stop":
            return self._send(200, app.glove.stop())

        if path == "/glove/mode":
            try:
                return self._send(200, app.glove.set_mode(str(data.get("mode", ""))))
            except ValueError as exc:
                return self._send(400, {"ok": False, "error": str(exc)})

        if path == "/glove/toggle":
            return self._send(200, app.glove.toggle_mode())

        if path == "/glove/zero":
            return self._send(200, app.glove.zero())

        if path == "/glove/frame":
            try:
                return self._send(200, app.glove.set_frame(str(data.get("frame", ""))))
            except ValueError as exc:
                return self._send(400, {"ok": False, "error": str(exc)})

        if path == "/glove/deadband":
            try:
                return self._send(200, app.glove.set_deadband(data.get("deadband") or {}))
            except ValueError as exc:
                return self._send(400, {"ok": False, "error": str(exc)})

        if path == "/glove/save":
            name = str(data.get("name") or "").strip()
            if not name or any(c in name for c in '\\/:*?"<>|'):
                return self._send(400, {"ok": False, "error": f"点位名不合法：{name!r}"})
            state = app.glove.state()
            if not state["live"]:
                return self._send(409, {"ok": False,
                                        "error": "手套没在跟手（没有新帧），先把手指摆成要的点位",
                                        "hint": state["hint"]})
            frames = int(data.get("frames", glove_mod.SNAPSHOT_FRAMES))
            motors = app.glove.snapshot(frames)
            if len(motors) < len(spec.MOTOR_IDS):
                return self._send(409, {"ok": False, "error": "数据不全，再摆一次"})
            speed = float(data.get("speed", app.glove.speed))
            torque = float(data.get("torque", app.glove.torque))
            pose = spec.clamp({mid: spec.Joint(deg, speed, torque)
                               for mid, deg in motors.items()})
            target = app.dirs.points / f"{name}.txt"
            if target.exists() and not data.get("overwrite"):
                return self._send(409, {"ok": False,
                                        "error": f"点位已存在：{target.name}"
                                                 "（要覆盖就加 \"overwrite\": true）"})
            store.save_point(target, pose)
            hit = [str(mid) for mid, deg in motors.items()
                   if deg >= app.glove.limits[mid] - 0.05]
            return self._send(200, {
                "ok": True, "name": name, "path": str(target), "frames": frames,
                "motors": {str(k): round(v, 1) for k, v in motors.items()},
                "saturated": hit, "issues": spec.check(pose),
            })

        if path == "/glove/teach":
            action = str(data.get("action") or "status").strip().lower()
            if action == "start":
                return self._send(200, app.glove.teach_start())
            if action == "stop":
                return self._send(200, app.glove.teach_stop())
            if action == "clear":
                return self._send(200, app.glove.clear_axes())
            if action == "status":
                return self._send(200, {"ok": True, "global": app.glove.teaching,
                                        "axes": {str(k): [round(c, 4) for c in v]
                                                 for k, v in app.glove.axes.items()}})
            return self._send(400, {"ok": False, "error": f"action 只能是 start/stop/clear，收到 {action!r}"})

        if path == "/glove/gain":
            try:
                return self._send(200, app.glove.set_gain(float(data.get("gain", 1.0))))
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})

        if path == "/pose":
            payload = data.get("motors")
            if payload is None:
                payload = {k: v for k, v in data.items() if k not in ("reason", "dry_run")}
            pose = spec.from_vendor(payload)
            held = [mid for mid in spec.MOTOR_IDS if mid not in pose]
            pose = spec.complete(pose, fallback=app.bus.pose())
            touched = list(pose)          # 只写这几路，其余保持
            result = app.apply(pose, reason=data.get("reason", "http:/pose"),
                               held=held, only=touched)
            return self._send(200 if result["ok"] else 422, result)

        if path == "/point":
            result = app.apply_point(data["name"], reason=data.get("reason"))
            return self._send(200 if result["ok"] else 422, result)

        if path == "/point/nudge":
            name = str(data.get("name") or "")
            try:
                target = store.resolve_point(name, app.dirs.points)
                pose = store.load_point(target)
            except (FileNotFoundError, ValueError) as exc:
                return self._send(404, {"ok": False, "error": str(exc)})
            try:
                for key, deg in (data.get("delta") or {}).items():
                    mid = spec.resolve(key).motor_id
                    joint = pose[mid]
                    pose[mid] = spec.Joint(float(joint.angle) + float(deg),
                                           joint.speed, joint.torque)
            except (KeyError, TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"delta 不对：{exc}"})
            pose = spec.clamp(pose)
            issues = spec.check(pose)
            store.save_point(target, pose)
            out = {"ok": True, "name": name,
                   "motors": {str(k): round(v.angle, 1) for k, v in pose.items()},
                   "issues": issues}
            if data.get("apply", True) and not spec.has_errors(issues):
                out["applied"] = app.apply(pose, reason=f"point:nudge:{name}")
            return self._send(200, out)

        if path == "/track":
            result = app.play_track(
                data["name"],
                scale=float(data.get("scale", 1.0)),
                dry_run=bool(data.get("dry_run", False)),
            )
            return self._send(200 if result["ok"] else 422, result)

        if path == "/action":
            result = app.run_action(str(data.get("name", "")))
            return self._send(200 if result["ok"] else 422, result)

        if path == "/hand/resume":
            result = app.resume_hand()
            return self._send(200 if result.get("ok") else 409, result)
        if path == "/stop":
            return self._send(200, app.stop())

        if path == "/arm/joints":
            joints = data.get("joints") or []
            result = app.arm_move(joints, apply=bool(data.get("apply", False)),
                                  timeout=float(data.get("timeout", 20.0)),
                                  force=bool(data.get("force", False)))
            return self._send(200 if result["ok"] else 422, result)

        if path == "/arm/action":
            # 组动作：{"name":"wave","apply":false,"speed":20,"cycles":3}
            # params 只接受 arm_actions 里登记的键；未知键会被 build() 明确报错。
            name = str(data.get("name") or "")
            if not name:
                return self._send(400, {"ok": False, "error": "缺 name（GET /arm/actions 有清单）"})
            start = data.get("start")
            if start is not None and (not isinstance(start, list) or len(start) != 6):
                return self._send(400, {"ok": False, "error": "start 需要 6 个关节角"})
            known = set(arm_actions.ACTIONS.get(name, {}).get("defaults", {}))
            params = {k: data[k] for k in known if k in data}
            try:
                speed = data.get("speed")
                result = app.arm_action(
                    name, apply=bool(data.get("apply", False)),
                    start=[float(v) for v in start] if start else None,
                    speed=None if speed in (None, "") else float(speed),
                    force=bool(data.get("force", False)),
                    timeout=float(data.get("timeout", 20.0)),
                    **params)
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})
            return self._send(200 if result["ok"] else 422, result)

        if path == "/arm/speed":
            result = app.arm_speed(data.get("speed"))
            code = 200 if result.get("ok") else (503 if not result.get("online", True) else 422)
            return self._send(code, result)

        if path == "/arm/stop":
            result = app.arm_stop()
            code = 200 if result.get("ok") else (503 if not result.get("online", True) else 422)
            return self._send(code, result)

        if path == "/arm/clear":
            result = app.arm_clear()
            code = 200 if result.get("ok") else (503 if not result.get("online", True) else 422)
            return self._send(code, result)

        if path == "/arm/home":
            # 归位：{"apply":false, "hand":"fist"}
            try:
                result = app.arm_home(apply=bool(data.get("apply", False)),
                                      pose_name=data.get("hand"),
                                      force=bool(data.get("force", False)))
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/arm/reset":
            # 重置 / 校准：{"apply":true, "hand":"fist"}
            # 回基准位姿 + 手腕累计扭转清零 + 手型归位 + 报实测偏差。
            try:
                result = app.arm_reset(apply=bool(data.get("apply", False)),
                                       pose_name=data.get("hand"),
                                       force=bool(data.get("force", False)))
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/arm/trace":
            # 二维手绘轨迹（单笔或多笔）：
            #   {"strokes":[[[u,v],...],...],        # 多笔，一笔一个数组
            #    "points":[[u,v],...],              # 兼容单笔，等价 strokes=[points]
            #    "apply":false, "closed":false, "speed":20,
            #    "sim":"physics",                   # 只做物理回放，不下发真机
            #    "config":{...可覆盖 TraceConfig...}}
            pts = data.get("points") or []
            shots = data.get("strokes") or []
            if not isinstance(shots, list) or not shots:
                shots = [pts] if pts else []
            shots = [s for s in shots if isinstance(s, list) and len(s) >= 2]
            if not shots:
                return self._send(400, {"ok": False,
                                        "error": "points/strokes 需要至少两个 [u,v] 点"})
            try:
                overrides = data.get("config") or {}
                cfg = trace2d.config_from_env()
                if overrides:
                    cfg = dataclasses.replace(
                        cfg, **{k: trace2d._coerce(k, v) for k, v in overrides.items()
                                if k in trace2d.TraceConfig.__dataclass_fields__})
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"config 不对：{exc}"})
            if "home" in data:
                cfg = dataclasses.replace(cfg, home_enabled=bool(data.get("home")))
            if data.get("hand_pose"):
                cfg = dataclasses.replace(cfg, hand_home_pose=str(data["hand_pose"]))
            try:
                result = app.arm_trace(None, cfg=cfg,
                                      apply=bool(data.get("apply", False)),
                                      seed=data.get("seed"),
                                      closed=bool(data.get("closed", False)),
                                      speed=data.get("speed"),
                                      force=bool(data.get("force", False)),
                                      strokes=shots,
                                      hand_pose=data.get("hand_pose"),
                                      sim=data.get("sim"), preview_token=data.get("preview_token"))
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/pen/state":
            return self._send(200, app._pen_state())

        if path == "/teach/sim-corner":
            if not app.sim_only or not app.arm_sim:
                return self._send(404, {"ok": False, "error": "仅隔离拟真工作台可用"})
            corner = data.get("corner")
            if corner not in ("tl", "br"):
                return self._send(400, {"ok": False, "error": "请选择模拟左上角或右下角"})
            seed = list(trace2d.DEFAULT.seed_joints)
            reference = App._flange_pose(seed)[:3] + list(teach_mod.SIM_RPY)
            sign = 1 if corner == "tl" else -1
            for scale in (1.0, 0.6, 0.35):
                pose = [reference[0] + 70 * sign * scale, reference[1] + 45 * sign * scale,
                        *reference[2:]]
                target = kin._ik_once(pose, seed, iters=120)
                if target is not None:
                    result = app.arm_move(target, apply=True, timeout=12.0)
                    with app._dispatch_lock:
                        job = app._device_job
                        if result.get("moved") and job and not job.cancelled.is_set():
                            app._sim_corner_target = (job.feed, corner, result.get("joints", target))
                    return self._send(200 if result.get("ok") else 422, {**result, "corner": corner})
            return self._send(422, {"ok": False, "error": "模拟纸角暂不可达"})

        if path == "/teach/corner":
            if app.sim_only and data.get("pose") is not None:
                return self._send(400, {"ok": False, "error": "拟真记角必须使用设备反馈"})
            # 记一个角：现场掰到纸的某个角、笔尖刚好碰到纸面，然后调这个。
            # 不给 pose 就取「现在这个姿态」——拖动示教掰完正好直接记。
            raw = data.get("pose")
            live = app._arm_live()
            if raw is None:
                feed = app.arm_feed
                if not live or feed is None:
                    return self._send(409, {"ok": False, "error": "没有新鲜机械臂反馈，未记录纸角"})
                try:
                    frame = feed.snapshot()
                    pose = [float(v) for v in frame["ToolVectorActual"]]
                    joints_now = [round(float(v), 3) for v in frame["QActual"]]
                except (arm_feed.FeedbackError, KeyError, TypeError, ValueError):
                    return self._send(409, {"ok": False, "error": "反馈缺少有效位姿或关节角，未记录纸角"})
                if feed is not app.arm_feed or not app._arm_live():
                    return self._send(409, {"ok": False, "error": "记录期间反馈通路发生变化，未记录纸角"})
                source = "robot"
            else:
                joints_now = None
                source = "manual"
                try:
                    pose = [float(v) for v in raw]
                except (TypeError, ValueError):
                    return self._send(400, {"ok": False, "error": "pose 里有非数字"})
                if len(pose) != 6:
                    return self._send(400, {"ok": False, "error": "pose 需要 6 个数"})
            # 竖直闸门（2026-12-09 加）：教角那一刻就看笔杆竖不竖，
            # 歪的超容差直接拒——歪 rpy 进了 tool_rpy，字就跟着歪。
            tilt_err = teach_mod.upright_reject(pose, sim_fist=app.sim_only)
            app.experiment.event('teach.upright', source=source, pose=pose, joints=joints_now,
                                 controller_time=frame.get('TimeStamp') if raw is None else None,
                                 rejection=tilt_err, tolerance=teach_mod.TILT_TOL_DEG)
            if tilt_err:
                return self._send(422, {
                    "ok": False, "error": tilt_err, "stage": "upright",
                    "tilt_deg": round(teach_mod.upright_deviation_deg(pose, sim_fist=app.sim_only), 2),
                    "tol_deg": teach_mod.TILT_TOL_DEG})
            # **同时**记关节角。上位机 30004 里 QActual 和 Pose 是一起给的，
            # 只记位姿就丢掉了「掰到那儿时是哪一支解」——规划时反解会乱跳。
            with app._dispatch_lock:
                if app.sim_only:
                    target = app._sim_corner_target
                    expected = "tl" if not app._teach.get("poses") else "br"
                    if (app._device_request_active or app._trace_job or not target or
                            target[0] is not app.arm_feed or target[1] != expected or
                            len(joints_now) != 6 or not all(math.isfinite(q) and abs(q - t) <= 1.5
                                                          for q, t in zip(joints_now, target[2]))):
                        return self._send(409, {"ok": False, "error": "请重新移动到当前模拟纸角，再记录"})
                    app._sim_corner_target = None
                session = teach_mod.add_corner_two(app._teach, pose, joints_now)
                app._teach = session if session.get("ok") else app._teach
            session["source"] = source
            session["live"] = source == "robot"
            return self._send(200 if session.get("ok") else 422, session)

        if path == "/teach/clear":
            app._teach = teach_mod.empty_session_two()
            return self._send(200, app._teach)

        if path == "/teach/apply":
            # 把**已经标定好**的工作区重新装回配置（重置/恢复）。
            #
            # 为什么需要这个：参数被改过、或者服务换了台机器、或者只是手滑把
            # 「按法兰高度」关掉了——workarea.json 还在，但规划已经不用它。
            # 更糟的是 z_is_flange 关掉时不会报错，只是笔整体悬空一个笔长的距离。
            out: Dict[str, Any] = {"ok": False}
            area = teach_mod.load()
            if len(area.corners) != 4:
                out["error"] = "还没标定过工作区：先教左上、右下两个角"
                return self._send(422, out)
            if area.grip_model != (teach_mod.SIM_FIST if app.sim_only else ""):
                return self._send(422, {"ok": False, "error": "握笔模型不匹配，请重新示教两角"})
            updates = teach_mod.config_for(area)
            # 调用方可以顺带改纸的参数，但**开关不给覆盖**——
            # 那两个开关和教出来的数据是一套的，单独关掉一定出错。
            try:
                cfg = trace2d.save_config(updates)
            except (OSError, TypeError, ValueError) as exc:
                out["error"] = "写参数失败：%s" % exc
                return self._send(422, out)
            check = teach_mod.is_active(area, cfg)
            out.update({"ok": bool(check.get("active")),
                        "area": area.as_dict(),
                        "applied": updates,
                        "config": cfg.as_dict(),
                        "active": bool(check.get("active")),
                        "problems": check.get("problems") or [],
                        "reason": check.get("reason")})
            app._teach = teach_mod.empty_session_two()
            return self._send(200 if out["ok"] else 422, out)

        if path == "/teach/forget":
            # 彻底忘掉工作区（换纸、换桌子的时候用）。
            # 只删文件不够：参数还停在 z_is_flange=true 上，那是给旧的纸用的。
            try:
                teach_mod.area_path().unlink()
                removed = True
            except OSError:
                removed = False
            try:
                trace2d.save_config({"workarea_quad": False, "z_is_flange": False})
            except (OSError, TypeError, ValueError):
                pass
            app._teach = teach_mod.empty_session_two()
            return self._send(200, {"ok": True, "removed": removed})

        if path == "/teach/height":
            # 第 2 步：定写字高度。拖动示教把笔尖按到纸面上，调这个。
            #
            # 直写（笔杆竖直）时笔轴 ∥ 工具 +Z，「笔尖-法兰」是常数偏移，
            # 所以高度 = 此刻的法兰 z，**不需要标笔尖**。
            # 工作区已标定就直接更新它的 flange_z 并重写参数；
            # 没标定就只回高度，等第 1 步做完随工作区一起生效。
            feed = app.arm_feed
            if feed is None or not app._arm_live():
                return self._send(409, {"ok": False,
                                        "error": "没有新鲜机械臂反馈，未记录写字高度"})
            try:
                pose = [float(v) for v in feed.snapshot()["ToolVectorActual"]]
            except (arm_feed.FeedbackError, KeyError, TypeError, ValueError):
                return self._send(409, {"ok": False, "error": "未读到有效法兰位姿"})
            if feed is not app.arm_feed or not app._arm_live() or len(pose) != 6 or not all(map(math.isfinite, pose)):
                return self._send(409, {"ok": False, "error": "反馈无效或通路已变化，未记录写字高度"})
            # 竖直闸门：写字高度和教角是同一个前提（笔杆竖直，偏移才是常数）
            tilt_err = teach_mod.upright_reject(pose, sim_fist=app.sim_only)
            if tilt_err:
                return self._send(422, {
                    "ok": False, "error": tilt_err, "stage": "upright",
                    "tilt_deg": round(teach_mod.upright_deviation_deg(pose, sim_fist=app.sim_only), 2),
                    "tol_deg": teach_mod.TILT_TOL_DEG})
            z = teach_mod.sim_contact_pose(pose)[2] if app.sim_only else float(pose[2])
            out: Dict[str, Any] = {"ok": True, "flange_z": round(z, 2),
                                   "tilt_deg": round(teach_mod.upright_deviation_deg(pose, sim_fist=app.sim_only), 2),
                                   "live": True}
            area = teach_mod.load()
            if len(area.corners) == 4:
                if area.grip_model != (teach_mod.SIM_FIST if app.sim_only else ""):
                    return self._send(422, {"ok": False, "error": "握笔模型不匹配，请重新示教两角"})
                area = dataclasses.replace(area, flange_z=z)
                teach_mod.save(area)
                try:
                    cfg = trace2d.save_config(teach_mod.config_for(area))
                    out["applied"] = bool(teach_mod.is_active(area, cfg).get("active"))
                except Exception as exc:   # 高度已落盘，别让收尾异常变 500（2026-12-09 炸过一次）
                    out["applied"] = False
                    out["error"] = "高度读到了，但参数没写进去：%s" % exc
            else:
                out["applied"] = False
                out["note"] = "还没标定工作区：先做第 1 步，高度会随两角一起定"
            return self._send(200, out)

        if path == "/teach/solve":
            # 两个对角点齐了就解工作区；save=True 顺手写盘并让规划立刻用上。
            poses = app._teach.get("poses") or []
            if len(poses) != 2:
                return self._send(422, {"ok": False,
                                        "error": "还差 %d 个角（左上、右下）"
                                                 % (2 - len(poses)),
                                        "done": len(poses)})
            aspect = data.get("aspect")
            out = teach_mod.solve_two(
                poses,
                aspect=(None if aspect in (None, "") else float(aspect)),
                joints=app._teach.get("joints") or None,
                sim_fist=app.sim_only,
                name=str(data.get("name") or "direct"),
                note=str(data.get("note") or ""))
            if out.get("ok") and data.get("save", True):
                raw = out["area"]
                area = teach_mod.WorkArea(
                    corners=tuple(tuple(c) for c in raw["corners"]),
                    flange_z=raw["flange_z"],
                    flatness_mm=raw["flatness_mm"],
                    attitude_spread_deg=raw["attitude_spread_deg"],
                    rpy=tuple(raw["rpy"]),
                    seed_joints=tuple(out.get("seed_joints") or ()),
                    grip_model=raw["grip_model"],
                    canvas_top_is_far=raw["canvas_top_is_far"],
                    mirror_x=raw["mirror"]["x"],
                    mirror_y=raw["mirror"]["y"],
                    name=raw["name"], note=raw["note"], stamp=raw["stamp"])
                out["saved"] = str(teach_mod.save(area))
                # 教完就把规划切到「用工作区四边形 + 法兰高度」，
                # 否则手填的矩形和 paper_z 还在生效，教了等于没教。
                try:
                    cfg = trace2d.save_config(teach_mod.config_for(area))
                    out["config"] = cfg.as_dict()
                    status = teach_mod.is_active(area, cfg)
                    out["problems"] = status.get("problems") or []
                    out["applied"] = bool(status.get("active"))
                except (OSError, TypeError, ValueError) as exc:
                    out["applied"] = False
                    out.setdefault("warnings", []).append(
                        "工作区存好了，但参数文件没写进去：%s" % exc)
                if out["applied"]:
                    app._teach = teach_mod.empty_session_two()
            return self._send(200 if out.get("ok") else 422, out)

        if path == "/pen/calibrate":
            # 标定笔尖：{"method":"plane"|"pivot","table_z":0,
            #             "touches":[{"pose":[x,y,z,rx,ry,rz],"z":0},...],
            #             "save":true,"name":"毛笔"}
            # 触点是**现场点出来的**：把笔尖落在一个已知高度上，记下当时的法兰
            # 位姿。没有触点时只回算法说明，不会瞎解。
            method = str(data.get("method") or "plane")
            touches = data.get("touches") or []
            if not isinstance(touches, list):
                return self._send(400, {"ok": False, "error": "touches 要是数组"})
            if method == "manual":
                # 手填：直接给三个数，不走最小二乘。现场临时改一下用它，
                # 但 source 会标成 manual —— 别把"填的"当成"量出来的"。
                raw = data.get("tip_tool")
                try:
                    tip = [float(v) for v in raw]
                except (TypeError, ValueError):
                    return self._send(400, {"ok": False,
                                            "error": "tip_tool 需要 3 个数"})
                if len(tip) != 3:
                    return self._send(400, {"ok": False, "error": "tip_tool 需要 3 个数"})
                grip = pengrip.PenGrip(
                    tip_tool=tuple(tip), name=str(data.get("name") or "manual"),
                    note=str(data.get("note") or ""), source="manual")
                out = {"ok": True, "tip_tool": [round(v, 3) for v in tip],
                       "extend_mm": round(grip.extend_mm, 1),
                       "method": "manual", "grip": grip.as_dict()}
                if data.get("save", True):
                    out["saved"] = str(pengrip.save(grip))
                return self._send(200, out)
            try:
                if method == "pivot":
                    result = pengrip.solve_tip_point(touches)
                else:
                    tz = data.get("table_z")
                    result = pengrip.solve_tip_plane(
                        touches,
                        table_z=(None if tz in (None, "") else float(tz)))
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"触点格式不对：{exc}"})
            if result.get("ok") and data.get("save"):
                grip = pengrip.PenGrip(
                    tip_tool=tuple(result["tip_tool"]),
                    name=str(data.get("name") or "calibrated"),
                    note=str(data.get("note") or ""),
                    source="calibrated",
                    residual_mm=result.get("max_residual_mm"),
                    samples=int(result.get("n") or 0))
                result["saved"] = str(pengrip.save(grip))
                result["grip"] = grip.as_dict()
            result["method"] = method
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/pen/verify":
            # 验一次：{"pose":[...],"expect_tip_z":0}；pose 不给就取当前姿态
            raw = data.get("pose")
            if raw is None:
                raw = App._flange_pose([float(v) for v in app._arm_now()])
            try:
                pose = [float(v) for v in raw]
            except (TypeError, ValueError):
                return self._send(400, {"ok": False, "error": "pose 里有非数字"})
            if len(pose) != 6:
                return self._send(400, {"ok": False, "error": "pose 需要 6 个数"})
            expect = data.get("expect_tip_z")
            if expect in (None, ""):
                cfg = trace2d.config_from_env()
                expect = cfg.paper_z
                if app.sim_only and cfg.z_is_flange:
                    expect += teach_mod.sim_tip_delta([cfg.tool_roll, cfg.tool_pitch, cfg.tool_yaw])[2]
            grip = (pengrip.PenGrip(tip_tool=teach_mod.SIM_TIP_MM, axis=(-1, 0, 0))
                    if app.sim_only else pengrip.load())
            return self._send(200, pengrip.verify(grip, pose, float(expect)))

        if path == "/pen/tune":
            # 逐指慢合，用接触位置反推握姿（算法微调）：
            #   {"step_deg":6,"overlap_deg":4,"apply":true,"fingers":[102,103]}
            # 探测本身会开合手指，不能作为无副作用预览。
            if data.get("apply") is not True:
                return self._send(400, {"ok": False, "applied": False,
                                        "error": "握姿探测会移动手指，须显式确认执行"})
            try:
                fingers = data.get("fingers")
                hand = app.guarded_hand()
                out = pengrip.tune_grasp(
                    hand,
                    fingers=(None if not fingers else [int(v) for v in fingers]),
                    step_deg=float(data.get("step_deg", 6.0)),
                    start_angle=float(data.get("start_angle", 0.0)),
                    speed=float(data.get("speed", 120.0)),
                    current=float(data.get("current", 1.2)),
                    hold_s=float(data.get("hold_s", 0.45)),
                    overlap_deg=float(data.get("overlap_deg", 4.0)))
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})
            out["applied"] = False
            if out.get("ok") and data.get("apply"):
                res = pengrip.apply_pose(hand, {int(k): float(v)
                                                  for k, v in out["pose"].items()})
                out["applied"] = bool(res.get("ok"))
                if not res.get("ok"):
                    out["apply_error"] = res.get("error")
            return self._send(200 if out.get("ok") else 422, out)

        if path == "/pen/upright":
            # 明确切到**竖直握笔**：把笔杆方向钉成 (0,0,-1)，笔尖位置单独留空。
            # 直写要的就是这个——姿态竖直，高度靠教点的法兰 z，笔尖不参与。
            raw = data.get("tip_tool")
            try:
                tip = [float(v) for v in raw] if raw else list(pengrip.DEFAULT_TIP_TOOL)
            except (TypeError, ValueError):
                return self._send(400, {"ok": False, "error": "tip_tool 需要 3 个数"})
            grip = pengrip.upright_grip(tip_tool=tip)
            out = {"ok": True, "grip": grip.as_dict(),
                   "seed_pose": {str(k): v for k, v in sorted(
                       pengrip.PEN_POSE_SEED.items())}}
            if data.get("save", True):
                out["saved"] = str(pengrip.save(grip))
            return self._send(200, out)

        if path == "/pen/grasp":
            # 直接下发一组握姿：{"pose":{"102":46,...}}；不给就用种子
            raw = data.get("pose")
            try:
                pose = ({int(k): float(v) for k, v in raw.items()} if raw
                        else dict(pengrip.PEN_POSE_SEED))
            except (AttributeError, TypeError, ValueError):
                return self._send(400, {"ok": False, "error": "pose 要是 {电机号: 角度}"})
            res = pengrip.apply_pose(app.guarded_hand(), pose)
            return self._send(200 if res.get("ok") else 422, res)

        if path == "/arm/text":
            # 汉字 → 轨迹：{"text":"永","em_mm":120,"gap_mm":18,"apply":false,...}
            # 和 /arm/trace 走同一条规划与下发链路，只是点的来源不同（字形 vs 手绘），
            # 所以返回结构也完全一致，前端可以直接复用。
            text = str(data.get("text") or "").strip()
            if not text:
                return self._send(400, {"ok": False, "error": "text 不能为空"})
            try:
                overrides = data.get("config") or {}
                cfg = trace2d.config_from_env()
                if overrides:
                    cfg = dataclasses.replace(
                        cfg, **{k: trace2d._coerce(k, v) for k, v in overrides.items()
                                if k in trace2d.TraceConfig.__dataclass_fields__})
                em = data.get("em_mm")
                plan = hanzi.plan(text, cfg,
                                  em_mm=(float(em) if em not in (None, "") else None),
                                  gap_mm=float(data.get("gap_mm", hanzi.DEFAULT_GAP_MM)))
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})
            except RuntimeError as exc:        # 取不到字库数据（断网 / 字不在库里）
                return self._send(422, {"ok": False, "error": str(exc)})
            if not plan.get("ok"):
                return self._send(422, plan)
            # 有了笔画点，后面的下发和 /arm/trace 完全一样：复用同一条通路
            try:
                result = app.arm_trace(None, cfg=cfg,
                                       apply=bool(data.get("apply", False)),
                                       seed=data.get("seed"),
                                       closed=False,
                                       speed=data.get("speed"),
                                       force=bool(data.get("force", False)),
                                       strokes=plan.get("_strokes"), preview_token=data.get("preview_token"))
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})
            result["text"] = text
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/arm/trace/config":
            # 写参数：{"blend_r_mm":7,"smooth_cp":45,...}，只认 PARAM_SPECS 里的键。
            if not isinstance(data, dict) or not data:
                return self._send(400, {"ok": False, "error": "需要至少一个参数"})
            try:
                cfg = trace2d.save_config(data)
            except (OSError, TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": f"参数不对：{exc}"})
            with app._dispatch_lock:
                app._trace_signing_key = os.urandom(32)
            return self._send(200, {"ok": True, **cfg.as_dict(),
                                    "params": list(trace2d.PARAM_SPECS),
                                    "config_path": str(trace2d.config_path())})

        if path == "/arm/check":
            joints = data.get("joints") or []
            if len(joints) != 6:
                return self._send(400, {"ok": False, "error": "需要 6 个关节角"})
            start = data.get("from")
            if not start:
                if app._arm_live():
                    start = [float(v) for v in app.arm_feed.snapshot()["QActual"]]
                else:
                    start = list(app.arm_sim_joints)
            from_joints = [float(v) for v in start]
            planned, notes, blocked = app.cable.choose(from_joints,
                                                       kin.clamp([float(v) for v in joints]))
            result = cell_mod.check_path(from_joints, planned, cell=app.scene.cell())
            result["scene"] = app.scene.summary()
            result["cable"] = {**app.cable.state(), "notes": notes}
            result["adjusted_joints"] = [round(v, 3) for v in planned]
            if blocked:
                result.update({"ok": False, "safe": False, "error": "；".join(notes)})
            result["ok"] = result.get("ok", False)
            return self._send(200 if result["ok"] else 422, result)

        if path == "/arm/cable/mark":
            if app._arm_live():
                joints = [float(v) for v in app.arm_feed.snapshot()["QActual"]]
            else:
                joints = list(app.arm_sim_joints)
            app.cable.mark(joints)
            return self._send(200, {"ok": True, **app.cable.state()})

        if path == "/arm/poses":
            # 保存姿态：{"name":"桌面抓取","joints":[...],"note":"..."}；
            # joints 不给就存「现在这个姿态」（真机在线读 30004）。
            name = data.get("name")
            raw = data.get("joints")
            joints: Optional[List[float]] = None
            if raw is not None:
                if not isinstance(raw, list) or len(raw) != 6:
                    return self._send(400, {"ok": False, "error": "joints 需要 6 个数"})
                try:
                    joints = [float(v) for v in raw]
                except (TypeError, ValueError):
                    return self._send(400, {"ok": False, "error": "joints 里有非数字"})
            try:
                result = app.arm_pose_save(
                    "" if name is None else str(name),
                    joints=joints,
                    note=str(data.get("note") or ""),
                    source=str(data.get("source") or ""))
            except (TypeError, ValueError) as exc:
                return self._send(422, {"ok": False, "error": str(exc)})
            return self._send(200, result)

        if path == "/arm/poses/delete":
            try:
                result = app.arm_pose_delete(str(data.get("name") or ""))
            except KeyError as exc:
                return self._send(404, {"ok": False, "error": str(exc.args[0])})
            except (TypeError, ValueError) as exc:
                return self._send(400, {"ok": False, "error": str(exc)})
            return self._send(200, result)

        if path == "/arm/record/capture":
            # 记一段：{"joints":[...]?, "hold_ms":300, "label":"抬起"}
            # joints 不给就取「现在这个姿态」（真机在线读 30004）。
            raw = data.get("joints")
            joints: Optional[List[float]] = None
            if raw is not None:
                if not isinstance(raw, list) or len(raw) != 6:
                    return self._send(400, {"ok": False, "error": "joints 需要 6 个数"})
                try:
                    joints = [float(v) for v in raw]
                except (TypeError, ValueError):
                    return self._send(400, {"ok": False, "error": "joints 里有非数字"})
            out = app.arm_rec_capture(joints, hold_ms=data.get("hold_ms", 0),
                                      label=data.get("label") or "")
            return self._send(200 if out.get("ok", True) else 422, out)

        if path == "/arm/record/start":
            return self._send(200, {**app.draft.start(data.get("speed", 20.0)),
                                    "ok": True})

        if path == "/arm/record/stop":
            return self._send(200, {**app.draft.stop(), "ok": True})

        if path == "/arm/record/undo":
            return self._send(200, {**app.draft.undo(), "ok": True})

        if path == "/arm/record/clear":
            return self._send(200, {**app.draft.clear(), "ok": True})

        if path == "/arm/record/plan":
            steps = data.get("steps")
            out = app.arm_rec_plan(steps if isinstance(steps, list) else None,
                                   start=data.get("start") or None)
            return self._send(200 if out.get("ok") else 422, out)

        if path == "/arm/record/save":
            # 存草稿：{"name":"打个招呼","steps":[...]?, "speed":20}
            out = app.arm_rec_save(data.get("name") or "",
                                   steps=data.get("steps") if isinstance(
                                       data.get("steps"), list) else None,
                                   speed=data.get("speed"))
            return self._send(200 if out.get("ok") else 422, out)

        if path == "/arm/record/delete":
            return self._send(200, app.arm_rec_delete(str(data.get("name") or "")))

        if path == "/arm/record/rename":
            return self._send(200, app.arm_rec_rename(str(data.get("old") or ""),
                                                      str(data.get("new") or "")))

        if path == "/arm/record/play":
            # 回放：{"name":"打个招呼","apply":false,"speed":20,"force":false}
            out = app.arm_rec_play(str(data.get("name") or ""),
                                   apply=bool(data.get("apply", False)),
                                   speed=data.get("speed"),
                                   force=bool(data.get("force", False)),
                                   timeout=float(data.get("timeout", 20.0)))
            return self._send(200 if out.get("ok") else 422, out)

        if path == "/arm/attach":
            ip = str(data.get("ip") or app.arm_ip or "192.168.5.1")
            # 用 detach 而不是 close：常驻拟真不能被重连真机顺手杀掉
            app.detach_arm()
            ok = app.attach_arm(ip)
            return self._send(200 if ok else 503,
                              {"ok": ok, "ip": ip, "error": app.arm_error})

        if path == "/arm/enable":
            on = data.get("on", True)
            if isinstance(on, str):
                on = on.strip().lower() in ("1", "true", "yes", "on")
            speed = data.get("speed")
            try:
                speed_val = None if speed in (None, "") else float(speed)
            except (TypeError, ValueError):
                return self._send(400, {"ok": False, "error": "speed 需要是数字"})
            result = app.arm_enable(bool(on), speed=speed_val)
            code = 200 if result.get("ok") else (503 if not result.get("online", True) else 422)
            return self._send(code, result)

        if path == "/arm/drag":
            on = data.get("on", True)
            if isinstance(on, str):
                on = on.strip().lower() in ("1", "true", "yes", "on")
            result = app.arm_drag(bool(on))
            code = 200 if result.get("ok") else (503 if not result.get("online", True) else 422)
            return self._send(code, result)

        if path == "/sim/enter":
            with app._sim_guard:
                child = app.isolated_sim(create=True)
                if child.arm_sim and not child._arm_live():
                    if app._sim_active:
                        return self._send(409, {"ok": False, "code": "sim_busy",
                                                "error": "拟真请求仍在运行，暂不能恢复反馈"})
                    child.detach_arm()
                    child._sim_corner_target = None
                    child._teach = teach_mod.empty_session_two()
                    child._trace_signing_key = os.urandom(32)
                    app._sim_epoch = None
                if not child.attach_sim_arm():
                    return self._send(503, {"ok": False, "error": child.arm_error
                                            or "拟真反馈接入失败"})
                if not app._sim_epoch:
                    app._sim_epoch = uuid.uuid4().hex
                return self._send(200, app.sim_status())

        if path == "/sim/exit":
            with app._sim_guard:
                supplied = self.headers.get("X-Handlink-Sim-Epoch")
                if supplied is not None and supplied != app._sim_epoch:
                    return self._sim_conflict()
                if app._sim_active:
                    return self._send(409, {"ok": False, "code": "sim_busy",
                                            "error": "拟真请求仍在运行，停止或等待完成后再退出"})
                child = app.isolated_sim()
                was_sim = bool(child and child.arm_sim)
                if was_sim:
                    child.detach_arm()
                    child._sim_corner_target = None
                    child._teach = teach_mod.empty_session_two()
                    with child._dispatch_lock:
                        child._trace_signing_key = os.urandom(32)
                app._sim_epoch = None
                return self._send(200, {**app.sim_status(), "was_sim": was_sim,
                                        "note": "已退出拟真；主设备通路未改变"})

        if path == "/sim/selfcheck":
            with app._sim_guard:
                supplied = self.headers.get("X-Handlink-Sim-Epoch")
                if supplied is not None and supplied != app._sim_epoch:
                    return self._sim_conflict()
            # 自检独占一个短生命周期的模拟器，不改变练习实例的速度或姿态。
            with _SimDirectory(prefix="handlink-selfcheck-") as directory:
                root = Path(directory)
                with config_scope(root / "config"):
                    check = App(bus_mod.open_sim(), root=root / "data", workdir=root, sim_only=True)
                    try:
                        out = check.sim_selfcheck()
                    finally:
                        check.close_arm()
                        check.bus.close()
            return self._send(200 if out.get("ok") else 422, out)

        if path == "/scene/calibrate":
            pixels = data.get("pixels") or []
            world = data.get("world")
            try:
                result = app.scene.calibrate(
                    pixels, world,
                    rotate=int(data.get("rotate") or 0),
                    mirror=bool(data.get("mirror", False)),
                    note=str(data.get("note") or ""),
                )
            except ValueError as exc:
                return self._send(422, {"ok": False, "error": str(exc)})
            app.ensure_scene_hub()
            return self._send(200, result)

        if path == "/scene/place":
            try:
                size = data.get("size") or ([0.06, 0.12] if data.get("kind") == "cylinder"
                                            else [0.06, 0.06, 0.06])
                result = app.scene.place(
                    name=str(data.get("name") or "物体"),
                    u=data.get("u"), v=data.get("v"),
                    x=data.get("x"), y=data.get("y"),
                    size=size, kind=str(data.get("kind") or "box"),
                    yaw=float(data.get("yaw") or 0.0),
                    ttl=float(data.get("ttl") or 0.0),
                    meta=data.get("meta") if isinstance(data.get("meta"), dict) else None,
                )
            except ValueError as exc:
                return self._send(422, {"ok": False, "error": str(exc)})
            return self._send(200, {"ok": True, "object": result})

        if path == "/scene/scan":
            action = str(data.get("action") or "").strip()
            if action == "background":
                frame = app.camera.read_raw()
                if frame is None:
                    return self._send(409, {"ok": False,
                                            "error": "没有画面（先打开摄像头）"})
                try:
                    app.scan.set_background(frame)
                except RuntimeError as exc:
                    return self._send(409, {"ok": False, "error": str(exc)})
                return self._send(200, {**app.scan.state(),
                                        "hint": "空桌背景已保存；现在放东西，再点开始扫描"})
            if action == "start":
                if not app.scene.calibrated:
                    return self._send(409, {"ok": False,
                                            "error": "桌面还没标定（先点桌面四角）"})
                app.scan.start()
                app.ensure_scene_hub()
                return self._send(200, app.scan.state())
            if action == "stop":
                return self._send(200, app.scan.stop())
            if action == "clear_background":
                return self._send(200, app.scan.clear_background())
            if action == "once":
                frame = app.camera.read_raw()
                if frame is None:
                    return self._send(409, {"ok": False,
                                            "error": "没有画面（先打开摄像头）"})
                result = app.scan.run(frame)
                return self._send(200, {"ok": True, "result": result,
                                        "scan": app.scan.state(),
                                        "summary": app.scene_summary()})
            return self._send(422, {"ok": False, "error": f"未知动作：{action}"})

        if path == "/scene/object":
            # 页面上点物体改名 / 改尺寸 / 删掉
            name = str(data.get("name") or "")
            if not name:
                return self._send(422, {"ok": False, "error": "缺 name"})
            if data.get("remove"):
                return self._send(200, {"ok": True,
                                        "removed": app.scene.remove_object(name)})
            try:
                obj = app.scene.update_object(
                    name, new_name=data.get("new_name"),
                    size=data.get("size"), yaw=data.get("yaw"),
                    kind=data.get("kind"))
            except ValueError as exc:
                return self._send(422, {"ok": False, "error": str(exc)})
            return self._send(200, {"ok": True, "object": obj})

        if path == "/scene/clear":
            source = data.get("source")
            n = app.scene.clear_objects(str(source) if source else None)
            return self._send(200, {"ok": True, "cleared": n})

        if path == "/scene/calibration/clear":
            return self._send(200, app.scene.clear_calibration())

        if path == "/scene/config":
            hub = app.ensure_scene_hub()
            hz = hub.set_hz(float(data.get("hz", hub.hz)))
            return self._send(200, {"ok": True, "hz": hz, "hub": hub.state()})

        if path == "/scene/detect":
            # 立刻跑一次（不依赖后台线程的节奏），用来验证标定和读数。
            frame = app.camera.read_raw()
            if frame is None:
                return self._send(409, {"ok": False, "error": "没有画面（先打开摄像头）"})
            reading = app.cube.analyze(frame)
            app.scene.update_cube(reading)
            box = None
            # 读 9 格失败时退回「只当它是一个立方体」：抓取只要位置。
            if not reading.get("found"):
                det = boxcv.find_box(frame)
                if det.get("found"):
                    loc = boxcv.locate(app.scene, det)
                    det["located"] = loc
                    if loc.get("ok"):
                        obj = app.scene.update_box(
                            loc["center"],
                            size=(loc["size_m"], loc["size_m"], loc["size_m"]),
                            yaw=float(loc.get("yaw") or 0.0),
                            meta={"origin": "box", "px": det.get("center_px"),
                                  "bbox": det.get("bbox"), "fill": det.get("fill"),
                                  "ms": det.get("ms")},
                        )
                        det["object"] = obj.get("object")
                box = det
            return self._send(200, {"ok": True, "reading": reading, "box": box,
                                    "summary": app.scene_summary()})

        if path == "/camera/open":
            cfg = cam_mod.CameraConfig.from_dict(data)
            app.camera.config = cfg
            try:
                result = app.camera.open()
            except RuntimeError as exc:
                return self._send(409, {"ok": False, "error": str(exc)})
            if result.get("ok"):
                app.ensure_scene_hub()      # 相机一开，标定过的场景就开始跑视觉
            return self._send(200, result)

        if path == "/camera/close":
            return self._send(200, app.camera.close())

        if path == "/camera/detect":
            result = app.camera.enable_recognition(
                enabled=bool(data.get("enable", True)),
                every=int(data.get("every", 6)),
                mode=str(data.get("mode", "hand")),
            )
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/camera/track":
            rect = [data.get("x", 0), data.get("y", 0),
                    data.get("w", 140), data.get("h", 110)]
            result = app.camera.set_template(rect)
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/vision/calibrate":
            return self._vision_calibrate(app, data)

        if path == "/vision/quad":
            return self._send(200, app.cube.set_manual(data.get("points")))

        if path == "/vision/analyze":
            frame = app.camera.read_raw()
            if frame is None:
                return self._send(409, {"ok": False, "error": "没有画面（先打开摄像头）"})
            reading = app.cube.analyze(frame)
            return self._send(200, {"ok": True, **reading})

        if path == "/audio/start":
            result = app.audio_start(data)
            return self._send(200 if result.get("ok") else 409, result)

        if path == "/audio/stop":
            return self._send(200, app.audio.stop())

        if path == "/audio/test":
            result = app.audio_test(data)
            return self._send(200 if result.get("ok") else 409, result)

        if path == "/ai":
            text = str(data.get("text", "")).strip()
            if not text:
                return self._send(400, {"ok": False, "error": "text 不能为空"})
            try:
                result = app.ai_run(
                    text,
                    dry_run=bool(data.get("dry_run", False)),
                    prefer_llm=bool(data.get("prefer_llm", False)),
                    speed_scale=float(data.get("speed_scale", 1.0)),
                )
            except ValueError as exc:
                return self._send(422, {"ok": False, "error": str(exc)})
            return self._send(200 if result.get("ok") else 422, result)

        if path == "/record/start":
            return self._send(200, app.start_recording(data.get("path"), float(data.get("hz", 20))))

        if path == "/record/stop":
            return self._send(200, app.stop_recording())

        if path == "/analyze":
            target = Path(data["path"])
            if not target.is_absolute():
                target = app.workdir / target
            stats = rec_mod.analyze(target)
            return self._send(200, {"ok": True, "stats": stats,
                                    "markdown": rec_mod.to_markdown(stats)})

        return self._send(404, {"ok": False, "error": f"未知路径 {path}"})


def _vision_calibrate(app: App, data: Dict[str, Any]) -> None:
    """魔方视觉的标定动作：学一个面的颜色 / 设托盘基准 / 清空。"""
    op = str(data.get("op") or "").strip().lower()
    if op == "reset":
        app.cube.reset()
        return app._send(200, {"ok": True, "reset": True})
    frame = app.camera.read_raw()
    if frame is None:
        return app._send(409, {"ok": False, "error": "没有画面（先打开摄像头）"})
    if op == "palette":
        face = str(data.get("face") or "").strip().upper()
        if face not in cubecv.LETTERS:
            return app._send(400, {"ok": False,
                                   "error": f"face 只能是 {'/'.join(cubecv.LETTERS)}"})
        result = app.cube.learn(face, frame)
        return app._send(200 if result.get("ok") else 422, result)
    if op == "reference":
        result = app.cube.set_reference(frame)
        return app._send(200 if result.get("ok") else 422, result)
    return app._send(400, {"ok": False, "error": f"未知 op: {op or '(空)'}（palette/reference/reset）"})


class _Server(ThreadingHTTPServer):
    # Windows 上 SO_REUSEADDR 允许两个进程绑同一端口，会让旧进程继续应答，
    # 所以这里关掉，端口占用就明确报错。
    allow_reuse_address = os.name != "nt"
    daemon_threads = True


def make_server(app: App, host: str = "127.0.0.1", port: int = DEFAULT_PORT) -> ThreadingHTTPServer:
    handler = type("BoundHandler", (Handler,), {"app": app})
    httpd = _Server((host, port), handler)
    return httpd


def serve(app: App, host: str = "127.0.0.1", port: int = DEFAULT_PORT) -> None:  # pragma: no cover
    httpd = make_server(app, host, port)
    print(f"handlink 服务已启动: http://{host}:{httpd.server_address[1]}")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()


def serve_parser() -> argparse.ArgumentParser:
    """serve 的参数表（``--sim-arm`` 的解析风格）。

    ``--sim-arm`` / ``--sim-physics`` 这类「用仿真代替硬件」的开关和 App 的字段
    一一对应。``handlink serve`` 子命令可以用 ``parents=[service.serve_parser()]``
    共享同一份定义，不必两处各写一遍。
    """
    p = argparse.ArgumentParser(prog="handlink-serve", description="本地 HTTP 服务")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=DEFAULT_PORT,
                   help=f"HTTP 端口（默认 {DEFAULT_PORT}）")
    p.add_argument("--root")
    p.add_argument("--points-dir")
    p.add_argument("--bus", dest="bus_name", choices=["sim", "can"], default="sim",
                   help="sim=仿真（默认），can=真机")
    p.add_argument("--dll", help="ECanVci64.dll 路径（can 模式）")
    p.add_argument("--hand", help="手部 CAN ID，如 0x65；留空自动识别")
    p.add_argument("--arm", metavar="IP",
                   help="协作臂 IP（如 192.168.5.1）；给了就连 30004，没接则三维视图用仿真")
    p.add_argument("--sim-arm", action="store_true",
                   help="不接真机：起一个进程内虚拟 Nova 5（真 29999/30004 协议）")
    p.add_argument("--sim-physics", action="store_true",
                   help="允许物理仿真：/arm/trace 传 sim=physics 时用 mujoco 回放测力，"
                        "不下发真机（需要 arm64 Python + mujoco）")
    return p


def main(argv: Optional[List[str]] = None) -> int:  # pragma: no cover - 起服务
    """``python -m handlink.service``：和 ``handlink serve`` 同一套开关。"""
    parser = serve_parser()
    args = parser.parse_args(argv)
    if args.sim_arm and (args.bus_name == "can" or args.arm):
        parser.error("--sim-arm 不能与 --bus can 或 --arm 同用")
    if args.bus_name == "can":
        from .canbus import DEFAULT_DLL, CanBus

        hand_bus = CanBus(dll=args.dll or DEFAULT_DLL,
                          hand_id=(int(args.hand, 0) if args.hand else None))
        hand_bus.open()
    else:
        hand_bus = bus_mod.open_sim()
    app = (App.pure_sim(hand_bus, physics_sim=args.sim_physics) if args.sim_arm else
           App(hand_bus, root=Path(args.root) if args.root else None,
               points_dir=Path(args.points_dir) if args.points_dir else None,
               physics_sim=args.sim_physics))
    if args.sim_arm:
        if app.attach_sim_arm():
            print(f"协作臂:   仿真 VirtualDobot 已启动"
                  f"（29999→{app.arm_port}，30004→{app.arm_feed.port}）")
        else:
            print(f"协作臂:   仿真启动失败 —— {app.arm_error}，三维视图退回静态仿真")
    elif args.arm:
        if app.attach_arm(args.arm):
            print(f"协作臂:   {args.arm} 已连上（30004 反馈）")
        else:
            print(f"协作臂:   {args.arm} 连不上 —— {app.arm_error}，三维视图退回仿真")
    if args.sim_physics:
        if physsim_mod is None or not getattr(physsim_mod, "AVAILABLE", False):
            print(f"物理仿真: 开关已打开，但引擎不可用 —— {physsim_install_hint()}", flush=True)
        else:
            print("物理仿真: 已启用（/arm/trace 的 sim=physics）", flush=True)
    print(f"演示页:   http://{args.host}:{args.port}/demo", flush=True)
    try:
        serve(app, args.host, args.port)
    finally:
        app.camera.close()
        app.close_arm()
        hand_bus.close()
    return 0


if __name__ == "__main__":                   # pragma: no cover
    raise SystemExit(main())
