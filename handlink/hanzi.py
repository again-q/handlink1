"""汉字笔顺数据 → 多段轨迹（毛笔字的第一步：字体转轨迹）。

为什么不走「字形轮廓」
----------------------
另一种做法是取字体的轮廓线（glyf 表），但那画出来是**空心字**：机械臂会沿着字的
外框描一圈，和真人拿毛笔写完全不是一回事。写毛笔字的主线是**笔画中心线 + 笔顺**，
所以这里用的是 makemeahanzi / hanzi-writer-data 的 ``medians``：

    {
      "strokes": ["M 428 824 Q ...", ...],   # SVG 轮廓（不用）
      "medians": [[[428,824],[451,809],...], ...],  # 每一笔的中心线折线，带笔顺
    }

坐标是 1024×1024 的方格、**y 轴向下**（SVG 习惯）。这里只做坐标换算，笔法（起笔
顿笔、提按、粗细）一概不碰——那是后面「量笔尖高度 + 调参」阶段的事。

数据从哪来
----------
``https://unpkg.com/hanzi-writer-data@2.0.1/<字>.json``，按需下载、落盘缓存到
``~/.handlink/hanzi/``。这个包是 makemeahanzi 的 npm 分发版，一份数据两种用。
"""
from __future__ import annotations

import json
import os
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .config_scope import scoped_path

#: hanzi-writer-data 的版本和地址模板。换源只改这一行。
VERSION = "2.0.1"
CDN = "https://unpkg.com/hanzi-writer-data@%s/%%s.json" % VERSION
#: 备用镜像，主 CDN 不通时依次试
MIRRORS = (
    "https://fastly.jsdelivr.net/npm/hanzi-writer-data@%s/%%s.json" % VERSION,
    "https://registry.npmmirror.com/hanzi-writer-data/%s/files/%%s.json" % VERSION,
)

#: 数据画布的边长（像素）。所有坐标除以它就是 0~1。
CANVAS = 1024.0

#: 缓存目录：HANDLINK_HANZI_DIR 或 ~/.handlink/hanzi
ENV_DIR = "HANDLINK_HANZI_DIR"


def cache_dir() -> Path:
    """缓存目录：拟真隔离目录，或环境变量 → 家目录 → 仓库内。

    最后那个兜底是必须的：本机沙箱只允许写工作区，``~/.handlink`` 会被拒
    （实测 WinError 5）。不兜底的话，「写缓存失败」会被误当成「下载失败」，
    报出来的错误是 403/超时，和真正的原因差十万八千里。
    """
    isolated = scoped_path("hanzi")
    if isolated is not None:
        return isolated
    env = os.environ.get(ENV_DIR)
    if env:
        return Path(env)
    home = Path.home() / ".handlink" / "hanzi"
    for cand in (home, Path(__file__).resolve().parent.parent / ".handlink" / "hanzi"):
        try:
            cand.mkdir(parents=True, exist_ok=True)
            probe = cand / ".writable"
            probe.write_text("", encoding="utf-8")
            probe.unlink()
            return cand
        except OSError:
            continue
    return home


def _urls(char: str) -> List[str]:
    q = urllib.parse.quote(char)
    return [t % q for t in (CDN, *MIRRORS)]


def load_raw(char: str, timeout: float = 15.0) -> Dict[str, Any]:
    """取一个字的原始 JSON：先看缓存，非拟真模式才允许下载。"""
    if len(char) != 1:
        raise ValueError("一次只能取一个汉字，收到：%r" % (char,))
    name = "%s.json" % char
    isolated = scoped_path("hanzi", name)
    path = isolated or cache_dir() / name
    if path.is_file():
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
            if isolated is None or isinstance(raw, dict):
                return raw
        except (OSError, ValueError):
            pass
    if isolated is not None:
        # Small original centerline fixture: horizontal first, vertical second.
        # The simulator can practice without downloading a font or using live data.
        if char == "十" and not path.exists():
            return {"medians": [[[270, 540], [730, 540]], [[500, 780], [500, 280]]]}
        raise RuntimeError(f"拟真离线模式：缺少或无法读取「{char}」的笔顺；可先用示例「十」")
    last: Optional[Exception] = None
    for url in _urls(char):
        try:
            # UA 必须像浏览器：unpkg 对非浏览器 UA 直接回 403（实测 handlink/1.0 被拒）
            req = urllib.request.Request(url, headers={
                # UA 必须是一条完整的浏览器串：只写 "Mozilla/5.0 (...)" 仍会被
                # unpkg 回 403（实测）；带上 Chrome/120 Safari/537.36 才放行。
                "User-Agent": ("Mozilla/5.0 (Windows NT 10.0; Win64; x64) "
                               "AppleWebKit/537.36 (KHTML, like Gecko) "
                               "Chrome/120.0 Safari/537.36"),
                "Accept": "application/json,*/*"})
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            try:                      # 缓存是加分项，写不进去不该影响这一次
                path.parent.mkdir(parents=True, exist_ok=True)
                tmp = path.with_name(path.name + ".tmp")
                tmp.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
                os.replace(tmp, path)
            except OSError:
                pass
            return data
        except Exception as exc:       # 网络问题、404、JSON 坏了都走下一个源
            last = exc
            continue
    raise RuntimeError("取不到「%s」的笔顺数据（试过 %d 个源）：%s"
                       % (char, len(_urls(char)), last))


def strokes_of(char: str, raw: Optional[Dict[str, Any]] = None) -> List[List[Tuple[float, float]]]:
    """一个字 → 笔画列表，每笔是 [(x, y), ...]，**画布归一化 0~1、y 轴向上**。

    y 要翻：数据是 SVG 习惯（y 向下），而画布（``trace2d.canvas_to_paper``）是
    y 向下、纸面 y 向上。翻在这里做，下游完全不用管数据长什么样。
    """
    data = raw if raw is not None else load_raw(char)
    out: List[List[Tuple[float, float]]] = []
    for median in data.get("medians") or []:
        pts: List[Tuple[float, float]] = []
        for p in median:
            if not isinstance(p, (list, tuple)) or len(p) < 2:
                continue
            # (u, v) 都是 0~1。**v 越大越靠字的上方**——数据是 1024 网格、y 轴向上
            # （用「王」验证过：顶横的平均 y=677，底横 y=118，顶横更大）。
            # 这里千万不能翻 y；早期版本按 SVG 的「y 向下」处理，结果整幅字上下颠倒。
            pts.append((float(p[0]) / CANVAS, float(p[1]) / CANVAS))
        if len(pts) >= 2:
            out.append(pts)
    return out


#: 一个字默认写多大（毫米）。``None`` = 用可达区最短边。
DEFAULT_EM_MM = 120.0
#: 字与字之间的间距（毫米）。
DEFAULT_GAP_MM = 18.0


def text_strokes(text: str, cfg: Any = None,
                 em_mm: Optional[float] = None,
                 gap_mm: float = DEFAULT_GAP_MM,
                 align: str = "center",
                 raw_of: Optional[Any] = None) -> List[List[List[float]]]:
    """一段文字 → 一组笔画（画布归一化 0~1），按**字号**排版，从左到右。

    为什么不能直接把字形铺满整张画布
    ---------------------------------
    画布对应的纸面是一个 740×300 mm 的矩形，而字形是**正方形**。把 1024×1024 的
    字形直接拉满 0~1，等于一个字写 740 mm 宽、还横向拉扁——单笔长度能到 130 mm，
    关节一次要转十几度，直接超红线。所以这里按 ``em_mm``（字号，毫米）排版：
    每个字占一个 ``em_mm × em_mm`` 的方框，整行在可达区里居中。

    返回的点直接喂给 ``trace2d.trace_strokes_to_joints(strokes)``。
    """
    from . import trace2d

    conf = cfg if cfg is not None else trace2d.DEFAULT
    chars = [c for c in str(text) if not c.isspace()]
    if not chars:
        return []

    # 用四点工作区标定过纸面时，纸不是手填的 region 矩形：字号必须按纸的
    # 实际宽高排，文字要落在纸面中央。否则大可达区（740×300）会盖住
    # 实际那张 136×96 的纸，预览和书写会跑到纸外。
    area = None
    if getattr(conf, "workarea_quad", True):
        from . import teach
        saved = teach.load()
        if len(saved.corners) == 4 and saved.width_mm > 0 and saved.height_mm > 0:
            area = saved
    if area is not None:
        width, depth = area.width_mm, area.height_mm
    else:
        x0, x1 = conf.region_x
        y0, y1 = conf.region_y
        width, depth = x1 - x0, y1 - y0

    n = len(chars)
    # 字号不能超过「可达区里放得下」的尺寸：横向要能塞下 n 个字 + 间距，
    # 纵向不能超出可达深度。
    limit_w = (width - gap_mm * (n - 1)) / n
    em = float(em_mm if em_mm else min(DEFAULT_EM_MM, depth))
    em = max(10.0, min(em, limit_w, depth))
    total_w = em * n + gap_mm * (n - 1)

    if area is not None:
        # 画布归一化坐标 (u,v) 直接就覆盖整张纸：u=0..1 是纸宽，v=0..1
        # 是纸高（从上到下）。字号换成画布单位后，直接以纸面中心排版。
        em_u, em_v = em / width, em / depth
        gap_u = gap_mm / width
        total_u = em_u * n + gap_u * (n - 1)
        if align == "left":
            left_u = 0.0
        elif align == "right":
            left_u = 1.0 - total_u
        else:
            left_u = (1.0 - total_u) / 2.0
        v_bottom = 0.5 + em_v / 2.0
        result: List[List[List[float]]] = []
        for i, ch in enumerate(chars):
            raw = raw_of(ch) if raw_of else load_raw(ch)
            for stroke in strokes_of(ch, raw):
                pts = []
                for u, v in stroke:
                    # 字形数据 v 越大越靠字顶；画布 v 从上往下，所以要反一下。
                    pts.append([left_u + i * (em_u + gap_u) + u * em_u,
                                v_bottom - v * em_v])
                result.append(pts)
        return result

    if align == "left":
        left = x0
    elif align == "right":
        left = x1 - total_w
    else:
        left = x0 + (width - total_w) / 2.0
    # 竖直方向居中：字形方框放在可达区中间
    top = y0 + (depth - em) / 2.0

    # 字形方框在纸面上的「底边」：纸面 y 越大越远离操作者，
    # 所以 v=0（字底）落在较小的 y 上，v=1（字顶）落在较大的 y 上。
    y_mid = (y1 + y0) / 2.0
    y_bottom = y_mid - em / 2.0

    paper_strokes: List[List[List[float]]] = []
    for i, ch in enumerate(chars):
        raw = raw_of(ch) if raw_of else load_raw(ch)
        cx = left + i * (em + gap_mm)
        for stroke in strokes_of(ch, raw):
            pts = []
            for u, v in stroke:
                # v 越大越靠字顶，纸面 y 越大越远离人 → 直接用加号。
                # 写成 y_top - v*em 会让整幅字上下颠倒（这里错过一次）。
                pts.append([cx + u * em, y_bottom + v * em])
            paper_strokes.append(pts)
    # 统一转回画布归一化坐标：下游（trace2d）只认 0~1
    return [[list(trace2d.paper_to_canvas(px, py, conf)) for px, py in stroke]
            for stroke in paper_strokes]


def plan(text: str, cfg: Any = None, em_mm: Optional[float] = None,
         gap_mm: float = DEFAULT_GAP_MM, align: str = "center") -> Dict[str, Any]:
    """文字 → 多段轨迹计划（和 ``/arm/trace`` 的返回结构一致）。

    这是「字体转轨迹」对外的**唯一**入口：页面和脚本都走它，保证同一份数据。
    ``em_mm`` 是字号（毫米），不传就用默认 120 mm。
    """
    from . import trace2d

    conf = cfg if cfg is not None else trace2d.DEFAULT
    strokes = text_strokes(text, conf, em_mm=em_mm, gap_mm=gap_mm, align=align)
    if not strokes:
        return {"ok": False, "error": "没有可写的字"}
    result = trace2d.trace_strokes_to_joints(strokes, conf)
    # 笔画本身也带回去：服务端要拿它再走一遍 arm_trace（下发那条路），
    # 不带的话就得把同一个字形算两遍。
    result["_strokes"] = strokes
    if result.get("ok"):
        result["text"] = text
        result["n_text_strokes"] = len(strokes)
        result["em_mm"] = em_mm if em_mm else min(DEFAULT_EM_MM,
                                                   max(10.0, conf.region_y[1] - conf.region_y[0]))
    return result
