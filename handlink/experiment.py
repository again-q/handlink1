"""Manual experiment flight recorder. No device opens, control calls or network IO."""
from __future__ import annotations

import dataclasses
import datetime as dt
import hashlib
import json
import math
from pathlib import Path
import queue
import re
import shutil
import struct
import threading
import time
import uuid

from . import arm_feed

ROOT = Path('Log') / 'experiments'
FRAME = struct.Struct('<QB1440s')  # host monotonic offset (ns), source, original controller packet
SOURCES = {0: 'unknown', 1: 'real', 2: 'sim'}
PRIVATE = re.compile('token|secret|passw|cookie|authorization|api.key|base64|credential|signature|^epoch$', re.I)
ACTION = re.compile(r'[A-Za-z0-9_-]{1,64}')


def clean(value, depth=0):
    """Serialize in the writer, never on a feedback/control thread."""
    if depth > 14:
        return '[depth]'
    if dataclasses.is_dataclass(value):
        value = vars(value)
    if isinstance(value, dict):
        return {str(k): clean(v, depth+1) for k, v in value.items() if not PRIVATE.search(str(k))}
    if isinstance(value, (list, tuple)):
        return [clean(v, depth+1) for v in value]
    if isinstance(value, str):
        return value[:2048]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if value is None or isinstance(value, (bool, float, int)):
        return value
    return str(value)[:256]


def dump(obj):
    return json.dumps(clean(obj), ensure_ascii=False, separators=(',', ':'), allow_nan=False)


def save(folder, meta):
    tmp = folder / 'session.tmp'
    tmp.write_text(dump(meta), encoding='utf-8')
    tmp.replace(folder / 'session.json')


def revision():
    # Includes uncommitted changes and works with packaged copies without git.
    digest = hashlib.sha256()
    for path in sorted(Path(__file__).parent.glob('*.py')):
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


class FeedObserver:
    def __init__(self, recorder, source):
        self.recorder, self.source = recorder, source

    def frame(self, raw):
        self.recorder.put(None, (self.source, raw))

    def event(self, kind, **fields):
        self.recorder.event(kind, source=SOURCES[self.source], **fields)


class Session:
    def __init__(self, root, snapshot, sample):
        self.id = dt.datetime.now().strftime('%Y%m%d-%H%M%S-') + uuid.uuid4().hex[:10]
        self.folder = root / self.id
        self.folder.mkdir(parents=True)
        self.sample = sample
        self.items = queue.Queue(maxsize=4096)
        self.finished = threading.Event()
        self.ready = threading.Event()
        self.frames = self.dropped = self.events = 0
        self.error = ''
        self.end = None
        self.meta = dict(version=1, id=self.id, before=snapshot(), code_sha256=revision(),
                         state='recording', frame_format=FRAME.format, sources=SOURCES)
        self.start = time.monotonic_ns()
        self.meta.update(start_unix_ns=time.time_ns(), start_monotonic_ns=self.start)
        self.thread = threading.Thread(target=self.write, name='experiment-writer', daemon=True)

    def write(self):
        try:
            save(self.folder, self.meta)
            with (self.folder/'feedback.bin').open('xb') as binary, (self.folder/'events.jsonl').open(
                    'x', encoding='utf-8', newline='\n', errors='backslashreplace') as events:
                def emit(t, kind, data):
                    try:
                        line = dump(dict(t_ns=t, kind=kind, **data))
                    except Exception:
                        self.dropped += 1
                        line = dump(dict(t_ns=t, kind='record.serialization_error', item=kind))
                    events.write(line + '\n')
                    self.events += 1

                next_sample = flush = 0
                if shutil.disk_usage(self.folder).free < 256 * 1024**2:
                    raise OSError('磁盘剩余不足 256 MiB')
                space = time.monotonic_ns() + 2_000_000_000
                self.ready.set()
                previous = None
                last_live = None
                while not self.finished.is_set() or not self.items.empty():
                    now = time.monotonic_ns()
                    if now >= space:
                        if shutil.disk_usage(self.folder).free < 256 * 1024**2:
                            raise OSError('磁盘剩余不足 256 MiB')
                        space = now + 2_000_000_000
                    if now >= flush:
                        events.flush()
                        binary.flush()
                        flush = now + 250_000_000
                    if now >= next_sample and self.end is None:
                        try:
                            sample = self.sample()
                            age = sample.get('arm_age_s')
                            live = age is not None and age < 1.5
                            if live != last_live:
                                emit(now-self.start, 'arm.feedback', dict(live=live, age_s=age))
                                last_live = live
                            emit(now-self.start, 'devices', sample)
                        except Exception as exc:
                            emit(now-self.start, 'devices.error', {'error': str(exc)})
                        next_sample = now + 50_000_000
                    try:
                        timeout = max(0, min(.05, (next_sample-time.monotonic_ns())/1e9)) if self.end is None else .02
                        t, kind, data = self.items.get(timeout=timeout)
                    except queue.Empty:
                        continue
                    if kind is not None:
                        emit(t, kind, data)
                        continue
                    source, raw = data
                    if len(raw) != arm_feed.FRAME_SIZE:
                        self.dropped += 1
                        continue
                    binary.write(FRAME.pack(t, source, raw))
                    self.frames += 1
                    state = (source, raw[1029], raw[1038], raw[1026], int.from_bytes(raw[24:32], 'little'))
                    if previous != state:
                        emit(t, 'arm.state', dict(source=SOURCES[source], error=state[1], collision=state[2],
                                                  enabled=state[3], mode=state[4]))
                        previous = state
            self.meta.update(state='closed', events=self.events, frames=self.frames, dropped=self.dropped)
            save(self.folder, self.meta)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
            self.end = time.monotonic_ns()
            self.finished.set()
            try:
                self.meta.update(state='incomplete', error=self.error, frames=self.frames, dropped=self.dropped)
                save(self.folder, self.meta)
            except Exception:
                pass  # the initial 'recording' manifest still distinguishes a partial archive
        finally:
            self.ready.set()


class Recorder:
    def __init__(self, root, snapshot, sample):
        self.root, self.snapshot, self.sample = root, snapshot, sample
        self.current = None
        self.local = threading.local()
        self.lifecycle = threading.Lock()
        self.gate = threading.Lock()

    def status(self):
        s = self.current
        pending = bool(s and s.finished.is_set() and s.thread.is_alive())
        error = (s.error or ('正在写入' if pending else '')) if s else ''
        return dict(ok=not error, active=bool(s and not s.finished.is_set()),
                    id=s.id if s else '', elapsed=round(((s.end or time.monotonic_ns())-s.start)/1e9, 2) if s else 0,
                    dropped=s.dropped if s else 0, error=error, frames=s.frames if s else 0)

    def start(self):
        with self.lifecycle:
            if self.current and self.current.thread.is_alive():
                raise ValueError('实验仍在记录或收尾')
            s = Session(self.root, self.snapshot, self.sample)
            s.thread.start()
            s.ready.wait()
            self.current = s
            return self.status()

    def stop(self, sid, reason='manual'):
        with self.lifecycle:
            s = self.current
            if not s or sid != s.id:
                raise ValueError('记录编号已变更')
            if not s.finished.is_set():
                with self.gate:
                    s.end = time.monotonic_ns()
                    s.meta.update(duration_ns=s.end-s.start, reason=reason)
                    # Queue consumer must see the closing snapshot before it finalizes.
                try:
                    s.meta['after'] = self.snapshot()
                except Exception as exc:
                    s.meta['snapshot_error'] = str(exc)
                s.finished.set()
            s.thread.join(timeout=4)
            if s.thread.is_alive():
                return {**self.status(), 'ok': False, 'error': '仍在写入，请稍后确认'}
            return self.status()

    def close(self):
        if self.status()['active']:
            self.stop(self.current.id, 'shutdown')

    def put(self, kind, data, sid=None):
        s = self.current
        if not s or s.finished.is_set():
            return False
        with self.gate:
            if s is not self.current or s.end is not None or (sid and sid != s.id):
                return False
            try:
                s.items.put_nowait((time.monotonic_ns()-s.start, kind, data))
                return True
            except queue.Full:
                s.dropped += 1
                return False

    def event(self, kind, **fields):
        if self.current:
            self.put(kind, {**fields, **getattr(self.local, 'context', {})}, getattr(self.local, 'sid', None))

    def bind_worker(self, run):
        context = getattr(self.local, 'context', {})
        sid = getattr(self.local, 'sid', None)

        def wrapped():
            self.local.context, self.local.sid = context, sid
            return run()
        return wrapped

    def begin(self, path, action, method='POST'):
        self.local.sid = self.current.id
        self.local.context = dict(request=uuid.uuid4().hex, path=path, method=method,
                                  action=action if ACTION.fullmatch(action) else '')
        self.local.started = time.monotonic_ns()
        self.event('http.request')

    def http(self, kind, data, **fields):
        ctx = getattr(self.local, 'context', None)
        if not ctx:
            return
        if not ctx['path'].startswith(('/arm/', '/teach/', '/pen/', '/hand/', '/camera/', '/glove/',
                                      '/vision/', '/scene/', '/action', '/pose', '/point', '/track', '/stop')):
            data = None
        self.event(kind, data=data, elapsed_ns=time.monotonic_ns()-self.local.started, **fields)

    def browser(self, sid, batch):
        if not self.current or self.current.id != sid or self.current.finished.is_set():
            raise ValueError('实验已结束或编号不匹配')
        if not isinstance(batch, list) or len(batch) > 64:
            raise ValueError('无效事件批次')
        count = 0
        for item in batch:
            if not isinstance(item, dict) or item.get('kind') not in (
                    'click', 'change', 'key', 'notice', 'page', 'error', 'pad', 'dropped'):
                continue
            fields = {k: v for k, v in item.items() if k in ('at_ms', 'value', 'x', 'y', 'count')
                      and isinstance(v, (int, float)) and abs(v) <= 2**53}
            for key in ('action', 'target', 'key', 'code', 'page', 'phase'):
                value = item.get(key)
                if isinstance(value, str) and re.fullmatch(r'[\w./:#-]{1,96}', value):
                    fields[key] = value
            count += self.put('ui.' + item['kind'], fields, sid)
        return {'ok': count == len(batch), 'accepted': count}
