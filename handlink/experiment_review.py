"""Offline only: python -m handlink.experiment_review [directory] [--export] [--action ID]."""
import argparse
from collections import Counter, deque
import json
from pathlib import Path
import struct

from . import arm_feed
from .experiment import FRAME, ROOT, SOURCES, dump


def latest(root=ROOT):
    sessions = list(root.glob('*/session.json'))
    if not sessions:
        raise ValueError('找不到实验记录')
    return max(sessions, key=lambda p: (p.parent.name[:15], p.stat().st_mtime_ns)).parent


def events(folder, stats):
    path = folder / 'events.jsonl'
    if not path.exists():
        stats['missing_events'] = True
        return
    with path.open('rb') as f:
        for line in f:
            try:
                event = json.loads(line)
                if isinstance(event, dict) and 'kind' in event and 't_ns' in event:
                    yield event
                else:
                    stats['invalid_lines'] += 1
            except (UnicodeError, ValueError):
                stats['invalid_lines'] += 1


def frames(folder, stats):
    path = folder / 'feedback.bin'
    if not path.exists():
        stats['missing_feedback'] = True
        return
    with path.open('rb') as f:
        while True:
            packet = f.read(FRAME.size)
            if not packet:
                return
            if len(packet) != FRAME.size:
                stats['partial_bytes'] = len(packet)
                return
            t, source, raw = FRAME.unpack(packet)
            if (source not in SOURCES or struct.unpack_from('<H', raw)[0] != arm_feed.FRAME_SIZE
                    or struct.unpack_from('<Q', raw, 48)[0] != arm_feed.TEST_VALUE):
                stats['invalid_frames'] += 1
                continue
            yield t, SOURCES[source], raw


def review(folder, export=False, action=None):
    folder = Path(folder)
    meta = json.loads((folder / 'session.json').read_text(encoding='utf-8'))
    if meta.get('version') != 1 or meta.get('frame_format') != FRAME.format:
        raise ValueError('记录版本不兼容')
    stats = Counter()
    counts = Counter()
    problems = deque(maxlen=24)
    clicks, related, posted, trace = {}, set(), set(), []
    outstanding = set()
    was_live = False
    for e in events(folder, stats):
        k, a = e['kind'], e.get('action')
        counts[k] += 1
        if action and a == action:
            trace.append(e)
        if k == 'ui.click':
            clicks[a] = e
        if k == 'http.request' and a:
            related.add(a)
            if e.get('method') == 'POST':
                posted.add(a)
        if k == 'command.send':
            outstanding.add(e.get('attempt_id'))
        if k in ('command.reply', 'command.error'):
            outstanding.discard(e.get('attempt_id'))
        if k == 'arm.feedback':
            if was_live and not e['live']:
                stats['feedback_interruptions'] += 1
            was_live = e['live']
        if k == 'ui.dropped':
            stats['browser_lost'] += e.get('count', 0)
        data = e.get('data') if isinstance(e.get('data'), dict) else {}
        if (k.endswith(('.error', '.exception', '.disconnected', '.connect_error', '.serialization_error'))
                or k == 'command.reply' and e.get('code') != 0
                or k == 'arm.state' and (e.get('error') or e.get('collision'))
                or k == 'http.response' and (e.get('status', 0) >= 400 or data.get('ok') is False)
                or k == 'ui.notice' and e.get('code') in ('error', 'blocked', 'required', 'stale',
                      'source_unknown', 'feedback_missing', 'source_mismatch', 'stop_requested')):
            stats['issues'] += 1
            row = {key: value for key, value in e.items() if key != 'data'}
            row['detail'] = str(data.get('error') or data.get('reason') or e.get('data') or '')[:300]
            problems.append(row)
    for row in problems:
        row['button'] = clicks.get(row.get('action'), {}).get('target')
    last = None
    sources = Counter()
    # Exclusive creation prevents overwriting an existing export or the original archive.
    out = (folder/'samples.jsonl').open('x', encoding='utf-8') if export else None
    try:
        for t, source, raw in frames(folder, stats):
            sources[source] += 1
            clock = struct.unpack_from('<Q', raw, 32)[0]
            gap = None if last is None else t - last[0]
            if gap is not None:
                stats['max_host_gap_ns'] = max(stats['max_host_gap_ns'], gap)
                if gap > 40_000_000:
                    stats['host_gaps_over_40ms'] += 1
                if source == last[1] and clock <= last[2]:
                    stats['nonincreasing_controller_time'] += 1
            last = t, source, clock
            if out:
                out.write(dump(dict(session=meta['id'], t_ns=t, source=source, gap_ns=gap,
                                    label=None, feedback=arm_feed.parse_frame(raw))) + '\n')
    finally:
        if out:
            out.close()
    if meta.get('frames') != sum(sources.values()) or meta.get('events') != sum(counts.values()):
        stats['counts_unconfirmed'] = True
    if outstanding:
        stats['commands_missing_result'] = len(outstanding)
    if not sources:
        stats['no_arm_feedback'] = True
    if meta['state'] != 'closed' or meta.get('dropped'):
        stats['incomplete'] = True
    return dict(id=meta['id'], state=meta['state'], dropped=meta.get('dropped'),
                duration_ns=meta.get('duration_ns'), error=meta.get('error'), frames=sources,
                events=counts, quality=stats, recent_issues=list(problems),
                clicks_without_linked_request=[v for key, v in clicks.items() if key not in related][-12:],
                clicks_with_get_only=[v for key, v in clicks.items() if key in related and key not in posted][-12:],
                action_events=trace)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder', nargs='?', type=Path)
    p.add_argument('--action', help='关联一个浏览器操作的全部事件')
    p.add_argument('--export', action='store_true', help='逐帧导出 samples.jsonl，不推断标签')
    args = p.parse_args()
    try:
        print(json.dumps(review(args.folder or latest(), args.export, args.action), ensure_ascii=False, indent=2))
    except (OSError, ValueError, KeyError) as exc:
        p.error(str(exc))


if __name__ == '__main__':
    main()
