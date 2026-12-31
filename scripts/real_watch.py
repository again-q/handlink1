"""Read-only R01 session. Stop via a per-session flag, never via robot commands."""
import argparse
from brush_lab import record


def watch(seconds):
    last = None
    def status(folder, t, state):
        nonlocal last
        key = (state['mode'], state['enabled'], state['speed_scaling'])
        if key != last:
            with (folder/'stages.txt').open('a', encoding='utf-8') as f:
                print(f'{t:.2f}s', state['mode_name'], key, state['pose'], file=f)
            last = key
        return (folder/'finish.request').exists()
    return record('real', 'R01', seconds, '示教观察；阶段按模式变化自动标记，非书写验收', finish=status)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--seconds', type=int, default=1200)
    n = p.parse_args().seconds
    if not 1 <= n <= 1800:
        p.error('1..1800')
    raise SystemExit(watch(n))
