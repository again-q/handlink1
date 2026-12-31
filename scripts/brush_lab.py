"""Browser companion. GET-only, loopback only; never connects to a controller."""
import argparse
import csv
import datetime as dt
import html
import http.client
import json
import math
from pathlib import Path
import re
import time

ROOT = Path(__file__).resolve().parents[1] / 'Log' / 'brush'
PORT = {'sim': 8765, 'real': 8766}


def get(port, path):
    c = http.client.HTTPConnection('127.0.0.1', port, timeout=2)
    try:
        c.request('GET', '/' + path)
        r = c.getresponse()
        if r.status != 200:
            raise ValueError(f'{path}: HTTP {r.status}')
        obj = json.load(r)
        if obj.get('ok') is not True:
            raise ValueError(path + ': 状态不可用')
        return obj
    finally:
        c.close()


def check(s, mode):
    if (s.get('online') is not True or s.get('sim') is not (mode == 'sim') or
            s.get('ip') != ('127.0.0.1' if mode == 'sim' else '192.168.5.1') or
            s.get('pose_source') != 'robot'):
        raise ValueError('反馈离线、回退或来源不符，记录中止')
    pose = s['pose']
    if len(pose) != 6 or not all(math.isfinite(x) for x in pose):
        raise ValueError('无效位姿')


def snapshot(port):
    cfg = get(port, 'arm/trace/config')
    cfg.pop('params', None)
    return dict(bus=get(port, 'health')['bus'], cfg=cfg, teach=get(port, 'teach/state'),
                pen=get(port, 'pen/state'))


def chart(rows, a, b, title):
    x, y = ([r[k] for r in rows] for k in (a, b))
    def axis(v, span):
        lo, hi = min(v), max(v)
        return [(t-lo)*span/max(hi-lo, 0.001) for t in v]
    if a == 1:
        scale = max(max(x)-min(x), max(y)-min(y), .001)
        x0, y0 = min(x), min(y)
        pts = [(20+(i-x0)*180/scale, 200-(j-y0)*180/scale) for i,j in zip(x,y)]
    else:
        pts = [(20+i,200-j) for i,j in zip(axis(x,360),axis(y,180))]
    line = ' '.join(f'{i:.2f},{j:.2f}' for i,j in pts)
    return (f'<h3>{title}</h3>横轴 {min(x):.3f} … {max(x):.3f} ｜纵轴 {min(y):.3f} … {max(y):.3f}'
            f'<svg viewBox="0 0 400 220"><polyline points="{line}" stroke="#087f78" fill="none"/>'
            f'<circle cx="{pts[-1][0]}" cy="{pts[-1][1]}" r="2" fill="#d35325"/></svg>')


def record(mode, name, seconds, note, *, finish=None):
    port = PORT[mode]
    check(get(port, 'arm/state'), mode)
    before = snapshot(port)
    stamp = dt.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    out = ROOT / f'{stamp}-{mode}-{name}'
    out.mkdir(parents=True)
    print('记录开始，程序不控制设备：', out, flush=True)
    rows, reason, after = [], '', None
    with (out/'feedback.csv').open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f)
        w.writerow('t_s x_mm y_mm z_mm rx ry rz tcp_m_s mode enabled error scaling j1 j2 j3 j4 j5 j6'.split())
        start = time.monotonic()
        try:
            while True:
                tick = time.monotonic()
                s = get(port, 'arm/state')
                check(s, mode)
                t = time.monotonic()-start
                row = [round(t,4), *s['pose'], s['tcp_speed_m_s'], s['mode'], s['enabled'], s['error_id'], s['speed_scaling'], *s['joints']]
                rows.append(row)
                w.writerow(row)
                if s['error_id']:
                    raise ValueError('报警字段非零；停止记录不等于停止机器')
                if finish is not None and len(rows) % 10 == 1:
                    f.flush()
                    if finish(out, t, s):
                        break
                if t >= seconds:
                    break
                time.sleep(max(0, .1-(time.monotonic()-tick)))
            after = snapshot(port)
            if any(before[k]!=after[k] for k in ('bus','cfg')) or before['teach']['area']!=after['teach']['area'] or before['pen']['grip']!=after['pen']['grip']:
                reason = '前后配置不同，不作单变量对照'
        except (Exception, KeyboardInterrupt) as exc:
            reason = '不完整：' + (str(exc) or '手动中断')
    meta = dict(mode=mode, port=port, name=name, note=note, started=stamp, requested_s=seconds,
                before=before, after=after, warning=reason, count=len(rows))
    (out/'session.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
    cfg, area = before['cfg'], before['teach']
    tag = '纯拟真' if mode=='sim' else '真臂反馈'
    info = [f'{tag} :{port} ｜ 手部 {before["bus"]} ｜ {name} ｜ {stamp}',
            reason or '采集完成（不是运动验收）', note, f'工作区激活 {area["active"]}，已存角点 {len(area["area"]["corners"])}，本轮示教 {area["done"]}/2，轨迹笔尖标定 {cfg["pen_calibrated"]}',
            f'笔法 {cfg["brush"]["enabled"]}，配置速度 {cfg["tip_speed_mm_s"]} mm/s，CP {cfg["smooth_cp"]}',
            f'{len(rows)} 次 HTTP 快照；非原始控制器帧，可能重复、漏采。TCP 不是受压笔尖。']
    if rows:
        gap = max((b[0]-a[0] for a,b in zip(rows,rows[1:])),default=0)
        info.append(f'时长 {rows[-1][0]:.2f}s，最大间隔 {gap:.3f}s，末次模式 {rows[-1][8]}，峰值 {max(r[7] for r in rows)*1000:.1f} mm/s')
    (out/'summary.txt').write_text('\n'.join(info),encoding='utf-8')
    page = '<meta charset="utf-8"><title>走笔记录</title><style>body{max-width:800px;margin:4% auto;font:17px/1.7 sans-serif;color:#193345}svg{display:block;background:#f1f6f6;width:65%}img{max-width:100%}</style>'
    page += '<h2>'+html.escape(info[0])+'</h2>'+'<br>'.join(map(html.escape,info[1:]))
    if rows:
        page += chart(rows,1,2,'TCP X / Y（mm，等比例）')+chart(rows,0,3,'时间 s / TCP Z mm')+chart(rows,0,7,'时间 s / TCP 速度 m/s')
    for key,title in [('preview','预览'),('result','结束状态'),('ink','可选实物')]:
        page += f'<h3>{title} · 同目录 {key}.png</h3><img src="{key}.png" alt="未附图">'
    (out/'report.html').write_text(page,encoding='utf-8')
    print('\n'.join(info), '\n',out/'report.html')
    return int(bool(reason))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode', choices=PORT)
    p.add_argument('name')
    p.add_argument('seconds',type=int,choices=range(0,181),metavar='0..180')
    p.add_argument('--note',default='')
    args = p.parse_args()
    if not re.fullmatch(r'[\w-]{1,36}', args.name):
        p.error('编号只用中英文、数字、横线或下划线，最长36字符')
    try:
        raise SystemExit(record(**vars(args)))
    except (OSError, ValueError, KeyError, http.client.HTTPException) as e:
        raise SystemExit(f'记录失败：{e}')
