#!/usr/bin/env python3
"""eval_gap_follow.py 결과 폴더(태그별 csv)를 (태그, 맵) 단위로 요약 → <폴더>/summary.csv + 콘솔 표.

  python3 sim_tools/summarize_results.py sim_tools/results/exp1122_carlen

열: 완주 수, 평균 바퀴, 완주한 회차의 평균 총 시간, 전체 최소 벽 거리(최소/중앙값)와 그 위치 s,
상자1~3 최소 벽 거리(최소/중앙값), 전환 구간 최소, 조향 변화율, mode_drops, 계산 시간, 결과, 충돌 위치 s.
"""

import csv
import glob
import os
import statistics as st
import sys


def num(rs, k):
    return [float(r[k]) for r in rs if r.get(k, '') not in ('', None)]


def mm(x, nd=3):
    return (round(min(x), nd), round(st.median(x), nd)) if x else ('', '')


def main():
    d = sys.argv[1]
    rows = []
    for f in sorted(glob.glob(os.path.join(d, '*.csv'))):
        if f.endswith('_trace.csv') or os.path.basename(f) == 'summary.csv':
            continue
        rows += list(csv.DictReader(open(f)))
    groups = {}
    for r in rows:
        groups.setdefault((r['tag'], r['map']), []).append(r)
    out = []
    for (tag, m), rs in groups.items():
        fin = [r for r in rs if r['finished'] == '1']
        tt = num(fin, 'total_time')
        o = dict(tag=tag, map=m, n=len(rs), finished=len(fin),
                 laps_mean=round(st.mean(int(r['laps_done']) for r in rs), 2),
                 time_mean=round(st.mean(tt), 2) if tt else '')
        o['min_clear_min'], o['min_clear_med'] = mm(num(rs, 'min_clearance'))
        o['min_clear_s'] = ' '.join(sorted({r.get('min_clear_s', '') for r in rs} - {''}))[:40]
        for j in (1, 2, 3):
            o[f'box{j}_min'], o[f'box{j}_med'] = mm(num(rs, f'box{j}_clear'))
        tc = num(rs, 'trans_min_clearance')
        o['trans_min'] = round(min(tc), 3) if tc else ''
        o['steer_rate_mean'] = round(st.mean(num(rs, 'steer_rate_mean')), 1)
        o['mode_drops'] = sum(int(r['mode_drops']) for r in rs)
        cb = num(rs, 'cb_ms_mean')
        o['cb_ms'] = round(st.mean(cb), 2) if cb else ''
        o['results'] = ','.join(sorted(r['result'][:3] for r in rs))
        o['col_s'] = ' '.join(sorted({r['col_s'] for r in rs if r['col_s']}))
        out.append(o)
    with open(os.path.join(d, 'summary.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    for o in out:
        box = ' / '.join(f"{o[f'box{j}_min']}" for j in (1, 2, 3))
        print(f"{o['tag']:20s} {o['map']:16s} 완주 {o['finished']}/{o['n']} 시간 {o['time_mean']!s:>6} "
              f"최소 {o['min_clear_min']!s:>5}(s {o['min_clear_s'][:11]:11s}) 상자 {box:17s} "
              f"전환 {o['trans_min']!s:>5} drops {o['mode_drops']} {o['results']} {o['col_s']}")
    print('→', os.path.join(d, 'summary.csv'))


if __name__ == '__main__':
    main()
