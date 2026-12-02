# -*- coding: utf-8 -*-
"""Analyze real v0.5.9 hold or v0.6.0 route CSV without scipy/matplotlib.
Creates metric summary CSV, Korean/English markdown report, and SVG plots.
No samples are invented. CLI: python analyze_pid_csv_v060.py path/to/log.csv
"""
from __future__ import annotations
import csv, math, sys, argparse, statistics, html
from pathlib import Path

THR=('v_fl','v_fr','v_rl','v_rr','h_l','h_r')
LIMITS={'roll_deg':2.0,'pitch_deg':2.0,'yaw_deg':3.0,'z':0.15}

def finite(x):
    try:
        v=float(x);return v if math.isfinite(v) else float('nan')
    except (TypeError,ValueError):return float('nan')
def angerr(a,b):return (a-b+180)%360-180

def draw_svg(path,panels,route=False):
    w,h=1040,180*len(panels)+55
    doc=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}">',
         '<rect width="100%" height="100%" fill="#ffffff"/>',
         '<text x="35" y="28" font-size="20" font-family="Arial" font-weight="bold" fill="#163b52">Gazebo ROV telemetry (measured CSV)</text>']
    for i,(label,xs,ys,targets,ylabel) in enumerate(panels):
        y0=52+i*180;left=72;right=w-35;top=y0+20;bottom=y0+137
        vals=[v for v in ys+targets if math.isfinite(v)]
        if not vals:continue
        lo=min(vals);hi=max(vals)
        span=max(hi-lo,0.1);lo-=span*.12;hi+=span*.12
        tmax=max(xs) if xs else 1; tmin=min(xs) if xs else 0
        if tmax==tmin:tmax+=1
        xf=lambda t:left+(t-tmin)/(tmax-tmin)*(right-left)
        yf=lambda v:bottom-(v-lo)/(hi-lo)*(bottom-top)
        doc += [f'<rect x="{left}" y="{top}" width="{right-left}" height="{bottom-top}" fill="#f8fafc" stroke="#d0dae1"/>',
                f'<text x="{left}" y="{y0+13}" font-size="13" font-family="Arial" fill="#163b52">{html.escape(label)} ({html.escape(ylabel)})</text>']
        for c in range(3):
            v=lo+(hi-lo)*c/2;y=yf(v)
            doc.append(f'<line x1="{left}" y1="{y:.1f}" x2="{right}" y2="{y:.1f}" stroke="#e5edf2"/>')
            doc.append(f'<text x="{left-7}" y="{y+4:.1f}" text-anchor="end" font-size="11" font-family="Arial" fill="#465964">{v:.2f}</text>')
        stride=max(1,len(xs)//1200)
        for data,color,dash in ((ys,'#1871ba',''),(targets,'#e59020','stroke-dasharray="7 4"')):
            pts=' '.join(f'{xf(xs[j]):.1f},{yf(data[j]):.1f}' for j in range(0,len(xs),stride) if math.isfinite(data[j]))
            doc.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="1.8" {dash}/>' )
        doc.append(f'<text x="{right-8}" y="{bottom+18}" text-anchor="end" font-size="10" font-family="Arial" fill="#586777">elapsed time (wall seconds): {tmin:.1f}–{tmax:.1f}</text>')
    doc.append('</svg>');path.write_text('\n'.join(doc),encoding='utf-8')

def process(inp:Path,root:Path):
    if not inp.is_file():raise FileNotFoundError(f'CSV not found: {inp}')
    with inp.open(newline='',encoding='utf-8-sig') as fp:
        data=list(csv.DictReader(fp))
    if not data:raise ValueError('CSV empty')
    required=['wall_elapsed_s','z','roll_deg','pitch_deg','yaw_deg','target_z','target_yaw_deg']
    if any(k not in data[0] for k in required):raise ValueError('Missing required columns: '+str([k for k in required if k not in data[0]]))
    rows=[]
    for r in data:
        if all(math.isfinite(finite(r.get(k))) for k in required):rows.append(r)
    if not rows:raise ValueError('No valid numeric samples')
    times=[finite(r['wall_elapsed_s']) for r in rows]
    indices=[i for i,t in enumerate(times) if t>=times[-1]-5]
    if not indices:raise ValueError('Unable to find final window')
    is_route='waypoint_id' in rows[0]
    metric=[];series=[]
    for name,targetcol in [('roll_deg',None),('pitch_deg',None),('yaw_deg','target_yaw_deg'),('z','target_z')]:
        obs=[finite(r[name]) for r in rows]
        tgt=[0.]*len(rows) if targetcol is None else [finite(r[targetcol]) for r in rows]
        err=[angerr(a,b) if name=='yaw_deg' else a-b for a,b in zip(obs,tgt)]
        aerr=[abs(e) for e in err];final=[err[i] for i in indices]
        rmse=lambda v:math.sqrt(sum(x*x for x in v)/len(v))
        item={'metric':name,'count':len(rows),'mean_abs_error':sum(aerr)/len(aerr),
          'rmse':rmse(err),'max_abs_error':max(aerr),
          'final5_mean_abs_error':sum(abs(x) for x in final)/len(final),
          'final5_rmse':rmse(final),'final5_max_abs_error':max(abs(x) for x in final),
          'threshold':LIMITS[name], 'pass_final5': max(abs(x) for x in final)<=LIMITS[name]}
        metric.append(item);series.append((name,times,obs,tgt,'deg' if name!='z' else 'm'))
    cmds=[finite(r.get(t)) for r in rows for t in THR]
    cmds=[v for v in cmds if math.isfinite(v)]
    saturation=sum(abs(v)>=34.5 for v in cmds)/len(cmds) if cmds else float('nan')
    span=times[-1]-times[0]
    complete='ROUTE_COMPLETE not recorded in CSV; see controller console.'
    if is_route:
        visited=[r['waypoint_id'] for r in rows if r.get('phase')=='ROUTE']
        furthest=max(int(r['waypoint_index']) for r in rows if r.get('waypoint_index','').isdigit()) if rows else 0
        complete=('FINISH_HOLD samples present' if any(r.get('phase')=='FINISH_HOLD' for r in rows) else 'No finish-hold samples: route not yet confirmed complete')
    root.mkdir(exist_ok=True,parents=True)
    summ=root/(inp.stem+'_metrics.csv')
    with summ.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(metric[0]));w.writeheader();w.writerows(metric)
    draw_svg(root/(inp.stem+'_timeseries.svg'),series)
    lines=[f'# PID CSV 분석 결과: {inp.name}', '',f'- 유효 측정 표본: **{len(rows)}개**',
      f'- 기록 구간: **{span:.2f}초 (wall-clock)**',
      '- 시간은 Gazebo simulation time이 아닌 PC 경과 시간입니다.',
      '- 합격 판정은 마지막 5초 전체 표본에 적용한 임시 기준입니다. 경로 전환이 포함된 로그에는 자세/깊이 평가만 참고하세요.',
      f'- 추진기 |명령| ≥ 34.5N 비율: **{saturation*100:.2f}%**' if math.isfinite(saturation) else '- 추진기 포화율 계산 불가',
      '', '|항목|전체 MAE|전체 RMSE|최대 절대오차|마지막 5초 최대|시험 기준|판정|',
      '|---|---:|---:|---:|---:|---:|---|']
    for m in metric:
        unit='°' if m['metric']!='z' else 'm'
        lines.append(f"|{m['metric']}|{m['mean_abs_error']:.3f}{unit}|{m['rmse']:.3f}{unit}|{m['max_abs_error']:.3f}{unit}|{m['final5_max_abs_error']:.3f}{unit}|±{m['threshold']:.2f}{unit}|{'PASS' if m['pass_final5'] else 'CHECK'}|")
    if span<10:
        lines+=['','**주의: 기록 길이가 10초 미만이라 정상적인 안정화 평가에 부족합니다.**']
    if is_route:
        dists=[finite(r.get('distance_to_wp_m')) for r in rows if r.get('phase')=='ROUTE']
        crosses=[finite(r.get('cross_track_m')) for r in rows if r.get('phase')=='ROUTE']
        crosses=[v for v in crosses if math.isfinite(v)]
        lines+=['','## 경로 추적 참고값',f'- 경유점 진행 인덱스 최댓값: {furthest}',
          f'- 경로 완료 징후: {complete}',
          f'- 추적 구간의 평균 |횡방향 오차|: {sum(abs(v) for v in crosses)/len(crosses):.3f}m' if crosses else '- 횡방향 오차 미측정',
          '- 본 패키지에는 구조물 실제 위치나 장애물 충돌 회피가 포함되지 않습니다.']
    rep=root/(inp.stem+'_report.md');rep.write_text('\n'.join(lines)+'\n',encoding='utf-8')
    print('INPUT:',inp,'SAMPLES:',len(rows),'DURATION_WALL_S:',round(span,3))
    for m in metric:print(m['metric'],'MAE=',round(m['mean_abs_error'],4),'RMSE=',round(m['rmse'],4),'final5_max=',round(m['final5_max_abs_error'],4),'PASS=',m['pass_final5'])
    print('SATURATION_RATE:',round(saturation,4) if math.isfinite(saturation) else 'not available')
    print('REPORT:',rep);print('METRICS_CSV:',summ);print('SVG:',root/(inp.stem+'_timeseries.svg'))

def main():
    p=argparse.ArgumentParser();p.add_argument('csvfile',type=Path)
    p.add_argument('--output-dir',type=Path,default=Path(__file__).resolve().parent/'reports')
    a=p.parse_args();process(a.csvfile,a.output_dir)

if __name__=='__main__':main()
