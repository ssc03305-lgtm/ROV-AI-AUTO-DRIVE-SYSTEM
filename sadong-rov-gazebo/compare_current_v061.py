# -*- coding: utf-8 -*-
"""Compare actual v0.6.1 current-condition CSVs; do not fabricate results.
Only latest valid run per case is used. Render plain CSV/MD/SVG, no dependencies.
"""
from __future__ import annotations
import csv, math, statistics, html
from pathlib import Path

ROOT=Path(__file__).resolve().parent
LOGS=ROOT/'logs'; REPORTS=ROOT/'reports'
CASES={'c00':0.0,'c02':0.2,'c05':0.5}
THR=('v_fl','v_fr','v_rl','v_rr','h_l','h_r')

def number(r,k):
    try:
        x=float(r[k])
        return x if math.isfinite(x) else float('nan')
    except (KeyError,TypeError,ValueError):return float('nan')
def pct(vals,p):
    vals=sorted(vals)
    if not vals:return float('nan')
    i=(len(vals)-1)*p;lo=int(i);hi=min(len(vals)-1,lo+1)
    return vals[lo]+(vals[hi]-vals[lo])*(i-lo)
def rmean(vals):return sum(vals)/len(vals) if vals else float('nan')
def get_case(case):
    paths=sorted(LOGS.glob(f'v061_{case}_route_*.csv'),key=lambda p:p.stat().st_mtime,reverse=True)
    for path in paths:
        try:
            with path.open('r',encoding='utf-8-sig',newline='') as f:
                rows=list(csv.DictReader(f))
            if rows and all(k in rows[0] for k in ('x','y','wall_elapsed_s','cross_track_m','phase','waypoint_id')):
                return path,rows
        except (OSError,UnicodeError):pass
    return None,[]

def analyse(case,vel,path,rows):
    valid=[r for r in rows if math.isfinite(number(r,'wall_elapsed_s')) and math.isfinite(number(r,'x')) and math.isfinite(number(r,'y'))]
    t=[number(r,'wall_elapsed_s') for r in valid]
    active=[r for r in valid if r.get('phase')=='ROUTE']
    cross=[abs(number(r,'cross_track_m')) for r in active]
    cross=[v for v in cross if math.isfinite(v)]
    zerr=[abs(number(r,'z')-number(r,'target_z')) for r in active]
    zerr=[v for v in zerr if math.isfinite(v)]
    yawerr=[abs(((number(r,'yaw_deg')-number(r,'target_yaw_deg')+180)%360)-180) for r in active]
    yawerr=[v for v in yawerr if math.isfinite(v)]
    surge_limit=number(active[0],'surge_limit_N') if active else float('nan')
    vel_gain=number(active[0],'vel_gain') if active else float('nan')
    surge_limit_fraction=(sum(number(r,'surge_at_limit')>=.5 for r in active)/len(active)) if active and math.isfinite(surge_limit) else float('nan')
    thrusts=[abs(number(r,k)) for r in active for k in THR]
    thrusts=[v for v in thrusts if math.isfinite(v)]
    # Finish-hold means all waypoints reached, but does not alone prove six-second hold completed.
    finish=any(r.get('phase')=='FINISH_HOLD' for r in valid)
    ids=[]
    for r in active:
        id=r.get('waypoint_id')
        if id not in ids:ids.append(id)
    last=valid[-1]
    return dict(case=case, current_y_m_s=vel, source_csv=path.name,
       samples=len(valid), route_samples=len(active), total_wall_s=(max(t)-min(t)) if t else float('nan'),
       furthest_attempted=ids[-1] if ids else '', all_waypoints_reached=('YES' if finish else 'NOT_CONFIRMED'),
       cross_track_mae_m=rmean(cross), cross_track_rmse_m=math.sqrt(rmean([v*v for v in cross])) if cross else float('nan'),
       cross_track_p95_m=pct(cross,.95), cross_track_max_m=max(cross) if cross else float('nan'),
       fraction_cross_gt_1m=(sum(v>1 for v in cross)/len(cross)) if cross else float('nan'),
       depth_mae_m=rmean(zerr), yaw_mae_deg=rmean(yawerr),
       controller_surge_limit_N=surge_limit, controller_vel_gain=vel_gain, controller_surge_limit_fraction=surge_limit_fraction,
       thrust_abs_mean_N=rmean(thrusts), thruster_sat_fraction=(sum(v>=34.5 for v in thrusts)/len(thrusts)) if thrusts else float('nan'),
       last_x_m=number(last,'x'),last_y_m=number(last,'y'),last_z_m=number(last,'z'))

def fmt(v,places=3):
    if isinstance(v,float):return f'{v:.{places}f}' if math.isfinite(v) else 'N/A'
    return str(v)

def plot_svg(runs):
    width=1000;height=410
    x0,x1=90,970;y0,y1=50,350
    alltime=[number(r,'wall_elapsed_s') for _,_,rows in runs for r in rows if r.get('phase')=='ROUTE' and math.isfinite(number(r,'wall_elapsed_s'))]
    cross=[abs(number(r,'cross_track_m')) for _,_,rows in runs for r in rows if r.get('phase')=='ROUTE' and math.isfinite(number(r,'cross_track_m'))]
    tmin=0;tmax=max(alltime,default=1); ymax=max(1.5,max(cross,default=0)*1.05)
    X=lambda t:x0+(t-tmin)/(tmax-tmin or 1)*(x1-x0)
    Y=lambda y:y1-y/ymax*(y1-y0)
    d=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
       '<rect width="100%" height="100%" fill="white"/>',
       '<text x="90" y="24" font-size="19" font-family="Arial" fill="#17394f">ROV cross-track error / measured wall-clock samples</text>',
       f'<rect x="{x0}" y="{y0}" width="{x1-x0}" height="{y1-y0}" fill="#f7fafb" stroke="#97a6b0"/>']
    for j in range(5):
        yy=ymax*j/4;py=Y(yy)
        d.append(f'<line x1="{x0}" y1="{py:.1f}" x2="{x1}" y2="{py:.1f}" stroke="#dce6eb"/>')
        d.append(f'<text x="{x0-9}" y="{py+4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{yy:.2f}</text>')
    colors={'c00':'#2970a8','c02':'#d78a18','c05':'#b74a83'}
    for idx,(case,_,rows) in enumerate(runs):
        pts=[]
        route=[r for r in rows if r.get('phase')=='ROUTE' and math.isfinite(number(r,'wall_elapsed_s')) and math.isfinite(number(r,'cross_track_m'))]
        stride=max(1,len(route)//3000)
        for r in route[::stride]:pts.append(f'{X(number(r,"wall_elapsed_s")):.1f},{Y(abs(number(r,"cross_track_m"))):.1f}')
        if pts:d.append(f'<polyline fill="none" stroke="{colors[case]}" stroke-width="1.8" points="{" ".join(pts)}"/>')
        d.append(f'<line x1="{120+idx*240}" y1="382" x2="{150+idx*240}" y2="382" stroke="{colors[case]}" stroke-width="3"/>')
        d.append(f'<text x="{157+idx*240}" y="386" font-size="12" font-family="Arial">{case} (Y={CASES[case]} m/s)</text>')
    d.extend([f'<text x="{(x0+x1)/2}" y="365" font-size="12" text-anchor="middle" font-family="Arial">PC elapsed time (s)</text>',
        '<text x="30" y="205" font-size="12" font-family="Arial" transform="rotate(-90 30 205)">|Cross track| (m)</text>','</svg>'])
    (REPORTS/'v061_current_cross_track.svg').write_text('\n'.join(d),encoding='utf-8')

def main():
    REPORTS.mkdir(parents=True,exist_ok=True)
    summaries=[];runs=[];missing=[]
    for case,vel in CASES.items():
        path,rows=get_case(case)
        if path is None:missing.append(case);continue
        summaries.append(analyse(case,vel,path,rows));runs.append((case,path,rows))
    if not summaries:
        print('NO_LOGS: No valid v061 CSV logs found. Run at least one current case.')
        return 2
    cols=list(summaries[0])
    out=REPORTS/'v061_current_comparison.csv'
    with out.open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=cols);writer.writeheader();writer.writerows(summaries)
    lines=['# Gazebo v0.6.1 해류 조건 비교 — 실제 측정 CSV', '',
      '모든 유속은 시험용 가정값. 고정된 +Y 방향의 균일 해류이며 사동항 관측 실측치가 아님.',
      '기록 시간은 Gazebo 시뮬레이션 시간이 아닌 PC 경과 시간; 서로 다른 PC 실행 성능이면 소요시간 직접 비교에 주의.',
      '횡방향 오차는 각 목표 선분의 무한 직선까지의 부호 있는 수직거리의 절댓값으로 계산. 실제 구조물 접근 안전거리와 다름.',
      '경유점 완료는 FINISH_HOLD 단계의 로그 존재로 추정하며 최종 6초 홀드까지 종료됐다는 뜻은 아님.', '',
      '| 조건 | Y유속 (m/s) | 전 구간 도달 추정 | 횡오차 평균 (m) | 횡오차 P95 (m) | 수심 MAE (m) | 추진기 포화 (%) |',
      '|---|---:|---|---:|---:|---:|---:|']
    for s in summaries:
        lines.append(f"| {s['case']} | {s['current_y_m_s']:.1f} | {s['all_waypoints_reached']} | {fmt(s['cross_track_mae_m'])} | {fmt(s['cross_track_p95_m'])} | {fmt(s['depth_mae_m'])} | {fmt(s['thruster_sat_fraction']*100)} |")
    if missing:lines += ['',f"**미실행 조건:** {', '.join(missing)} — 값은 생성하지 않음"]
    lines+=['','**해석 주의:** 강한 횡해류에서 추력 한계/회전 제약 때문에 경유점 미도달이나 시간초과가 발생할 수 있음.',
      '이는 물리적 작업 가능성 판단을 위한 단서이지, ROV 실해역 사용 가능성의 직접적인 인증 결과가 아님.']
    (REPORTS/'v061_current_comparison.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    plot_svg(runs)
    print('INPUT_CASES:', ', '.join(s['case'] for s in summaries),'MISSING:',', '.join(missing) if missing else 'none')
    print('COMPARISON_CSV:',out)
    print('REPORT:',REPORTS/'v061_current_comparison.md')
    print('GRAPH:',REPORTS/'v061_current_cross_track.svg')
    for s in summaries:print(s['case'],'avg_cross_track_m=',fmt(s['cross_track_mae_m']),'final_wp=',s['furthest_attempted'],'reached=',s['all_waypoints_reached'])
    return 0
if __name__=='__main__':raise SystemExit(main())
