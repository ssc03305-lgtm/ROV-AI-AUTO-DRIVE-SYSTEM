# -*- coding: utf-8 -*-
"""Compare c00/c02/c05 v0.6.3 baseline vs bounded AI assist from new runs only.

No dependency on pandas/matplotlib. Results are exploratory; time is wall-clock;
route segment distance clamped to finite segment unlike old infinite-line metric.
"""
from __future__ import annotations
import argparse, csv, json, math, statistics, html
from pathlib import Path

ROOT=Path(__file__).resolve().parent


def f(row,key,default=float('nan')):
    try:return float(row[key])
    except (ValueError,TypeError,KeyError):return default


def rmse(v):return math.sqrt(statistics.fmean(x*x for x in v)) if v else None

def percentile(v, frac):
    if not v:return None
    z=sorted(v)
    k=(len(z)-1)*frac
    a=int(math.floor(k));b=int(math.ceil(k))
    return z[a]*(b-k)+z[b]*(k-a) if a!=b else z[a]

def segment_distance(p,a,b):
    dx=b[0]-a[0];dy=b[1]-a[1]
    den=dx*dx+dy*dy
    t=0 if den<1e-12 else max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/den))
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)

def load_route():
    with (ROOT/'waypoints_v060.csv').open(encoding='utf-8-sig',newline='') as h:
        data=list(csv.DictReader(h))
    return [(504.,800.)]+[(float(r['x_m']),float(r['y_m'])) for r in data]

def read_latest(case,mode):
    logs=list((ROOT/'logs').glob(f'v063_{case}_{mode}_B*.csv'))
    if not logs:return None,[]
    filename=max(logs,key=lambda p:p.stat().st_mtime)
    with filename.open(encoding='utf-8-sig',newline='') as h:rows=list(csv.DictReader(h))
    return filename,rows

def estimate_ai_rmse(rows):
    import bisect
    rr=[r for r in rows if r.get('phase')=='ROUTE' and r.get('ai_predicted_dy_1s_m')]
    t=[f(r,'wall_elapsed_s') for r in rr]
    errors=[];cv=[]
    for i in range(0,len(rr),10):
        j=bisect.bisect_left(t,t[i]+1.)
        if j>=len(rr):continue
        if j>0 and abs(t[j-1]-t[i]-1)<abs(t[j]-t[i]-1):j-=1
        if abs(t[j]-t[i]-1)>.15 or rr[i]['waypoint_id']!=rr[j]['waypoint_id']:continue
        actual=f(rr[j],'y')-f(rr[i],'y')
        dy=f(rr[i],'ai_predicted_dy_1s_m')
        v=f(rr[i],'actual_vy_m_s')
        if all(map(math.isfinite,(actual,dy,v))):
            errors.append(dy-actual)
            cv.append(v*(t[j]-t[i])-actual)
    return {'ai_rmse_m':rmse(errors),'cv_rmse_m':rmse(cv),'prediction_samples':len(errors)}

def summarize(case,mode,path,rows,route):
    if not rows:return None
    active=[r for r in rows if r.get('phase')=='ROUTE']
    if not active:return {'error':'No ROUTE rows','file':str(path)}
    segment=[];poly=[];depth=[];yaw=[];sat=[];corr=[];traces=[]
    for r in active:
        x,y=f(r,'x'),f(r,'y')
        if not all(map(math.isfinite,(x,y))):continue
        wpidx=int(f(r,'waypoint_index',1))
        j=max(1,min(len(route)-1,wpidx))
        segment.append(segment_distance((x,y),route[j-1],route[j]))
        poly.append(min(segment_distance((x,y),a,b) for a,b in zip(route,route[1:])))
        zz=f(r,'z');zt=f(r,'target_z')
        if math.isfinite(zz) and math.isfinite(zt):depth.append(abs(zz-zt))
        yawerror=abs(f(r,'heading_error_deg'))
        if math.isfinite(yawerror):yaw.append(yawerror)
        thr=[abs(f(r,k)) for k in ('v_fl','v_fr','v_rl','v_rr','h_l','h_r')]
        if all(map(math.isfinite,thr)):sat.append(max(thr)/35)
        corr.append(abs(f(r,'ai_applied_correction_y_N',0)))
        traces.append((x,y))
    # FINISH_HOLD means WP05 arrival, not guaranteed 6-sec hold complete.
    confirmed=any(r.get('phase')=='FINISH_HOLD' for r in rows)
    attempted={r.get('waypoint_id') for r in active}
    last=rows[-1]
    return dict(case=case,mode=mode,file=path.name,rows=len(rows),route_rows=len(active),
        wp05_arrived=confirmed,confirmed_reached_last_wp='FINISH_HOLD' if confirmed else 'NO',
        attempted_waypoints=sorted(attempted),last_waypoint=last.get('waypoint_id'),
        final_x=f(last,'x'),final_y=f(last,'y'),final_z=f(last,'z'),
        route_duration_wall_s=f(last,'wall_elapsed_s'),
        segment_error_rmse_m=rmse(segment),segment_error_mean_m=statistics.fmean(segment),
        segment_error_p95_m=percentile(segment,.95),
        segment_error_max_m=max(segment),
        polyline_error_rmse_m=rmse(poly),
        depth_mae_m=statistics.fmean(depth) if depth else None,
        heading_mae_deg=statistics.fmean(yaw) if yaw else None,
        max_motor_usage_pct=100*max(sat) if sat else None,
        motor_near_limit_pct=100*sum(v>=.95 for v in sat)/len(sat) if sat else None,
        surge_near_limit_pct=100*sum(int(f(r,'surge_at_limit',0)) for r in active)/len(active),
        ai_active_pct=100*sum(r.get('ai_gate')=='ACTIVE' for r in active)/len(active),
        mean_ai_abs_force_N=statistics.fmean(corr),
        **estimate_ai_rmse(rows),_traces=traces)

def compact(x):
    if isinstance(x,float):return round(x,5) if math.isfinite(x) else None
    if isinstance(x,list):return [compact(v) for v in x]
    if isinstance(x,dict):return {k:compact(v) for k,v in x.items()}
    return x

def svg_plot(entries,route,path):
    if not entries:return
    paths=[route]+[e['_traces'] for e in entries if e.get('_traces')]
    xx=[p[0] for line in paths for p in line];yy=[p[1] for line in paths for p in line]
    if not xx or not yy:return
    xmin,xmax=min(xx)-2,max(xx)+2;ymin,ymax=min(yy)-2,max(yy)+2
    span=max(xmax-xmin,ymax-ymin,8.)
    cx=(xmin+xmax)/2;cy=(ymin+ymax)/2
    xmin=cx-span/2;xmax=cx+span/2;ymin=cy-span/2;ymax=cy+span/2
    W=840;H=610;pad=60
    def xy(p):return (pad+(p[0]-xmin)/(xmax-xmin)*(W-2*pad),H-pad-(p[1]-ymin)/(ymax-ymin)*(H-2*pad))
    def path_data(points):
        step=max(1,len(points)//3000)
        return ' '.join(('M' if j==0 else 'L')+f'{xy(p)[0]:.1f},{xy(p)[1]:.1f}' for j,p in enumerate(points[::step]))
    parts=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}">',
        '<rect width="840" height="610" fill="#fff"/>',
        '<text x="35" y="34" font-family="sans-serif" font-weight="bold" font-size="20">v0.6.3 Gazebo route A/B (local XY meters)</text>',
        '<text x="35" y="56" font-family="sans-serif" font-size="12" fill="#555">Curves are measured trajectories, not surveyed bathymetry.</text>',
        f'<rect x="{pad}" y="{pad}" width="{W-2*pad}" height="{H-2*pad}" fill="#fafcff" stroke="#aaa"/>',
        f'<path d="{path_data(route)}" fill="none" stroke="#191f2a" stroke-width="3" stroke-dasharray="8 5"/>']
    colors=['#1c83ce','#e07822','#8f54c3','#147b58','#d34b70','#bb9d23']
    for idx,e in enumerate(entries):
        col=colors[idx%len(colors)]
        parts.append(f'<path d="{path_data(e["_traces"])}" fill="none" stroke="{col}" stroke-width="2.2"/>')
    for i,p in enumerate(route):
        x,y=xy(p)
        parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.2" fill="#111"/>')
        parts.append(f'<text x="{x+5:.1f}" y="{y-6:.1f}" font-family="sans-serif" font-size="11">{html.escape("START" if i==0 else "WP"+str(i))}</text>')
    legend=['Target route (black dashed)'] + [f'{e["case"]} {e["mode"]} (RMSE {e["segment_error_rmse_m"]:.2f}m)' for e in entries]
    for j,label in enumerate(legend):
        parts.append(f'<text x="{pad+12}" y="{H-pad+17+j*14}" font-family="sans-serif" font-size="11" fill="{("#111" if j==0 else colors[(j-1)%len(colors)])}">{html.escape(label)}</text>')
    parts.append('</svg>')
    path.write_text('\n'.join(parts),encoding='utf8')

def main():
    p=argparse.ArgumentParser();p.add_argument('--case',choices=('c00','c02','c05'),default='c05');args=p.parse_args()
    route=load_route()
    entries=[]
    for mode in ('baseline','assist'):
        path,rows=read_latest(args.case,mode)
        if path:
            entry=summarize(args.case,mode,path,rows,route)
            if entry:entries.append(entry)
    if not entries:
        raise SystemExit('NO_LOGS: run baseline and assist trials first, with 10/11 PowerShell scripts.')
    report=ROOT/'reports';report.mkdir(exist_ok=True)
    raw=compact([{k:v for k,v in e.items() if k!='_traces'} for e in entries])
    (report/f'v063_compare_{args.case}.json').write_text(json.dumps(raw,indent=2,ensure_ascii=False),encoding='utf8')
    keys=list(raw[0].keys())
    with (report/f'v063_compare_{args.case}.csv').open('w',newline='',encoding='utf-8-sig') as h:
        w=csv.DictWriter(h,fieldnames=keys);w.writeheader();w.writerows(raw)
    svg_plot(entries,route,report/f'v063_xy_trajectories_{args.case}.svg')
    lines=[f'# v0.6.3 c05/case comparison: {args.case}',
           '', 'The CSV uses PC wall time, not simulation time. These are trial Gazebo values.',
           'Finish = recorded FINISH_HOLD, not proof of final 6-sec stabilization.',
           'Segment error uses the finite target segment; missing WP completion means partial route.',
           'AI was trained on older c02/c05 runs; within-run prediction guards are weak evidence only.', '']
    for e in entries:
        lines += [f'## {e["mode"]} — {e["file"]}',
                f'- WP05 reached: {e["wp05_arrived"]}',
                f'- Segment RMSE: {e["segment_error_rmse_m"]:.3f} m',
                f'- Segment P95: {e["segment_error_p95_m"]:.3f} m',
                f'- Depth MAE: {e["depth_mae_m"]:.4f} m',
                f'- Motor near ±35N: {e["motor_near_limit_pct"]:.2f}%',
                f'- AI active: {e["ai_active_pct"]:.2f}%; mean |AI Fy|: {e["mean_ai_abs_force_N"]:.3f} N',
                f'- 1-s Y prediction RMSE: {e["ai_rmse_m"] if e["ai_rmse_m"] is not None else "N/A"}', '']
    if len(entries)==2:
        base,assist=entries
        if base['wp05_arrived']==assist['wp05_arrived']:
            delta=assist['segment_error_rmse_m']-base['segment_error_rmse_m']
            lines.append(f'## Change in segment RMSE (assist minus baseline): {delta:+.3f} m')
        else:
            lines.append('## Completion status differed; comparing full-run aggregate RMSE is NOT apples-to-apples.')
    (report/f'v063_compare_{args.case}.md').write_text('\n'.join(lines),encoding='utf8')
    for row in raw:
        print(f"{row['mode']}: WP05={row['wp05_arrived']} segment_RMSE={row['segment_error_rmse_m']:.3f}m AI_ACTIVE={row['ai_active_pct']:.1f}%")
    print('OUTPUT:',report)

if __name__=='__main__':main()
