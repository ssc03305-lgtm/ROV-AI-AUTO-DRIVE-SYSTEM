# -*- coding: utf-8 -*-
"""Evaluate 1-second Y displacement predictions on fresh Gazebo v0.6.2 logs."""
import argparse, bisect, csv, json, math, statistics
from pathlib import Path
root=Path(__file__).resolve().parent

def measure(path):
    with path.open(encoding='utf-8-sig',newline='') as f:
        rows=[r for r in csv.DictReader(f) if r.get('phase')=='ROUTE' and r.get('ai_predicted_dy_1s_m')]
    t=[float(r['wall_elapsed_s']) for r in rows]
    errors=[];baseline=[]
    for i in range(0,len(rows),5):
        j=bisect.bisect_left(t,t[i]+1.)
        if j>=len(rows):continue
        if j>0 and abs(t[j-1]-t[i]-1.)<abs(t[j]-t[i]-1.):j-=1
        if abs(t[j]-t[i]-1.)>.11 or rows[j]['waypoint_id']!=rows[i]['waypoint_id']:continue
        real=float(rows[j]['y'])-float(rows[i]['y'])
        pred=float(rows[i]['ai_predicted_dy_1s_m'])
        baseline_pred=float(rows[i]['actual_vy_m_s'])*(t[j]-t[i])
        errors.append(pred-real);baseline.append(baseline_pred-real)
    if not errors:return {'error':'Insufficient matching records','file':path.name}
    return {'file':path.name,'samples':len(errors), 'ai_rmse_m':math.sqrt(statistics.fmean(e*e for e in errors)),
            'ai_mae_m':statistics.fmean(abs(e) for e in errors),
            'constant_velocity_rmse_m':math.sqrt(statistics.fmean(e*e for e in baseline)),
            'ai_outperforms_baseline':statistics.fmean(e*e for e in errors)<statistics.fmean(e*e for e in baseline)}

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--case',choices=['c00','c02','c05'],default='c05');args=ap.parse_args()
    logs=sorted((root/'logs').glob(f'v062_{args.case}_ai_shadow_v062_*.csv'))
    if not logs:raise SystemExit(f'No v0.6.2 AI shadow log found for {args.case}. Run 10_run_ai_shadow_waypoints.ps1 first.')
    result=measure(logs[-1]);out=root/'reports';out.mkdir(exist_ok=True)
    name=out/f'v062_ai_shadow_evaluation_{args.case}.json'
    name.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2));print('SAVED:',name)
if __name__=='__main__':main()
