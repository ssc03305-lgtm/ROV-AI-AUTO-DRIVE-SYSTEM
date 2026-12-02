# -*- coding: utf-8 -*-
"""Train a small supervised ML model from actual Gazebo route logs.
No external dependencies. Predict Y displacement 1s into the future.
CAUTION: shadow-mode-only; training data contains a failed c05 trajectory.
"""
import argparse, bisect, csv, json, math, statistics
from pathlib import Path

ROOT = Path(__file__).resolve().parent
HORIZON = 1.0
FEAT_NAMES=['vy','current_y','current_y_squared','surge_f_y','yaw_torque','vy_current','surge_f_y_current','target_y_error','vx']

def val(row, k, fallback=0.):
    try: return float(row.get(k, fallback))
    except (ValueError, TypeError): return fallback

def features(row):
    cy=val(row,'current_y_m_s'); vy=val(row,'actual_vy_m_s'); vx=val(row,'actual_vx_m_s')
    fy=val(row,'surge_N')*math.sin(math.radians(val(row,'yaw_deg')))
    return [vy,cy,cy*cy,fy,val(row,'yaw_torque_Nm'),vy*cy,fy*cy,
            max(-20.,min(20.,val(row,'target_y')-val(row,'y'))),vx]

def gather(path):
    with path.open(encoding='utf-8-sig',newline='') as f:
        data=[r for r in csv.DictReader(f) if r.get('phase')=='ROUTE']
    t=[val(r,'wall_elapsed_s') for r in data]
    samples=[]
    for i in range(0,len(data),5):
        ti=t[i]
        j=bisect.bisect_left(t,ti+HORIZON)
        if j>=len(data): continue
        if j>0 and abs(t[j-1]-ti-HORIZON)<abs(t[j]-ti-HORIZON):j-=1
        if abs(t[j]-ti-HORIZON)>.11:continue
        if data[i].get('waypoint_id') != data[j].get('waypoint_id'):continue
        rows=data[i],data[j]
        inputs=features(data[i]);target=val(data[j],'y')-val(data[i],'y')
        if all(math.isfinite(z) for z in inputs+[target]):
            samples.append((ti,inputs,target,val(data[i],'actual_vy_m_s')*HORIZON))
    return samples

def solve(mat, rhs):
    n=len(rhs);a=[list(mat[i])+[rhs[i]] for i in range(n)]
    for i in range(n):
        pivot=max(range(i,n),key=lambda k:abs(a[k][i]))
        a[i],a[pivot]=a[pivot],a[i]
        if abs(a[i][i])<1.e-12:raise ArithmeticError('Degenerate matrix')
        div=a[i][i]
        for j in range(i,n+1):a[i][j]/=div
        for k in range(n):
            if k==i:continue
            mul=a[k][i]
            for j in range(i,n+1):a[k][j]-=mul*a[i][j]
    return [a[i][-1] for i in range(n)]

def fit(rows,reg=6.):
    n=len(rows);nf=len(FEAT_NAMES)
    mean=[statistics.fmean(r[1][i] for r in rows) for i in range(nf)]
    sd=[]
    for i in range(nf):
        v=statistics.fmean((r[1][i]-mean[i])**2 for r in rows)**.5
        sd.append(max(v,1e-5))
    cov=[[0.]*(nf+1) for _ in range(nf+1)];rhs=[0.]*(nf+1)
    for _, x, y, _ in rows:
        X=[1.]+[(x[i]-mean[i])/sd[i] for i in range(nf)]
        for i in range(nf+1):
            rhs[i]+=X[i]*y
            for j in range(nf+1):cov[i][j]+=X[i]*X[j]
    for i in range(1,nf+1): cov[i][i]+=reg
    w=solve(cov,rhs)
    return {'schema':'sadong_rov_ai_shadow_v062','horizon_s':HORIZON,'feature_names':FEAT_NAMES,
            'mean':mean,'std':sd,'weights':w,'training_samples':n,
            'training_cases':['c02','c05'],'controller_training_version':'v0611',
            'data_limitations':'Trained on two trial-world trajectories, including failed c05. Not validated for v0613 or real sea.'}

def predict(model, x):
    return model['weights'][0]+sum(w*(v-m)/s for w,v,m,s in zip(model['weights'][1:],x,model['mean'],model['std']))

def metrics(model, rows):
    errors=[predict(model,r[1])-r[2] for r in rows]
    base=[r[3]-r[2] for r in rows]
    return {'n':len(rows),'rmse_m':(statistics.fmean(e*e for e in errors))**.5,
            'mae_m':statistics.fmean(abs(e) for e in errors),
            'constant_velocity_rmse_m':(statistics.fmean(e*e for e in base))**.5}

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--output',default=str(ROOT/'ai_shadow_model_v062.json'))
    args=ap.parse_args()
    inputs={}
    for case in ['c02','c05']:
        matches=sorted((ROOT/'reference_logs').glob(f'v061_{case}_route_v0611_*.csv'))
        if not matches:raise FileNotFoundError(f'Expected reference_logs for {case}')
        inputs[case]=gather(matches[-1])
        if len(inputs[case])<100:raise RuntimeError(f'Not enough usable data {case}')
    training=[];holdout={}
    for case, samples in inputs.items():
        cut=int(len(samples)*.7)
        training.extend(samples[:cut]);holdout[case]=samples[cut:]
    model=fit(training)
    report={'purpose':'experimental ML shadow baseline, not motor controller',
            'prediction':'1 second future Y displacement [m]',
            'train_n':len(training), 'holdout_results':{case:metrics(model,holdout[case]) for case in holdout},
            'interpretation':'Contiguous time split per case; correlated samples and only 2 current values. Compare with constant velocity.'}
    model['holdout']=report['holdout_results']
    model_path=Path(args.output);model_path.write_text(json.dumps(model,indent=2,ensure_ascii=False),encoding='utf-8')
    (ROOT/'ai_shadow_training_report_v062.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
    print('TRAINING_DONE:',model_path)
    print(json.dumps(report,indent=2,ensure_ascii=False))
if __name__=='__main__': main()
