# -*- coding: utf-8 -*-
"""Print useful evidence from the old v0.6.1 and new v0.6.1.1 route CSV. No external libraries."""
from __future__ import annotations
import argparse,csv,math,sys
from pathlib import Path

def num(row,key):
    try:return float(row.get(key,''))
    except (TypeError,ValueError):return float('nan')

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--case',choices=('c00','c02','c05'),default='c02')
    ap.add_argument('--path',default='')
    a=ap.parse_args()
    root=Path(__file__).resolve().parent
    candidates=[]
    if a.path:
        candidates=[Path(a.path)]
    else:
        for folder in (root/'logs',root.parent/'ulleung_gazebo_v061_ocean_current'/'logs'):
            if folder.exists():candidates.extend(folder.glob(f'v061_{a.case}_route_*.csv'))
    candidates=[p for p in candidates if p.is_file()]
    if not candidates:
        print('NO_LOG: no CSV found. Old v0.6.1 log folder can be provided using --path.')
        return 2
    path=max(candidates,key=lambda p:p.stat().st_mtime)
    try:
        with path.open(newline='',encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    except Exception as exc:
        print('READ_ERROR:',exc);return 3
    if not rows:
        print('EMPTY_LOG:',path);return 4
    route=[r for r in rows if r.get('phase')=='ROUTE']
    if not route:
        print('NO_ROUTE_ROWS:',path,'rows:',len(rows));return 5
    first=route[0];last=route[-1]
    d=[num(r,'distance_to_wp_m') for r in route if math.isfinite(num(r,'distance_to_wp_m'))]
    same_wp=[r for r in route if r.get('waypoint_id')==last.get('waypoint_id')]
    close=[r for r in same_wp if num(r,'distance_to_wp_m') < .9]
    slow=[r for r in same_wp if num(r,'planar_speed_m_s') < .5]
    both=[r for r in same_wp if num(r,'distance_to_wp_m')<.9 and num(r,'planar_speed_m_s')<.5]
    print('SOURCE:',path)
    print('ROWS:',len(rows),'ROUTE_ROWS:',len(route),'LAST_WP:',last.get('waypoint_id'))
    print('RUN_TIME_S:',first.get('wall_elapsed_s'),'to',last.get('wall_elapsed_s'))
    print('CLOSEST_DISTANCE_M:',f'{min(d):.3f}' if d else 'N/A')
    print('LAST: distance=',last.get('distance_to_wp_m'), 'speed=',last.get('planar_speed_m_s'),
          'pos_xyz=',tuple(last.get(k) for k in ('x','y','z')),
          'yaw_deg=',last.get('yaw_deg'), 'target_yaw_deg=',last.get('target_yaw_deg'), 'surge_N=',last.get('surge_N'))
    print('LAST_WP_GATE_SAMPLES: distance<0.9m=',len(close),'speed<0.5m/s=',len(slow),'both=',len(both))
    print('LAST_SAMPLES:')
    for r in route[-5:]:
        print('   t=',r.get('wall_elapsed_s'),'WP=',r.get('waypoint_id'),
              'dist=',r.get('distance_to_wp_m'),'speed=',r.get('planar_speed_m_s'),
              'x=',r.get('x'),'y=',r.get('y'), 'yaw=',r.get('yaw_deg'),'surge=',r.get('surge_N'))
    print('NOTE: exit code 6 means per-waypoint timeout (150 seconds). This log alone cannot prove current or propulsion failure.')
    return 0

if __name__=='__main__':sys.exit(main())
