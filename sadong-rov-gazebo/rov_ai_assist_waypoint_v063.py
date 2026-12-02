# -*- coding: utf-8 -*-
"""v0.6.3 bounded AI assist, with v0.6.1.3 baseline; current-aware thrust boost / world-frame counter-current feedforward, retaining v0.5.9 PID and physical thrusters.
Only synthetic local waypoints; no set_pose, no lateral thrusters, no obstacle avoidance.
"""
from __future__ import annotations
import csv, math, time, argparse, sys
from pathlib import Path
from datetime import datetime
from nav_guidance_v0613 import ArrivalGate, CurrentAdaptiveGuidance, adaptive_surge_limit
from ai_assist_v063 import Assist
CASES={'c00':0.0, 'c02':0.2, 'c05':0.5}
WORLD_NAMES={key:f'sadong_rov_current_v061_{key}' for key in CASES}
WORLD='sadong_rov_current_v061_c00'
PERIOD=.05
MISSING_TIMEOUT_S=12
MAX_WP_WALL_S=150
TOTAL_MAX_WALL_S=840


def load_route(path:Path):
    route=[]
    with path.open(newline='',encoding='utf-8-sig') as f:
        for r in csv.DictReader(f):
            p=(float(r['x_m']),float(r['y_m']),float(r['z_m']))
            if not all(math.isfinite(q) for q in p): raise ValueError('nonfinite waypoint')
            if not -2000<p[2]<0:raise ValueError('Waypoint Z outside plausible experiment range')
            route.append((r['id'],*p))
    if not route:raise ValueError('empty route')
    return route

def validate_route_against_obj(route):
    # Geometric sanity check only; OBJ is trial and has not been georeferenced.
    import importlib.util
    script=Path(__file__).resolve().parent/'09_measure_terrain_v056.py'
    spec=importlib.util.spec_from_file_location('terrain_probe_v056',script)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    triangles=mod.load_triangles()
    last=(504.,800.);min_clear=float('inf')
    for id,x,y,z in route:
        seg=math.hypot(x-last[0],y-last[1]);steps=max(1,math.ceil(seg))
        for i in range(steps+1):
            f=i/steps;px=last[0]+f*(x-last[0]);py=last[1]+f*(y-last[1])
            bed=mod.probe(triangles,px,py)
            if bed is None:raise ValueError(f'WAYPOINT_PREFLIGHT_FAIL: no seabed at XY ({px:.2f},{py:.2f}); segment to {id}')
            clear=z-.20-bed['z']
            min_clear=min(min_clear,clear)
            if clear < 1.5:raise ValueError(f'WAYPOINT_PREFLIGHT_FAIL: <1.5m hull clearance ({clear:.2f}m) near ({px:.2f},{py:.2f})')
        last=(x,y)
    return min_clear

def crosstrack(a,b,p):
    dx=b[0]-a[0];dy=b[1]-a[1]
    length=math.hypot(dx,dy)
    return 0 if length<1e-6 else ((p[0]-a[0])*dy-(p[1]-a[1])*dx)/length

def send_zero(bridge):
    for i in range(16):
        bridge.zero();time.sleep(.04)

def execute(args):
    global WORLD
    WORLD=WORLD_NAMES[args.case]
    current_y=CASES[args.case]
    print(f'v0.6.3: CASE={args.case}; CURRENT=(0,{current_y:g},0) m/s WORLD={WORLD}; MAX_SURGE={args.max_surge:.1f}N; VEL_GAIN={args.vel_gain:.1f}; CURRENT_COMP={args.current_comp:.2f}; BOOST_PER_MPS={args.boost_per_mps:.1f}N/(m/s)',flush=True)
    assist=Assist(enabled=(args.mode=='assist'),gain=args.ai_gain,max_force=args.ai_max_force)
    print(f'AI_V063: mode={args.mode}; Ridge v062; max world-Y correction=±{args.ai_max_force:g}N; '
          'online prediction quality + OOD gates; original PID and motor limits retained',flush=True)
    route=load_route(Path(args.waypoints))
    print('WORLD:',WORLD, 'ROUTE:',[(p[0],p[1],p[2],p[3]) for p in route],flush=True)
    clearance=validate_route_against_obj(route)
    print(f'OBJ_CLEARANCE_PREFLIGHT_OK: min estimated hull-bottom clearance {clearance:.2f} m (trial mesh, unverified datum)',flush=True)
    if args.dry_run:
        print('DRY_RUN: no Gazebo connection made. These are NOT surveyed inspection points.')
        return 0
    import rov_thruster_pid_v059 as v59
    v59.WORLD=WORLD
    bridge=v59.Bridge();print('Waiting for pose telemetry; Play Gazebo...',flush=True)
    time.sleep(1.5) # transport discovery
    pid_roll=v59.LowpassPID(14,.15,8,limit=6,ilimit=1,wrap=True)
    pid_pitch=v59.LowpassPID(18,.15,10,limit=8,ilimit=1,wrap=True)
    pid_yaw=v59.LowpassPID(12,.08,9,limit=5,ilimit=1,wrap=True)
    pid_depth=v59.LowpassPID(65,1.8,85,limit=50,ilimit=3)
    root=Path(__file__).resolve().parent;logs=root/'logs';logs.mkdir(exist_ok=True)
    filename=logs/('v063_'+args.case+'_'+args.mode+'_B'+str(int(args.max_surge))+'_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')
    print('CSV_LOG:',filename,flush=True)
    keys=['wall_elapsed_s','case_id','current_x_m_s','current_y_m_s','current_z_m_s','phase','waypoint_id','waypoint_index','x','y','z',
          'roll_deg','pitch_deg','yaw_deg','target_x','target_y','target_z',
          'target_yaw_deg','distance_to_wp_m','cross_track_m','planar_speed_m_s',
          'surge_N','heave_N','roll_torque_Nm','pitch_torque_Nm','yaw_torque_Nm',
          'controller_version','arrival_hold_s','heading_error_deg','actual_vx_m_s','actual_vy_m_s','target_vx_m_s','target_vy_m_s','velocity_error_m_s','surge_limit_N','surge_at_limit','vel_gain',
          'current_comp_factor','current_ff_N','ff_x_N','ff_y_N','raw_surge_N','boost_per_mps','max_surge_cap_N','yaw_headroom_limited','ai_predicted_dy_1s_m','ai_predicted_y_1s_m',
          'ai_mode','ai_gate','ai_residual_dy_m','ai_requested_correction_y_N','ai_applied_correction_y_N',
          'ai_ood_zscore','ai_online_n','ai_online_rmse_m','cv_online_rmse_m','yaw_preassist_deg']+v59.THR
    idx=0;start=None;step_time=time.monotonic();wp_enter=None;hold_start=None
    last_xy=None;filtered_v=(0.,0.);missing_since=None;last_print=0.;finish=False
    last_end=None
    last_yaw_tau=0.
    arrival=ArrivalGate(radius=1.20,speed=.85,dwell=.40)
    guidance=CurrentAdaptiveGuidance(vel_gain=args.vel_gain,current_comp=args.current_comp)
    best_dist=float('inf');last_progress_time=None;last_stall_print=0.
    try:
        with filename.open('w',encoding='utf-8-sig',newline='') as fp:
            writer=csv.DictWriter(fp,fieldnames=keys);writer.writeheader()
            while True:
                now=time.monotonic();snap,received=bridge.snapshot()
                if v59.ROV not in snap or now-received>1.:
                    bridge.zero()
                    if missing_since is None:missing_since=now
                    if now-missing_since> MISSING_TIMEOUT_S:
                        print('ABORT: pose telemetry missing >12 s; zero thrust sent.',flush=True)
                        return 4
                    time.sleep(PERIOD);step_time=time.monotonic();continue
                missing_since=None
                if start is None:
                    start=now;wp_enter=now;last_progress_time=now
                    print('POSE_RECEIVED: waypoint controller engaged',flush=True)
                elapsed=now-start
                if elapsed>TOTAL_MAX_WALL_S:
                    print('ABORT: route overall timeout. Check CSV.',flush=True)
                    return 5
                dt=v59.clamp(now-step_time,.02,.25);step_time=now
                x,y,z,roll,pitch,yaw=snap[v59.ROV]
                if last_xy is not None:
                    raw_v=((x-last_xy[0])/dt,(y-last_xy[1])/dt)
                    filtered_v=(.7*filtered_v[0]+.3*raw_v[0],.7*filtered_v[1]+.3*raw_v[1])
                last_xy=(x,y)
                speed=math.hypot(*filtered_v)
                # Evaluate stored predictions only after the real ~1s future position arrives.
                quality=assist.online(now,y,route[min(idx,len(route)-1)][0])
                arrival_hold_s=0.; heading_error=0.;target_vx=0.;target_vy=0.;vel_error=0.
                surge_request=0.; current_ff=0.;ff_x=0.;ff_y=0.;surge=0.
                ai_info={'reason':'NOT_ROUTE','correction_N':0.,'requested_N':0.,
                    'pred_dy':None,'residual':None,'ood_z':None,
                    'online_n':quality['n'],'online_ai_rmse':quality['ai_rmse_m'],
                    'online_cv_rmse':quality['cv_rmse_m']}
                yaw_preassist=0.
                if elapsed < 4.0:
                    phase='INITIAL_HOLD';wp=route[0]
                    desired_yaw=0.;target_z=-5.
                    dist=math.hypot(wp[1]-x,wp[2]-y);cross=0
                elif idx<len(route):
                    phase='ROUTE';wp=route[idx];target_z=wp[3]
                    dx,dy=wp[1]-x,wp[2]-y;dist=math.hypot(dx,dy)
                    desired_yaw=math.atan2(dy,dx)
                    segment_start= (504.,800.) if idx==0 else (route[idx-1][1],route[idx-1][2])
                    cross=crosstrack(segment_start,(wp[1],wp[2]),(x,y))
                    # Use measured *ground* velocity to steer against current drift.
                    # No waypoint is skipped on time or by passing its projection.
                    gd=guidance.command(x,y,wp[1],wp[2],filtered_v[0],filtered_v[1],yaw,
                                        current_x=0.,current_y=current_y)
                    desired_yaw=gd['desired_yaw'];surge_request=gd['raw_surge_N']
                    current_ff=gd['current_ff_N'];ff_x=gd['ff_x_N'];ff_y=gd['ff_y_N']
                    heading_error=gd['heading_error']
                    target_vx=gd['desired_vx'];target_vy=gd['desired_vy'];vel_error=gd['vel_error']
                    yaw_preassist=math.degrees(desired_yaw)
                    # Evaluate the offline-trained 1-second Y displacement model
                    # using the planned pre-AI action, then request a tiny world-Y
                    # correction. Convert this to a new heading & *forward* force;
                    # the vehicle still has no independent sway thruster.
                    force_x=gd['force_request_x_N']
                    force_y=gd['force_request_y_N']
                    planned_surge=v59.clamp(surge_request,-14.,args.max_surge)
                    row_preview=dict(current_y_m_s=current_y,
                        actual_vx_m_s=filtered_v[0],actual_vy_m_s=filtered_v[1],
                        yaw_deg=math.degrees(yaw),surge_N=planned_surge,
                        yaw_torque_Nm=last_yaw_tau,
                        target_y=wp[2],y=y)
                    ai_info=assist.evaluate(now,row_preview,wp_id=wp[0],
                        heading_error_rad=gd['heading_error'],
                        ground_speed=speed,distance_m=dist,phase='ROUTE')
                    ai_y=ai_info['correction_N']
                    if ai_y:
                        force_y+=ai_y
                        desired_yaw=math.atan2(force_y,force_x)
                        guidance.last_heading=desired_yaw
                        heading_error=(desired_yaw-yaw+math.pi)%(2*math.pi)-math.pi
                        forward_v=filtered_v[0]*math.cos(yaw)+filtered_v[1]*math.sin(yaw)
                        surge_request=force_x*math.cos(yaw)+force_y*math.sin(yaw)
                        if abs(heading_error)>.70:
                            surge_request=v59.clamp(-35.*forward_v,-11.,0.)
                    reached,arrival_hold_s=arrival.update(now,dist,speed)
                    if reached:
                        print(f'WAYPOINT_REACHED {wp[0]}: dist={dist:.2f}m, ground_speed={speed:.2f}m/s, elapsed={elapsed:.1f}s',flush=True)
                        idx+=1;wp_enter=now;arrival.reset();guidance.reset_heading()
                        best_dist=float('inf');last_progress_time=now;last_stall_print=now
                        if idx==len(route):
                            finish=True;last_end=now
                    if dist < best_dist-.10:
                        best_dist=dist;last_progress_time=now
                    if not finish and now-last_progress_time>18 and now-last_stall_print>10:
                        print(f'WAYPOINT_STALL_DIAG {wp[0]}: dist={dist:.2f}m speed={speed:.2f}m/s '
                              f'x={x:.2f} y={y:.2f} vx={filtered_v[0]:+.2f} vy={filtered_v[1]:+.2f} '
                              f'yaw={math.degrees(yaw):+.1f}deg target_yaw={math.degrees(desired_yaw):+.1f}deg '
                              f'raw_surge={surge_request:+.1f}N ff={current_ff:+.1f}N',flush=True)
                        last_stall_print=now
                    if now-wp_enter>MAX_WP_WALL_S and not finish:
                        print(f'ABORT_EXIT_6_WAYPOINT_TIMEOUT: {wp[0]} {MAX_WP_WALL_S}s, '
                              f'distance={dist:.2f}m, ground_speed={speed:.2f}m/s, '
                              f'position=({x:.2f},{y:.2f},{z:.2f}), '
                              f'velocity=({filtered_v[0]:+.2f},{filtered_v[1]:+.2f})m/s, '
                              'see CSV and 08_diagnose_case.ps1.',flush=True)
                        fp.flush()
                        return 6
                else:
                    phase='FINISH_HOLD';wp=route[-1];target_z=wp[3]
                    desired_yaw=0.;dist=math.hypot(wp[1]-x,wp[2]-y);cross=0.
                    if finish and now-last_end>6.:
                        print('ROUTE_COMPLETE: all waypoints reached; end hold 6 s finished.',flush=True)
                        break
                rt=pid_roll.update(0.,roll,dt)
                pt=pid_pitch.update(0.,pitch,dt)
                yt=pid_yaw.update(desired_yaw,yaw,dt)
                last_yaw_tau=yt
                heave=pid_depth.update(target_z,z,dt)
                if phase=='ROUTE':
                    surge_limit=adaptive_surge_limit(abs(current_y),yt,base=48.,
                       boost_per_mps=args.boost_per_mps,absolute_cap=args.max_surge)
                    surge=v59.clamp(surge_request,-14.,surge_limit)
                    yaw_cap=v59.clamp(68. - abs(yt)/.24,0.,68.)
                    yaw_limited=1 if surge_limit<min(args.max_surge,48.+args.boost_per_mps*abs(current_y))-.001 else 0
                else:
                    surge=0.;surge_limit=0.;yaw_limited=0
                cmds=v59.mix(heave,rt,pt,yt,surge)
                ok=bridge.push(cmds)
                if not ok and int(elapsed)%5==0:
                    print('WARNING: publish returned False on at least one thruster.',flush=True)
                data=dict(wall_elapsed_s=f'{elapsed:.3f}',case_id=args.case,current_x_m_s=0.,current_y_m_s=current_y,current_z_m_s=0.,phase=phase,
                    waypoint_id=wp[0],waypoint_index=min(idx+1,len(route)),
                    x=f'{x:.5f}',y=f'{y:.5f}',z=f'{z:.5f}',
                    roll_deg=f'{math.degrees(roll):.3f}',pitch_deg=f'{math.degrees(pitch):.3f}',yaw_deg=f'{math.degrees(yaw):.3f}',
                    target_x=wp[1],target_y=wp[2],target_z=target_z,
                    target_yaw_deg=f'{math.degrees(desired_yaw):.3f}',
                    distance_to_wp_m=f'{dist:.4f}',cross_track_m=f'{cross:.4f}',planar_speed_m_s=f'{speed:.4f}',
                    surge_N=f'{surge:.3f}',heave_N=f'{heave:.3f}',
                    roll_torque_Nm=f'{rt:.3f}',pitch_torque_Nm=f'{pt:.3f}',yaw_torque_Nm=f'{yt:.3f}',
                    controller_version='v063_'+args.mode, arrival_hold_s=f'{arrival_hold_s:.3f}',
                    heading_error_deg=f'{math.degrees(heading_error):.3f}',
                    actual_vx_m_s=f'{filtered_v[0]:.4f}',actual_vy_m_s=f'{filtered_v[1]:.4f}',
                    target_vx_m_s=f'{target_vx:.4f}',target_vy_m_s=f'{target_vy:.4f}',
                    velocity_error_m_s=f'{vel_error:.4f}',surge_limit_N=f'{surge_limit:.3f}',surge_at_limit=(1 if phase=='ROUTE' and surge >= surge_limit-0.01 else 0),vel_gain=f'{args.vel_gain:.1f}',
                    current_comp_factor=f'{args.current_comp:.2f}',current_ff_N=f'{current_ff:.3f}',ff_x_N=f'{ff_x:.3f}',ff_y_N=f'{ff_y:.3f}',
                    raw_surge_N=f'{surge_request:.3f}',boost_per_mps=f'{args.boost_per_mps:.2f}',
                    max_surge_cap_N=f'{args.max_surge:.1f}',yaw_headroom_limited=yaw_limited)
                data.update(ai_mode=args.mode,ai_gate=ai_info['reason'],
                    ai_residual_dy_m=('' if ai_info['residual'] is None else f"{ai_info['residual']:.6f}"),
                    ai_requested_correction_y_N=f"{ai_info['requested_N']:.6f}",
                    ai_applied_correction_y_N=f"{ai_info['correction_N']:.6f}",
                    ai_ood_zscore=('' if ai_info['ood_z'] is None else f"{ai_info['ood_z']:.3f}"),
                    ai_online_n=ai_info['online_n'],
                    ai_online_rmse_m=('' if ai_info['online_ai_rmse'] is None else f"{ai_info['online_ai_rmse']:.6f}"),
                    cv_online_rmse_m=('' if ai_info['online_cv_rmse'] is None else f"{ai_info['online_cv_rmse']:.6f}"),
                    yaw_preassist_deg=f'{yaw_preassist:.3f}')
                if ai_info['pred_dy'] is not None:
                    data['ai_predicted_dy_1s_m']=f"{ai_info['pred_dy']:.6f}"
                    data['ai_predicted_y_1s_m']=f"{y+ai_info['pred_dy']:.6f}"
                data.update({k:f'{cmds[k]:.3f}' for k in v59.THR})
                writer.writerow(data)
                if elapsed-last_print>=2:
                    print(f't={elapsed:5.1f}s WP={wp[0]} d={dist:5.2f}m cross={cross:+5.2f}m '
                      f'Z={z:+5.2f}m yaw={math.degrees(yaw):+6.1f}° surge={surge:+5.1f}/{surge_limit:.1f}N ff={current_ff:.1f}N speed={speed:.2f}m/s dwell={arrival_hold_s:.1f}s AI={ai_info["reason"]} Fy={ai_info["correction_N"]:+.2f}N',flush=True)
                    last_print=elapsed;fp.flush()
                time.sleep(max(.01,PERIOD-(time.monotonic()-now)))
    except KeyboardInterrupt:
        print('USER_ABORT: Ctrl+C',flush=True)
        return 130
    finally:
        send_zero(bridge)
        print('ZERO_COMMANDS_SENT / CSV saved. Never run two controllers concurrently.',flush=True)
    return 0

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--case',choices=sorted(CASES),required=True,help='Must match the running Gazebo world')
    parser.add_argument('--waypoints',default=str(Path(__file__).resolve().parent/'waypoints_v060.csv'))
    parser.add_argument('--dry-run',action='store_true')
    parser.add_argument('--mode',choices=('baseline','assist'),default='baseline')
    parser.add_argument('--ai-gain',type=float,default=30.,help='World Y-force N per meter of model residual')
    parser.add_argument('--ai-max-force',type=float,choices=(0.,2.,5.),default=5.)
    parser.add_argument('--max-surge',type=float,choices=(48.0,52.0,56.0),default=56.0,help='Maximum total horizontal surge N: 48 / 52 / 56; automatic yaw reserve applies')
    parser.add_argument('--vel-gain',type=float,choices=(40.0,60.0),default=60.0,help='Planar velocity tracking gain')
    parser.add_argument('--current-comp',type=float,choices=(0.,0.5,1.),default=1.,help='Counter-current feedforward fraction 0 / .5 / 1')
    parser.add_argument('--boost-per-mps',type=float,choices=(0.,8.,16.),default=16.,help='Additional total forward thrust limit N per m/s of current')
    args=parser.parse_args()
    if not 0 <= args.ai_gain <= 40: parser.error('--ai-gain must be between 0 and 40')
    return execute(args)

if __name__=='__main__':sys.exit(main())
