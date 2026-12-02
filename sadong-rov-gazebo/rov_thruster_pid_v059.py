# -*- coding: utf-8 -*-
"""Gazebo Jetty v0.5.9 - 6 physical propeller joints + outer-loop R/P/Y/Z PID.
No teleportation, no set_pose. Uses gz.transport Python, gz.msgs.Double / Pose_V.
Runs on Windows in the existing gz-env used for v0.5.8.
"""
from __future__ import annotations
import argparse, csv, math, threading, time, sys
from pathlib import Path
from datetime import datetime
try:
    from gz.transport import Node
    from gz.msgs.double_pb2 import Double
    from gz.msgs.pose_v_pb2 import Pose_V
except Exception as exc:
    print('IMPORT_ERROR:', repr(exc), 'Run 00_check_package.ps1',flush=True)
    raise SystemExit(2)

WORLD = 'sadong_rov_thrusters_pid_v059'
ROV = 'ROV_PID_BLUE'
REF = 'ROV_PASSIVE_RED'
THR = ['v_fl','v_fr','v_rl','v_rr','h_l','h_r']
MAX_THRUST=35.0
PERIOD=.05  # 20 Hz wall-clock; simulation slows down on heavy machines.

def clamp(v,lo,hi): return max(lo,min(hi,v))
def angwrap(v): return (v+math.pi)%(2*math.pi)-math.pi

def orientation(q):
    x,y,z,w=q.x,q.y,q.z,q.w
    roll=math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    pitch=math.asin(clamp(2*(w*y-z*x),-1,1))
    yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
    return roll,pitch,yaw

class LowpassPID:
    def __init__(self,kp,ki,kd,limit=8,ilimit=3,wrap=False):
        self.kp,self.ki,self.kd,self.limit,self.ilimit,self.wrap=kp,ki,kd,limit,ilimit,wrap
        self.acc=0.;self.last=None;self.deriv=0.
    def update(self,target,x,dt):
        err = angwrap(target-x) if self.wrap else (target-x)
        dt=clamp(dt,0.02,0.25)
        self.acc=clamp(self.acc+err*dt,-self.ilimit,self.ilimit)
        if self.last is not None:
            vel=angwrap(x-self.last)/dt if self.wrap else (x-self.last)/dt
            self.deriv=0.65*self.deriv+0.35*vel
        self.last=x
        out=self.kp*err + self.ki*self.acc - self.kd*self.deriv
        return clamp(out,-self.limit,self.limit)

class Bridge:
    def __init__(self,model=ROV):
        self.model=model
        self.node=Node();self.lock=threading.Lock()
        self.data={};self.last_received=0.;self.sample_count=0
        self.publishers={}
        for joint in THR:
            topic=f'/model/{model}/joint/joint_{joint}/cmd_thrust'
            self.publishers[joint]=self.node.advertise(topic,Double)
        self.node.subscribe(Pose_V,f'/world/{WORLD}/pose/info',self.cb)
    def cb(self,msg):
        now=time.monotonic();found={}
        for pose in msg.pose:
            if pose.name in (self.model,REF):
                r,p,y=orientation(pose.orientation)
                found[pose.name]=(pose.position.x,pose.position.y,pose.position.z,r,p,y)
        if found:
            with self.lock:
                self.data.update(found);self.last_received=now;self.sample_count+=1
    def snapshot(self):
        with self.lock: return dict(self.data),self.last_received
    def push(self,commands):
        good=True
        for j in THR:
            msg=Double();msg.data=clamp(float(commands.get(j,0.)), -MAX_THRUST, MAX_THRUST)
            good=self.publishers[j].publish(msg) and good
        return good
    def zero(self): return self.push({})

def mix(heave,roll_tau,pitch_tau,yaw_tau,surge):
    # Body frame: +X forward, +Y left, +Z up.
    # Roll moment Tx = sum(y_i Fz_i); pitch Ty = -sum(x_i Fz_i)
    # Yaw Tz = -sum(y_i Fx_i) for the two horizontal thrusters.
    ans={}
    for name, xsign, ysign in [('v_fl',1,1),('v_fr',1,-1),('v_rl',-1,1),('v_rr',-1,-1)]:
        ans[name]=heave/4 + ysign*roll_tau/(4*.19) - xsign*pitch_tau/(4*.27)
    ans['h_l']=surge/2-yaw_tau/(2*.24)
    ans['h_r']=surge/2+yaw_tau/(2*.24)
    return {k:clamp(v,-MAX_THRUST,MAX_THRUST) for k,v in ans.items()}

def run():
    ap=argparse.ArgumentParser(description='6 physical thrusters with outer-loop PID; do not run concurrently with another thruster controller.')
    ap.add_argument('--mode',choices=['smoke','pid','stop'],default='pid')
    ap.add_argument('--scenario',choices=['hold','demo'],default='hold')
    ap.add_argument('--duration',type=float,default=0,help='0 = hold indefinitely; demo defaults 38 sec')
    args=ap.parse_args()
    bridge=Bridge();zero={n:0. for n in THR}
    print('World:',WORLD,'Model:',ROV,flush=True)
    print('Physical thrusters:', ', '.join(bridge.publishers),flush=True)
    # Allow publishers to be discovered before first messages, otherwise first commands may be lost.
    time.sleep(1.5)
    if args.mode=='stop':
        for _ in range(20):bridge.zero();time.sleep(.05)
        print('ZERO_COMMANDS_SENT. If Gazebo is still moving, close the server to be certain.',flush=True)
        return 0
    if args.mode=='smoke':
        # Horizontal thrust pulse, PID NOT running. Re-run with a new world to observe cleanly.
        print('SMOKE: waiting for pose and forward-thrust pulse (12N per horizontal propeller).',flush=True)
        for _ in range(80):
            d,t=bridge.snapshot()
            if ROV in d and time.monotonic()-t<1:break
            time.sleep(.1)
        else:
            print('NO_POSE: Press Play, ensure world name is correct, confirm server started.',flush=True)
            return 3
        start=d[ROV];print('START_XYZ:',tuple(round(v,3) for v in start[:3]),flush=True)
        try:
            for _ in range(65):
                bridge.push({'h_l':12,'h_r':12});time.sleep(PERIOD)
        finally:
            for _ in range(12):bridge.zero();time.sleep(.05)
        data,_=bridge.snapshot();end=data.get(ROV)
        if end:
            print('END_XYZ:',tuple(round(v,3) for v in end[:3]),flush=True)
            print('DISPLACEMENT_M:',round(math.dist(start[:3],end[:3]),3),flush=True)
        print('SMOKE_DONE: propulsion test completed. No pose teleportation used.',flush=True)
        return 0
    pid_roll=LowpassPID(14.0,0.15,8.0,limit=6.0,ilimit=1.0,wrap=True)
    pid_pitch=LowpassPID(18.0,0.15,10.0,limit=8.,ilimit=1.0,wrap=True)
    pid_yaw=LowpassPID(12.0,0.08,9.0,limit=5.,ilimit=1.0,wrap=True)
    pid_depth=LowpassPID(65.0,1.8,85.0,limit=50.,ilimit=3.)
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S')
    logdir=Path(__file__).resolve().parent/'logs';logdir.mkdir(exist_ok=True)
    logfile=logdir/f'v059_pid_{args.scenario}_{stamp}.csv'
    print('CSV_LOG:',logfile,flush=True)
    print('PID loop 20Hz (wall time), initial target z=-5.0m, roll=pitch=yaw=0.',flush=True)
    print('Stop with Ctrl+C in this terminal. Emergency stop script also provided.',flush=True)
    print('If controller loses pose telemetry, it sends ZERO thrust for safety.',flush=True)
    start=None;laststep=time.monotonic();nextlog=0.;lasttick=0.
    try:
        with logfile.open('w',newline='',encoding='utf-8-sig') as fp:
            out=csv.writer(fp)
            out.writerow(['wall_elapsed_s','x','y','z','roll_deg','pitch_deg','yaw_deg','target_z','target_yaw_deg', 'heave_N','surge_N','roll_torque_Nm','pitch_torque_Nm','yaw_torque_Nm']+THR+['passive_x','passive_y','passive_z','passive_yaw_deg'])
            while True:
                now=time.monotonic();data,last_seen=bridge.snapshot()
                if ROV not in data or now-last_seen>1.0:
                    bridge.zero()
                    if now-lasttick>2.0:
                        print('WAITING_FOR_POSE: press Play; if telemetry disappears, thrust reset to zero.',flush=True);lasttick=now
                    time.sleep(PERIOD);laststep=time.monotonic();continue
                if start is None:
                    start=now
                    print('POSE_RECEIVED: PID control engaged',flush=True)
                elapsed=now-start
                if args.duration>0 and elapsed>=args.duration:break
                if args.scenario=='demo' and args.duration==0 and elapsed>=38:break
                x,y,z,roll,pitch,yaw=data[ROV]
                target_z=-5.;target_yaw=0.;surge=0.
                if args.scenario=='demo':
                    if 7<=elapsed<13: surge=20.0
                    if 16<=elapsed<24: target_z=-5.8
                    if 26<=elapsed<33:target_yaw=math.radians(20)
                dt=clamp(now-laststep,0.02,0.25);laststep=now
                # Regulate angles in body axes and vertical depth with physical propeller forces.
                rt=pid_roll.update(0.,roll,dt)
                pt=pid_pitch.update(0.,pitch,dt)
                yt=pid_yaw.update(target_yaw,yaw,dt)
                h=pid_depth.update(target_z,z,dt)
                cmds=mix(h,rt,pt,yt,surge)
                ok=bridge.push(cmds)
                if not ok and now-lasttick>2:
                    print('WARNING: One or more Gazebo transport publishes failed.',flush=True);lasttick=now
                passive=data.get(REF,(float('nan'),)*6)
                out.writerow([f'{elapsed:.3f}',*[f'{v:.5f}' for v in (x,y,z)],
                    *[f'{math.degrees(v):.3f}' for v in (roll,pitch,yaw)],f'{target_z:.3f}',f'{math.degrees(target_yaw):.3f}',
                    *[f'{v:.3f}' for v in (h,surge,rt,pt,yt)],*[f'{cmds[j]:.3f}' for j in THR],
                    *[f'{v:.4f}' for v in passive[:3]],f'{math.degrees(passive[5]):.3f}'])
                if elapsed>=nextlog:
                    print(f't={elapsed:5.1f}s  X={x:7.2f} Z={z:+6.2f} roll={math.degrees(roll):+5.1f} pitch={math.degrees(pitch):+5.1f} yaw={math.degrees(yaw):+5.1f} | Fz={h:+5.1f}N Fx={surge:+5.1f}N',flush=True)
                    nextlog=elapsed+1.;fp.flush()
                time.sleep(max(.01,PERIOD-(time.monotonic()-now)))
    except KeyboardInterrupt:
        print('\nCtrl+C: stopping all 6 thrusters...',flush=True)
    finally:
        for _ in range(16):bridge.zero();time.sleep(.04)
        print('ZERO_COMMANDS_SENT / CSV saved. Do not run two controllers at once.',flush=True)
    return 0

if __name__=='__main__':
    sys.exit(run())
