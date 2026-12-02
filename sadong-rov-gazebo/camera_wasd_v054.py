"""Sadong spectator camera controls (experimental Windows keyboard bridge).

Uses gz.transport15 + gz.msgs GUI CameraTracking service, not a native Gazebo FPS mode.
Listens to *only* movement keys via Win32 GetAsyncKeyState when Gazebo has focus.
Needs GUI opened with gui/large_scene.config containing CameraTracking.
"""
import argparse
import ctypes
import math
import sys
import threading
import time
from ctypes import wintypes

try:
    from gz.transport import Node
    from gz.msgs.pose_pb2 import Pose
    from gz.msgs.gui_camera_pb2 import GUICamera
    from gz.msgs.boolean_pb2 import Boolean
except Exception as ex:
    print('IMPORT_ERROR:', repr(ex), flush=True)
    print('Use the existing gz-env with gz-transport-python and gz-msgs bindings.')
    raise SystemExit(2)

u32 = ctypes.windll.user32
u32.GetAsyncKeyState.argtypes = [ctypes.c_int]
u32.GetAsyncKeyState.restype = ctypes.c_short
u32.GetForegroundWindow.restype = wintypes.HWND
u32.GetWindowTextW.argtypes = [wintypes.HWND, wintypes.LPWSTR, ctypes.c_int]
u32.GetWindowTextW.restype = ctypes.c_int

VK = dict(W=0x57, A=0x41, S=0x53, D=0x44, Q=0x51, E=0x45,
          LEFT=0x25, UP=0x26, RIGHT=0x27, DOWN=0x28,
          SHIFT=0x10)

def key(name):
    return bool(u32.GetAsyncKeyState(VK[name]) & 0x8000)

def gazebo_focused():
    hwnd=u32.GetForegroundWindow()
    buf=ctypes.create_unicode_buffer(256)
    u32.GetWindowTextW(hwnd, buf, 256)
    return 'Gazebo' in buf.value

def euler_from_quat(q):
    x,y,z,w=q.x,q.y,q.z,q.w
    pitch=math.asin(max(-1.,min(1.,2*(w*y-z*x))))
    yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
    return pitch,yaw

def set_euler(q,pitch,yaw):
    # Quaternion for roll=0; keep it normalized to avoid invalid GUI camera pose.
    sp,cp=math.sin(pitch/2),math.cos(pitch/2)
    sy,cy=math.sin(yaw/2),math.cos(yaw/2)
    q.x=-sp*sy; q.y=sp*cy; q.z=cp*sy; q.w=cp*cy

class Camera:
    def __init__(self):
        self.lock=threading.Lock()
        self.current=None
        self.node=Node()
        self.node.subscribe(Pose, '/gui/camera/pose', self.received)
    def received(self,msg):
        with self.lock:
            p=Pose();p.CopyFrom(msg);self.current=p
    def snapshot(self):
        with self.lock:
            if self.current is None: return None
            p=Pose();p.CopyFrom(self.current);return p
    def move(self,p):
        req=GUICamera()
        req.pose.CopyFrom(p)
        req.projection_type='orbit'
        ok,reply=self.node.request('/gui/move_to/pose',req,GUICamera,Boolean,1200)
        return ok and getattr(reply,'data',False)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--speed',type=float,default=110.,help='meters per second')
    ap.add_argument('--test',action='store_true',help='one 50m right move to check camera service')
    args=ap.parse_args()
    cam=Camera()
    print('Connecting to GUI /gui/camera/pose ...',flush=True)
    for _ in range(60):
        pose=cam.snapshot()
        if pose is not None:break
        time.sleep(0.1)
    else:
        print('NO_CAMERA_POSE: Check Gazebo GUI is open with CameraTracking plugin.',flush=True)
        return 3
    print('CAMERA_POSE_OK: camera telemetry received',flush=True)
    if args.test:
        test=Pose();test.CopyFrom(pose);test.position.x+=50
        ok=cam.move(test)
        print('MOVE_REQUEST:',ok,'(observe the GUI for an actual movement)',flush=True)
        return 0 if ok else 4
    print('WASD forward/left/back/right | Q/E down/up | arrow L/R turn, up/down look')
    print('Hold Shift for x3 speed. Uses Gazebo focused window only. Ctrl+C here to stop.')
    last=time.monotonic();next_request=0.; failures=0
    # GUI move-to-pose is a transition service. Rate is limited on purpose.
    try:
        while True:
            now=time.monotonic();dt=min(0.25,now-last);last=now
            if not gazebo_focused():
                time.sleep(.06);continue
            keys={name:key(name) for name in VK}
            moving=any(keys.get(k) for k in ('W','A','S','D','Q','E','LEFT','RIGHT','UP','DOWN'))
            if not moving or now<next_request:
                time.sleep(.035);continue
            p=cam.snapshot()
            if p is None:time.sleep(.1);continue
            pitch,yaw=euler_from_quat(p.orientation)
            # Move by a modest step per request; not a frame-perfect FPS controller.
            dt_step=.22
            yaw += (int(keys['LEFT'])-int(keys['RIGHT']))*0.65*dt_step
            pitch+= (int(keys['DOWN'])-int(keys['UP']))*0.55*dt_step
            pitch=max(-1.35,min(1.35,pitch))
            speed=args.speed*(3 if keys['SHIFT'] else 1)*dt_step
            forward=int(keys['W'])-int(keys['S'])
            strafe=int(keys['D'])-int(keys['A'])
            up=int(keys['E'])-int(keys['Q'])
            horiz=math.hypot(forward,strafe)
            if horiz>0:
                forward/=horiz;strafe/=horiz
            p.position.x += speed*(math.cos(yaw)*forward-math.sin(yaw)*strafe)
            p.position.y += speed*(math.sin(yaw)*forward+math.cos(yaw)*strafe)
            p.position.z += speed*up
            set_euler(p.orientation,pitch,yaw)
            next_request=now+.22
            if cam.move(p): failures=0
            else:
                failures+=1
                if failures==1 or failures%10==0:
                    print('CAMERA_REQUEST_FAILED: camera service unavailable or not accepting pose',flush=True)
            time.sleep(.02)
    except KeyboardInterrupt:
        print('\nStopped spectator controller. Gazebo remains open.',flush=True)
    return 0

if __name__=='__main__':
    sys.exit(main())
