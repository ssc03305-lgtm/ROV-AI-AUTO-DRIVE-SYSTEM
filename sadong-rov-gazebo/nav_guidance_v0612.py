# -*- coding: utf-8 -*-
"""v0.6.1.2 pure-python drift-aware planar guidance; independent of Gazebo imports."""
import math

def clamp(x, a, b): return max(a, min(b,x))
def wrap(a): return (a+math.pi)%(2*math.pi)-math.pi

class ArrivalGate:
    """Require both proximity and controlled speed for a minimum dwell time."""
    def __init__(self, radius=1.20, speed=0.85, dwell=0.40):
        self.radius, self.speed, self.dwell=radius,speed,dwell
        self.since=None
    def reset(self): self.since=None
    def update(self, now, distance, ground_speed):
        if distance <= self.radius and ground_speed <= self.speed:
            if self.since is None: self.since=now
            elapsed=max(0.,now-self.since)
            return elapsed>=self.dwell,elapsed
        self.reset()
        return False,0.

class DriftAwareGuidance:
    """A point-approach law using world-frame position and measured ground velocity.

    For no-sway-thruster ROVs, orient toward the desired *change in velocity*, not
    just toward the target point. This includes wind/current-induced sideways drift.
    The output is a limited body-frame surge thrust and desired yaw only.
    """
    def __init__(self, pos_gain=.55, max_desired_speed=.70, vel_gain=60., max_surge=48.):
        self.pos_gain,self.max_desired_speed,self.vel_gain,self.max_surge=pos_gain,max_desired_speed,vel_gain,max_surge
        self.last_heading=None
    def reset_heading(self): self.last_heading=None
    def command(self,x,y,target_x,target_y,vx,vy,yaw):
        dx=target_x-x;dy=target_y-y
        vwant_x=self.pos_gain*dx;vwant_y=self.pos_gain*dy
        vmag=math.hypot(vwant_x,vwant_y)
        if vmag>self.max_desired_speed:
            k=self.max_desired_speed/vmag;vwant_x*=k;vwant_y*=k
        verr_x=vwant_x-vx;verr_y=vwant_y-vy
        verr_mag=math.hypot(verr_x,verr_y)
        if verr_mag>.025:
            desired_yaw=math.atan2(verr_y,verr_x)
            self.last_heading=desired_yaw
        else:
            desired_yaw=self.last_heading if self.last_heading is not None else yaw
        heading_error=wrap(desired_yaw-yaw)
        forward_v=vx*math.cos(yaw)+vy*math.sin(yaw)
        desired_along=self.vel_gain*(verr_x*math.cos(yaw)+verr_y*math.sin(yaw))
        if abs(heading_error)>.70:
            # Turn toward velocity correction, avoiding large thrust in wrong direction.
            surge=clamp(-35.*forward_v,-11.,0.)
        else:
            surge=clamp(desired_along,-14.,self.max_surge)
        return dict(desired_yaw=desired_yaw,heading_error=heading_error,
                    surge=surge,desired_vx=vwant_x,desired_vy=vwant_y,
                    measured_vx=vx,measured_vy=vy,vel_error=verr_mag)
