# -*- coding: utf-8 -*-
"""v0.6.1.3: world-frame current drag feedforward + velocity feedback.

Pure Python controller: no Gazebo dependency. Coefficients are trial SDF
longitudinal damping; compensation is a heuristic, not measured forces.
"""
import math


def clamp(x, a, b):
    return max(a, min(b, x))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class ArrivalGate:
    def __init__(self, radius=1.20, speed=0.85, dwell=0.40):
        self.radius, self.speed, self.dwell = radius, speed, dwell
        self.since = None

    def reset(self):
        self.since = None

    def update(self, now, distance, ground_speed):
        if distance <= self.radius and ground_speed <= self.speed:
            if self.since is None:
                self.since = now
            elapsed = max(0., now - self.since)
            return elapsed >= self.dwell, elapsed
        self.reset()
        return False, 0.


class CurrentAdaptiveGuidance:
    """Desired velocity tracking with configurable current feedforward.

    Controller measures position-derived ground velocity. For a known *uniform*
    world-frame current, an approximate counter-current force is added to the
    desired world-frame horizontal force vector before choosing yaw. This
    feedforward is aligned against the current, which is achievable with two
    surge thrusters after yaw alignment, without imaginary sway thrusters.

    Important: these coefficients are experimental trial-world coefficients.
    They only approximate body-axis hydrodynamic drag when current-aligned.
    """
    def __init__(self, pos_gain=.55, max_desired_speed=.70, vel_gain=60.,
                 current_comp=1., drag_linear=40., drag_quadratic=60.):
        self.pos_gain = pos_gain
        self.max_desired_speed = max_desired_speed
        self.vel_gain = vel_gain
        self.current_comp = current_comp
        self.drag_linear = drag_linear
        self.drag_quadratic = drag_quadratic
        self.last_heading = None

    def reset_heading(self):
        self.last_heading = None

    def command(self, x, y, target_x, target_y, vx, vy, yaw,
                current_x=0., current_y=0.):
        dx = target_x - x
        dy = target_y - y
        vwant_x = self.pos_gain * dx
        vwant_y = self.pos_gain * dy
        vmag = math.hypot(vwant_x, vwant_y)
        if vmag > self.max_desired_speed:
            scale = self.max_desired_speed / vmag
            vwant_x *= scale
            vwant_y *= scale
        verr_x = vwant_x - vx
        verr_y = vwant_y - vy
        current_speed = math.hypot(current_x, current_y)
        force_ff = self.current_comp * (self.drag_linear * current_speed +
                                       self.drag_quadratic * current_speed ** 2)
        if current_speed > 1e-8:
            ff_x = -force_ff * current_x / current_speed
            ff_y = -force_ff * current_y / current_speed
        else:
            ff_x = ff_y = 0.
        demand_x = self.vel_gain * verr_x + ff_x
        demand_y = self.vel_gain * verr_y + ff_y
        if math.hypot(demand_x, demand_y) > 0.025:
            desired_yaw = math.atan2(demand_y, demand_x)
            self.last_heading = desired_yaw
        else:
            desired_yaw = self.last_heading if self.last_heading is not None else yaw
        heading_error = wrap(desired_yaw - yaw)
        forward_v = vx * math.cos(yaw) + vy * math.sin(yaw)
        raw = demand_x * math.cos(yaw) + demand_y * math.sin(yaw)
        if abs(heading_error) > .70:
            # Retain the established v0612 turn-first / braking strategy.
            raw = clamp(-35. * forward_v, -11., 0.)
        return dict(desired_yaw=desired_yaw, heading_error=heading_error,
                    raw_surge_N=raw, desired_vx=vwant_x, desired_vy=vwant_y,
                    measured_vx=vx, measured_vy=vy,
                    vel_error=math.hypot(verr_x, verr_y),
                    current_ff_N=force_ff, ff_x_N=ff_x, ff_y_N=ff_y,
                    force_request_x_N=demand_x, force_request_y_N=demand_y)


def adaptive_surge_limit(current_speed, yaw_torque_nm, *, base=48.,
                         boost_per_mps=16., absolute_cap=56.,
                         per_thruster_cap=35., yaw_arm=.24,
                         margin_per_thruster=1.):
    """Sum of horizontal thrust [N], reserving yaw authority before mixing.

    h_l = surge/2 - yaw_tau/(2*yaw_arm)
    h_r = surge/2 + yaw_tau/(2*yaw_arm)
    Limit is chosen before mixing so neither thruster is clipped, subject to
    these force commands and the 1 N per-thruster margin.
    """
    current_cap = min(absolute_cap, base + boost_per_mps * max(0., current_speed))
    yaw_cap = 2. * (per_thruster_cap - margin_per_thruster -
                     abs(yaw_torque_nm) / (2. * yaw_arm))
    return max(0., min(current_cap, yaw_cap))
