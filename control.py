#!/usr/bin/env python3
"""
control.py - Smooth, jerk-limited, zone-blended closed-loop servo controller
             with Shoulder-Lead Counterbalance, Web Auto/Manual Toggle &
             Two-Stage Quintic Home Position Reset for Auto-IV-Robot.

Listens for real-time vein & hand targets from vision.py over localhost UDP
(127.0.0.1:5005) and serves an interactive web control panel on port 5006
(embedding http://<host>:5000/video_feed automatically) plus a CORS REST API:
  GET  /api/status
  POST /api/mode        {"mode": "auto"|"manual"} or {"toggle": true}
  POST /api/manual      {"channel": 4|1|2|3, "angle": <deg>} or {"angles": {...}}
  POST /api/home        (smooth brake -> safe 2-stage quintic reset to 90 deg)
  POST /api/permission  {"active": true|false} or {"toggle": true}
  POST /api/stop        (smooth S-curve brake to hold in manual mode)

PCA9685 channels:
  CH4: Base         -> Actuated whenever hand OR vein shifts LEFT / RIGHT
  CH1: Shoulder     -> Active 60 kg counterbalance (bends back before elbow forward)
  CH2: Elbow        -> Dominant when vein is in the MIDDLE vertical zone
  CH3: End Effector -> Dominant on far TOP / BOTTOM vein offset

Run safely in dry-run mode first (with vision.py running in Terminal 1):
  python3 ~/Auto-IV-Robot/control.py --dry-run

Run live with hardware (recommended manual verification first):
  python3 ~/Auto-IV-Robot/control.py --start-mode manual
"""

import argparse
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import signal
import socket
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import urlparse

# Localhost UDP link from vision.py 
UDP_HOST = "127.0.0.1"
UDP_PORT = 5005

# Built-in web UI & REST API port
WEB_HOST = "0.0.0.0"
WEB_PORT = 5006
VISION_WEB_PORT = 5000  

# Control loop rate
LOOP_HZ = 50.0
SUBSTEP_MAX_DT = 0.005  

# Camera mounting geometry:
CAMERA_MODE = "eye_in_hand"

# Shoulder CH1 - 60 kg servo
SHOULDER_MODE = "active"
RELEASE_CH1_PWM_WHEN_DISABLED = False
SHOULDER_HOLD_ANGLE = 90.0
SHOULDER_ACTUATION_RANGE = 180
SHOULDER_PULSE_MIN = 500
SHOULDER_PULSE_MAX = 2500
SHOULDER_COUNTERBALANCE_ENABLED = True

# Mechanical direction calibration:
ELBOW_FORWARD_DIR = 1.0

SHOULDER_BACK_DIR = -1.0
SHOULDER_PRE_TILT_DEG = 5.0          
SHOULDER_ELBOW_COMP_RATIO = 0.45     
SHOULDER_MAX_BACK_OFFSET_DEG = 18.0  
SHOULDER_ENGAGE_FWD_DEG = 1.0       
SHOULDER_RELEASE_FWD_DEG = 0.3       
SHOULDER_LEAD_TOL_DEG = 1.8         
SHOULDER_LEAD_CLEAR_DEG = 0.8        
SHOULDER_HOLD_DELAY_S = 0.20        
SHOULDER_RELEASE_DELAY_S = 0.60   

# Joint angle limits
SAFE_LIMITS: Dict[int, Tuple[float, float]] = {
    4: (45.0, 135.0),
    1: (70.0, 110.0),
    2: (55.0, 125.0),
    3: (55.0, 125.0),
}
EXTENDED_LIMITS: Dict[int, Tuple[float, float]] = {
    4: (15.0, 165.0),
    1: (45.0, 135.0),
    2: (30.0, 150.0),
    3: (30.0, 150.0),
}

# Vision tracking direction
BASE_DIR = -1.0   
ELBOW_DIR = 1.0      
EE_DIR = 1.0         

# Horizontal (Base CH4)
BASE_MID_WEIGHT = 0.70       
BASE_BLEND_START = 0.12      
BASE_BLEND_FULL = 0.48       
HAND_FALLBACK_FOR_BASE = True

# Vertical split 
EE_MID_WEIGHT = 0.15          
EE_FAR_WEIGHT = 0.85          
VERT_BLEND_FULL = 0.72        

# mechanical wrist leveling
EE_ELBOW_COUPLING = 0.0

# Look-ahead gain
BASE_KP_DEG = 26.0            
VERT_KP_DEG = 14.0          

# Workspace span 
BASE_WORKSPACE_SPAN = 42.0
VERT_WORKSPACE_SPAN = 26.0

# Coordinated multi-axis synchronization 
MIN_SYNC_SCALE = 0.35
TARGET_SMOOTH_ALPHA = 0.34    

# Vision filtering
MIN_CONFIDENCE = 0.45         
TARGET_TIMEOUT_S = 0.60       
EMA_ALPHA = 0.24              
HAND_EMA_ALPHA = 0.28         
LOCK_FRAMES = 3              
MAX_SINGLE_JUMP = 0.55       
OUTLIER_CONFIRM_FRAMES = 3  

# Hysteresis deadband
DEADBAND_ENTER = 0.032        
DEADBAND_EXIT = 0.062         
HAND_DEADBAND_ENTER = 0.055   
HAND_DEADBAND_EXIT = 0.105
FIXED_DEADBAND_DEG = 0.55    

#Home Position Reset
HOME_AVG_SPEED_DEG_S = 8.0    
HOME_MIN_DURATION_S = 2.0     
HOME_RETRACT_MIN_DURATION_S = 1.6  
HOME_MAX_DURATION_S = 7.0    
HOME_BRAKE_TIMEOUT_S = 0.80   
HOME_WRITE_DELTA_DEG = 0.04  

# hard safety 
MAX_TICK_STEP_DEG = 0.65      
MIN_WRITE_DELTA_DEG = 0.08    
TELEMETRY_HZ = 5.0            



def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def smootherstep(edge0: float, edge1: float, x: float) -> float:
    """C2 quintic transition: zero slope & zero curvature at edge0 and edge1."""
    if edge1 <= edge0:
        return 1.0 if x >= edge1 else 0.0
    u = clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return u * u * u * (u * (u * 6.0 - 15.0) + 10.0)


def integrate_smootherstep(edge0: float, edge1: float, x: float) -> float:
    """
    Exact analytic integral of smootherstep(edge0, edge1, t) from t=0 to t=x (x>=0).
    Guarantees strictly monotonic, C2-smooth displacement in fixed-camera mode.
    """
    if x <= edge0:
        return 0.0
    span = max(edge1 - edge0, 1e-6)
    if x >= edge1:
        return 0.5 * span + (x - edge1)
    u = (x - edge0) / span
    return span * (u**6 - 3.0 * (u**5) + 2.5 * (u**4))


def compute_zone_weights(nx: float, ny: float) -> Tuple[float, float, float]:
    """
    Return smooth (w_base_x, w_elbow_y, w_ee_y) for eye-in-hand tracking:
      - Left/right       -> w_base_x starts at 0.70 and ramps smoothly to 1.00
      - Middle vertical  -> w_elbow_y = 0.85, w_ee_y = 0.15
      - Far top/bottom   -> w_ee_y ramps smoothly to 0.85, w_elbow_y = 0.15
    """
    ax = abs(nx)
    ay = abs(ny)
    w_base = BASE_MID_WEIGHT + (1.0 - BASE_MID_WEIGHT) * smootherstep(
        BASE_BLEND_START, BASE_BLEND_FULL, ax
    )
    ee_frac = EE_MID_WEIGHT + (EE_FAR_WEIGHT - EE_MID_WEIGHT) * smootherstep(
        VERT_BLEND_START, VERT_BLEND_FULL, ay
    )
    elbow_frac = 1.0 - ee_frac
    return w_base, elbow_frac, ee_frac


def compute_fixed_displacements(nx: float, ny: float) -> Tuple[float, float, float]:
    """
    Monotonic C2-integrated normalized displacements (dx_base, dy_elbow, dy_ee)
    for fixed-camera mode so neither elbow nor end effector ever reverses backward.
    """
    ax = abs(nx)
    ay = abs(ny)
    sx = 1.0 if nx >= 0.0 else -1.0
    sy = 1.0 if ny >= 0.0 else -1.0

    i_base = BASE_MID_WEIGHT * ax + (1.0 - BASE_MID_WEIGHT) * integrate_smootherstep(
        BASE_BLEND_START, BASE_BLEND_FULL, ax
    )
    max_i_base = BASE_MID_WEIGHT + (1.0 - BASE_MID_WEIGHT) * integrate_smootherstep(
        BASE_BLEND_START, BASE_BLEND_FULL, 1.0
    )
    norm_base = sx * (i_base / max(max_i_base, 1e-6))

    i_far_y = integrate_smootherstep(VERT_BLEND_START, VERT_BLEND_FULL, ay)
    i_ee = EE_MID_WEIGHT * ay + (EE_FAR_WEIGHT - EE_MID_WEIGHT) * i_far_y
    i_elbow = ay - i_ee
    return norm_base, sy * i_elbow, sy * i_ee


def quintic_profile(tau: float, duration: float) -> Tuple[float, float, float]:
    """
    5th-order minimum-jerk polynomial s(tau), ds/dt, d2s/dt2 for tau in [0, 1].
    Guarantees zero velocity and zero acceleration at both start and finish.
    """
    t = clamp(tau, 0.0, 1.0)
    t2 = t * t
    t3 = t2 * t
    t4 = t3 * t
    t5 = t4 * t
    inv_d = 1.0 / max(duration, 1e-4)
    s = 10.0 * t3 - 15.0 * t4 + 6.0 * t5
    ds_dt = (30.0 * t2 - 60.0 * t3 + 30.0 * t4) * inv_d
    dds_dt2 = (60.0 * t - 180.0 * t2 + 120.0 * t3) * (inv_d * inv_d)
    return s, ds_dt, dds_dt2


# 3RD-ORDER (S-CURVE) SERVO AXIS SYNCHRONIZER
@dataclass
class SCurveAxis:
    """
    Critically damped 3rd-order S-curve axis:
      (s + omega)^3 = s^3 + 3*omega*s^2 + 3*omega^2*s + omega^3
    Ensures strictly continuous position, velocity, AND acceleration (bounded jerk)
    with zero overshoot on single-axis, manual, or coordinated multi-axis moves.
    """
    name: str
    channel: int
    home: float
    min_angle: float
    max_angle: float
    hard_min: float
    hard_max: float
    max_speed: float             #
    max_accel: float            
    max_jerk: float            
    omega: float = 3.6           # Natural response frequency (rad/s)
    pulse_min: int = 500
    pulse_max: int = 2500
    actuation_range: int = 180
    current: float = field(init=False)
    velocity: float = field(default=0.0, init=False)
    accel: float = field(default=0.0, init=False)
    smooth_target: float = field(init=False)
    last_written: Optional[float] = field(default=None, init=False)

    def __post_init__(self) -> None:
        self.home = clamp(self.home, self.min_angle, self.max_angle)
        self.current = self.home
        self.smooth_target = self.home

    def set_limits(self, low: float, high: float) -> None:
        self.min_angle = clamp(low, self.hard_min, self.hard_max)
        self.max_angle = clamp(high, self.min_angle, self.hard_max)
        self.smooth_target = clamp(self.smooth_target, self.min_angle, self.max_angle)

    def _gains(self) -> Tuple[float, float, float, float]:
        k_p = self.omega / 3.0
        k_v = self.omega
        k_a = 3.0 * self.omega
        k_a_brake = 4.0 * self.omega  # Critically damped velocity
        return k_p, k_v, k_a, k_a_brake

    def seed_target(self) -> None:
        self.smooth_target = self.current

    def update_smooth_target(self, raw_target: float) -> float:
        raw_clamped = clamp(raw_target, self.min_angle, self.max_angle)
        self.smooth_target = (
            (1.0 - TARGET_SMOOTH_ALPHA) * self.smooth_target
            + TARGET_SMOOTH_ALPHA * raw_clamped
        )
        return self.smooth_target

    def step_toward(self, target: float, dt: float, speed_scale: float = 1.0) -> float:
        """Advance along a jerk-limited, zero-overshoot S-curve toward target."""
        target = clamp(target, self.min_angle, self.max_angle)
        s = clamp(speed_scale, MIN_SYNC_SCALE, 1.0)
        v_eff = self.max_speed * s
        a_eff = self.max_accel * s
        j_eff = self.max_jerk * s
        k_p, k_v, k_a, _ = self._gains()

        start_pos = self.current
        steps = max(1, int(math.ceil(dt / SUBSTEP_MAX_DT)))
        sub_dt = dt / steps

        for _ in range(steps):
            dist = target - self.current
            if abs(dist) < 0.03 and abs(self.velocity) < 0.08 and abs(self.accel) < 0.25:
                self.velocity = 0.0
                self.accel = 0.0
                break

            v_lin = k_p * abs(dist)
            v_brake = math.sqrt(max(0.0, 2.0 * (0.65 * a_eff) * abs(dist)))
            v_ref = math.copysign(min(v_eff, v_lin, v_brake), dist)

            a_ref = clamp(k_v * (v_ref - self.velocity), -a_eff, a_eff)
            jerk = clamp(k_a * (a_ref - self.accel), -j_eff, j_eff)

            self.accel = clamp(self.accel + jerk * sub_dt, -self.max_accel, self.max_accel)
            self.velocity = clamp(
                self.velocity + self.accel * sub_dt, -self.max_speed, self.max_speed
            )

            next_pos = self.current + self.velocity * sub_dt
            if next_pos <= self.hard_min:
                self.current = self.hard_min
                if self.velocity < 0.0:
                    self.velocity = 0.0
                if self.accel < 0.0:
                    self.accel = 0.0
            elif next_pos >= self.hard_max:
                self.current = self.hard_max
                if self.velocity > 0.0:
                    self.velocity = 0.0
                if self.accel > 0.0:
                    self.accel = 0.0
            else:
                self.current = next_pos

        self.current = clamp(
            self.current,
            start_pos - MAX_TICK_STEP_DEG,
            start_pos + MAX_TICK_STEP_DEG,
        )
        return self.current

    def brake_to_hold(self, dt: float) -> float:
        """Critically damped S-curve deceleration to a complete stop (zero jerk/drop)."""
        if abs(self.velocity) < 0.03 and abs(self.accel) < 0.08:
            self.velocity = 0.0
            self.accel = 0.0
            return self.current

        _, k_v, _, k_a_brake = self._gains()
        start_pos = self.current
        steps = max(1, int(math.ceil(dt / SUBSTEP_MAX_DT)))
        sub_dt = dt / steps

        for _ in range(steps):
            prev_vel = self.velocity
            a_ref = clamp(k_v * (0.0 - self.velocity), -self.max_accel, self.max_accel)
            jerk = clamp(k_a_brake * (a_ref - self.accel), -self.max_jerk, self.max_jerk)

            self.accel = clamp(self.accel + jerk * sub_dt, -self.max_accel, self.max_accel)
            new_vel = clamp(
                self.velocity + self.accel * sub_dt, -self.max_speed, self.max_speed
            )
            if prev_vel != 0.0 and (new_vel * prev_vel < 0.0) and abs(new_vel) < 0.5:
                self.velocity = 0.0
                self.accel = 0.0
                break
            self.velocity = new_vel

            next_pos = self.current + self.velocity * sub_dt
            if next_pos <= self.hard_min or next_pos >= self.hard_max:
                self.current = clamp(next_pos, self.hard_min, self.hard_max)
                self.velocity = 0.0
                self.accel = 0.0
                break
            self.current = next_pos

        self.current = clamp(
            self.current,
            start_pos - MAX_TICK_STEP_DEG,
            start_pos + MAX_TICK_STEP_DEG,
        )
        return self.current


def step_synchronized(
    axes: Tuple[SCurveAxis, ...],
    targets: Tuple[float, ...],
    active_flags: Tuple[bool, ...],
    dt: float,
) -> None:
    """
    Coordinate all active axes so they start, accelerate, cruise, and finish
    together along one smooth path (eliminating mismatched multi-motor jerks).
    """
    dists: List[float] = [
        abs(t - a.current) if active else 0.0
        for a, t, active in zip(axes, targets, active_flags)
    ]
    est_times: List[float] = [
        (d / a.max_speed) if (active and d > 0.05) else 0.0
        for a, d, active in zip(axes, dists, active_flags)
    ]
    t_sync = max(est_times) if est_times else 0.0

    for axis, target, active, dist in zip(axes, targets, active_flags, dists):
        if not active:
            axis.brake_to_hold(dt)
            continue
        if t_sync > 1e-4 and dist > 0.05:
            scale = clamp((dist / t_sync) / axis.max_speed, MIN_SYNC_SCALE, 1.0)
        else:
            scale = 1.0
        axis.step_toward(target, dt, speed_scale=scale)


class ShoulderCounterbalanceGuard:
    """
    Ensures the Shoulder (CH1, 60 kg servo) bends slightly backward BEFORE the
    Elbow (CH2) turns in the forward direction, and maintains proportional
    backward lean until the Elbow safely retracts back toward home.
    """
    def __init__(self) -> None:
        self.latched: bool = False
        self.settled_since: Optional[float] = None
        self.last_release_ok_since: Optional[float] = None
        self.elbow_gated: bool = False
        self.required_angle: float = SHOULDER_HOLD_ANGLE
        self.back_offset: float = 0.0

    def reset(self, shoulder_home: float) -> None:
        self.latched = False
        self.settled_since = None
        self.last_release_ok_since = None
        self.elbow_gated = False
        self.required_angle = shoulder_home
        self.back_offset = 0.0

    def safe_angle_for_elbow_pos(
        self,
        shoulder: SCurveAxis,
        elbow: SCurveAxis,
        elbow_angle: float,
        keep_current_if_deeper: bool = False,
    ) -> float:
        """Compute static safe backward shoulder angle for a given elbow position."""
        fwd = max(0.0, ELBOW_FORWARD_DIR * (elbow_angle - elbow.home))
        if fwd <= SHOULDER_RELEASE_FWD_DEG:
            raw_sh = shoulder.home
        else:
            offset = clamp(
                SHOULDER_PRE_TILT_DEG + SHOULDER_ELBOW_COMP_RATIO * fwd,
                0.0,
                SHOULDER_MAX_BACK_OFFSET_DEG,
            )
            raw_sh = shoulder.home + (SHOULDER_BACK_DIR * offset)
        safe_sh = clamp(raw_sh, shoulder.min_angle, shoulder.max_angle)
        if keep_current_if_deeper:
            cur_back = SHOULDER_BACK_DIR * (shoulder.current - shoulder.home)
            req_back = SHOULDER_BACK_DIR * (safe_sh - shoulder.home)
            if cur_back > req_back:
                return clamp(shoulder.current, shoulder.min_angle, shoulder.max_angle)
        return safe_sh

    def compute_required_shoulder(
        self,
        shoulder: SCurveAxis,
        elbow: SCurveAxis,
        target_elbow: float,
        now: float,
    ) -> Tuple[float, bool]:
        delta_fwd = ELBOW_FORWARD_DIR * (target_elbow - elbow.current)
        turning_forward = delta_fwd > SHOULDER_FWD_TRIG_DEG
        curr_fwd = max(0.0, ELBOW_FORWARD_DIR * (elbow.current - elbow.home))
        tgt_fwd = max(0.0, ELBOW_FORWARD_DIR * (target_elbow - elbow.home))
        worst_fwd = max(curr_fwd, tgt_fwd)

        # Hysteresis latch avoids shoulder bobbing when elbow hovers near 90°
        if turning_forward or worst_fwd > SHOULDER_ENGAGE_FWD_DEG:
            self.latched = True
            self.last_release_ok_since = None
        elif self.latched and worst_fwd <= SHOULDER_RELEASE_FWD_DEG and not turning_forward:
            if self.last_release_ok_since is None:
                self.last_release_ok_since = now
            elif (now - self.last_release_ok_since) >= SHOULDER_RELEASE_DELAY_S:
                self.latched = False
                self.last_release_ok_since = None
        else:
            self.last_release_ok_since = None

        if self.latched:
            self.back_offset = clamp(
                SHOULDER_PRE_TILT_DEG + SHOULDER_ELBOW_COMP_RATIO * worst_fwd,
                0.0,
                SHOULDER_MAX_BACK_OFFSET_DEG,
            )
        else:
            self.back_offset = 0.0

        raw_sh = shoulder.home + (SHOULDER_BACK_DIR * self.back_offset)
        safe_sh = clamp(raw_sh, shoulder.min_angle, shoulder.max_angle)
        self.required_angle = safe_sh
        return safe_sh, turning_forward

    def enforce(
        self,
        shoulder: SCurveAxis,
        elbow: SCurveAxis,
        desired_shoulder: float,
        desired_elbow: float,
        now: float,
    ) -> Tuple[float, float, bool]:
        """
        Return (safe_shoulder_target, gated_elbow_target, elbow_is_waiting).
        - Forces shoulder to at least safe_sh (respects deeper manual lean).
        - Holds elbow steady/braked before forward travel until shoulder finishes
          leaning backward and settles for SHOULDER_HOLD_DELAY_S.
        """
        if not SHOULDER_COUNTERBALANCE_ENABLED:
            self.elbow_gated = False
            self.settled_since = None
            self.back_offset = 0.0
            self.required_angle = desired_shoulder
            return (
                clamp(desired_shoulder, shoulder.min_angle, shoulder.max_angle),
                desired_elbow,
                False,
            )

        safe_sh, turning_forward = self.compute_required_shoulder(
            shoulder, elbow, desired_elbow, now
        )

        # Enforce minimum safe backward lean without overriding a deeper manual lean
        req_back = SHOULDER_BACK_DIR * (safe_sh - shoulder.home)
        des_back = SHOULDER_BACK_DIR * (desired_shoulder - shoulder.home)
        if des_back < req_back:
            eff_sh = safe_sh
        else:
            eff_sh = clamp(desired_shoulder, shoulder.min_angle, shoulder.max_angle)

        if not turning_forward:
            self.elbow_gated = False
            self.settled_since = None
            return eff_sh, desired_elbow, False

        # Positive shortfall means shoulder is not yet as far back as safe_sh
        shortfall = SHOULDER_BACK_DIR * (safe_sh - shoulder.current)
        if self.elbow_gated:
            if shortfall <= SHOULDER_LEAD_CLEAR_DEG:
                if self.settled_since is None:
                    self.settled_since = now
                if (now - self.settled_since) >= SHOULDER_HOLD_DELAY_S:
                    self.elbow_gated = False
            else:
                self.settled_since = None
        else:
            if shortfall > SHOULDER_LEAD_TOL_DEG:
                self.elbow_gated = True
                self.settled_since = None

        if self.elbow_gated:
            return eff_sh, elbow.current, True
        return eff_sh, desired_elbow, False



class RobotHardware:
    def __init__(self, dry_run: bool, axes: Tuple[SCurveAxis, ...]) -> None:
        self.dry_run = dry_run
        self.kit = None
        self.shoulder_locked = False
        self._last_i2c_error_log = 0.0

        if self.dry_run:
            return

        try:
            from adafruit_servokit import ServoKit
        except ImportError as exc:
            raise RuntimeError(
                "adafruit_servokit is not installed. Run with --dry-run to test, "
                "or install adafruit-circuitpython-servokit."
            ) from exc

        self.kit = ServoKit(channels=16)

        #active channels (CH4, CH1, CH2, CH3)
        for axis in axes:
            servo = self.kit.servo[axis.channel]
            servo.actuation_range = axis.actuation_range
            servo.set_pulse_width_range(axis.pulse_min, axis.pulse_max)
            servo.angle = axis.current
            axis.last_written = axis.current

        # Configure shoulder CH1
        if SHOULDER_MODE == "hold":
            ch1 = self.kit.servo[1]
            ch1.actuation_range = SHOULDER_ACTUATION_RANGE
            ch1.set_pulse_width_range(SHOULDER_PULSE_MIN, SHOULDER_PULSE_MAX)
            ch1.angle = clamp(SHOULDER_HOLD_ANGLE, 0.0, float(SHOULDER_ACTUATION_RANGE))
            self.shoulder_locked = True
        elif SHOULDER_MODE == "disabled" and RELEASE_CH1_PWM_WHEN_DISABLED:
            self.kit.servo[1].angle = None

    def write_axis(
        self,
        axis: SCurveAxis,
        force: bool = False,
        min_delta: Optional[float] = None,
    ) -> None:
        if self.dry_run or self.kit is None:
            return
        thresh = MIN_WRITE_DELTA_DEG if min_delta is None else min_delta
        if (
            not force
            and axis.last_written is not None
            and abs(axis.current - axis.last_written) < thresh
        ):
            return
        try:
            self.kit.servo[axis.channel].angle = axis.current
            axis.last_written = axis.current
        except OSError as exc:
            now = time.monotonic()
            if now - self._last_i2c_error_log > 1.0:
                print(f"\n[WARN] I2C write failed on CH{axis.channel}: {exc}", flush=True)
                self._last_i2c_error_log = now

    def hold_all(self, axes: Tuple[SCurveAxis, ...]) -> None:
        """Actively hold last safe position on shutdown (prevents sudden drop)."""
        for axis in axes:
            self.write_axis(axis, force=True)

    def release_all(self, axes: Tuple[SCurveAxis, ...]) -> None:
        """Release PWM ONLY when explicitly requested via --release."""
        if self.dry_run or self.kit is None:
            return
        for axis in axes:
            try:
                self.kit.servo[axis.channel].angle = None
            except OSError:
                pass
        if self.shoulder_locked:
            try:
                self.kit.servo[1].angle = None
            except OSError:
                pass


@dataclass
class VisionReading:
    has_hand: bool = False
    hand_nx: Optional[float] = None
    hand_ny: Optional[float] = None
    has_vein: bool = False
    vein_nx: float = 0.0
    vein_ny: float = 0.0
    confidence: float = 0.0
    axis_angle_deg: Optional[float] = None


def create_udp_socket(host: str, port: int) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((host, port))
    sock.setblocking(False)
    return sock


def drain_latest_packet(sock: socket.socket) -> Optional[Dict[str, Any]]:
    """Drain queued UDP datagrams and keep only the newest frame (zero lag)."""
    latest_bytes = None
    while True:
        try:
            data, _ = sock.recvfrom(4096)
            latest_bytes = data
        except BlockingIOError:
            break
        except OSError:
            break

    if latest_bytes is None:
        return None
    try:
        payload = json.loads(latest_bytes.decode("utf-8"))
        return payload if isinstance(payload, dict) else None
    except (UnicodeDecodeError, json.JSONDecodeError):
        return None


def _safe_norm(val: Any) -> Optional[float]:
    if val is None:
        return None
    try:
        f = float(val)
    except (TypeError, ValueError):
        return None
    if math.isnan(f) or math.isinf(f):
        return None
    return clamp(f, -1.0, 1.0)


def parse_vision_packet(payload: Dict[str, Any]) -> VisionReading:
    """
    Parse both hand centroid (for continuous Base left/right tracking) and
    verified straight vein target (for precision vein alignment).
    """
    reading = VisionReading()
    has_hand = bool(payload.get("hand_detected", False))
    reading.has_hand = has_hand

    if has_hand:
        reading.hand_nx = _safe_norm(payload.get("hand_nx"))
        reading.hand_ny = _safe_norm(payload.get("hand_ny"))

    if not has_hand or not payload.get("vein_found", False):
        return reading

    try:
        conf = float(payload.get("confidence", 1.0))
    except (TypeError, ValueError):
        return reading
    if math.isnan(conf) or conf < MIN_CONFIDENCE:
        return reading

    nx = _safe_norm(payload.get("nx"))
    ny = _safe_norm(payload.get("ny"))
    if nx is None or ny is None:
        try:
            px = float(payload["px"])
            py = float(payload["py"])
            w = float(payload["width"])
            h = float(payload["height"])
            if w <= 0.0 or h <= 0.0:
                return reading
            nx = clamp((px - (w * 0.5)) / (w * 0.5), -1.0, 1.0)
            ny = clamp((py - (h * 0.5)) / (h * 0.5), -1.0, 1.0)
        except (KeyError, TypeError, ValueError):
            return reading

    axis_deg: Optional[float] = None
    raw_axis = payload.get("axis_angle_deg")
    if raw_axis is not None:
        try:
            val = float(raw_axis)
            if not (math.isnan(val) or math.isinf(val)):
                axis_deg = val
        except (TypeError, ValueError):
            axis_deg = None

    reading.has_vein = True
    reading.vein_nx = nx
    reading.vein_ny = ny
    reading.confidence = clamp(conf, 0.0, 1.0)
    reading.axis_angle_deg = axis_deg
    return reading



class SharedControllerState:
    def __init__(self, axes: Tuple[SCurveAxis, ...], initial_mode: str, dry_run: bool) -> None:
        self.lock = threading.Lock()
        self.mode: str = initial_mode  
        self.extra_permission: bool = False
        self.dry_run: bool = dry_run

        #50 Hz control loop
        self.mode_change_seq: int = 0
        self.home_request_seq: int = 0
        self.stop_request_seq: int = 0
        self.manual_targets: Dict[int, float] = {a.channel: a.home for a in axes}

        init_angles: Dict[str, Any] = {str(a.channel): round(a.current, 2) for a in axes}
        if SHOULDER_MODE != "active":
            init_angles["1"] = SHOULDER_HOLD_ANGLE if SHOULDER_MODE == "hold" else None

        # Telemetry snapshot written by the 50 Hz control loop
        self.status: Dict[str, Any] = {
            "ok": True,
            "mode": initial_mode,
            "state": "IDLE" if initial_mode == "auto" else "MANUAL",
            "homing": False,
            "homing_phase": "IDLE",
            "homing_progress": 0.0,
            "extra_permission": False,
            "dry_run": dry_run,
            "camera_mode": CAMERA_MODE,
            "shoulder_mode": SHOULDER_MODE,
            "shoulder_hold_angle": SHOULDER_HOLD_ANGLE,
            "cb_enabled": SHOULDER_COUNTERBALANCE_ENABLED and SHOULDER_MODE == "active",
            "elbow_waiting": False,
            "sh_back_offset": 0.0,
            "sh_required": SHOULDER_HOLD_ANGLE,
            "vision_port": VISION_WEB_PORT,
            "tracking_source": "NONE",
            "hand_detected": False,
            "vein_found": False,
            "err": [0.0, 0.0],
            "hand_err": [0.0, 0.0],
            "confidence": 0.0,
            "axis_deg": None,
            "weights": [
                int(round(BASE_MID_WEIGHT * 100)),
                int(round((1.0 - EE_MID_WEIGHT) * 100)),
                int(round(EE_MID_WEIGHT * 100)),
            ],
            "limits": {str(a.channel): [a.min_angle, a.max_angle] for a in axes},
            "angles": init_angles,
            "targets": {str(a.channel): round(a.home, 2) for a in axes},
            "home_angles": {str(a.channel): a.home for a in axes},
        }

    def _active_limits(self) -> Dict[int, Tuple[float, float]]:
        return EXTENDED_LIMITS if self.extra_permission else SAFE_LIMITS

    def get_status(self) -> Dict[str, Any]:
        with self.lock:
            return dict(self.status)

    def set_mode(self, new_mode: Optional[str] = None, toggle: bool = False) -> Dict[str, Any]:
        with self.lock:
            target = ("manual" if self.mode == "auto" else "auto") if toggle else new_mode
            if target not in ("auto", "manual"):
                return {"ok": False, "error": "mode must be 'auto' or 'manual'", **self.status}
            if target != self.mode:
                self.mode = target
                self.mode_change_seq += 1
            elif self.status.get("homing") and target == "auto":
                self.mode_change_seq += 1
            self.status["mode"] = self.mode
            return {"ok": True, **self.status}

    def set_permission(self, active: Optional[bool] = None, toggle: bool = False) -> Dict[str, Any]:
        with self.lock:
            self.extra_permission = (not self.extra_permission) if toggle else bool(active)
            lims = self._active_limits()
            for ch, (lo, hi) in lims.items():
                if ch in self.manual_targets:
                    self.manual_targets[ch] = clamp(self.manual_targets[ch], lo, hi)
            self.status["extra_permission"] = self.extra_permission
            self.status["limits"] = {str(ch): [lo, hi] for ch, (lo, hi) in lims.items()}
            return {"ok": True, **self.status}

    def set_manual_angles(self, updates: Dict[int, float]) -> Tuple[int, Dict[str, Any]]:
        with self.lock:
            if self.mode != "manual":
                return 409, {
                    "ok": False,
                    "error": "Switch to MANUAL mode before moving sliders.",
                    **self.status,
                }
            lims = self._active_limits()
            applied = False
            for ch, raw_angle in updates.items():
                if ch not in lims or ch not in self.manual_targets:
                    continue
                lo, hi = lims[ch]
                self.manual_targets[ch] = clamp(float(raw_angle), lo, hi)
                applied = True
            if not applied:
                return 400, {
                    "ok": False,
                    "error": "No active channel (4, 1, 2, or 3) provided.",
                    **self.status,
                }
            self.status["targets"] = {str(ch): round(v, 2) for ch, v in self.manual_targets.items()}
            if self.status.get("homing"):
                self.status["homing"] = False
            return 200, {"ok": True, **self.status}

    def request_home(self) -> Dict[str, Any]:
        with self.lock:
            self.mode = "manual"
            self.home_request_seq += 1
            self.status["mode"] = "manual"
            self.status["homing"] = True
            self.status["homing_phase"] = "BRAKING"
            self.status["homing_progress"] = 0.0
            return {"ok": True, **self.status}

    def request_stop(self) -> Dict[str, Any]:
        with self.lock:
            self.mode = "manual"
            self.stop_request_seq += 1
            self.status["mode"] = "manual"
            self.status["homing"] = False
            self.status["homing_phase"] = "IDLE"
            return {"ok": True, **self.status}

    def sync_manual_targets_to_current(self, axes: Tuple[SCurveAxis, ...]) -> None:
        with self.lock:
            for axis in axes:
                self.manual_targets[axis.channel] = axis.current

    def snapshot_commands(self) -> Tuple[str, bool, int, int, int, Dict[int, float]]:
        with self.lock:
            return (
                self.mode,
                self.extra_permission,
                self.mode_change_seq,
                self.home_request_seq,
                self.stop_request_seq,
                dict(self.manual_targets),
            )

    def publish_telemetry(
        self,
        *,
        mode: str,
        state: str,
        homing_phase: str,
        homing_progress: float,
        extra_permission: bool,
        elbow_waiting: bool,
        sh_back_offset: float,
        sh_required: float,
        tracking_source: str,
        hand_detected: bool,
        vein_found: bool,
        err_x: float,
        err_y: float,
        hand_err_x: float,
        hand_err_y: float,
        confidence: float,
        axis_deg: Optional[float],
        w_base: float,
        w_elbow: float,
        w_ee: float,
        axes: Tuple[SCurveAxis, ...],
        targets: Tuple[float, ...],
    ) -> None:
        angles_map: Dict[str, Any] = {str(a.channel): round(a.current, 2) for a in axes}
        if SHOULDER_MODE != "active":
            angles_map["1"] = SHOULDER_HOLD_ANGLE if SHOULDER_MODE == "hold" else None
        with self.lock:
            self.status = {
                "ok": True,
                "mode": mode,
                "state": state,
                "homing": homing_phase != "IDLE",
                "homing_phase": homing_phase,
                "homing_progress": round(clamp(homing_progress, 0.0, 1.0), 3),
                "extra_permission": extra_permission,
                "dry_run": self.dry_run,
                "camera_mode": CAMERA_MODE,
                "shoulder_mode": SHOULDER_MODE,
                "shoulder_hold_angle": SHOULDER_HOLD_ANGLE,
                "cb_enabled": SHOULDER_COUNTERBALANCE_ENABLED and SHOULDER_MODE == "active",
                "elbow_waiting": elbow_waiting,
                "sh_back_offset": round(sh_back_offset, 2),
                "sh_required": round(sh_required, 2),
                "vision_port": VISION_WEB_PORT,
                "tracking_source": tracking_source,
                "hand_detected": hand_detected,
                "vein_found": vein_found,
                "err": [round(err_x, 3), round(err_y, 3)],
                "hand_err": [round(hand_err_x, 3), round(hand_err_y, 3)],
                "confidence": round(confidence, 3),
                "axis_deg": round(axis_deg, 1) if axis_deg is not None else None,
                "weights": [
                    int(round(w_base * 100.0)),
                    int(round(w_elbow * 100.0)),
                    int(round(w_ee * 100.0)),
                ],
                "limits": {str(a.channel): [a.min_angle, a.max_angle] for a in axes},
                "angles": angles_map,
                "targets": {str(a.channel): round(t, 2) for a, t in zip(axes, targets)},
                "home_angles": {str(a.channel): a.home for a in axes},
            }

#webpage
CONTROL_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>IV Robot: Control &amp; Manual Console</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }

    body {
      background-color: #161616;
      color: #f2f2f2;
      font-family: "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
      display: flex;
      flex-direction: column;
      align-items: center;
      min-height: 100vh;
      padding: 18px 14px 36px;
    }

    h1.page-title {
      font-size: 23px;
      font-weight: 700;
      letter-spacing: 0.2px;
      color: #ffffff;
      margin-bottom: 10px;
      text-align: center;
    }

    .status-banner {
      width: 960px;
      max-width: 96vw;
      font-size: 12px;
      color: #9ed0ff;
      background-color: rgba(46, 155, 230, 0.12);
      border: 1px solid #2e9be6;
      border-radius: 5px;
      padding: 7px 14px;
      margin-bottom: 12px;
      text-align: center;
      font-variant-numeric: tabular-nums;
    }

    .status-banner.pretilt {
      color: #ffe399;
      background-color: rgba(243, 156, 18, 0.16);
      border-color: #f39c12;
    }

    .video-frame {
      position: relative;
      width: 960px;
      max-width: 96vw;
      min-height: 220px;
      border: 2px solid #2e9be6;
      border-radius: 5px;
      overflow: hidden;
      background-color: #0b0b0b;
      line-height: 0;
      margin-bottom: 18px;
      display: flex;
      align-items: center;
      justify-content: center;
    }

    .video-frame img { width: 100%; height: auto; display: block; }

    .video-fallback {
      position: absolute;
      inset: 0;
      display: none;
      align-items: center;
      justify-content: center;
      text-align: center;
      padding: 16px;
      font-size: 13px;
      line-height: 1.5;
      color: #9e9e9e;
      background-color: #0d0d0d;
    }

    .mode-bar {
      width: 680px;
      max-width: 96vw;
      background-color: #202327;
      border: 1px solid #2e3238;
      border-radius: 10px;
      padding: 14px 18px;
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 12px;
      margin-bottom: 14px;
    }

    .mode-info { display: flex; flex-direction: column; gap: 3px; }
    .mode-label-row { display: flex; align-items: center; gap: 8px; font-size: 14px; font-weight: 700; }

    .mode-pill {
      padding: 3px 9px;
      border-radius: 999px;
      font-size: 11px;
      font-weight: 800;
      letter-spacing: 0.4px;
      text-transform: uppercase;
    }

    .mode-pill.auto { background-color: rgba(46, 204, 113, 0.2); color: #5ef09b; border: 1px solid #2ecc71; }
    .mode-pill.manual { background-color: rgba(46, 155, 230, 0.2); color: #6bc2ff; border: 1px solid #2e9be6; }
    .mode-sub { font-size: 11.5px; color: #9ea6b2; }

    .btn-mode-toggle {
      min-width: 220px;
      padding: 11px 18px;
      border: none;
      border-radius: 6px;
      font-size: 12.5px;
      font-weight: 800;
      letter-spacing: 0.4px;
      text-transform: uppercase;
      color: #ffffff;
      cursor: pointer;
      transition: background-color 0.18s ease, box-shadow 0.18s ease, transform 0.1s ease;
    }

    .btn-mode-toggle.auto { background-color: #2ecc71; box-shadow: 0 0 14px rgba(46, 204, 113, 0.4); }
    .btn-mode-toggle.manual { background-color: #2e9be6; box-shadow: 0 0 14px rgba(46, 155, 230, 0.45); }
    .btn-mode-toggle:active, .btn-home:active, .btn-stop:active { transform: scale(0.97); }

    .action-row {
      width: 680px;
      max-width: 96vw;
      display: flex;
      flex-wrap: wrap;
      justify-content: center;
      gap: 12px;
      margin-bottom: 12px;
    }

    .btn-home {
      flex: 1 1 260px;
      padding: 12px 18px;
      border: none;
      border-radius: 6px;
      font-size: 12.5px;
      font-weight: 800;
      letter-spacing: 0.4px;
      text-transform: uppercase;
      color: #ffffff;
      background-color: #9b59b6;
      box-shadow: 0 0 14px rgba(155, 89, 182, 0.35);
      cursor: pointer;
    }

    .btn-home:hover { background-color: #ad6bc9; }
    .btn-home.homing { background-color: #f39c12; color: #141414; box-shadow: 0 0 18px rgba(243, 156, 18, 0.55); }

    .btn-stop {
      flex: 0 1 180px;
      padding: 12px 16px;
      border: 1px solid #e74c3c;
      border-radius: 6px;
      font-size: 12.5px;
      font-weight: 800;
      letter-spacing: 0.4px;
      text-transform: uppercase;
      color: #ffd0cb;
      background-color: rgba(231, 76, 60, 0.18);
      cursor: pointer;
    }

    .btn-stop:hover { background-color: rgba(231, 76, 60, 0.32); }

    .home-progress-wrap {
      width: 680px;
      max-width: 96vw;
      display: none;
      flex-direction: column;
      gap: 4px;
      margin-bottom: 14px;
    }
    .home-progress-wrap.visible { display: flex; }
    .home-progress-track { width: 100%; height: 8px; border-radius: 999px; background-color: #2c3138; overflow: hidden; }
    .home-progress-fill { height: 100%; width: 0%; border-radius: 999px; background: linear-gradient(90deg, #9b59b6, #f39c12); transition: width 0.12s linear; }
    .home-progress-text { font-size: 11px; color: #f6c66d; text-align: center; font-variant-numeric: tabular-nums; }

    .permission-box {
      width: 390px;
      max-width: 94vw;
      border: 1.5px dashed #d97a1f;
      border-radius: 8px;
      background-color: rgba(217, 122, 31, 0.05);
      padding: 12px 18px 11px;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 8px;
      margin-bottom: 16px;
    }

    .permission-title { color: #f09230; font-size: 12.5px; font-weight: 700; }
    .permission-btn { border: none; border-radius: 4px; padding: 7px 18px; font-size: 11px; font-weight: 800; letter-spacing: 0.35px; text-transform: uppercase; cursor: pointer; }
    .permission-btn.active { background-color: #f59e0b; color: #141414; }
    .permission-btn.inactive { background-color: #3a3a3a; color: #cccccc; }
    .permission-note { font-size: 10.5px; color: #9e9e9e; text-align: center; }

    .manual-hint { font-size: 12px; color: #a8b0bc; margin-bottom: 10px; text-align: center; }

    .servo-grid {
      width: 680px;
      max-width: 96vw;
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: 12px;
    }

    .servo-card {
      background-color: #202327;
      border: 1px solid #2e3238;
      border-radius: 8px;
      padding: 12px 12px 15px;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 9px;
      transition: opacity 0.2s ease, border-color 0.2s ease;
    }

    .servo-card.locked-card { opacity: 0.62; }
    .servo-card.active-manual { border-color: #2e9be6; }
    .servo-card.cb-alert { border-color: #f39c12; }
    .servo-label { color: #4da3ff; font-size: 12px; font-weight: 700; text-align: center; white-space: nowrap; }
    .servo-angle { color: #eaeaea; font-size: 19px; font-weight: 600; font-variant-numeric: tabular-nums; }
    .servo-slider { width: 100%; accent-color: #2e9be6; cursor: pointer; }
    .servo-slider:disabled { cursor: not-allowed; accent-color: #666c75; }
    .servo-bounds { width: 100%; display: flex; justify-content: space-between; font-size: 10px; color: #888888; font-variant-numeric: tabular-nums; }

    @media (max-width: 640px) {
      .servo-grid { grid-template-columns: repeat(2, 1fr); }
      .btn-mode-toggle { width: 100%; }
    }
  </style>
</head>
<body>
  <h1 class="page-title">IV Robot: Control &amp; Manual Console</h1>
  <div id="statusBanner" class="status-banner">Connecting to control.py...</div>

  <div class="video-frame">
    <img id="videoStream" alt="IV Vein Detection Feed" />
    <div id="videoFallback" class="video-fallback">
      Live camera stream unavailable on port __VISION_PORT__.<br />
      Make sure <strong>vision.py</strong> is running in Terminal 1.
    </div>
  </div>

  <div class="mode-bar">
    <div class="mode-info">
      <div class="mode-label-row">
        <span>Control Mode:</span>
        <span id="modeBadge" class="mode-pill auto">AUTONOMOUS</span>
      </div>
      <div class="mode-sub" id="modeSub">Tracking hand (CH4 Base) &amp; straight vein (CH2/CH3) with CH1 counterbalance</div>
    </div>
    <button id="modeToggleBtn" class="btn-mode-toggle auto" type="button">
      SWITCH TO MANUAL CONTROL
    </button>
  </div>

  <div class="action-row">
    <button id="homeBtn" class="btn-home" type="button">
      HOME POSITION RESET (90° SAFE 2-STAGE)
    </button>
    <button id="stopBtn" class="btn-stop" type="button">
      SMOOTH STOP / HOLD
    </button>
  </div>

  <div id="homeProgressWrap" class="home-progress-wrap">
    <div class="home-progress-track">
      <div id="homeProgressFill" class="home-progress-fill"></div>
    </div>
    <div id="homeProgressText" class="home-progress-text">Homing smoothly... 0%</div>
  </div>

  <div class="permission-box">
    <div class="permission-title">Extra Degree Permission</div>
    <button id="permBtn" class="permission-btn inactive" type="button">
      SAFE LIMITS ACTIVE
    </button>
    <div id="permNote" class="permission-note">CH4: 45°–135° | CH1: 70°–110° | CH2: 55°–125° | CH3: 55°–125°</div>
  </div>

  <div id="manualHint" class="manual-hint">
    Switch to <strong>Manual Control</strong> to drag servo sliders smoothly.
  </div>

  <div class="servo-grid">
    <div class="servo-card locked-card" id="card-4">
      <div class="servo-label">Base (CH4)</div>
      <div class="servo-angle" id="val-4">90.0°</div>
      <input class="servo-slider" id="slider-4" data-ch="4" type="range" min="45" max="135" step="0.5" value="90" disabled />
      <div class="servo-bounds"><span id="min-4">45°</span><span id="max-4">135°</span></div>
    </div>

    <div class="servo-card locked-card" id="card-1">
      <div class="servo-label">Shoulder (CH1)</div>
      <div class="servo-angle" id="val-1">90.0°</div>
      <input class="servo-slider" id="slider-1" data-ch="1" type="range" min="70" max="110" step="0.5" value="90" disabled />
      <div class="servo-bounds"><span id="min-1">70°</span><span id="max-1">110°</span></div>
    </div>

    <div class="servo-card locked-card" id="card-2">
      <div class="servo-label">Elbow (CH2)</div>
      <div class="servo-angle" id="val-2">90.0°</div>
      <input class="servo-slider" id="slider-2" data-ch="2" type="range" min="55" max="125" step="0.5" value="90" disabled />
      <div class="servo-bounds"><span id="min-2">55°</span><span id="max-2">125°</span></div>
    </div>

    <div class="servo-card locked-card" id="card-3">
      <div class="servo-label">End Effector (CH3)</div>
      <div class="servo-angle" id="val-3">90.0°</div>
      <input class="servo-slider" id="slider-3" data-ch="3" type="range" min="55" max="125" step="0.5" value="90" disabled />
      <div class="servo-bounds"><span id="min-3">55°</span><span id="max-3">125°</span></div>
    </div>
  </div>

  <script>
    const VISION_PORT = __VISION_PORT__;
    const videoStream = document.getElementById("videoStream");
    const videoFallback = document.getElementById("videoFallback");
    const statusBanner = document.getElementById("statusBanner");
    const modeBadge = document.getElementById("modeBadge");
    const modeSub = document.getElementById("modeSub");
    const modeToggleBtn = document.getElementById("modeToggleBtn");
    const homeBtn = document.getElementById("homeBtn");
    const stopBtn = document.getElementById("stopBtn");
    const homeProgressWrap = document.getElementById("homeProgressWrap");
    const homeProgressFill = document.getElementById("homeProgressFill");
    const homeProgressText = document.getElementById("homeProgressText");
    const permBtn = document.getElementById("permBtn");
    const permNote = document.getElementById("permNote");
    const manualHint = document.getElementById("manualHint");
    const activeChannels = __ACTIVE_CHANNELS__;

    let currentMode = "auto";
    let draggingChannel = null;
    const sendTimers = {};
    const pendingValues = {};

    videoStream.addEventListener("error", () => {
      videoStream.style.display = "none";
      videoFallback.style.display = "flex";
    });
    videoStream.addEventListener("load", () => {
      videoStream.style.display = "block";
      videoFallback.style.display = "none";
    });
    videoStream.src = `${window.location.protocol}//${window.location.hostname}:${VISION_PORT}/video_feed`;

    async function postJSON(url, payload = {}) {
      try {
        const res = await fetch(url, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
        });
        const data = await res.json();
        applyStatus(data);
        return data;
      } catch (_) {
        statusBanner.textContent = "Disconnected from control.py API.";
        return null;
      }
    }

    function sendManualNow(ch, angle) {
      if (sendTimers[ch]) {
        clearTimeout(sendTimers[ch]);
        sendTimers[ch] = null;
      }
      delete pendingValues[ch];
      postJSON("/api/manual", { channel: ch, angle: angle });
    }

    function queueManualSend(ch, angle) {
      pendingValues[ch] = angle;
      if (sendTimers[ch]) return;
      sendTimers[ch] = setTimeout(() => {
        const val = pendingValues[ch];
        sendTimers[ch] = null;
        delete pendingValues[ch];
        if (val !== undefined) {
          postJSON("/api/manual", { channel: ch, angle: val });
        }
      }, 50);
    }

    function applyStatus(data) {
      if (!data || !data.mode) return;
      currentMode = data.mode;
      const isAuto = currentMode === "auto";
      const isHoming = Boolean(data.homing);
      const isPreTilt = Boolean(data.elbow_waiting);
      const dryTxt = data.dry_run ? "DRY-RUN" : "LIVE";
      const err = data.err || [0, 0];
      const w = data.weights || [70, 85, 15];
      const conf = Number(data.confidence || 0).toFixed(2);
      const src = data.tracking_source || "NONE";
      const cbTxt = data.cb_enabled ? `CB=ON(bk=${Number(data.sh_back_offset || 0).toFixed(1)}°)` : "CB=OFF";

      statusBanner.textContent =
        `${dryTxt} | State: ${data.state} | ${cbTxt} | Source: ${src} | ` +
        `err=(${Number(err[0]).toFixed(2)}, ${Number(err[1]).toFixed(2)}) conf=${conf} | ` +
        `weights=(CH4:${w[0]}% CH2:${w[1]}% CH3:${w[2]}%)`;
      statusBanner.classList.toggle("pretilt", isPreTilt);

      modeBadge.textContent = isAuto ? "AUTONOMOUS" : "MANUAL";
      modeBadge.classList.toggle("auto", isAuto);
      modeBadge.classList.toggle("manual", !isAuto);

      modeToggleBtn.textContent = isAuto
        ? "SWITCH TO MANUAL CONTROL"
        : "SWITCH TO AUTONOMOUS CONTROL";
      modeToggleBtn.classList.toggle("auto", isAuto);
      modeToggleBtn.classList.toggle("manual", !isAuto);

      if (isHoming) {
        if (data.homing_phase === "RETRACT") {
          modeSub.textContent = "Stage 1/2: Retracting Elbow to 90° while Shoulder supports load...";
        } else if (data.homing_phase === "BRAKING") {
          modeSub.textContent = "Decelerating smoothly to rest before homing...";
        } else {
          modeSub.textContent = "Stage 2/2: Gliding Shoulder & arm smoothly to 90°...";
        }
      } else if (isPreTilt) {
        modeSub.textContent = "Shoulder (CH1) bending backward first before Elbow advances forward...";
      } else if (isAuto) {
        modeSub.textContent = "Tracking hand left/right (CH4) & straight vein (CH2/CH3) with CH1 counterbalance";
      } else {
        modeSub.textContent = "Manual S-curve active — CH1 automatically leans back before CH2 turns forward";
      }

      const pct = Math.round((Number(data.homing_progress || 0)) * 100);
      homeBtn.classList.toggle("homing", isHoming);
      homeBtn.textContent = isHoming
        ? (data.homing_phase === "BRAKING" ? "BRAKING SMOOTHLY..." :
           data.homing_phase === "RETRACT" ? `RETRACTING ELBOW... ${pct}%` : `HOMING... ${pct}%`)
        : "HOME POSITION RESET (90° SAFE 2-STAGE)";
      homeProgressWrap.classList.toggle("visible", isHoming);
      homeProgressFill.style.width = `${pct}%`;
      homeProgressText.textContent =
        data.homing_phase === "BRAKING"
          ? "Decelerating gently to rest before homing..."
          : data.homing_phase === "RETRACT"
          ? `Stage 1: Retracting elbow safely while shoulder counterbalances (${pct}%)`
          : `Synchronized minimum-jerk glide to 90.0° (${pct}%)`;

      const ext = Boolean(data.extra_permission);
      permBtn.textContent = ext ? "EXTENDED LIMITS: ACTIVE" : "SAFE LIMITS ACTIVE";
      permBtn.classList.toggle("active", ext);
      permBtn.classList.toggle("inactive", !ext);

      const lim = data.limits || {};
      const c4 = lim["4"] || [45, 135];
      const c1 = lim["1"] || [70, 110];
      const c2 = lim["2"] || [55, 125];
      const c3 = lim["3"] || [55, 125];
      permNote.textContent =
        `CH4: ${c4[0]}°–${c4[1]}° | CH1: ${c1[0]}°–${c1[1]}° | CH2: ${c2[0]}°–${c2[1]}° | CH3: ${c3[0]}°–${c3[1]}°`;

      manualHint.innerHTML = isAuto
        ? "Switch to <strong>Manual Control</strong> to drag servo sliders smoothly."
        : "Drag any slider — CH1 leans back automatically before CH2 advances forward.";

      if (!activeChannels.includes(1)) {
        const shVal = data.angles ? data.angles["1"] : null;
        document.getElementById("val-1").textContent =
          shVal === null || shVal === undefined ? "OFF" : `${Number(shVal).toFixed(0)}°H`;
      }

      document.getElementById("card-1").classList.toggle("cb-alert", isPreTilt);

      activeChannels.forEach((ch) => {
        const slider = document.getElementById(`slider-${ch}`);
        const card = document.getElementById(`card-${ch}`);
        const valEl = document.getElementById(`val-${ch}`);
        const bounds = lim[String(ch)];
        if (bounds) {
          slider.min = bounds[0];
          slider.max = bounds[1];
          document.getElementById(`min-${ch}`).textContent = `${bounds[0]}°`;
          document.getElementById(`max-${ch}`).textContent = `${bounds[1]}°`;
        }

        const enableSlider = !isAuto;
        slider.disabled = !enableSlider;
        card.classList.toggle("locked-card", !enableSlider);
        card.classList.toggle("active-manual", enableSlider);

        if (draggingChannel !== ch && data.angles && data.angles[String(ch)] !== undefined) {
          const ang = Number(data.angles[String(ch)]);
          slider.value = ang;
          valEl.textContent = `${ang.toFixed(1)}°`;
        }
      });
    }

    modeToggleBtn.addEventListener("click", () => { postJSON("/api/mode", { toggle: true }); });
    homeBtn.addEventListener("click", () => { draggingChannel = null; postJSON("/api/home"); });
    stopBtn.addEventListener("click", () => { draggingChannel = null; postJSON("/api/stop"); });
    permBtn.addEventListener("click", () => { postJSON("/api/permission", { toggle: true }); });

    activeChannels.forEach((ch) => {
      const slider = document.getElementById(`slider-${ch}`);
      const valEl = document.getElementById(`val-${ch}`);

      slider.addEventListener("pointerdown", () => {
        if (currentMode === "manual") draggingChannel = ch;
      });
      slider.addEventListener("input", () => {
        if (currentMode !== "manual") return;
        const angle = parseFloat(slider.value);
        valEl.textContent = `${angle.toFixed(1)}°`;
        queueManualSend(ch, angle);
      });
      slider.addEventListener("change", () => {
        if (currentMode !== "manual") return;
        const angle = parseFloat(slider.value);
        valEl.textContent = `${angle.toFixed(1)}°`;
        draggingChannel = null;
        sendManualNow(ch, angle);
      });
    });

    const releaseDrag = () => { draggingChannel = null; };
    window.addEventListener("pointerup", releaseDrag);
    window.addEventListener("pointercancel", releaseDrag);
    window.addEventListener("mouseup", releaseDrag);
    window.addEventListener("touchend", releaseDrag);

    async function poll() {
      try {
        const res = await fetch("/api/status", { cache: "no-store" });
        if (res.ok) applyStatus(await res.json());
      } catch (_) {}
    }

    poll();
    setInterval(poll, 180);
  </script>
</body>
</html>
"""


class ReuseThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def make_http_handler(shared: SharedControllerState, html_bytes: bytes):
    class ControlHTTPHandler(BaseHTTPRequestHandler):
        def log_message(self, _format: str, *_args: Any) -> None:
            return

        def _send_cors(self) -> None:
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")

        def _send_bytes(self, code: int, content_type: str, body: bytes) -> None:
            try:
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self._send_cors()
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def _send_json(self, code: int, payload: Dict[str, Any]) -> None:
            raw = json.dumps(payload).encode("utf-8")
            self._send_bytes(code, "application/json; charset=utf-8", raw)

        def _read_json(self) -> Dict[str, Any]:
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                return {}
            if length <= 0 or length > 16384:
                return {}
            try:
                body = self.rfile.read(length)
                data = json.loads(body.decode("utf-8"))
                return data if isinstance(data, dict) else {}
            except (UnicodeDecodeError, json.JSONDecodeError, OSError):
                return {}

        def do_OPTIONS(self) -> None:
            self._send_bytes(204, "text/plain; charset=utf-8", b"")

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                self._send_bytes(200, "text/html; charset=utf-8", html_bytes)
            elif path in ("/api/status", "/status"):
                self._send_json(200, shared.get_status())
            else:
                self._send_json(404, {"ok": False, "error": "Not found"})

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            data = self._read_json()

            if path == "/api/mode":
                res = shared.set_mode(toggle=True) if data.get("toggle") else shared.set_mode(new_mode=data.get("mode"))
                self._send_json(200 if res.get("ok") else 400, res)
                return

            if path == "/api/manual":
                updates: Dict[int, float] = {}
                if "channel" in data and "angle" in data:
                    try:
                        updates[int(data["channel"])] = float(data["angle"])
                    except (TypeError, ValueError):
                        self._send_json(400, {"ok": False, "error": "Invalid channel or angle"})
                        return
                elif isinstance(data.get("angles"), dict):
                    for k, v in data["angles"].items():
                        try:
                            updates[int(k)] = float(v)
                        except (TypeError, ValueError):
                            continue
                if not updates:
                    self._send_json(400, {"ok": False, "error": "Provide channel & angle or angles map"})
                    return
                code, res = shared.set_manual_angles(updates)
                self._send_json(code, res)
                return

            if path == "/api/home":
                self._send_json(200, shared.request_home())
                return

            if path == "/api/permission":
                res = shared.set_permission(toggle=True) if data.get("toggle") else shared.set_permission(active=data.get("active", False))
                self._send_json(200, res)
                return

            if path == "/api/stop":
                self._send_json(200, shared.request_stop())
                return

            self._send_json(404, {"ok": False, "error": "Not found"})

    return ControlHTTPHandler


def build_axes() -> Tuple[SCurveAxis, Optional[SCurveAxis], SCurveAxis, SCurveAxis]:
    """
    Neutral zero-offset home angles (90°), safe/extended limits, and jerk-limited
    S-curve profiles for CH4 (Base), CH1 (60 kg Shoulder), CH2 (Elbow), CH3 (EE).
    """
    base = SCurveAxis(
        name="BASE",
        channel=4,
        home=90.0,
        min_angle=SAFE_LIMITS[4][0],
        max_angle=SAFE_LIMITS[4][1],
        hard_min=EXTENDED_LIMITS[4][0],
        hard_max=EXTENDED_LIMITS[4][1],
        max_speed=24.0,    
        max_accel=38.0,     
        max_jerk=85.0,     
        omega=4.2,     
    )
    shoulder: Optional[SCurveAxis] = (
        SCurveAxis(
            name="SHOULDER",
            channel=1,
            home=SHOULDER_HOLD_ANGLE,
            min_angle=SAFE_LIMITS[1][0],
            max_angle=SAFE_LIMITS[1][1],
            hard_min=EXTENDED_LIMITS[1][0],
            hard_max=EXTENDED_LIMITS[1][1],
            max_speed=8.0,     
            max_accel=12.0,     
            max_jerk=24.0,     
            omega=2.8,         
            pulse_min=SHOULDER_PULSE_MIN,
            pulse_max=SHOULDER_PULSE_MAX,
            actuation_range=SHOULDER_ACTUATION_RANGE,
        )
        if SHOULDER_MODE == "active"
        else None
    )
    elbow = SCurveAxis(
        name="ELBOW",
        channel=2,
        home=90.0,
        min_angle=SAFE_LIMITS[2][0],
        max_angle=SAFE_LIMITS[2][1],
        hard_min=EXTENDED_LIMITS[2][0],
        hard_max=EXTENDED_LIMITS[2][1],
        max_speed=12.0,  
        max_accel=18.0,
        max_jerk=36.0,
        omega=3.4,
    )
    ee = SCurveAxis(
        name="EE",
        channel=3,
        home=90.0,
        min_angle=SAFE_LIMITS[3][0],
        max_angle=SAFE_LIMITS[3][1],
        hard_min=EXTENDED_LIMITS[3][0],
        hard_max=EXTENDED_LIMITS[3][1],
        max_speed=14.0,     
        max_accel=20.0,
        max_jerk=40.0,
        omega=3.6,
    )
    return base, shoulder, elbow, ee


def main() -> int:
    global VISION_WEB_PORT

    parser = argparse.ArgumentParser(
        description="Auto-IV-Robot jerk-limited controller with CH1 Shoulder-Lead Counterbalance"
    )
    parser.add_argument("--dry-run", action="store_true", help="Simulate without touching PCA9685.")
    parser.add_argument("--release", action="store_true", help="Release PWM on Ctrl+C.")
    parser.add_argument("--host", default=UDP_HOST, help=f"UDP bind host ({UDP_HOST})")
    parser.add_argument("--port", type=int, default=UDP_PORT, help=f"UDP bind port ({UDP_PORT})")
    parser.add_argument("--web-host", default=WEB_HOST, help=f"Web UI bind host ({WEB_HOST})")
    parser.add_argument("--web-port", type=int, default=WEB_PORT, help=f"Web UI port ({WEB_PORT})")
    parser.add_argument("--vision-port", type=int, default=VISION_WEB_PORT, help=f"vision.py port ({VISION_WEB_PORT})")
    parser.add_argument("--start-mode", choices=("auto", "manual"), default="auto", help="Initial control mode.")
    args = parser.parse_args()
    VISION_WEB_PORT = args.vision_port

    base, shoulder, elbow, ee = build_axes()
    axes: Tuple[SCurveAxis, ...] = (
        (base, shoulder, elbow, ee) if shoulder is not None else (base, elbow, ee)
    )
    active_ch_list = [a.channel for a in axes]
    cb_guard = ShoulderCounterbalanceGuard()

    if SHOULDER_MODE == "disabled":
        print("[SAFE] CH1 (SHOULDER) is DISABLED — brace the shoulder mechanically.")
    elif SHOULDER_MODE == "active":
        print(
            f"[ACTIVE] CH1 (60kg SHOULDER) ENABLED ({SAFE_LIMITS[1][0]:.0f}°–{SAFE_LIMITS[1][1]:.0f}°) | "
            f"Counterbalance={'ON' if SHOULDER_COUNTERBALANCE_ENABLED else 'OFF'} "
            f"(pre={SHOULDER_PRE_TILT_DEG:.1f}°, ratio={SHOULDER_ELBOW_COMP_RATIO:.2f}, "
            f"ELBOW_FWD_DIR={ELBOW_FORWARD_DIR:+.0f}, SH_BACK_DIR={SHOULDER_BACK_DIR:+.0f})"
        )
    else:
        print(f"[HOLD] CH1 (SHOULDER) actively HOLDING {SHOULDER_HOLD_ANGLE:.1f}°.")

    hw = RobotHardware(dry_run=args.dry_run, axes=axes)
    sock = create_udp_socket(args.host, args.port)
    shared = SharedControllerState(axes=axes, initial_mode=args.start_mode, dry_run=args.dry_run)

    html_bytes = (
        CONTROL_HTML
        .replace("__VISION_PORT__", str(args.vision_port))
        .replace("__ACTIVE_CHANNELS__", json.dumps(active_ch_list))
        .encode("utf-8")
    )
    http_server = ReuseThreadingHTTPServer(
        (args.web_host, args.web_port),
        make_http_handler(shared, html_bytes),
    )
    web_thread = threading.Thread(target=http_server.serve_forever, daemon=True)
    web_thread.start()

    print(
        f"[INIT] HW={'DRY-RUN' if args.dry_run else 'LIVE'} | StartMode={args.start_mode.upper()} | "
        f"Camera={CAMERA_MODE} | UDP={args.host}:{args.port} | "
        f"WebUI=http://127.0.0.1:{args.web_port}/"
    )

    running = True

    def handle_stop(_signum, _frame) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, handle_stop)
    signal.signal(signal.SIGTERM, handle_stop)

    period = 1.0 / LOOP_HZ
    next_tick = time.monotonic()
    last_time = next_tick
    last_telemetry = 0.0

    # Command sequence trackers
    prev_ext_perm = False
    seen_mode_seq = 0
    seen_home_seq = 0
    seen_stop_seq = 0

    # Two-stage safe homing state ("IDLE" | "BRAKING" | "RETRACT" | "MOVING")
    homing_phase = "IDLE"
    homing_two_stage = False
    homing_brake_start = 0.0
    homing_move_start = 0.0
    homing_duration = HOME_MIN_DURATION_S
    homing_start_angles: Tuple[float, ...] = tuple(a.home for a in axes)
    homing_retract_sh_target = SHOULDER_HOLD_ANGLE
    homing_progress = 0.0
    stop_braking = False
    home_hold_active = False

    # Vision tracking state
    state = "IDLE" if args.start_mode == "auto" else "MANUAL"
    tracking_source = "NONE"
    elbow_waiting = False
    was_tracking = False
    last_packet_time = 0.0
    last_vein_time = 0.0
    last_hand_time = 0.0
    had_lock_once = False

    vein_streak = 0
    hand_streak = 0
    outlier_count = 0
    hand_outlier_count = 0

    hand_detected = False
    vein_found = False
    filt_nx = 0.0
    filt_ny = 0.0
    filt_hand_nx = 0.0
    filt_hand_ny = 0.0
    last_conf = 0.0
    last_axis_deg: Optional[float] = None

    locked_x = False
    locked_y = False
    w_base = BASE_MID_WEIGHT
    w_elbow = 1.0 - EE_MID_WEIGHT
    w_ee = EE_MID_WEIGHT
    curr_targets: Tuple[float, ...] = tuple(a.home for a in axes)

    try:
        while running:
            now = time.monotonic()
            dt = clamp(now - last_time, 0.001, 0.05)
            last_time = now
            elbow_waiting = False

            # 1. Drain latest UDP vision packet
            packet = drain_latest_packet(sock)
            if packet is not None:
                last_packet_time = now
                reading = parse_vision_packet(packet)
                hand_detected = reading.has_hand
                vein_found = reading.has_vein

                if reading.has_hand and reading.hand_nx is not None:
                    last_hand_time = now
                    h_ny = reading.hand_ny if reading.hand_ny is not None else 0.0
                    if hand_streak == 0:
                        filt_hand_nx, filt_hand_ny = reading.hand_nx, h_ny
                        hand_outlier_count = 0
                        hand_streak = 1
                    else:
                        h_jump = abs(reading.hand_nx - filt_hand_nx)
                        if h_jump > MAX_SINGLE_JUMP:
                            hand_outlier_count += 1
                            if hand_outlier_count >= OUTLIER_CONFIRM_FRAMES:
                                filt_hand_nx, filt_hand_ny = reading.hand_nx, h_ny
                                hand_outlier_count = 0
                                hand_streak += 1
                        else:
                            hand_outlier_count = 0
                            filt_hand_nx = (1.0 - HAND_EMA_ALPHA) * filt_hand_nx + HAND_EMA_ALPHA * reading.hand_nx
                            filt_hand_ny = (1.0 - HAND_EMA_ALPHA) * filt_hand_ny + HAND_EMA_ALPHA * h_ny
                            hand_streak += 1
                else:
                    hand_streak = 0
                    hand_outlier_count = 0

                if reading.has_vein:
                    last_vein_time = now
                    last_conf = reading.confidence
                    last_axis_deg = reading.axis_angle_deg
                    if vein_streak == 0:
                        filt_nx, filt_ny = reading.vein_nx, reading.vein_ny
                        outlier_count = 0
                        vein_streak = 1
                    else:
                        jump = math.hypot(reading.vein_nx - filt_nx, reading.vein_ny - filt_ny)
                        if jump > MAX_SINGLE_JUMP:
                            outlier_count += 1
                            if outlier_count >= OUTLIER_CONFIRM_FRAMES:
                                filt_nx, filt_ny = reading.vein_nx, reading.vein_ny
                                outlier_count = 0
                                vein_streak += 1
                        else:
                            outlier_count = 0
                            filt_nx = (1.0 - EMA_ALPHA) * filt_nx + EMA_ALPHA * reading.vein_nx
                            filt_ny = (1.0 - EMA_ALPHA) * filt_ny + EMA_ALPHA * reading.vein_ny
                            vein_streak += 1
                else:
                    vein_streak = 0
                    outlier_count = 0
                    last_conf = 0.0
                    last_axis_deg = None

            # 2. Read pending web commands safely
            mode, ext_perm, mode_seq, home_seq, stop_seq, manual_targets = shared.snapshot_commands()

            if ext_perm != prev_ext_perm:
                prev_ext_perm = ext_perm
                lim_map = EXTENDED_LIMITS if ext_perm else SAFE_LIMITS
                for axis in axes:
                    lo, hi = lim_map[axis.channel]
                    axis.set_limits(lo, hi)

            if stop_seq != seen_stop_seq:
                seen_stop_seq = stop_seq
                homing_phase = "IDLE"
                homing_two_stage = False
                homing_progress = 0.0
                stop_braking = True
                home_hold_active = False
                was_tracking = False
                shared.sync_manual_targets_to_current(axes)
                for axis in axes:
                    axis.seed_target()

            if home_seq != seen_home_seq:
                seen_home_seq = home_seq
                stop_braking = False
                home_hold_active = False
                was_tracking = False
                homing_phase = "BRAKING"
                homing_two_stage = False
                homing_brake_start = now
                homing_progress = 0.0
                locked_x = False
                locked_y = False

            if mode_seq != seen_mode_seq:
                seen_mode_seq = mode_seq
                if mode == "manual":
                    stop_braking = False
                    was_tracking = False
                    locked_x = False
                    locked_y = False
                    shared.sync_manual_targets_to_current(axes)
                    for axis in axes:
                        axis.seed_target()
                    manual_targets = {a.channel: a.current for a in axes}
                else:
                    homing_phase = "IDLE"
                    homing_two_stage = False
                    homing_progress = 0.0
                    stop_braking = False
                    home_hold_active = False
                    was_tracking = False
                    vein_streak = 0
                    hand_streak = 0
                    locked_x = False
                    locked_y = False
                    for axis in axes:
                        axis.seed_target()

            if homing_phase != "IDLE" and mode == "manual" and not shared.get_status().get("homing", False):
                homing_phase = "IDLE"
                homing_two_stage = False
                homing_progress = 0.0
                home_hold_active = False

            # 3. Execute active motion mode
            if homing_phase == "BRAKING":
                tracking_source = "NONE"
                state = "HOMING_BRAKE"
                all_stopped = True
                for axis in axes:
                    axis.brake_to_hold(dt)
                    hw.write_axis(axis, min_delta=HOME_WRITE_DELTA_DEG)
                    if abs(axis.velocity) > 0.15 or abs(axis.accel) > 0.50:
                        all_stopped = False
                curr_targets = tuple(a.home for a in axes)

                if all_stopped or (now - homing_brake_start) >= HOME_BRAKE_TIMEOUT_S:
                    homing_start_angles = tuple(a.current for a in axes)
                    elbow_fwd_now = max(0.0, ELBOW_FORWARD_DIR * (elbow.current - elbow.home))
                    max_dist = max(abs(a.home - s) for a, s in zip(axes, homing_start_angles))

                    if max_dist <= 0.10:
                        for axis in axes:
                            axis.current = axis.home
                            axis.velocity = 0.0
                            axis.accel = 0.0
                            axis.seed_target()
                            hw.write_axis(axis, force=True)
                        cb_guard.reset(shoulder.home if shoulder is not None else SHOULDER_HOLD_ANGLE)
                        shared.sync_manual_targets_to_current(axes)
                        homing_phase = "IDLE"
                        homing_progress = 1.0
                        home_hold_active = True
                        state = "HOME_HOLD"
                    elif (
                        shoulder is not None
                        and SHOULDER_COUNTERBALANCE_ENABLED
                        and elbow_fwd_now > 1.0
                    ):
                        # Stage 1: retract elbow (+ base/ee) back to 90° while CH1 supports load
                        homing_two_stage = True
                        homing_retract_sh_target = cb_guard.safe_angle_for_elbow_pos(
                            shoulder, elbow, elbow.current, keep_current_if_deeper=True
                        )
                        retract_dist = max(
                            abs(base.home - base.current),
                            abs(elbow.home - elbow.current),
                            abs(ee.home - ee.current),
                        )
                        homing_duration = clamp(
                            retract_dist / max(HOME_AVG_SPEED_DEG_S, 1.0),
                            HOME_RETRACT_MIN_DURATION_S,
                            HOME_MAX_DURATION_S,
                        )
                        homing_move_start = now
                        homing_phase = "RETRACT"
                        homing_progress = 0.0
                    else:
                        homing_two_stage = False
                        homing_duration = clamp(
                            max_dist / max(HOME_AVG_SPEED_DEG_S, 1.0),
                            HOME_MIN_DURATION_S,
                            HOME_MAX_DURATION_S,
                        )
                        homing_move_start = now
                        homing_phase = "MOVING"
                        homing_progress = 0.0

            elif homing_phase == "RETRACT":
                tracking_source = "NONE"
                state = "HOMING_RETRACT"
                tau = clamp((now - homing_move_start) / homing_duration, 0.0, 1.0)
                s, ds_dt, dds_dt2 = quintic_profile(tau, homing_duration)
                homing_progress = 0.55 * tau

                # Retract Base, Elbow, EE smoothly to home; hold/lean CH1 back safely
                retract_map = {a.channel: start for a, start in zip(axes, homing_start_angles)}
                for axis in (base, elbow, ee):
                    start_pos = retract_map[axis.channel]
                    delta = axis.home - start_pos
                    axis.current = clamp(start_pos + delta * s, axis.hard_min, axis.hard_max)
                    axis.velocity = delta * ds_dt
                    axis.accel = delta * dds_dt2
                    hw.write_axis(axis, min_delta=HOME_WRITE_DELTA_DEG)

                sh_settled = True
                if shoulder is not None:
                    if tau < 1.0:
                        shoulder.step_toward(homing_retract_sh_target, dt)
                    else:
                        shoulder.brake_to_hold(dt)
                    hw.write_axis(shoulder, min_delta=HOME_WRITE_DELTA_DEG)
                    sh_settled = abs(shoulder.velocity) < 0.25 and abs(shoulder.accel) < 0.60
                    curr_targets = (base.home, homing_retract_sh_target, elbow.home, ee.home)
                else:
                    curr_targets = (base.home, elbow.home, ee.home)

                if tau >= 1.0 and sh_settled:
                    for axis in (base, elbow, ee):
                        axis.current = axis.home
                        axis.velocity = 0.0
                        axis.accel = 0.0
                        axis.seed_target()
                        hw.write_axis(axis, force=True)
                    homing_start_angles = tuple(a.current for a in axes)
                    max_dist = max(abs(a.home - st) for a, st in zip(axes, homing_start_angles))
                    if max_dist <= 0.10:
                        if shoulder is not None:
                            shoulder.current = shoulder.home
                            shoulder.velocity = 0.0
                            shoulder.accel = 0.0
                            shoulder.seed_target()
                            hw.write_axis(shoulder, force=True)
                            cb_guard.reset(shoulder.home)
                        shared.sync_manual_targets_to_current(axes)
                        homing_phase = "IDLE"
                        homing_two_stage = False
                        homing_progress = 1.0
                        home_hold_active = True
                        state = "HOME_HOLD"
                    else:
                        homing_duration = clamp(
                            max_dist / max(HOME_AVG_SPEED_DEG_S, 1.0),
                            HOME_MIN_DURATION_S,
                            HOME_MAX_DURATION_S,
                        )
                        homing_move_start = now
                        homing_phase = "MOVING"

            elif homing_phase == "MOVING":
                tracking_source = "NONE"
                state = "HOMING"
                tau = clamp((now - homing_move_start) / homing_duration, 0.0, 1.0)
                s, ds_dt, dds_dt2 = quintic_profile(tau, homing_duration)
                homing_progress = (0.55 + 0.45 * tau) if homing_two_stage else tau
                curr_targets = tuple(a.home for a in axes)

                for axis, start_pos in zip(axes, homing_start_angles):
                    delta = axis.home - start_pos
                    axis.current = clamp(start_pos + delta * s, axis.hard_min, axis.hard_max)
                    axis.velocity = delta * ds_dt
                    axis.accel = delta * dds_dt2
                    hw.write_axis(axis, min_delta=HOME_WRITE_DELTA_DEG)

                if tau >= 1.0:
                    for axis in axes:
                        axis.current = axis.home
                        axis.velocity = 0.0
                        axis.accel = 0.0
                        axis.seed_target()
                        hw.write_axis(axis, force=True)
                    cb_guard.reset(shoulder.home if shoulder is not None else SHOULDER_HOLD_ANGLE)
                    shared.sync_manual_targets_to_current(axes)
                    homing_phase = "IDLE"
                    homing_two_stage = False
                    homing_progress = 1.0
                    home_hold_active = True
                    state = "HOME_HOLD"

            elif mode == "manual":
                tracking_source = "NONE"
                if stop_braking:
                    state = "STOP_HOLD"
                    still_moving = False
                    for axis in axes:
                        axis.brake_to_hold(dt)
                        hw.write_axis(axis)
                        if abs(axis.velocity) > 0.08 or abs(axis.accel) > 0.25:
                            still_moving = True
                    shared.sync_manual_targets_to_current(axes)
                    curr_targets = tuple(a.current for a in axes)
                    if not still_moving:
                        stop_braking = False
                else:
                    t_base = clamp(manual_targets.get(4, base.current), base.min_angle, base.max_angle)
                    t_elbow_raw = clamp(manual_targets.get(2, elbow.current), elbow.min_angle, elbow.max_angle)
                    t_ee = clamp(manual_targets.get(3, ee.current), ee.min_angle, ee.max_angle)

                    if shoulder is not None:
                        t_sh_raw = clamp(manual_targets.get(1, shoulder.current), shoulder.min_angle, shoulder.max_angle)
                        t_sh, t_elbow, elbow_waiting = cb_guard.enforce(
                            shoulder=shoulder,
                            elbow=elbow,
                            desired_shoulder=t_sh_raw,
                            desired_elbow=t_elbow_raw,
                            now=now,
                        )
                        curr_targets = (t_base, t_sh, t_elbow, t_ee)
                    else:
                        t_elbow = t_elbow_raw
                        curr_targets = (t_base, t_elbow, t_ee)

                    act_flags = tuple(
                        (False if (axis is elbow and elbow_waiting) else
                         (abs(t - axis.current) > 0.05 or abs(axis.velocity) > 0.08))
                        for axis, t in zip(axes, curr_targets)
                    )

                    if elbow_waiting:
                        home_hold_active = False
                        state = "SH_PRE_TILT"
                    elif any(act_flags):
                        home_hold_active = False
                        state = "MANUAL_MOVE"
                    else:
                        state = "HOME_HOLD" if home_hold_active else "MANUAL"

                    step_synchronized(
                        axes=axes,
                        targets=curr_targets,
                        active_flags=act_flags,
                        dt=dt,
                    )
                    for axis in axes:
                        hw.write_axis(axis)

            else:
                # AUTONOMOUS CLOSED-LOOP TRACKING
                timed_out = (last_packet_time == 0.0) or ((now - last_packet_time) > TARGET_TIMEOUT_S)
                vein_ready = (
                    (not timed_out)
                    and vein_found
                    and (vein_streak >= LOCK_FRAMES)
                    and ((now - last_vein_time) <= TARGET_TIMEOUT_S)
                )
                hand_ready = (
                    HAND_FALLBACK_FOR_BASE
                    and (not timed_out)
                    and hand_detected
                    and (hand_streak >= HAND_LOCK_FRAMES)
                    and ((now - last_hand_time) <= TARGET_TIMEOUT_S)
                )

                if timed_out:
                    vein_streak = 0
                    hand_streak = 0
                    locked_x = False
                    locked_y = False
                    was_tracking = False
                    tracking_source = "NONE"
                    state = "HOLD_TIMEOUT" if had_lock_once else "IDLE"
                    curr_targets = tuple(a.current for a in axes)
                    for axis in axes:
                        axis.brake_to_hold(dt)
                        axis.seed_target()
                        hw.write_axis(axis)

                elif vein_ready:
                    had_lock_once = True
                    tracking_source = "VEIN"
                    if not was_tracking:
                        for axis in axes:
                            axis.seed_target()
                        was_tracking = True

                    w_base, w_elbow, w_ee = compute_zone_weights(filt_nx, filt_ny)

                    if CAMERA_MODE == "eye_in_hand":
                        prev_lx, prev_ly = locked_x, locked_y
                        locked_x = abs(filt_nx) <= DEADBAND_EXIT if locked_x else abs(filt_nx) <= DEADBAND_ENTER
                        locked_y = abs(filt_ny) <= DEADBAND_EXIT if locked_y else abs(filt_ny) <= DEADBAND_ENTER
                        if prev_lx and not locked_x:
                            base.seed_target()
                        if prev_ly and not locked_y:
                            elbow.seed_target()
                            ee.seed_target()

                        if locked_x:
                            base.seed_target()
                            t_base = base.current
                            base_active = False
                        else:
                            raw_base = base.current + (BASE_DIR * BASE_KP_DEG * w_base * filt_nx)
                            t_base = base.update_smooth_target(raw_base)
                            base_active = True

                        if locked_y:
                            elbow.seed_target()
                            ee.seed_target()
                            t_elbow_raw = elbow.current
                            t_ee = ee.current
                            elbow_active = False
                            ee_active = False
                        else:
                            elbow_delta = ELBOW_DIR * VERT_KP_DEG * w_elbow * filt_ny
                            ee_delta = EE_DIR * VERT_KP_DEG * w_ee * filt_ny
                            raw_elbow = elbow.current + elbow_delta
                            raw_ee = ee.current + ee_delta + (EE_ELBOW_COUPLING * elbow_delta)
                            t_elbow_raw = elbow.update_smooth_target(raw_elbow)
                            t_ee = ee.update_smooth_target(raw_ee)
                            elbow_active = True
                            ee_active = True
                    else:
                        dx_b, dy_el, dy_ee = compute_fixed_displacements(filt_nx, filt_ny)
                        raw_base = base.home + (BASE_DIR * BASE_WORKSPACE_SPAN * dx_b)
                        raw_elbow = elbow.home + (ELBOW_DIR * VERT_WORKSPACE_SPAN * dy_el)
                        raw_ee = (
                            ee.home
                            + (EE_DIR * VERT_WORKSPACE_SPAN * dy_ee)
                            + EE_ELBOW_COUPLING * (raw_elbow - elbow.home)
                        )
                        t_base = base.update_smooth_target(raw_base)
                        t_elbow_raw = elbow.update_smooth_target(raw_elbow)
                        t_ee = ee.update_smooth_target(raw_ee)

                        locked_x = abs(t_base - base.current) <= FIXED_DEADBAND_DEG
                        el_locked = abs(t_elbow_raw - elbow.current) <= FIXED_DEADBAND_DEG
                        ee_locked = abs(t_ee - ee.current) <= FIXED_DEADBAND_DEG
                        locked_y = el_locked and ee_locked
                        base_active = not locked_x
                        elbow_active = not el_locked
                        ee_active = not ee_locked

                    if shoulder is not None:
                        t_sh, t_elbow, elbow_waiting = cb_guard.enforce(
                            shoulder=shoulder,
                            elbow=elbow,
                            desired_shoulder=shoulder.home,
                            desired_elbow=t_elbow_raw,
                            now=now,
                        )
                        sh_active = abs(t_sh - shoulder.current) > 0.05 or abs(shoulder.velocity) > 0.08
                        curr_targets = (t_base, t_sh, t_elbow, t_ee)
                        sync_flags: Tuple[bool, ...] = (
                            base_active,
                            sh_active,
                            (elbow_active and not elbow_waiting),
                            ee_active,
                        )
                    else:
                        curr_targets = (t_base, t_elbow_raw, t_ee)
                        sync_flags = (base_active, elbow_active, ee_active)

                    step_synchronized(
                        axes=axes,
                        targets=curr_targets,
                        active_flags=sync_flags,
                        dt=dt,
                    )
                    if elbow_waiting:
                        state = "SH_PRE_TILT"
                    else:
                        state = "LOCKED" if (locked_x and locked_y) else "TRACK_VEIN"
                    for axis in axes:
                        hw.write_axis(axis)

                elif hand_ready:
                    had_lock_once = True
                    tracking_source = "HAND"
                    if not was_tracking:
                        base.seed_target()
                        was_tracking = True

                    w_base, _, _ = compute_zone_weights(filt_hand_nx, 0.0)
                    locked_y = False
                    elbow.seed_target()
                    ee.seed_target()

                    if CAMERA_MODE == "eye_in_hand":
                        prev_lx = locked_x
                        locked_x = (
                            abs(filt_hand_nx) <= HAND_DEADBAND_EXIT
                            if locked_x
                            else abs(filt_hand_nx) <= HAND_DEADBAND_ENTER
                        )
                        if prev_lx and not locked_x:
                            base.seed_target()
                        if locked_x:
                            base.seed_target()
                            t_base = base.current
                            base_active = False
                        else:
                            raw_base = base.current + (BASE_DIR * BASE_KP_DEG * w_base * filt_hand_nx)
                            t_base = base.update_smooth_target(raw_base)
                            base_active = True
                    else:
                        dx_b, _, _ = compute_fixed_displacements(filt_hand_nx, 0.0)
                        raw_base = base.home + (BASE_DIR * BASE_WORKSPACE_SPAN * dx_b)
                        t_base = base.update_smooth_target(raw_base)
                        locked_x = abs(t_base - base.current) <= FIXED_DEADBAND_DEG
                        base_active = not locked_x

                    if shoulder is not None:
                        t_sh, _, _ = cb_guard.enforce(
                            shoulder=shoulder,
                            elbow=elbow,
                            desired_shoulder=shoulder.home,
                            desired_elbow=elbow.current,
                            now=now,
                        )
                        sh_active = abs(t_sh - shoulder.current) > 0.05 or abs(shoulder.velocity) > 0.08
                        curr_targets = (t_base, t_sh, elbow.current, ee.current)
                        sync_flags = (base_active, sh_active, False, False)
                    else:
                        curr_targets = (t_base, elbow.current, ee.current)
                        sync_flags = (base_active, False, False)

                    step_synchronized(
                        axes=axes,
                        targets=curr_targets,
                        active_flags=sync_flags,
                        dt=dt,
                    )
                    state = "HAND_CENTER" if locked_x else "TRACK_HAND"
                    for axis in axes:
                        hw.write_axis(axis)

                else:
                    was_tracking = False
                    locked_x = False
                    locked_y = False
                    tracking_source = "NONE"
                    if vein_found or hand_detected:
                        state = "ACQUIRING"
                    else:
                        state = "HOLD_NO_HAND" if had_lock_once else "IDLE"
                    curr_targets = tuple(a.current for a in axes)
                    for axis in axes:
                        axis.brake_to_hold(dt)
                        axis.seed_target()
                        hw.write_axis(axis)

            # 4. Publish telemetry to Web UI & terminal
            disp_ex = filt_nx if tracking_source == "VEIN" else (filt_hand_nx if tracking_source == "HAND" else 0.0)
            disp_ey = filt_ny if tracking_source == "VEIN" else 0.0
            shared.publish_telemetry(
                mode=mode,
                state=state,
                homing_phase=homing_phase,
                homing_progress=homing_progress,
                extra_permission=ext_perm,
                elbow_waiting=elbow_waiting,
                sh_back_offset=cb_guard.back_offset,
                sh_required=cb_guard.required_angle,
                tracking_source=tracking_source,
                hand_detected=hand_detected,
                vein_found=vein_found,
                err_x=disp_ex,
                err_y=disp_ey,
                hand_err_x=filt_hand_nx if hand_detected else 0.0,
                hand_err_y=filt_hand_ny if hand_detected else 0.0,
                confidence=last_conf if vein_found else 0.0,
                axis_deg=last_axis_deg if vein_found else None,
                w_base=w_base,
                w_elbow=w_elbow,
                w_ee=w_ee,
                axes=axes,
                targets=curr_targets,
            )

            if now - last_telemetry >= (1.0 / TELEMETRY_HZ):
                if SHOULDER_MODE == "hold":
                    ch1_str = f"{SHOULDER_HOLD_ANGLE:5.1f}°(H)"
                elif shoulder is not None:
                    tag = "←" if cb_guard.back_offset > 0.1 else " "
                    ch1_str = f"{shoulder.current:5.1f}°{tag}"
                else:
                    ch1_str = "  OFF  "
                ax_str = f"{last_axis_deg:+5.0f}°" if (vein_found and last_axis_deg is not None) else "  -- "
                print(
                    f"\r[{mode.upper():<6}|{state:<14}] src={tracking_source:<4} "
                    f"bk={cb_guard.back_offset:4.1f}° err=({disp_ex:+.2f},{disp_ey:+.2f}) ax={ax_str} | "
                    f"CH4:{base.current:5.1f}° CH1:{ch1_str} "
                    f"CH2:{elbow.current:5.1f}° CH3:{ee.current:5.1f}°   ",
                    end="",
                    flush=True,
                )
                last_telemetry = now

            next_tick += period
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0.0:
                time.sleep(sleep_for)
            else:
                next_tick = time.monotonic()

    finally:
        sock.close()
        http_server.shutdown()
        http_server.server_close()
        if args.release:
            print("\n[EXIT] Releasing servo PWM (--release set).")
            hw.release_all(axes)
        else:
            print("\n[EXIT] Holding last safe angles (no abrupt drop).")
            hw.hold_all(axes)

    return 0


if __name__ == "__main__":
    sys.exit(main())