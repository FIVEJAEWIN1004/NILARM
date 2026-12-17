"""Velocity-continuous multi-waypoint joint moves streamed through omx_f.

omx_f.move_joints() runs one rest-to-rest quintic per call, so a chain of
calls stops at every waypoint.  Here every segment is a quintic with zero
acceleration at both ends, so velocity and acceleration stay continuous
across waypoints.  Each waypoint is still reached exactly; only joints that
keep moving in the same direction pass it with a non-zero (capped) speed.
"""

from __future__ import annotations

import math

import numpy as np
from omx_f import stream

# Servo Profile Velocity 30 x 0.229 rpm and Profile Acceleration
# 10 x 214.577 rev/min^2 (omx_f.config), in deg/s and deg/s^2.
MAX_JOINT_SPEED_DPS = 41.2
MAX_JOINT_ACCEL_DPS2 = 215.0
DEFAULT_JOINT_SPEED_DPS = MAX_JOINT_SPEED_DPS
DEFAULT_JOINT_ACCEL_DPS2 = MAX_JOINT_ACCEL_DPS2

# ZV input shaper for the trapezoid moves (residual arm-tip vibration,
# 2026-11-07): the command is split into two copies, the second delayed by
# half the damped vibration period, so the two excitations cancel. None =
# off. Measure the frequency / damping ratio with
# tools.arm_vibration_measure. Each move gets ~half a period longer.
# Measured 2026-11-07 (vibration_20261107_235751.csv, joint1 swing on the
# "transit" profile): 5.8 Hz, damping 0.11; with the shaper the residual
# swing went 1.84 -> 0.26 deg (camera 3.16 -> 0.87 px), overshoot ~1.6 -> 0.
# Adds ~0.09 s per trapezoid move.
SHAPER_FREQ_HZ = 5.8
SHAPER_DAMPING = 0.11
# The ringing it cancels is joint1's swing: a move turning joint1 less than
# this (lift, descent, drop, hover return) runs unshaped and skips its
# ~0.09 s (2026-11-09; 0 = shape every move as before).
SHAPER_MIN_JOINT1_DEG = 20.0


def zv_shaper(freq_hz: float, damping: float) -> tuple[float, float, float]:
    """(A1, A2, delay s) of the zero-vibration shaper for one mode."""
    damping = min(max(float(damping), 0.0), 0.9)
    k = math.exp(-damping * math.pi / math.sqrt(1.0 - damping * damping))
    damped_hz = float(freq_hz) * math.sqrt(1.0 - damping * damping)
    return 1.0 / (1.0 + k), k / (1.0 + k), 0.5 / damped_hz


def zv_shape(start, points, hz, freq_hz=None, damping=None):
    """points (sampled at hz, starting after `start`) through the ZV shaper:
    A1 * p(t) + A2 * p(t - delay), p = start before 0 and the last point
    after the end. Convex weights: every joint stays within the original
    path's speed / acceleration and ends exactly at the last point."""
    freq_hz = SHAPER_FREQ_HZ if freq_hz is None else freq_hz
    damping = SHAPER_DAMPING if damping is None else damping
    points = [np.asarray(p, dtype=float) for p in points]
    if not freq_hz or not points:
        return points
    a1, a2, delay = zv_shaper(freq_hz, damping)
    shift = max(1, int(round(delay * hz)))
    start = np.asarray(start, dtype=float)
    end = points[-1]

    def at(i):
        return start if i < 0 else (points[i] if i < len(points) else end)

    shaped = [a1 * at(i) + a2 * at(i - shift) for i in range(len(points) + shift)]
    shaped[-1] = end
    return shaped


def set_profile_limits(speed_dps: float, accel_dps2: float) -> None:
    """Load phase (v4 LoadAwareOmxFollower): plan checks follow the servo
    profile it set for the 5 joints."""
    global MAX_JOINT_SPEED_DPS, MAX_JOINT_ACCEL_DPS2
    MAX_JOINT_SPEED_DPS = float(speed_dps)
    MAX_JOINT_ACCEL_DPS2 = float(accel_dps2)


def segment_speedups(start, targets, durations, speedup):
    """Per segment: min(speedup, duration / its rest-to-rest quintic floor
    at the current limits), never below 1."""
    out = []
    previous = np.asarray(start, dtype=float)
    for target, duration in zip(targets, durations):
        delta = float(np.max(np.abs(np.degrees(np.asarray(target) - previous))))
        floor = max(1.875 * delta / MAX_JOINT_SPEED_DPS,
                    math.sqrt(5.7735 * delta / MAX_JOINT_ACCEL_DPS2))
        out.append(speedup if floor <= 0.0
                   else min(float(speedup), max(1.0, float(duration) / floor)))
        previous = np.asarray(target, dtype=float)
    return out


def speedup_steps(speedup: float):
    """speedup, then gentler steps down to 1: the fastest one a plan passes."""
    steps = []
    for k in (1.0, 0.75, 0.5, 0.25, 0.0):
        value = float(speedup) ** k
        if not steps or value < steps[-1] - 1e-9:
            steps.append(value)
    return steps


_CHECK_SAMPLES = 400
_VIA_SCALES = (1.0, 0.5, 0.25, 0.125, 0.0)


def _coefficients(p0, p1, v0, v1, duration):
    """Quintic p(t) = sum c_k t^k with p, v given and zero end accelerations."""
    delta, t = p1 - p0, duration
    c3 = (20.0 * delta - (8.0 * v1 + 12.0 * v0) * t) / (2.0 * t**3)
    c4 = (-30.0 * delta + (14.0 * v1 + 16.0 * v0) * t) / (2.0 * t**4)
    c5 = (12.0 * delta - 6.0 * (v1 + v0) * t) / (2.0 * t**5)
    zero = np.zeros_like(p0)
    return np.stack([p0, v0, zero, c3, c4, c5])


def _evaluate(coeffs, t, order=0):
    powers = range(order, 6)
    return sum(
        coeffs[k] * (math.factorial(k) / math.factorial(k - order)) * t ** (k - order)
        for k in powers
    )


def via_velocities(points, durations, caps_dps):
    """Waypoint velocities [rad/s]: zero at both ends, at reversals and stops."""
    velocities = [np.zeros_like(points[0]) for _ in points]
    for i, cap_dps in enumerate(caps_dps, start=1):
        before = (points[i] - points[i - 1]) / durations[i - 1]
        after = (points[i + 1] - points[i]) / durations[i]
        same_direction = before * after > 0.0
        speed = np.minimum(
            np.minimum(np.abs(before), np.abs(after)), math.radians(cap_dps)
        )
        velocities[i] = np.where(same_direction, np.sign(before) * speed, 0.0)
    return velocities


def check_segment(coeffs, p0, p1, duration) -> bool:
    """Speed/acceleration limits and no overshoot past either waypoint."""
    t = np.linspace(0.0, duration, _CHECK_SAMPLES)[:, None]
    position = _evaluate(coeffs, t)
    speed = np.degrees(np.abs(_evaluate(coeffs, t, 1)))
    accel = np.degrees(np.abs(_evaluate(coeffs, t, 2)))
    low, high = np.minimum(p0, p1) - 1e-9, np.maximum(p0, p1) + 1e-9
    return bool(
        np.all(speed <= MAX_JOINT_SPEED_DPS + 1e-9)
        and np.all(accel <= MAX_JOINT_ACCEL_DPS2 + 1e-9)
        and np.all((position >= low) & (position <= high))
    )


def plan(start, targets, durations, caps_dps, hz):
    """Return (durations, via velocities, coefficients) or raise ValueError.

    Durations are rounded up to whole control periods so every waypoint is
    written exactly.  Via speeds shrink until every segment passes the checks;
    with all via speeds at zero this is the existing rest-to-rest motion.
    """
    if len(caps_dps) != len(targets) - 1:
        raise ValueError("중간 waypoint마다 연결속도 상한이 필요합니다.")
    points = [np.asarray(start, dtype=float)] + [
        np.asarray(target, dtype=float) for target in targets
    ]
    durations = [
        math.ceil(float(duration) * hz - 1e-9) / hz for duration in durations
    ]
    if min(durations) <= 0.0:
        raise ValueError("구간 시간은 0보다 커야 합니다.")
    for scale in _VIA_SCALES:
        velocities = via_velocities(
            points, durations, [cap * scale for cap in caps_dps]
        )
        segments = [
            _coefficients(points[i], points[i + 1], velocities[i],
                          velocities[i + 1], durations[i])
            for i in range(len(durations))
        ]
        if all(
            check_segment(segments[i], points[i], points[i + 1], durations[i])
            for i in range(len(durations))
        ):
            return durations, velocities, segments
    raise ValueError("연속 궤적이 관절 속도·가속도 한계를 넘습니다.")


def sample_path(targets, durations, segments, hz):
    """Yield control-period points; each waypoint is yielded exactly."""
    for target, duration, coeffs in zip(targets, durations, segments):
        steps = round(duration * hz)
        for k in range(1, steps):
            yield _evaluate(coeffs, k / hz)
        yield np.asarray(target, dtype=float)


def trapezoid_path(q0, q1, speed_dps, accel_dps2, hz):
    """Rest-to-rest trapezoid on the largest joint change (a triangle when it
    is too short to reach speed_dps); the other joints follow in proportion.
    A quintic peaks at 1.875x its average speed, so at the same servo speed
    limit this is ~1.7x faster on long moves.  The last point is q1 exactly.
    """
    q0, q1 = np.asarray(q0, dtype=float), np.asarray(q1, dtype=float)
    distance = float(np.max(np.abs(np.degrees(q1 - q0))))
    if distance <= 0.0:
        yield q1
        return
    speed = min(float(speed_dps), math.sqrt(distance * float(accel_dps2)))
    ramp = speed / float(accel_dps2)
    total = distance / speed + ramp
    steps = max(1, math.ceil(total * hz - 1e-9))
    for k in range(1, steps + 1):
        t = min(k / hz, total)
        if t < ramp:
            s = 0.5 * accel_dps2 * t * t
        elif t > total - ramp:
            s = distance - 0.5 * accel_dps2 * (total - t) ** 2
        else:
            s = speed * (t - 0.5 * ramp)
        yield q0 + (q1 - q0) * (s / distance)


def move_joints_trapezoid(arm, target, speed_dps, accel_dps2,
                          max_speed_dps=MAX_JOINT_SPEED_DPS,
                          max_accel_dps2=None) -> int:
    """One rest-to-rest trapezoid move within the servo profile limits.

    max_speed_dps / max_accel_dps2: the caller raised the servo profile for
    this move (default: the module limits).
    """
    if max_accel_dps2 is None:
        max_accel_dps2 = MAX_JOINT_ACCEL_DPS2
    if not (0.0 < speed_dps <= max_speed_dps
            and 0.0 < accel_dps2 <= max_accel_dps2):
        raise ValueError("사다리꼴 속도·가속도가 서보 한계를 넘습니다.")
    current = np.asarray(arm.joints(), dtype=float)
    target = arm.check_limits(target, current)
    path = trapezoid_path(current, target, speed_dps, accel_dps2, arm.hz)
    if SHAPER_FREQ_HZ and needs_shaping(current, target):
        path = zv_shape(current, list(path), arm.hz)
    return stream(path, arm._write, arm.hz)


def needs_shaping(start, target) -> bool:
    """The move turns joint1 at least SHAPER_MIN_JOINT1_DEG."""
    return abs(math.degrees(float(target[0]) - float(start[0]))) >= SHAPER_MIN_JOINT1_DEG


def move_joints_continuous(arm, segments, via_speed_caps_dps) -> int:
    """Stream [(target_rad, duration_s), ...] through every target, ending at rest.

    via_speed_caps_dps[i] caps the joint speed while passing segments[i]'s
    target; 0 makes it a full stop.  Limits and the whole plan are checked
    before the first point is written.  A write error stops streaming.
    """
    current = np.asarray(arm.joints(), dtype=float)
    targets = []
    previous = current
    for target, _duration in segments:
        previous = arm.check_limits(target, previous)
        targets.append(previous)
    # Load-phase speedup (v4 LoadAwareOmxFollower), like its move_joints.
    # First each segment as fast as its own rest-to-rest floor allows (a short
    # acceleration-bound lift must not slow a long fold after it), then, if
    # that plan does not fit, one shared speedup stepping down.
    speedup = float(getattr(arm, "time_scale", 1.0))
    durations = [duration for _target, duration in segments]
    tries = [segment_speedups(current, targets, durations, speedup)]
    tries += [[step] * len(durations) for step in speedup_steps(speedup)]
    error = None
    for speedups in tries:
        try:
            durations_out, _velocities, coeffs = plan(
                current,
                targets,
                [d / k for d, k in zip(durations, speedups)],
                # a cap count mismatch is plan()'s ValueError, not an IndexError
                [cap * min(speedups[i], speedups[min(i + 1, len(speedups) - 1)])
                 for i, cap in enumerate(via_speed_caps_dps[:len(speedups)])]
                + list(via_speed_caps_dps[len(speedups):]),
                arm.hz,
            )
            break
        except ValueError as failed:
            error = failed
    else:
        raise error
    durations = durations_out
    return stream(sample_path(targets, durations, coeffs, arm.hz), arm._write, arm.hz)
