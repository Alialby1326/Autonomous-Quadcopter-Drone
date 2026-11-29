"""Attitude estimators, run host-side for comparison against each other.

This is the scratchpad for estimator math. Nothing here flies -- the real
estimator will run on the STM32 -- but the host is where it's cheap to try one
against another on the same recorded data.

Each estimator takes `ImuSample`s one at a time and returns an `Attitude`.
`visualize_attitude.py` runs every entry in `ESTIMATORS` side by side, so trying
a new idea means writing a class and adding one line to that dict.

Conventions (see CLAUDE.md "Frames"):

    body frame   X forward, Y left, Z up (the MPU9250's)
    angles       Z-Y-X Euler, radians: R = Rz(yaw) @ Ry(pitch) @ Rx(roll),
                 body -> world
    roll  > 0    about +X: carries +Y toward +Z, i.e. a RIGHT bank
    pitch > 0    about +Y: carries +Z toward +X, i.e. NOSE DOWN
    yaw   > 0    about +Z: carries +X toward +Y, i.e. NOSE LEFT (counter-
                 clockwise seen from above); 0 = nose at magnetic north, so
                 yaw is the negative of a compass heading

Level and at rest the accelerometer reads (0, 0, +g). In a right bank it reads
positive Y; nose down, negative X.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np

from .telemetry import ImuSample


@dataclass(frozen=True)
class Attitude:
    roll: float  # rad
    pitch: float  # rad
    yaw: Optional[float] = None  # rad; None when the estimator can't observe it


def rotation_matrix(att: Attitude) -> np.ndarray:
    """Body -> world rotation for an attitude. Unobserved yaw is drawn as 0."""
    cr, sr = math.cos(att.roll), math.sin(att.roll)
    cp, sp = math.cos(att.pitch), math.sin(att.pitch)
    yaw = att.yaw or 0.0
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


# -- math --------------------------------------------------------------------

ROLL_MAX_RAD = math.radians(85)
PITCH_MAX_RAD = math.radians(85)


def accel_to_pitch_roll(ax: float, ay: float, az: float) -> tuple[float, float]:
    """Exact Z-Y-X roll and pitch from gravity, for a board that isn't accelerating.

    At rest the accelerometer reads g * (-sin p, cos p sin r, cos p cos r), so
    ay/az = tan r on its own, while pitch has to come from ax against the whole
    of the remaining length. Using sqrt(ax^2 + az^2) for roll instead, as this
    did before, mixes pitch into roll: about 4 deg low at 30 deg roll + 30 deg
    pitch.
    """
    eps = 1e-9
    pitch = math.atan(-ax / (math.sqrt(ay * ay + az * az) + eps))
    roll = math.atan2(ay, az)
    pitch = max(-PITCH_MAX_RAD, min(PITCH_MAX_RAD, pitch))
    roll = max(-ROLL_MAX_RAD, min(ROLL_MAX_RAD, roll))
    return pitch, roll


MAG_MIN_UT = 1.0  # below this the field is missing (no mag data), not small


def mag_to_yaw(mx: float, my: float, mz: float, roll: float, pitch: float) -> Optional[float]:
    """Tilt-compensated compass: yaw from the body-frame field and a known tilt.

    Undo roll then pitch, which leaves the field in a level frame that differs
    from the world frame only by yaw. There the horizontal part of the field
    points at magnetic north, so its direction gives yaw. The vertical part
    (the dip, large at most latitudes) drops out, which is why tilt matters:
    without this step, a few degrees of tilt mixes the dip into the horizontal
    components and swings the heading by far more than the tilt.

    No hard- or soft-iron correction yet, so nearby metal and the board's own
    currents bias the result.
    """
    if math.sqrt(mx * mx + my * my + mz * mz) < MAG_MIN_UT:
        return None
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    # Ry(pitch) @ Rx(roll) @ m
    level_x = cp * mx + sp * (sr * my + cr * mz)
    level_y = cr * my - sr * mz
    return math.atan2(-level_y, level_x)


# -- estimators --------------------------------------------------------------


class AccelTilt:

    def reset(self) -> None:
        pass

    def update(self, s: ImuSample, dt: float) -> Attitude:
        pitch, roll = accel_to_pitch_roll(s.ax, s.ay, s.az)
        return Attitude(roll, pitch)


class AccelTilt_MagYaw:
    """AccelTilt's roll and pitch, plus yaw from the magnetometer.

    Inherits AccelTilt's weakness: roll and pitch are only right while the
    board isn't accelerating, and any tilt error leaks into the yaw through
    the tilt compensation. Yaw is None when there is no magnetometer data.
    """

    def reset(self) -> None:
        pass

    def update(self, s: ImuSample, dt: float) -> Attitude:
        pitch, roll = accel_to_pitch_roll(s.ax, s.ay, s.az)
        return Attitude(roll, pitch, mag_to_yaw(s.mx, s.my, s.mz, roll, pitch))


class Smoothed:
    """First-order low-pass on another estimator's roll/pitch.

    The original viewer smoothed with a fixed alpha per *rendered frame*, which
    made the filter depend on the render rate. This uses a time constant and
    the device's dt instead, so it behaves the same at any loop rate.
    """

    def __init__(self, inner, tau_s: float):
        self.inner = inner
        self.tau_s = tau_s
        self.state: Optional[Attitude] = None

    def reset(self) -> None:
        self.inner.reset()
        self.state = None

    def update(self, s: ImuSample, dt: float) -> Attitude:
        raw = self.inner.update(s, dt)
        if self.state is None or dt <= 0:
            self.state = raw
        else:
            a = dt / (self.tau_s + dt)
            self.state = Attitude(
                self.state.roll + a * (raw.roll - self.state.roll),
                self.state.pitch + a * (raw.pitch - self.state.pitch),
                raw.yaw,
            )
        return self.state


def wrap_pi(angle: float) -> float:
    """Wrap to (-pi, pi], so 179 deg and -179 deg are 2 deg apart, not 358."""
    return math.atan2(math.sin(angle), math.cos(angle))


G_MS2 = 9.80665
ACCEL_TRUST_BAND = 0.15  # |a|/g within 1 +- this: the accelerometer is measuring gravity


class Complementary:
    """Gyro for fast motion, accelerometer and magnetometer for the long run.

    Each step integrates the gyro's body rates into the Euler angles, then
    pulls them a little toward the AccelTilt_MagYaw reading. The gyro is
    smooth and immediate but drifts; the accelerometer and magnetometer don't
    drift but are noisy and get fooled by vibration and acceleration. tau_s
    sets the crossover: over spans shorter than tau_s the gyro dominates,
    over longer ones the references do.

    Two guards:
    - while |a| is outside 1 +- ACCEL_TRUST_BAND g the board is accelerating,
      so the accelerometer isn't measuring tilt; roll and pitch coast on the
      gyro alone (and so does yaw, whose tilt compensation needs them).
    - yaw is blended through the shortest way round, so crossing +-180 deg
      doesn't swing the estimate through 0.
    """

    def __init__(self, tau_s: float = 0.5):
        self.tau_s = tau_s
        self.reference = AccelTilt_MagYaw()
        self.state: Optional[Attitude] = None

    def reset(self) -> None:
        self.state = None

    def update(self, s: ImuSample, dt: float) -> Attitude:
        ref = self.reference.update(s, dt)
        if self.state is None or dt <= 0:
            self.state = ref
            return self.state

        roll, pitch = self.state.roll, self.state.pitch
        yaw = self.state.yaw if self.state.yaw is not None else 0.0

        # Body rates -> Z-Y-X Euler angle rates (rad/s). Singular at pitch
        # +-90 deg, which the 85 deg clamp on the reference keeps us away from.
        p, q, r = (math.radians(v) for v in (s.gx, s.gy, s.gz))
        sr, cr = math.sin(roll), math.cos(roll)
        cp, tp = math.cos(pitch), math.tan(pitch)
        roll += (p + sr * tp * q + cr * tp * r) * dt
        pitch += (cr * q - sr * r) * dt
        yaw += ((sr * q + cr * r) / cp) * dt

        a = dt / (self.tau_s + dt)  # weight given to the reference this step
        a_norm = math.sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az) / G_MS2
        if abs(a_norm - 1.0) <= ACCEL_TRUST_BAND:
            roll += a * (ref.roll - roll)
            pitch += a * (ref.pitch - pitch)
            if ref.yaw is not None:
                yaw += a * wrap_pi(ref.yaw - yaw)

        have_yaw = self.state.yaw is not None or ref.yaw is not None
        self.state = Attitude(roll, pitch, wrap_pi(yaw) if have_yaw else None)
        return self.state


# Display name -> factory. Insertion order sets the plot colors, and the first
# entry is the one drawn solid in the 3D view.
ESTIMATORS: dict[str, Callable[[], object]] = {
    "accel": AccelTilt,
    "accel lpf 0.1s": lambda: Smoothed(AccelTilt(), tau_s=0.1),
    "accel + mag yaw": AccelTilt_MagYaw,
    "complementary 0.5s": Complementary,
}
