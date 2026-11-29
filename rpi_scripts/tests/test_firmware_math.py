"""Compile the firmware's pure-math modules on the host and test them.

attitude.c, pid.c and mixer.c include no HAL, so the host C compiler can build
them into a shared library that ctypes loads. That lets every C estimator be
run sample for sample against its Python twin in droneviz/attitude.py (over a
synthetic flight and a real recording), and the PID and mixer signs be pinned,
without a board. A new entry in ESTIMATORS fails here until it has a C port. Skipped when no C compiler is installed.
"""

import ctypes
import math
import random
import shutil
import subprocess
from pathlib import Path

import pytest

from droneviz.attitude import ESTIMATORS
from droneviz.telemetry import ImuSample

REPO = Path(__file__).resolve().parents[2]
SOURCES = [REPO / "Core" / "Src" / name for name in ("attitude.c", "pid.c", "mixer.c")]
CC = shutil.which("cc") or shutil.which("gcc")

pytestmark = pytest.mark.skipif(CC is None, reason="no host C compiler")


class CAttitude(ctypes.Structure):
    _fields_ = [("roll_deg", ctypes.c_float), ("pitch_deg", ctypes.c_float),
                ("yaw_deg", ctypes.c_float), ("yaw_valid", ctypes.c_uint8)]


class CSensors(ctypes.Structure):
    _fields_ = [(name, ctypes.c_float)
                for name in ("ax", "ay", "az", "gx", "gy", "gz", "mx", "my", "mz")]


class CLowPass(ctypes.Structure):
    _fields_ = [("tau_s", ctypes.c_float), ("initialized", ctypes.c_uint8),
                ("state", CAttitude)]


class CComplementary(ctypes.Structure):
    _fields_ = [("tau_s", ctypes.c_float), ("initialized", ctypes.c_uint8),
                ("yaw_valid", ctypes.c_uint8), ("roll", ctypes.c_float),
                ("pitch", ctypes.c_float), ("yaw", ctypes.c_float)]


class CPid(ctypes.Structure):
    _fields_ = [(name, ctypes.c_float)
                for name in ("kp", "ki", "kd", "i_limit", "out_limit", "integral")]


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    so = tmp_path_factory.mktemp("fw") / "fwmath.so"
    subprocess.run([CC, "-shared", "-fPIC", "-O2", "-Wall", "-Werror",
                    f"-I{REPO / 'Core' / 'Inc'}", *map(str, SOURCES), "-o", str(so), "-lm"],
                   check=True)
    lib = ctypes.CDLL(str(so))
    f, P = ctypes.c_float, ctypes.POINTER
    lib.Attitude_AccelTilt.argtypes = [P(CSensors), P(CAttitude)]
    lib.Attitude_AccelTiltMagYaw.argtypes = [P(CSensors), P(CAttitude)]
    lib.Attitude_LowPassReset.argtypes = [P(CLowPass)]
    lib.Attitude_LowPassUpdate.argtypes = [P(CLowPass), P(CAttitude), f, P(CAttitude)]
    lib.Attitude_ComplementaryReset.argtypes = [P(CComplementary)]
    lib.Attitude_ComplementaryUpdate.argtypes = [P(CComplementary), P(CSensors), f, P(CAttitude)]
    lib.Pid_Update.argtypes = [P(CPid), f, f, f, f]
    lib.Pid_Update.restype = f
    lib.Pid_Reset.argtypes = [P(CPid)]
    lib.Mixer_QuadX.argtypes = [f, f, f, f, P(f * 4)]
    return lib


# -- attitude.c against droneviz.attitude, estimator by estimator --------------

def sensors(s: ImuSample) -> CSensors:
    return CSensors(s.ax, s.ay, s.az, s.gx, s.gy, s.gz, s.mx, s.my, s.mz)


class CEstimator:
    """Wraps one C estimator in the Python estimators' update(sample, dt) shape."""

    def __init__(self, lib, name: str):
        self.lib, self.name = lib, name
        self.lowpass = CLowPass(tau_s=0.1)
        self.comp = CComplementary(tau_s=0.5)

    def update(self, s: ImuSample, dt: float) -> CAttitude:
        out, raw = CAttitude(), CAttitude()
        if self.name == "accel":
            self.lib.Attitude_AccelTilt(ctypes.byref(sensors(s)), ctypes.byref(out))
        elif self.name == "accel lpf 0.1s":
            self.lib.Attitude_AccelTilt(ctypes.byref(sensors(s)), ctypes.byref(raw))
            self.lib.Attitude_LowPassUpdate(ctypes.byref(self.lowpass), ctypes.byref(raw),
                                            dt, ctypes.byref(out))
        elif self.name == "accel + mag yaw":
            self.lib.Attitude_AccelTiltMagYaw(ctypes.byref(sensors(s)), ctypes.byref(out))
        elif self.name == "complementary 0.5s":
            self.lib.Attitude_ComplementaryUpdate(ctypes.byref(self.comp), ctypes.byref(sensors(s)),
                                                  dt, ctypes.byref(out))
        else:
            raise KeyError(f"no C port registered for estimator {self.name!r}")
        return out


def synthetic_flight(seconds: float = 20.0) -> list[tuple[ImuSample, float]]:
    """A wandering attitude with consistent gyro, plus the awkward cases.

    Noise on every axis, bursts of acceleration (the complementary filter must
    coast), magnetometer dropouts (no yaw reference), a dt of zero, and a yaw
    that sweeps through +-180 deg.
    """
    from test_attitude import at_rest_facing

    rng = random.Random(7)
    out, t = [], 0.0
    while t < seconds:
        dt = 0.0 if len(out) == 300 else 0.01 * rng.uniform(0.8, 1.2)
        t += dt
        # Euler angles (deg) and their rates (deg/s).
        r, rd = 40 * math.sin(0.7 * t), 28 * math.cos(0.7 * t)
        p, pd = 30 * math.sin(0.45 * t + 1), 13.5 * math.cos(0.45 * t + 1)
        y, yd = (30 * t + 150 + 180) % 360 - 180, 30.0
        # Euler rates -> body rates, the inverse of the filter's mapping.
        cr, sr = math.cos(math.radians(r)), math.sin(math.radians(r))
        cp, sp = math.cos(math.radians(p)), math.sin(math.radians(p))
        gx, gy, gz = rd - sp * yd, cr * pd + sr * cp * yd, -sr * pd + cr * cp * yd
        s = at_rest_facing(r, p, y)
        scale = 1.4 if 5 < t % 7 < 5.5 else 1.0  # accelerating: |a| leaves the trust band
        noise = lambda k: rng.gauss(0, k)
        mag_ok = not (8 < t < 9)
        s = ImuSample(t, s.ax * scale + noise(0.2), s.ay * scale + noise(0.2), s.az * scale + noise(0.2),
                      gx + noise(0.5), gy + noise(0.5), gz + noise(0.5),
                      (s.mx + noise(0.5)) * mag_ok, (s.my + noise(0.5)) * mag_ok,
                      (s.mz + noise(0.5)) * mag_ok)
        out.append((s, dt))
    return out


def recorded_flight() -> list[tuple[ImuSample, float]]:
    from droneviz.sources import iter_log
    samples = list(iter_log(str(RECORDED_LOG), realtime=False))
    return [(s, s.t - prev.t if prev else 0.0) for prev, s in zip([None] + samples, samples)]


RECORDED_LOG = REPO / "data" / "telemetry" / "IMU_SPI_run"


def assert_same(c: CAttitude, py, where: str):
    assert c.roll_deg == pytest.approx(math.degrees(py.roll), abs=0.02), where
    assert c.pitch_deg == pytest.approx(math.degrees(py.pitch), abs=0.02), where
    assert c.yaw_valid == (py.yaw is not None), where
    if py.yaw is not None:
        yaw_diff = (c.yaw_deg - math.degrees(py.yaw) + 180) % 360 - 180  # +-180 are equal
        assert abs(yaw_diff) < 0.05, where


@pytest.mark.parametrize("name", list(ESTIMATORS))
@pytest.mark.parametrize("flight", ["synthetic", "recorded"])
def test_c_estimator_matches_python(lib, name, flight):
    if flight == "recorded" and not RECORDED_LOG.exists():
        pytest.skip("no recorded log")
    samples = synthetic_flight() if flight == "synthetic" else recorded_flight()
    c_est, py_est = CEstimator(lib, name), ESTIMATORS[name]()
    for i, (s, dt) in enumerate(samples):
        assert_same(c_est.update(s, dt), py_est.update(s, dt), f"{flight} sample {i}, t={s.t:.3f}")


def test_complementary_reset_restarts_from_the_reference(lib):
    from test_attitude import at_rest_facing
    comp = CComplementary(tau_s=0.5)
    out = CAttitude()
    level = sensors(at_rest_facing(0, 0, 0))
    for _ in range(50):
        lib.Attitude_ComplementaryUpdate(ctypes.byref(comp), ctypes.byref(level), 0.01, ctypes.byref(out))
    lib.Attitude_ComplementaryReset(ctypes.byref(comp))
    banked = sensors(at_rest_facing(30, 0, 0))
    lib.Attitude_ComplementaryUpdate(ctypes.byref(comp), ctypes.byref(banked), 0.01, ctypes.byref(out))
    assert out.roll_deg == pytest.approx(30, abs=0.01)  # snapped, not blended


def test_attitude_without_mag_has_no_yaw(lib):
    out = CAttitude()
    lib.Attitude_AccelTiltMagYaw(ctypes.byref(sensors(ImuSample(0, 0, 0, 9.81, 0, 0, 0, 0, 0, 0))),
                                 ctypes.byref(out))
    assert out.yaw_valid == 0


# -- pid.c -------------------------------------------------------------------

def make_pid(**gains) -> CPid:
    values = dict(kp=0.0, ki=0.0, kd=0.0, i_limit=1.0, out_limit=1.0, integral=0.0)
    values.update(gains)
    return CPid(**values)


def test_pid_proportional_opposes_the_error(lib):
    pid = make_pid(kp=0.01)
    # Banked 10 deg right, setpoint level: command a left-roll (negative) torque.
    assert lib.Pid_Update(ctypes.byref(pid), 0.0, 10.0, 0.0, 0.01) == pytest.approx(-0.1)


def test_pid_derivative_damps_the_measured_rate(lib):
    pid = make_pid(kd=0.002)
    # Rolling right at 50 deg/s with no error yet: push back against the motion.
    assert lib.Pid_Update(ctypes.byref(pid), 0.0, 0.0, 50.0, 0.01) == pytest.approx(-0.1)


def test_pid_derivative_ignores_setpoint_steps(lib):
    pid = make_pid(kd=1.0)
    assert lib.Pid_Update(ctypes.byref(pid), 30.0, 0.0, 0.0, 0.01) == 0.0


def test_pid_integral_accumulates_and_is_clamped(lib):
    pid = make_pid(ki=1.0, i_limit=0.2)
    lib.Pid_Update(ctypes.byref(pid), 1.0, 0.0, 0.0, 0.05)
    assert pid.integral == pytest.approx(0.05)
    for _ in range(100):
        lib.Pid_Update(ctypes.byref(pid), 1.0, 0.0, 0.0, 0.05)
    assert pid.integral == pytest.approx(0.2)
    lib.Pid_Reset(ctypes.byref(pid))
    assert pid.integral == 0.0


def test_pid_output_is_clamped(lib):
    pid = make_pid(kp=10.0, out_limit=0.3)
    assert lib.Pid_Update(ctypes.byref(pid), 0.0, 90.0, 0.0, 0.01) == pytest.approx(-0.3)


# -- mixer.c -----------------------------------------------------------------

def mix(lib, throttle=0.5, roll=0.0, pitch=0.0, yaw=0.0):
    out = (ctypes.c_float * 4)()
    lib.Mixer_QuadX(throttle, roll, pitch, yaw, ctypes.byref(out))
    return list(out)  # MOTOR_1 FL, MOTOR_2 FR, MOTOR_3 RR, MOTOR_4 RL


def test_mixer_positive_roll_raises_the_left_motors(lib):
    fl, fr, rr, rl = mix(lib, roll=0.1)
    assert fl > 0.5 and rl > 0.5 and fr < 0.5 and rr < 0.5


def test_mixer_positive_pitch_raises_the_rear_motors(lib):
    fl, fr, rr, rl = mix(lib, pitch=0.1)
    assert rr > 0.5 and rl > 0.5 and fl < 0.5 and fr < 0.5


def test_mixer_positive_yaw_raises_the_cw_motors(lib):
    fl, fr, rr, rl = mix(lib, yaw=0.1)
    assert fl > 0.5 and rr > 0.5 and fr < 0.5 and rl < 0.5


def test_mixer_corrections_cancel_in_total_thrust(lib):
    assert sum(mix(lib, roll=0.1, pitch=-0.05, yaw=0.07)) == pytest.approx(2.0, abs=1e-6)


def test_mixer_clamps_to_0_1(lib):
    out = mix(lib, throttle=0.95, roll=0.2)
    assert max(out) == 1.0 and min(out) >= 0.0
    assert min(mix(lib, throttle=0.0, roll=0.3)) == 0.0
