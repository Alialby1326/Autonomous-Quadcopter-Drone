"""Compile the firmware's pure-math modules on the host and test them.

attitude.c, pid.c and mixer.c include no HAL, so the host C compiler can build
them into a shared library that ctypes loads. That lets the C estimator be
checked against its Python twin in droneviz/attitude.py, and the PID and mixer
signs be pinned, without a board. Skipped when no C compiler is installed.
"""

import ctypes
import math
import random
import shutil
import subprocess
from pathlib import Path

import pytest

from droneviz.attitude import AccelTilt_MagYaw
from droneviz.telemetry import ImuSample

REPO = Path(__file__).resolve().parents[2]
SOURCES = [REPO / "Core" / "Src" / name for name in ("attitude.c", "pid.c", "mixer.c")]
CC = shutil.which("cc") or shutil.which("gcc")

pytestmark = pytest.mark.skipif(CC is None, reason="no host C compiler")


class CAttitude(ctypes.Structure):
    _fields_ = [("roll_deg", ctypes.c_float), ("pitch_deg", ctypes.c_float),
                ("yaw_deg", ctypes.c_float), ("yaw_valid", ctypes.c_uint8)]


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
    f = ctypes.c_float
    lib.Attitude_AccelTiltMagYaw.argtypes = [f] * 6 + [ctypes.POINTER(CAttitude)]
    lib.Pid_Update.argtypes = [ctypes.POINTER(CPid), f, f, f, f]
    lib.Pid_Update.restype = f
    lib.Pid_Reset.argtypes = [ctypes.POINTER(CPid)]
    lib.Mixer_QuadX.argtypes = [f, f, f, f, ctypes.POINTER(f * 4)]
    return lib


# -- attitude.c against droneviz.attitude.AccelTilt_MagYaw ---------------------

def c_attitude(lib, s: ImuSample) -> CAttitude:
    out = CAttitude()
    lib.Attitude_AccelTiltMagYaw(s.ax, s.ay, s.az, s.mx, s.my, s.mz, ctypes.byref(out))
    return out


def test_attitude_matches_python_over_random_attitudes(lib):
    from test_attitude import at_rest_facing
    rng = random.Random(7)
    for _ in range(500):
        s = at_rest_facing(rng.uniform(-80, 80), rng.uniform(-80, 80), rng.uniform(-180, 180))
        py = AccelTilt_MagYaw().update(s, 0.01)
        c = c_attitude(lib, s)
        assert c.roll_deg == pytest.approx(math.degrees(py.roll), abs=0.01)
        assert c.pitch_deg == pytest.approx(math.degrees(py.pitch), abs=0.01)
        assert c.yaw_valid == 1
        yaw_diff = (c.yaw_deg - math.degrees(py.yaw) + 180) % 360 - 180  # +-180 are equal
        assert abs(yaw_diff) < 0.05


def test_attitude_without_mag_has_no_yaw(lib):
    c = c_attitude(lib, ImuSample(0, 0, 0, 9.81, 0, 0, 0, 0, 0, 0))
    assert c.yaw_valid == 0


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
