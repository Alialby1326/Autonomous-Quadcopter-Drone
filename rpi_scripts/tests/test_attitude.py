"""Sign conventions every estimator must honour, whatever its math.

CLAUDE.md "Frames": X forward, Y left, Z up. A right bank puts gravity on
*positive* body Y; nose down puts it on *negative* body X. This has already
caused one wrong test, so it is pinned here against each registered estimator.
"""

import math

import numpy as np
import pytest

from droneviz.attitude import ESTIMATORS, Attitude, rotation_matrix
from droneviz.telemetry import ImuSample

G = 9.80665


def at_rest(roll_deg: float, pitch_deg: float) -> ImuSample:
    """What a stationary IMU reads at this attitude: world-up in body frame."""
    r = rotation_matrix(Attitude(math.radians(roll_deg), math.radians(pitch_deg)))
    ax, ay, az = G * r.T @ np.array([0.0, 0.0, 1.0])
    return ImuSample(0.0, ax, ay, az, 0, 0, 0, 0, 0, 0)


def settle(name: str, sample: ImuSample) -> Attitude:
    est = ESTIMATORS[name]()
    att = None
    for _ in range(200):  # 2 s at 100 Hz, long enough for any smoothing
        att = est.update(sample, 0.01)
    return att


@pytest.mark.parametrize("name", list(ESTIMATORS))
def test_level_is_zero(name):
    att = settle(name, at_rest(0, 0))
    assert att.roll == pytest.approx(0, abs=1e-6)
    assert att.pitch == pytest.approx(0, abs=1e-6)


@pytest.mark.parametrize("name", list(ESTIMATORS))
def test_right_bank_is_positive_roll(name):
    sample = at_rest(20, 0)
    assert sample.ay > 0  # gravity on +Y, per CLAUDE.md
    att = settle(name, sample)
    assert math.degrees(att.roll) == pytest.approx(20, abs=0.5)
    assert abs(math.degrees(att.pitch)) < 0.5


@pytest.mark.parametrize("name", list(ESTIMATORS))
def test_nose_down_is_positive_pitch(name):
    sample = at_rest(0, 20)
    assert sample.ax < 0
    att = settle(name, sample)
    assert math.degrees(att.pitch) == pytest.approx(20, abs=0.5)
    assert abs(math.degrees(att.roll)) < 0.5


# Earth's field at a mid-northern latitude: 20 uT toward north (world +X),
# 45 uT down. The large dip is what makes tilt compensation matter.
FIELD_WORLD = np.array([20.0, 0.0, -45.0])


def at_rest_facing(roll_deg: float, pitch_deg: float, yaw_deg: float) -> ImuSample:
    """Accel and mag readings of a stationary IMU at this attitude."""
    att = Attitude(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg))
    r = rotation_matrix(att)
    ax, ay, az = G * r.T @ np.array([0.0, 0.0, 1.0])
    mx, my, mz = r.T @ FIELD_WORLD
    return ImuSample(0.0, ax, ay, az, 0, 0, 0, mx, my, mz)


def test_mag_yaw_nose_left_is_positive():
    sample = at_rest_facing(0, 0, 30)
    assert sample.my < 0  # nose left of north: north is off to the right, -Y
    att = ESTIMATORS["accel + mag yaw"]().update(sample, 0.01)
    assert math.degrees(att.yaw) == pytest.approx(30, abs=0.01)


@pytest.mark.parametrize("roll, pitch, yaw", [
    (0, 0, 0), (0, 0, -60), (0, 0, 170),
    (20, 0, 45), (-30, 0, -120),   # banked
    (0, 20, 45), (0, -30, 100),    # pitched
])
def test_mag_yaw_is_tilt_compensated(roll, pitch, yaw):
    att = ESTIMATORS["accel + mag yaw"]().update(at_rest_facing(roll, pitch, yaw), 0.01)
    assert math.degrees(att.yaw) == pytest.approx(yaw, abs=0.01)


def test_mag_yaw_without_mag_data_is_none():
    att = ESTIMATORS["accel + mag yaw"]().update(at_rest(10, 5), 0.01)
    assert att.yaw is None


@pytest.mark.parametrize("name", list(ESTIMATORS))
@pytest.mark.parametrize("roll, pitch", [(30, 30), (-40, 25), (60, -20)])
def test_combined_roll_and_pitch(name, roll, pitch):
    # Single-axis tilts can't catch a formula that mixes pitch into roll.
    att = settle(name, at_rest(roll, pitch))
    assert math.degrees(att.roll) == pytest.approx(roll, abs=0.5)
    assert math.degrees(att.pitch) == pytest.approx(pitch, abs=0.5)


def test_log_replay_splices_resets_and_corrupt_stamps(tmp_path):
    """imu.log's shape: steady 10 ms, a board reset, then one garbled stamp."""
    from droneviz.sources import iter_log
    from droneviz.telemetry import format_line

    stamps = [600.00, 600.01, 600.02, 2.00, 2.01, 42478.0, 2.03, 2.04]
    log = tmp_path / "x.log"
    log.write_text("\n".join(format_line(ImuSample(t, 0, 0, G, 0, 0, 0, 0, 0, 0)) for t in stamps))

    times = [s.t for s in iter_log(str(log), realtime=False)]
    # The garbled stamp is dropped by parse_line; the reset becomes one
    # typical 10 ms step. Before, replay slept ~11.6 h at the garbled line.
    assert np.diff(times) == pytest.approx([0.01, 0.01, 0.01, 0.01, 0.02, 0.01])


# -- complementary filter ------------------------------------------------------

def _with(sample: ImuSample, **changes) -> ImuSample:
    import dataclasses
    return dataclasses.replace(sample, **changes)


def test_complementary_follows_the_gyro_while_accelerating():
    # 2 g on the accelerometer: outside the trust band, so only the gyro counts.
    from droneviz.attitude import Complementary
    est = Complementary()
    level = at_rest_facing(0, 0, 0)
    est.update(level, 0.01)
    shaking = _with(level, ax=0.0, ay=0.0, az=2 * G, gx=90.0)  # rolling right at 90 deg/s
    for _ in range(10):
        att = est.update(shaking, 0.01)
    assert math.degrees(att.roll) == pytest.approx(9.0, abs=0.01)  # 0.1 s * 90 deg/s


def test_complementary_corrects_drift_toward_the_accelerometer():
    from droneviz.attitude import Complementary
    est = Complementary(tau_s=0.5)
    est.update(at_rest_facing(0, 0, 0), 0.01)
    est.state = Attitude(math.radians(20), 0.0, 0.0)  # gyro has drifted 20 deg
    still = at_rest_facing(0, 0, 0)
    for _ in range(50):  # one time constant
        att = est.update(still, 0.01)
    assert math.degrees(att.roll) == pytest.approx(20 * math.exp(-1), abs=0.5)
    for _ in range(450):  # five time constants in total
        att = est.update(still, 0.01)
    assert abs(math.degrees(att.roll)) < 0.2


def test_complementary_smooths_accelerometer_noise():
    import random
    from droneviz.attitude import AccelTilt, Complementary
    rng = random.Random(1)
    comp, raw = Complementary(), AccelTilt()
    base = at_rest_facing(10, 0, 0)
    comp_err, raw_err = [], []
    for _ in range(500):
        noisy = _with(base, ax=base.ax + rng.gauss(0, 0.5), ay=base.ay + rng.gauss(0, 0.5))
        comp_err.append(math.degrees(comp.update(noisy, 0.01).roll) - 10)
        raw_err.append(math.degrees(raw.update(noisy, 0.01).roll) - 10)
    rms = lambda xs: math.sqrt(sum(x * x for x in xs[100:]) / len(xs[100:]))
    assert rms(comp_err) < rms(raw_err) / 5


def test_complementary_yaw_takes_the_short_way_across_180():
    from droneviz.attitude import Complementary
    est = Complementary(tau_s=0.5)
    est.update(at_rest_facing(0, 0, 179), 0.01)
    for _ in range(300):
        att = est.update(at_rest_facing(0, 0, -179), 0.01)
        assert abs(math.degrees(att.yaw)) > 170  # never swings back through 0
    assert math.degrees(att.yaw) == pytest.approx(-179, abs=0.1)
