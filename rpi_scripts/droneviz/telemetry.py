"""Wire format for IMU samples.

The STM32 emits one line per sample over UART:

    I,<t_us>,<roll>,<pitch>,<yaw>,<u_roll>,<u_pitch>,<u_yaw>,
      <ax>,<ay>,<az>,<gx>,<gy>,<gz>,<mx>,<my>,<mz>,<flags>,<exec_us>

(one line on the wire). roll/pitch/yaw are the firmware's own attitude
estimate in degrees and u_* its PID outputs (torque commands into the mixer,
0 while the controller is idled); they arrive as `ImuSample.control`.

`exec_us` is how long the firmware's previous loop iteration was busy, in
microseconds: the loop's CPU budget, to compare against its period.

Older logs still parse: 13 fields (no control block, control None) and 12
fields (no exec_us either, exec_us None).

Units are the sensor's natural ones, already scaled on the MCU:

    accel  m/s^2      body frame
    gyro   deg/s      body frame
    mag    uT         body frame, already remapped out of the AK8963's own frame

`t_us` is microseconds since MCU boot, from the free-running TIM5 counter --
not a wall clock. It is what makes honest log replay possible: the recorded
timing is the *device's*, not the host's guess at it.

The body frame is X forward, Y left, Z up. At rest and level the accelerometer
reads roughly (0, 0, +9.81) -- it measures specific force, so the axis pointing
up reads +g.

Keep FLAG_* in sync with Core/Inc/imu.h.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

# Telemetry health flags. Mirror of the TLM_FLAG_* defines in Core/Inc/imu.h.
FLAG_IMU_ERROR = 1 << 0  # accel/gyro SPI transfer failed; values are stale
FLAG_MAG_STALE = 1 << 1  # no new magnetometer sample this cycle (mag runs slower)
FLAG_MAG_OVERFLOW = 1 << 2  # AK8963 HOFL set; field saturated, sample discarded
FLAG_LOOP_OVERRUN = 1 << 3  # the control loop missed its deadline
FLAG_UNCALIBRATED = 1 << 4  # gyro bias calibration has not completed

FLAG_NAMES = {
    FLAG_IMU_ERROR: "IMU_ERROR",
    FLAG_MAG_STALE: "MAG_STALE",
    FLAG_MAG_OVERFLOW: "MAG_OVERFLOW",
    FLAG_LOOP_OVERRUN: "LOOP_OVERRUN",
    FLAG_UNCALIBRATED: "UNCALIBRATED",
}

FRAME_PREFIX = "I"
CONTROL_FIELDS = 6  # roll, pitch, yaw, u_roll, u_pitch, u_yaw
FRAME_FIELDS = 19  # prefix + timestamp + control + 9 axes + flags + exec_us
EXEC_FRAME_FIELDS = 13  # recorded before the control block was added
LEGACY_FRAME_FIELDS = 12  # recorded before exec_us was added


def describe_flags(flags: int) -> str:
    """Render a flags word as a readable string, for logs and the HUD."""
    if not flags:
        return "ok"
    names = [name for bit, name in FLAG_NAMES.items() if flags & bit]
    known = 0
    for bit in FLAG_NAMES:
        known |= bit
    unknown = flags & ~known
    if unknown:
        names.append(f"UNKNOWN(0x{unknown:x})")
    return "|".join(names)


@dataclass(frozen=True)
class ControlState:
    """What the firmware's control loop computed for one sample."""

    roll_deg: float
    pitch_deg: float
    yaw_deg: float  # 0 while the magnetometer has no reading
    u_roll: float  # PID outputs: torque commands into the mixer
    u_pitch: float
    u_yaw: float


@dataclass(frozen=True)
class ImuSample:
    """One synchronized 9-axis reading."""

    t: float  # seconds since device boot
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float
    mx: float
    my: float
    mz: float
    flags: int = 0
    exec_us: Optional[int] = None  # previous loop iteration's busy time; None in old logs
    control: Optional[ControlState] = None  # firmware attitude + PID; None in old logs

    @property
    def accel(self) -> np.ndarray:
        """Specific force, m/s^2."""
        return np.array([self.ax, self.ay, self.az], dtype=float)

    @property
    def gyro_dps(self) -> np.ndarray:
        """Angular rate as it arrives on the wire, deg/s."""
        return np.array([self.gx, self.gy, self.gz], dtype=float)

    @property
    def mag(self) -> np.ndarray:
        """Magnetic field, uT, body frame."""
        return np.array([self.mx, self.my, self.mz], dtype=float)

    @property
    def mag_valid(self) -> bool:
        """False when the magnetometer had nothing new or useful to say."""
        return not (self.flags & (FLAG_MAG_STALE | FLAG_MAG_OVERFLOW))


def format_line(sample: ImuSample) -> str:
    """Render a sample in the MCU's wire format.

    Used by record_log.py and by the tests; keeps one definition of the format
    rather than letting the writer and the parser drift apart.
    """
    c = sample.control
    control = "" if c is None else (
        f"{c.roll_deg:.2f},{c.pitch_deg:.2f},{c.yaw_deg:.2f},"
        f"{c.u_roll:.4f},{c.u_pitch:.4f},{c.u_yaw:.4f},"
    )
    if c is not None and sample.exec_us is None:
        raise ValueError("the wire format has no frame with control but without exec_us")
    return (
        f"{FRAME_PREFIX},{int(round(sample.t * 1e6))},{control}"
        f"{sample.ax:.4f},{sample.ay:.4f},{sample.az:.4f},"
        f"{sample.gx:.4f},{sample.gy:.4f},{sample.gz:.4f},"
        f"{sample.mx:.3f},{sample.my:.3f},{sample.mz:.3f},"
        f"{sample.flags}"
        + ("" if sample.exec_us is None else f",{sample.exec_us}")
    )


def parse_line(line: str) -> Optional[ImuSample]:
    """Parse one wire-format line, or return None if it isn't one.

    Returns None rather than raising: a serial link picks up partial lines on
    connect and garbage on a baud mismatch, and neither should stop the stream.
    Anything that isn't a well-formed frame is simply not a frame.
    """
    line = line.strip()
    if not line.startswith(FRAME_PREFIX + ","):
        return None

    parts = line.split(",")
    if len(parts) not in (FRAME_FIELDS, EXEC_FRAME_FIELDS, LEGACY_FRAME_FIELDS):
        return None

    try:
        t_us = int(parts[1])
        control = None
        if len(parts) == FRAME_FIELDS:
            control = ControlState(*(float(p) for p in parts[2:2 + CONTROL_FIELDS]))
            parts = parts[:2] + parts[2 + CONTROL_FIELDS:]  # now shaped like the 13-field frame
        values = [float(p) for p in parts[2:11]]
        flags = int(parts[11])
        exec_us = int(parts[12]) if len(parts) == EXEC_FRAME_FIELDS else None
    except ValueError:
        return None
    if not 0 <= t_us <= 0xFFFFFFFF:
        return None  # TIM5 is 32-bit; anything else was corrupted on the wire
    if exec_us is not None and not 0 <= exec_us <= 0xFFFFFFFF:
        return None

    return ImuSample(t_us / 1e6, *values, flags=flags, exec_us=exec_us, control=control)

