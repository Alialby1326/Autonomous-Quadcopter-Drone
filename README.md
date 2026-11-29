# Autonomous-Quadcopter-Drone

### (in progress)
### Currently learning throughout EE curriculum and trying to apply knowledge to the project along the way.
The goal is to build an autonomous quadcopter drone fusing multiple sensors and implementing computer vision for autonomy in the future.
Custom Quadcopter Drone Project:
- STM32F401CC "Blackpill" as the microcontroller
- Raspberry Pi to handle commands from Bluetooth (controller tbd), high-level navigation, and computer vision in the future.
- Custom PCB to be made to integrate sensors and distribute power
  #### Sensors: IMU: MPU9250, Barometer: BMP280, GPS: GT-U7

## Architecture

The attitude estimator and the PID loop run **on the STM32**, as one deterministic
loop: read IMU → estimate attitude → PID → motor PWM. The Raspberry Pi sits
outside that loop and sends setpoints, logs telemetry, and will eventually run
navigation and computer vision.

```
STM32                                    Raspberry Pi / laptop 
  IMU -> attitude -> PID -> PWM  --->    logging, visualization, tuning
         ^                               nav / CV (future)
         |  setpoints
```

The full component diagram — peripherals, the telemetry link, host tooling, and
what is still planned — is in [docs/DESIGN.md](docs/DESIGN.md).

## Building the firmware

command-line build:

```sh
sudo apt install gcc-arm-none-eabi cmake make
cmake -B build -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-toolchain.cmake
cmake --build build
```

### Flashing

```sh
cmake --build build --target flash
```

Rebuilds if anything changed, then writes `build/drone_code.elf` over SWD with an
ST-Link, verifies it, and resets the board. Wire the ST-Link to the Blackpill's
4-pin debug header: SWDIO → DIO (PA13), SWCLK → CLK (PA14), GND → GND.

The Blackpill can be flashed over its own USB-C port using the
STM32's built-in DFU bootloader. Hold BOOT0, tap NRST, release BOOT0, then:

```sh
cmake -B build -DFLASH_PORT=usb1
cmake --build build --target flash
```

The flash target uses STM32CubeProgrammer's command-line tool. It finds it
automatically, from a standalone CubeProgrammer install or the copy bundled with
STM32CubeIDE, and the configure step prints which one it picked. To use another,
configure with `-DSTM32_PROGRAMMER_CLI=/path/to/STM32_Programmer_CLI`. Under WSL it
runs the Windows `.exe`, so the ST-Link stays on Windows and needs no USB
passthrough.

## Telemetry

The firmware emits one line per sample on USART1 at **460800 baud**:

```
I,<t_us>,<roll>,<pitch>,<yaw>,<u_roll>,<u_pitch>,<u_yaw>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<mx>,<my>,<mz>,<flags>,<exec_us>
```

`roll`/`pitch`/`yaw` are the on-board attitude estimate in degrees and `u_roll`/`u_pitch`/`u_yaw`
the PID outputs fed to the mixer (0 while the controller is idled). Older 13- and 12-field logs
still replay. The sensor units are m/s², deg/s and µT; `t_us` is microseconds from the free-running TIM5
counter. `flags` reports health — IMU bus (SPI) failure, stale or saturated magnetometer,
loop overrun, uncalibrated gyro — so a frozen sensor is visible in the stream
instead of looking like steady level flight. `exec_us` is how long the previous
loop iteration was busy, in microseconds; compare it with the loop period (10 ms
at 100 Hz) to see how much headroom is left. `record_log.py` prints its mean,
p99 and max when it stops. Older 12-field recordings still parse.

Writes go into a ring buffer drained by DMA, so the control loop never blocks on
the UART and every sample is transmitted rather than every tenth.

## Host tools (`rpi_scripts/`)

```sh
cd rpi_scripts
pip install -r requirements.txt
```

```sh
# record the board, then watch it live or replay the capture
python record_log.py --port /dev/ttyUSB0 --output flight.log      # -> data/telemetry/flight.log
python record_log.py --port /dev/ttyUSB0 --timing --seconds 10    # -> data/timing/capture_<time>.log
python record_log.py --port /dev/ttyUSB0 --monitor     # just watch: every line, incl. "#" status messages
python record_log.py --port /dev/ttyUSB0 --monitor 250 # same, at most one sample line per 250 ms
python visualize_attitude.py --port /dev/ttyUSB0
python visualize_attitude.py --log flight.log --loop   # a bare name is looked up in data/

python -m pytest tests/
```

The visualizer runs every attitude estimator in `droneviz/attitude.py` on the
same samples and draws them side by side: a 3D quadcopter, roll and pitch over
time, and |a|/g to show when the accelerometer is seeing more than gravity.
It is a host-side bench for comparing estimator math, not the flight estimator.

Recordings live in `data/` at the repo root, whatever directory the tools are run from:

- `data/telemetry/` — IMU captures; `record_log.py` saves here by default
- `data/timing/` — loop-timing runs, saved with `record_log.py --timing`

`--output` takes a bare file name (saved into that folder) or a path with a
directory (used as given); without it the name is timestamped, so captures are
never overwritten. `visualize_attitude.py --log` accepts a bare name and looks
in `data/telemetry/`, then `data/timing/`.

- `droneviz/telemetry.py` — wire format and `ImuSample`
- `droneviz/sources.py` — serial / log, one sample stream
- `droneviz/paths.py` — where recordings are saved and found
- `droneviz/attitude.py` — attitude estimators under comparison
- `tests/test_attitude.py` — pins every estimator's roll/pitch sign convention
- `tests/test_wire_contract.py` — fails if the C and Python copies of the
  wire format drift apart
- `tests/test_firmware_math.py` — compiles the firmware's estimators, PID and
  mixer (`attitude.c`, `pid.c`, `mixer.c`) on the host, runs every C estimator
  sample for sample against its Python twin, and checks the frame's sign
  conventions

## Frames

Sensor frame is the MPU9250's own: X forward, Y left, Z up. Level and at rest,
the accelerometer reads ≈ (0, 0, +9.81). The AK8963 magnetometer's die is bonded
in rotated relative to the accel/gyro, so the driver remaps it
(`mag X → accel Y`, `mag Y → accel X`, `mag Z → −accel Z`) — everything
downstream sees one consistent frame.

## Roadmap

### Phase 1: Control and Firmware testing
The STM32 Blackpill is being used to run control logic for the IMU. Once this is tested, the PID controller should be written, and the Raspberry Pi must be ready to handle commands and communicate them to the STM32 via UART.

- [x] configure timers, clock, and test PWM (hardware testing)
- [ ] Port IMU (MPU9250) sensor from i2c to SPI and retest
- [ ] Implement Barometer (bmp280) with i2c, incorporate into telemetry
- [ ] Implement GPS (GT-U7) with uart, incorporate into telemetry
- [x] Gyro bias calibration at boot
- [x] Non-blocking DMA telemetry, one line per sample, microsecond timestamps
- [x] Python scripts to record and plot the raw IMU stream
- [ ] Hard-iron / soft-iron magnetometer calibration (redo after the PCB exists)
- [x] Confirm the IMU stream on hardware with `record_log.py` 
- [ ] Write PID controller on STM32
- [ ] Attitude estimation on the STM32 w/ configurable estimators
- [x] Four synchronized ESC-PWM channels on TIM3 (PA6/PA7/PB0/PB1), LEDs standing in for motors
- [ ] Create quadcopter dynamics model for PID testing, ground-truth simulation against attitude filters, and future companion computer implementation.

Goal for phase 1:
- [ ] Stable telemetry, PID initial testing, and implemented host tooling for visualizing attitude filters, paving the way for future design on the Raspberry Pi companion computer.

### Phase 2: Initial hardware build 
Initial build without the companion computer, basic flight with onboard attitude estimation on the STM32.



