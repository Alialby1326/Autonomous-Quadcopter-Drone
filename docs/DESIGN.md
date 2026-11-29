# System design

Solid boxes and arrows are implemented; dashed ones are planned or reserved.
See the [README](../README.md#architecture) for the reasoning behind the split
between the STM32 and the Raspberry Pi. There is no CubeMX: each firmware module
sets up its own peripheral, pins, DMA and interrupts, as labelled on its box.

```mermaid
flowchart TB

%% Layout (TB): top row = Planned on the Pi | Operator
%%              middle  = Firmware | Host       (node_spacer sits between them)
%%              bottom  = Board Hardware | USART1 link
%% Mermaid's default (dagre) layout stacks two subgraphs vertically whenever an
%% edge joins them directly. node_spacer is an invisible node outside both boxes
%% whose layout links into each keep Firmware and Host side by side.
%% "~~~" links are invisible and exist only to place things. Several of them make
%% dagre draw an arrow upward (e.g. sensors below the scheduler, USART1 below the
%% host). That depends on declaration order: Operator must be the first node, and
%% each node's layout links must come before its real edges. Re-render after edits.

node_operator(("Operator"))

%% ───────────────────────── Planned on the Pi ─────────────────────────
subgraph group_planned["Planned on the Pi"]
  direction TB
  node_nav_cv["Navigation / CV"]
  node_setpoints["Setpoint uplink"]
end

%% ───────────────────────── STM32 firmware ─────────────────────────
subgraph group_fw["STM32F401 Firmware · 84 MHz · the only flight-critical path"]
  direction TB

  subgraph group_loop["100 Hz control loop · main.c"]
    direction TB
    node_flight_loop["Scheduler<br/>signed-diff timing, overrun flag"]
    node_est_c["Attitude estimator (C ports of all host estimators) [attitude.c]"]
    node_pid["PID<br/>quad-X mixer<br/>[pid.c, mixer.c]"]
  end

  node_timebase["µs Timebase · TIM5 1 MHz<br/>[timebase.c]"]
  node_imu_driver["IMU driver<br/>gyro cal · mag axis remap<br/>[imu.c]"]
  node_spi["SPI2 ·<br/> 5.25 MHz data reads<br/>[imu.c]"]
  node_motors["Motors · TIM3 · 4 ch PWM @ 400 Hz<br/>ESC 1000–2000 µs, or LED 0–100% duty [motors.c]"]
  node_telemetry["Telemetry ring buffer [telemetry.c]"]
  node_uart["USART1 TX DMA2 Stream 7<br/> 460800 baud [telemetry.c]"]
end

%% ───────────────────────── Host tooling ─────────────────────────
subgraph group_host["Host / Raspberry Pi · rpi_scripts/ (outside the flight loop)"]
  direction TB

  node_codec["Wire format<br/>parse_line · format_line · ImuSample<br/>drops malformed / torn lines<br/>[telemetry.py]"]
  node_recorder["Log recorder<br/>--monitor [MS]: print only, no file<br/>[record_log.py]"]
  node_logfile[("data/telemetry/ · data/timing/<br/>wire format, verbatim<br/>[droneviz/paths.py]")]

  subgraph group_sources["Sample sources → Iterator[ImuSample] · droneviz/sources.py"]
    direction TB
    node_src_serial["iter_serial"]
    node_src_log["iter_log"]
  end

  node_visualizer["Attitude comparison<br/>3D model · roll/pitch · |a|/g<br/>[visualize_attitude.py + attitude.py]"]
end

%% ───────────────────────── Board hardware ─────────────────────────
subgraph group_hw["Board Hardware"]
  direction TB
  node_mpu[("MPU9250<br/>accel + gyro<br/>+ AK8963 mag, polled by<br/>its internal I²C master")]
  node_leds["LEDs<br/>(stand-in for motors)"]
  node_escs["ESCs + Motors<br/>(not yet wired)"]
  node_stlink["ST-Link V2<br/>SWD"]
end

node_spacer[" "]
node_flash["Flash<br/>cmake --target flash"]

%% ───────────────────────── The seam ─────────────────────────
node_link{{"USART1 → CP210x USB-UART · 460800 baud<br/>I,t_us,roll,pitch,yaw,u_roll,u_pitch,u_yaw,<br/>ax,ay,az,gx,gy,gz,mx,my,mz,flags,exec_us<br/>deg · torque cmd · m/s² · deg/s · µT<br/>WSL: usbipd attach (can drop bytes)"}}

%% ─── Layout-only (invisible) links ───
node_recorder ~~~ node_src_serial
node_visualizer ~~~ node_link
node_flight_loop ~~~ node_timebase
node_flight_loop ~~~ node_imu_driver
node_imu_driver ~~~ node_spi
node_setpoints ~~~ node_spacer

%% ─── Operator and planned control ───
node_operator -.->|"commands"| node_setpoints
node_operator -->|"runs"| node_recorder
node_operator -->|"visualize attitude"| node_visualizer
node_operator -->|"runs"| node_flash
node_nav_cv -.-> node_setpoints
node_setpoints -.->|"USART1 RX (no uplink yet)"| node_flight_loop

%% ─── Spacer: holds Firmware and Host side by side (invisible) ───
node_spacer ~~~ node_codec
node_spacer ~~~ node_telemetry
node_spacer ~~~ node_est_c

%% ─── Flashing (Windows owns the ST-Link; no usbipd) ───
node_flash -->|"USB"| node_stlink
node_stlink -->|"SWD: .elf image"| group_fw

%% ─── Firmware data path ───
node_spi <-->|"one 22-byte burst:<br/>accel · temp · gyro · EXT_SENS mag"| node_mpu
node_spi --> node_imu_driver
node_imu_driver -->|"IMU_ReadAll → MPU9250_Data"| node_flight_loop
node_timebase -->|"Timebase_Micros() → t_us"| node_flight_loop
node_flight_loop -->|"Telemetry_SendImu (memcpy)"| node_telemetry
node_telemetry -->|"Telemetry_Service drains"| node_uart
node_uart --> node_link
node_flight_loop -->|"Motors_Init at boot<br/>(LED scaling while BENCH_LED_OUTPUT)"| node_motors
node_motors -->|"LED scaling: dark at 0"| node_leds

%% ─── Closed loop (bench: no arming yet, BENCH_LED_OUTPUT) ───
node_flight_loop -->|"accel · mag"| node_est_c
node_est_c -->|"roll / pitch (deg)"| node_pid
node_flight_loop -->|"gyro: D term, yaw rate"| node_pid
node_pid -->|"Motors_SetThrottle<br/>at bench throttle"| node_motors
node_motors -.->|"signal, once armed"| node_escs

%% ─── Host data path ───
node_link -->|"serial"| node_recorder
node_link -->|"serial"| node_src_serial
node_recorder --> node_logfile
node_logfile --> node_src_log
node_src_serial & node_src_log --> node_visualizer
node_codec -.->|"parse_line"| node_recorder
node_codec -.->|"parse_line"| node_src_serial

%% ─── Styling ───
classDef toneNeutral fill:#f8fafc,stroke:#334155,stroke-width:1.5px,color:#0f172a
classDef toneBlue fill:#dbeafe,stroke:#2563eb,stroke-width:1.5px,color:#172554
classDef toneAmber fill:#fef3c7,stroke:#d97706,stroke-width:1.5px,color:#78350f
classDef toneMint fill:#dcfce7,stroke:#16a34a,stroke-width:1.5px,color:#14532d
classDef toneRose fill:#ffe4e6,stroke:#e11d48,stroke-width:1.5px,color:#881337
classDef toneIndigo fill:#e0e7ff,stroke:#4f46e5,stroke-width:1.5px,color:#312e81
classDef planned fill:#f8fafc,stroke:#64748b,stroke-width:1.5px,stroke-dasharray:5 4,color:#475569

class node_flight_loop,node_est_c,node_pid,node_timebase,node_imu_driver,node_spi,node_motors,node_telemetry,node_uart toneBlue
class node_recorder,node_logfile,node_src_serial,node_src_log,node_codec,node_visualizer,node_flash toneAmber
class node_link toneRose
class node_mpu,node_leds,node_stlink,node_operator toneIndigo
class node_escs,node_nav_cv,node_setpoints planned
classDef spacer fill:none,stroke:none,color:transparent
class node_spacer spacer
```
