# Autonomous Drop Session - 2026-07-22

This note records today's simulator / flight-controller alignment work so the next session can resume without rediscovery.

## User Direction

- Pause autonomous leveling/control algorithm tuning.
- Autonomous mode should stay minimal:
  - auto unlock / auto arm / prevent re-lock only
  - keep normal Betaflight flight-control behavior where it can satisfy the need
  - only add autonomous-specific control logic when official behavior is proven insufficient
- First make Betaflight SITL and Gazebo agree on:
  - motor order and physical direction
  - static roll / pitch / yaw
  - dynamic roll / pitch / yaw / gyro
  - closed-loop latency

## Code Changes In Progress

Artifact archive:

```text
/home/y/betaflight-y/session_artifacts_2026-07-22/
```

This directory contains copied CSV/log/SDF test artifacts plus:

```text
betaflight-y.diff
aeroloop_gazebo.diff
```

### Betaflight repo

Repo: `/home/y/betaflight-y`

Modified files:

- `src/platform/SIMULATOR/sitl.c`
  - Gazebo accel X sign fixed:
    - `x = +pkt->imu_linear_acceleration_xyz[0] * ACC_SCALE`
    - `y = -pkt->imu_linear_acceleration_xyz[1] * ACC_SCALE`
    - `z = -pkt->imu_linear_acceleration_xyz[2] * ACC_SCALE`
  - Gazebo bridge virtual mag reworked to use Betaflight rMat / Euler convention.
  - Added default-off latency logs:
    - enable with `SITL_LATENCY_LOG=1`
    - emits `SITL_FDM_RECV`
    - emits `SITL_MOTOR_SEND`
    - uses absolute `CLOCK_MONOTONIC` microseconds, not SITL-relative `micros64_real()`.
- `src/test/sitl/drop_auto_arm_read_msp_attitude.py`
  - New helper, reads MSP attitude.
  - With `--raw-imu`, also reads MSP raw IMU.
- Existing dirty autonomous-mode files remain from prior work:
  - `src/main/fc/core.c`
  - `src/main/flight/autonomous_mode.c`
  - `src/main/flight/autonomous_mode.h`
  - `src/main/flight/mixer.c`
  - `src/main/flight/pid.c`

Current Betaflight diff stat:

```text
src/main/fc/core.c                |   2 +-
src/main/flight/autonomous_mode.c | 105 ++++++++++++++++++++++++++++++++++---
src/main/flight/autonomous_mode.h |   3 ++
src/main/flight/mixer.c           |   5 ++
src/main/flight/pid.c             |   6 +++
src/platform/SIMULATOR/sitl.c     | 106 +++++++++++++++++++++++++++++++++++---
6 files changed, 211 insertions(+), 16 deletions(-)
```

### Gazebo repo

Repo: `/home/y/aeroloop_gazebo`

Modified files:

- `plugins/BetaflightPlugin.cc`
  - Keeps motor receive polling short instead of 1s blocking after online.
  - Sends state every sim step even while optional hold is active.
  - Added optional simulator-side hold support.
  - Enables link velocity / acceleration checks.
  - Added default-off latency logs:
    - enable with `BF_LATENCY_LOG=1`
    - emits `GZ_FDM_SEND`
    - emits `GZ_MOTOR_RECV`
    - uses absolute `CLOCK_MONOTONIC` microseconds.
- `models/betaloop_iris_with_standoffs/model.sdf`
  - Current rotor mapping / model dynamics are under suspicion. Do not assume this file is correct.

Current Gazebo diff stat:

```text
models/betaloop_iris_with_standoffs/model.sdf |  40 ++---
plugins/BetaflightPlugin.cc                   | 205 ++++++++++++++++++++------
2 files changed, 176 insertions(+), 69 deletions(-)
```

## Validated So Far

### Static attitude mapping

After accel X fix:

```text
Gazebo roll +10  -> MSP roll  +9.9
Gazebo pitch +10 -> MSP pitch +9.9
Gazebo pitch -10 -> MSP pitch -9.9
```

Raw IMU examples:

```text
level:    acc=(0,0,255)
roll+10:  acc=(0,44,252)
pitch+10: acc=(-44,0,252)
pitch-10: acc=(44,0,252)
```

### Static yaw mapping

With virtual mag and `trust_mag = ON`:

```text
yaw0   truth 0   -> MSP 2
yaw45  truth 45  -> MSP 47
yaw90  truth 90  -> MSP 92
yaw180 truth 180 -> MSP 182
```

The approximately 2 degree offset is expected from synthetic magnetic declination.

Tilted yaw static checks were also good:

```text
roll10_y45:   truth r=10 y=45  -> MSP r=9.9 y=46
pitch10_y45:  truth p=10 y=45  -> MSP p=9.9 y=46
roll10_y180:  truth r=10 y=180 -> MSP r=9.9 y=182
pitch10_y180: truth p=10 y=180 -> MSP p=9.9 y=182
```

### Static pitch +5, yaw 90 check

Short non-release static retest:

```text
Gazebo truth: z=10.00 roll=0.00 pitch=5.00 yaw=90.00 tilt=5.00
MSP:          roll=0.00 pitch=4.90 yaw=91.00
RAW_IMU:      acc=(-22,0,254), gyro=(0,0,0), mag=(238,2047,-3540)
```

Conclusion: the static attitude / sensor mapping is not the cause of the pitch5 release failure.

### Motor order / physical response

Earlier motor direction/order validation:

```text
BF[0] REAR_R  -> roll - / pitch +
BF[1] FRONT_R -> roll - / pitch -
BF[2] REAR_L  -> roll + / pitch +
BF[3] FRONT_L -> roll + / pitch -
```

Current SDF intended mapping:

```text
BF[0] -> rotor_3 rear-right
BF[1] -> rotor_0 front-right
BF[2] -> rotor_1 rear-left
BF[3] -> rotor_2 front-left
```

Do not treat this as fully proven for closed-loop dynamics. It is now suspected that rotor direction / LiftDrag / yaw torque may still be inconsistent.

## Latency Measurement

Added default-off latency probes and measured with nonzero motor output after release.

Log files:

```text
/tmp/latency_gz.log
/tmp/latency_sitl.log
/tmp/latency_release.log
```

Measured active-output closed-loop path:

```text
ACTIVE sensor Gazebo send -> SITL recv:
median 0.071 ms, p90 0.146 ms, p99 0.354 ms

ACTIVE SITL recv -> SITL motor send:
median 0.566 ms, p90 0.869 ms, p99 1.020 ms

ACTIVE SITL motor send -> Gazebo recv:
median 3.330 ms, p90 3.749 ms, p99 3.908 ms

ACTIVE total Gazebo FDM send -> Gazebo motor recv:
median 3.982 ms, p90 3.989 ms, p99 4.006 ms
```

One outlier around 59 ms matched a Gazebo / host scheduling stall. Normal closed-loop delay is about one 4 ms Gazebo physics step. Fixed feedback latency is not the primary suspect.

## Release Tests Today

### 10m level static release

Files:

```text
/tmp/drop_10m_level.sdf
/tmp/drop_10m_truth.csv
/tmp/drop_10m_msp.csv
/tmp/drop_10m_sitl.log
/tmp/drop_10m_gz.log
/tmp/drop_10m_release.log
```

Result:

```text
Release trigger: t=10.653s, z=9.979m
After 8s: z 9.979m -> 9.735m
Drop: about 0.265m
Gazebo roll/pitch/yaw stayed essentially level: roll 0, pitch 0, yaw 90
MSP roll/pitch/yaw stayed: 0, 0, 92
Motors active, mostly equal
```

Conclusion: level release looks stable, but this hides axis / yaw torque problems because motor outputs are nearly equal.

### 10m pitch +5 static release with GUI

Files:

```text
/tmp/drop_10m_pitch5_gui.sdf
/tmp/drop_10m_pitch5_gui_gz.log
/tmp/drop_10m_pitch5_gui_sitl.log
/tmp/drop_10m_pitch5_gui_release.log
/tmp/drop_10m_pitch5_current_truth.csv
/tmp/drop_10m_pitch5_current_msp.csv
```

Observed by user in Gazebo GUI:

```text
On release, yaw kept spinning, aircraft rose, then crashed.
Flight controller did not stabilize it.
```

SITL motor logs confirm instability / saturation:

```text
Initial release response around fdm_ts=36.752:
m0=0.081 m1=0.708 m2=0.081 m3=0.708

Later saturated state:
m0=1.000 m1=1.000 m2=0.055 m3=0.055
```

Current-state snapshot after failure was inconsistent because the model was effectively back/static on the support pose:

```text
Gazebo truth: roll=0, pitch=5, yaw=90, z=10
MSP:          roll=180, pitch=0, yaw=51
RAW_IMU:      acc=(0,0,-256)
```

This snapshot should not be used as a static mapping failure. The separate clean static retest proved static mapping is OK.

Conclusion: pitch5 release exposes dynamic closed-loop / actuator model mismatch. It is not just a PID tuning issue.

### Direct motor test

Generated world:

```text
/tmp/direct_pitch5_nosupport.sdf
```

Command:

```text
python3 /home/y/betaflight-y/src/test/sitl/drop_auto_arm_send_motor_packet.py \
  --motors 0.08 0.70 0.08 0.70 --rate-hz 250 --duration 3.0
```

Files:

```text
/tmp/direct_pitch_front_high_truth.csv
/tmp/direct_pitch_front_high_motor.log
/tmp/direct_pitch5_gz.log
```

Result:

```text
t=0.00 z=0.17 r=0.1 p=-0.1 y=88.6 tilt=0.1
t=0.50 z=0.20 r=0.1 p=-7.8 y=88.6 tilt=7.8
t=1.00 z=0.28 r=0.1 p=-41.1 y=88.5 tilt=41.1
t=1.50 z=0.23 r=179.7 p=-70.1 y=-91.1 tilt=109.9
t=2.00 z=0.03 r=179.9 p=0.6 y=-91.3 tilt=179.3
```

Interpretation:

- Direct motor command can flip the aircraft and yaw representation jumps near inversion.
- The test was not ideal because the model started too low / without support and hit the ground quickly.
- Still useful: dynamic response can go unstable independent of Betaflight control logic.

## Main Unresolved Problem

Pitch +5 release fails dynamically even though static attitude mapping is correct.

Most likely suspects:

1. Gazebo rotor / LiftDrag configuration is not dynamically consistent with Betaflight motor order and spin directions.
2. Propeller `turningDirection` / joint velocity sign / LiftDrag `forward` vectors may make pitch correction create yaw torque or inverted thrust/torque.
3. Betaflight mixer may be correct in static motor-order tests but not matched to the actual dynamic actuator model.
4. The aircraft model may still be too aggressive / unrealistic, causing fast saturation that hides sign errors.

Do not resume autonomous attitude-control tuning until these are resolved.

## Recommended Next Session Plan

1. Start with no Betaflight controller.
2. Use direct motor packet tests at a safe height with support/hold removed cleanly.
3. Test four motor primitives and verify truth response:

```text
front high / rear low  -> pitch only, no yaw
rear high / front low  -> pitch only opposite, no yaw
left high / right low  -> roll only, no yaw
right high / left low  -> roll only opposite, no yaw
CW pair high / CCW pair low -> yaw only
CCW pair high / CW pair low -> yaw only opposite
```

4. If direct motor dynamics are wrong, fix Gazebo `model.sdf` / `BetaflightPlugin.cc` before touching flight control.
5. After direct motor dynamics are correct, repeat:

```text
10m level release
10m pitch +5 release
10m roll +5 release
10m yaw/tilted combinations
```

6. Only after that revisit autonomous-mode control behavior.

## Useful Commands

Build Betaflight SITL:

```bash
make -C /home/y/betaflight-y TARGET=SITL
```

Build Gazebo plugin:

```bash
cmake --build /home/y/aeroloop_gazebo/plugins/build
```

Generate 10m pitch5 support world:

```bash
python3 /home/y/betaflight-y/src/test/sitl/drop_auto_arm_make_gazebo_world.py \
  --height 10 --roll-deg 0 --pitch-deg 5 --support-plane \
  --output /tmp/drop_10m_pitch5_gui.sdf
```

Run Gazebo GUI:

```bash
BF_LATENCY_LOG=1 \
GZ_SIM_RESOURCE_PATH=/home/y/aeroloop_gazebo/models \
GZ_SIM_SYSTEM_PLUGIN_PATH=/home/y/aeroloop_gazebo/plugins/build \
gz sim -r /tmp/drop_10m_pitch5_gui.sdf
```

Run Gazebo server only:

```bash
GZ_SIM_RESOURCE_PATH=/home/y/aeroloop_gazebo/models \
GZ_SIM_SYSTEM_PLUGIN_PATH=/home/y/aeroloop_gazebo/plugins/build \
gz sim -s -r /tmp/drop_10m_pitch5_gui.sdf
```

Run SITL:

```bash
SITL_LATENCY_LOG=1 /home/y/betaflight-y/obj/main/betaflight_SITL.elf
```

Release:

```bash
python3 /home/y/betaflight-y/src/test/sitl/drop_auto_arm_gazebo_release.py \
  --stable-seconds 3.0 --drop-mode-seconds 0.5 --release-delay 0.1 \
  --hold-seconds 20.0 --remove-model release_support --no-unpause
```

Record Gazebo truth:

```bash
python3 /home/y/betaflight-y/src/test/sitl/drop_auto_arm_record_gazebo_truth.py \
  --duration 10 --output /tmp/test_truth.csv
```

Record MSP attitude + raw IMU:

```bash
python3 /home/y/betaflight-y/src/test/sitl/drop_auto_arm_read_msp_attitude.py \
  --samples 100 --rate-hz 20 --raw-imu > /tmp/test_msp.csv
```

Direct motor command:

```bash
python3 /home/y/betaflight-y/src/test/sitl/drop_auto_arm_send_motor_packet.py \
  --motors 0.08 0.70 0.08 0.70 --rate-hz 250 --duration 3.0
```

## Process State At End

At the time of this note, no `gz sim` or `betaflight_SITL` process was running.
