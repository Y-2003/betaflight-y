# Autonomous Drop Session - 2026-07-21

## User Goal

继续昨天的竞速穿越机自主投放实验：母机释放后，飞控进入自主模式，自动解锁，先快速调平，再刹停下落并进入悬停。今天重点从 1.5m 水平释放推进到 10m 水平释放和 10 度倾斜释放。

## Important Repositories

- Betaflight fork: `/home/y/betaflight-y`
- Gazebo model/plugin: `/home/y/aeroloop_gazebo`

## Baseline Commit Already Pushed

`/home/y/betaflight-y` 当前远端是用户自己的仓库：

```bash
git@github.com:Y-2003/betaflight-y.git
```

今天早些时候已推送提交：

```text
69caa0ba2 Add autonomous drop hover mode
```

该提交包含基础 autonomous drop hover mode。今天后续还有未提交实验改动。

## Main Changes Still Uncommitted

Betaflight side:

- `src/main/fc/core.c`
  - 自主模式接管时调整 ALT/POS hold 触发条件。
- `src/main/flight/autonomous_mode.c`
  - 加入 `AUTONOMOUS_MODE_LEVEL_RECOVERY`：解锁后先调平，再进入 emergency hover。
  - 当前调平阶段油门：`AUTONOMOUS_MODE_LEVEL_RECOVERY_THROTTLE 0.36f`。
  - 当前不强制 `POS_HOLD`：`autonomousModeShouldForcePositionHold()` 返回 `false`。
  - 保持 `EMERGENCY_HOVER` 接管，不再过早退出到 `HOVER_ACTIVE`。
- `src/main/flight/autonomous_mode.h`
  - 新增 `AUTONOMOUS_MODE_LEVEL_RECOVERY` 状态和 `autonomousModeShouldForcePositionHold()` 声明。
- `src/main/flight/mixer.c`
  - 自主 emergency hover 时用 `autonomousModeGetEmergencyThrottle()` 覆盖油门。

Gazebo side:

- `models/betaloop_iris_with_standoffs/model.sdf`
  - 质量/惯量/阻尼/升力系数等今天被调整过。
  - 关键修正：Betaflight QUADX 电机输出顺序必须和物理 rotor 顺序一致。
  - 当前 plugin rotor 顺序应为：
    - `BF[0] REAR_R(CW) -> rotor_3_joint`
    - `BF[1] FRONT_R(CCW) -> rotor_0_joint`
    - `BF[2] REAR_L(CCW) -> rotor_1_joint`
    - `BF[3] FRONT_L(CW) -> rotor_2_joint`
- `plugins/BetaflightPlugin.cc`
  - 加入 hold/release 支持。
  - `ReceiveMotorCommand()` 保持 1ms 非长阻塞轮询，避免 Gazebo PreUpdate 被 1s recv timeout 拉慢。
  - FDM 加速度改成 proper acceleration。
  - gyro 当前按 IMU sensor frame 发送给 SITL，匹配 `sitl_gyro.h` 的 Gazebo bridge 输入约定。

## Root Cause Found Today

10m 水平释放失败的主因不是飞控无法解锁，也不是单纯油门参数，而是 Gazebo SDF 中 Betaflight 电机输出顺序和实际 rotor 顺序不一致。

现象：

- 修正前，10m 水平释放下 pitch 会逐渐漂到 20-28 度，最终触地/倒扣。
- 修正 gyro 但未修电机顺序时，结果更差，0.7s 左右姿态已经剧烈偏离。
- 修正电机顺序后，10m 水平释放稳定，roll/pitch 基本保持 0。

## Verified Results

### 10m horizontal support release - success

CSV:

```text
/tmp/drop_level_support_10m_motor_mapping_fix.csv
```

Key samples:

```text
dt=0.00 z=9.979 vz=-0.550 roll=0.00 pitch=0.00 yaw=90.0
dt=0.50 z=9.252 vz=-0.467 roll=-0.00 pitch=0.00 yaw=90.0
dt=1.50 z=9.149 vz=0.351  roll=0.00  pitch=0.00 yaw=90.0
dt=3.00 z=9.169 vz=-0.248 roll=0.00  pitch=0.00 yaw=90.0
dt=8.00 z=9.188 vz=0.232  roll=0.00  pitch=-0.00 yaw=90.1
dt=12.00 z=9.172 vz=-0.251 roll=0.00 pitch=-0.00 yaw=90.1
```

Interpretation:

- Auto-arm succeeded on first attempt.
- Aircraft did not touch ground.
- Attitude stayed level.
- Final height after 12s was about 9.17m, around 0.8m below release height.
- This confirms the 10m horizontal baseline is now usable.

### 10m pitch 10 degree support release - still failing

Most useful latest CSV:

```text
/tmp/drop_pitch10_support_10m_low_level_throttle.csv
```

Key samples:

```text
dt=0.00 z=9.982 vz=-0.548 roll=0.00  pitch=10.00 yaw=90.0
dt=0.50 z=9.177 vz=-1.274 roll=-0.04 pitch=13.95 yaw=89.8
dt=1.00 z=8.909 vz=-0.427 roll=2.69  pitch=16.50 yaw=97.3
dt=2.00 z=8.143 vz=-1.130 roll=-17.19 pitch=-5.82 yaw=-1.4
dt=4.00 z=4.898 vz=-2.180 roll=-20.41 pitch=-21.95 yaw=49.6
dt=5.00 z=1.552 vz=-4.974 roll=-13.47 pitch=47.02 yaw=-164.9
dt=8.00 z=0.033 vz=0.001 roll=179.56 pitch=0.90 yaw=147.7
```

Interpretation:

- Auto-arm still succeeds.
- It no longer exits emergency hover early after the latest guard change.
- But pitch 10 release still develops large horizontal velocity and ultimately hits ground.
- Current problem is horizontal velocity / yaw / attitude coupling after tilted release, not the old 10m horizontal drift problem.

## Failed / Rejected Experiments Today

1. Force `POS_HOLD` during autonomous hover:

```c
bool autonomousModeShouldForcePositionHold(void)
{
    return autonomousModeShouldForceHover();
}
```

Result:

- Did not improve pitch 10 release.
- Still ran away horizontally and touched ground.
- Reverted to `return false;`.

2. Level recovery throttle at `0.52f`:

Result:

- Too aggressive for tilted release; can convert tilt into horizontal acceleration before attitude is recovered.
- Changed to `0.36f` for current working tree.

3. Let emergency hover complete immediately after velocity appears stopped:

Result:

- It could transition to `HOVER_ACTIVE` too early.
- Current tree avoids returning true from the settle-confirm block, so emergency hover remains active during recovery.

## Current Best Understanding

- 10m horizontal release is now fixed enough for baseline work.
- 10 degree pitch release still fails because the aircraft accelerates horizontally while trying to recover.
- The correct next task is not blindly increasing throttle.
- Next work should either:
  - implement a dedicated tilted-release recovery phase that limits vertical thrust until attitude is level and horizontal velocity is controlled, or
  - correctly integrate Betaflight position/velocity controller for autonomous horizontal braking, after verifying yaw/gyro/GPS frame signs.

## Useful Commands

Build Betaflight SITL:

```bash
cd /home/y/betaflight-y
make -C /home/y/betaflight-y TARGET=SITL
```

Build Gazebo plugin:

```bash
cmake --build /home/y/aeroloop_gazebo/plugins/build
```

Generate 10m horizontal support world:

```bash
cd /home/y/betaflight-y
python3 src/test/sitl/drop_auto_arm_make_gazebo_world.py \
  --height 10 \
  --support-plane \
  --output /tmp/betaloop_drop_level_support_10m_current_mapping.sdf
```

Generate 10m pitch 10 support world:

```bash
cd /home/y/betaflight-y
python3 src/test/sitl/drop_auto_arm_make_gazebo_world.py \
  --height 10 \
  --pitch-deg 10 \
  --support-plane \
  --output /tmp/betaloop_drop_pitch10_support_10m.sdf
```

Run Gazebo:

```bash
cd /home/y/aeroloop_gazebo
GZ_SIM_RESOURCE_PATH=/home/y/aeroloop_gazebo/models \
GZ_SIM_SYSTEM_PLUGIN_PATH=/home/y/aeroloop_gazebo/plugins/build \
gz sim -s -r /tmp/betaloop_drop_level_support_10m_current_mapping.sdf
```

Run SITL:

```bash
cd /home/y/betaflight-y
./obj/main/betaflight_SITL.elf
```

Record Gazebo truth:

```bash
cd /home/y/betaflight-y
python3 src/test/sitl/drop_auto_arm_record_gazebo_truth.py \
  --duration 120 \
  --post-trigger-seconds 12 \
  --output /tmp/drop_next.csv
```

Trigger release:

```bash
cd /home/y/betaflight-y
python3 src/test/sitl/drop_auto_arm_gazebo_release.py \
  --stable-seconds 2 \
  --drop-mode-seconds 0.5 \
  --release-delay 0.1 \
  --remove-model release_support \
  --hold-seconds 15
```

Check for leftover processes:

```bash
ps -eo pid,cmd | rg "(gz sim|betaflight_SITL|drop_auto_arm|gz topic)"
```

## Files / Artifacts From Today

Important CSVs:

- `/tmp/drop_level_support_10m_current_mapping.csv` - old failing horizontal 10m before final motor mapping fix.
- `/tmp/drop_level_support_10m_damping035.csv` - old failing horizontal 10m with damping change only.
- `/tmp/drop_level_support_10m_gyro_frame_fix.csv` - failed after gyro frame change but before motor mapping fix.
- `/tmp/drop_level_support_10m_motor_mapping_fix.csv` - successful 10m horizontal baseline.
- `/tmp/drop_pitch10_support_10m_low_level_throttle.csv` - latest useful pitch 10 failure case.

BFL logs generated today:

- `LOG00001.BFL` through `LOG00035.BFL` in `/home/y/betaflight-y`.
- `LOG00001.BFL` to `LOG00003.BFL` are zero bytes.

## Current Working Tree Reminder

There are still uncommitted changes in both repos. Do not assume all changes are ready to commit. The known good result is specifically the 10m horizontal baseline after the SDF motor mapping fix.

Before committing, review diffs carefully and separate:

- keep: motor mapping fix, plugin timing/IMU fixes, test scripts, useful autonomous state changes;
- review: model aerodynamic coefficients/inertia/drag changes;
- review or remove: noisy debug prints and BFL raw logs.
