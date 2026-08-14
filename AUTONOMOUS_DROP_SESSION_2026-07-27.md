# Autonomous Drop Session - 2026-07-27

This note records today's follow-up work so the next session can resume without re-deriving the current state.

## User Goal

- Keep the autonomous drop recovery work focused on the real flight controller in `betaflight-y`.
- Use the official Betaflight hold modes where possible.
- Keep the system able to recover from `10m / pitch=5deg / static release`.
- Defer STM32/navigation integration until stable hover is solved.

## Repository State Confirmed Today

- Active flight-controller repo: `/home/y/betaflight-y`
- Secondary repo `/home/y/betaflight2-y` was only checked, then deleted on request.
- Current active repo remote:
  - `git@github.com:Y-2003/betaflight-y.git`
- There is no separate official Betaflight test-branch clone in the workspace.

## Files Confirmed as Flight-Controller Changes

These are the code paths currently modified in the active repo and relevant to the aircraft build:

- `src/main/config/config.c`
- `src/main/fc/core.c`
- `src/main/flight/alt_hold_multirotor.c`
- `src/main/flight/alt_hold_multirotor.h`
- `src/main/flight/autonomous_mode.c`
- `src/main/flight/autonomous_mode.h`
- `src/main/flight/autopilot.h`
- `src/main/flight/mixer.c`
- `src/main/flight/pid.c`
- `src/main/flight/position_estimator.c`
- `src/main/io/gps_virtual.c`
- `src/platform/SIMULATOR/sitl.c`

## New Test Helpers

These are simulator-side helpers only:

- `src/test/sitl/drop_auto_arm_gazebo_release.py`
- `src/test/sitl/drop_auto_arm_make_gazebo_world.py`
- `src/test/sitl/drop_auto_arm_read_msp_attitude.py`
- `src/test/sitl/drop_auto_arm_record_gazebo_truth.py`
- `src/test/sitl/drop_auto_arm_release.py`
- `src/test/sitl/drop_auto_arm_send_motor_packet.py`

## What Was Changed Today

- Confirmed the repo state and file scope.
- Confirmed the current autonomous recovery path is built around:
  - emergency hover recovery
  - forced AltHold target setting
  - delayed POS_HOLD handoff after stable hover
- Investigated the capture and post-capture throttle logic.
- Ran multiple SITL/Gazebo verification passes on `10m / pitch=5deg`.
- Tuned post-capture behavior to address two competing failures:
  - too much upward flyaway after capture
  - too much altitude loss when the throttle was clamped too hard

## Current Control Direction

The current direction is:

- keep `capture` as the point where a target hover altitude is recorded
- let emergency hover continue until the aircraft is actually stable
- only hand off to the official hold modes after stability is proven
- use the official AltHold target as the forced hover reference

## Recent Simulation Findings

### Initial issue

The earlier `10m / pitch=5deg` case produced large upward flyaway after capture when the official AltHold handoff happened too early.

### Later issue

When post-capture throttle was reduced too aggressively, the aircraft stopped climbing but lost too much altitude instead of settling into a hover.

### Current conclusion

The remaining problem is balancing:

- enough throttle to preserve attitude authority
- not so much throttle that the aircraft climbs away
- not so little throttle that it keeps sinking

## Current Useful Facts

- `capture` currently records a hover target altitude derived from the current altitude, then the system keeps emergency control active until stable.
- `autonomousModeShouldForcePositionHold()` is still gated so POS_HOLD only starts after stable hover.
- The official AltHold path has forced-target support through `setAltitudeHoldTarget()`.
- The current work is still inside the active `betaflight-y` repo only.

## Last Verified Build

- `make -C /home/y/betaflight-y TARGET=SITL -j2`
- Build succeeded after the latest autonomous-mode edits.

## Notes For Next Session

- Continue tuning the post-capture altitude controller.
- Recheck whether the capture target should be relative to release altitude or current altitude.
- Keep the simulator test case anchored on `10m / pitch=5deg / static release`.
- Do not add STM32/navigation behavior until hover stabilization is solved.
