#include <math.h>                   // 提供sqrtf()和fmaxf()
#include <stdbool.h>                // 提供bool类型
#include <stdint.h>                 // 提供uint8_t、uint32_t等类型
#include <stdio.h>                  // SITL测试阶段用于终端打印
#include <stdlib.h>                 // getenv() for SITL diagnostics
#include <string.h>                 // strcmp() for SITL diagnostics

#include "platform.h"               // Betaflight平台相关基础定义

#include "common/time.h"
#include "common/maths.h"
#include "flight/position.h"            // getAltitudeCmControl()、cmpTimeUs()
#include "drivers/time.h"              // micros()

#include "build/debug.h"            // SITL测试阶段用于在App/黑盒中显示成功标志

#include "config/feature.h"          // featureIsEnabled()

#include "fc/core.h"                 // tryArm(), tryAutonomousArm()
#include "fc/runtime_config.h"       // ARMING_FLAG、STATE等运行状态
#include "fc/rc_controls.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/alt_hold.h"
#include "rx/rx.h"

#include "io/gps.h"                  // gpsSol、gpsData等GPS数据

#include "sensors/acceleration.h"    // acc结构和加速度计状态
#include "sensors/sensors.h"         // sensors(SENSOR_ACC/GPS)

#include "flight/autonomous_mode.h"    // 当前模块的头文件

/*
 * 第一版使用固定参数。
 * 后续验证成功后，可改成Betaflight PG/CLI配置参数。
 */
#define AUTONOMOUS_MODE_ENABLED                   true     // 是否编译后默认启用自动解锁功能

#define DROP_RELEASE_HEIGHT_M                   1.5f   // 预设释放高度，单位m
#define DROP_MINIMUM_FLIGHT_HEIGHT_M            0.0f    // 最低安全飞行高度，单位m
#define DROP_ARM_HEIGHT_MARGIN_M                0.0f    // 解锁提前预留高度，单位m

#define DROP_FREEFALL_ENTER_G                   0.25f    // accNorm低于此值，进入释放候选状态
#define DROP_FREEFALL_EXIT_G                    0.45f    // accNorm高于此值，取消释放候选状态
#define DROP_FREEFALL_CONFIRM_US                50000    // 自由落体确认时间，50ms

#define DROP_STARTUP_STABLE_US                  2000000  // 上电稳定等待时间，2秒

#define DROP_RETRY_INTERVAL_US                  150000   // 两次解锁请求之间间隔，150ms
#define DROP_DEADLINE_RESERVE_US                100000   // 截止时间安全裕量，100ms
#define DROP_MAXIMUM_ATTEMPTS                   15       // 一次任务中最多申请解锁15次

#define DROP_MINIMUM_GPS_SATELLITES             8        // GPS最少卫星数
#define DROP_MAXIMUM_GPS_AGE_MS                 300      // GPS速度数据最大允许年龄
#define DROP_MAXIMUM_GPS_SPEED_ACCURACY_MPS     3.0f     // GPS报告速度误差最大允许值
#define DROP_GPS_VELOCITY_MARGIN_MPS            1.0f     // 额外增加的向下速度安全裕量

#define DROP_WORST_CASE_DOWN_VELOCITY_MPS       5.0f     // GPS无效时使用的最坏向下初速度

#define DROP_GRAVITY_MPS2                       9.80665f  // 重力加速度，单位m/s²

#define DROP_MODE_COMMAND_CHANNEL               AUX3
#define DROP_MODE_COMMAND_THRESHOLD             1800
#define DROP_RELEASE_COMMAND_CHANNEL            AUX4
#define DROP_RELEASE_COMMAND_THRESHOLD          1800

#define AUTONOMOUS_MODE_SUCCESS_MARKER            12345

#define AUTONOMOUS_MODE_SETTLE_CONFIRM_US        120000
#define AUTONOMOUS_MODE_MIN_RECOVERY_US          100000
#define AUTONOMOUS_MODE_LEVEL_RECOVERY_MIN_US     100000
#define AUTONOMOUS_MODE_LEVEL_RECOVERY_TIMEOUT_US 800000
#define AUTONOMOUS_MODE_LEVEL_RECOVERY_READY_DEG 5.0f
#define AUTONOMOUS_MODE_LEVEL_RECOVERY_GUARD_DEG 12.0f
#define AUTONOMOUS_MODE_LEVEL_RATE_P_DPS_PER_DEG 45.0f
#define AUTONOMOUS_MODE_LEVEL_RATE_LIMIT_DPS     720.0f
#define AUTONOMOUS_MODE_YAW_HOLD_P_DPS_PER_DEG   8.0f
#define AUTONOMOUS_MODE_YAW_HOLD_LIMIT_DPS       180.0f

/*
 * MARK5 DC O4 Pro / SPEEDX2 2107.5 1960KV / Gemfan 5136-3 / 6S 1400mAh
 * first-pass aircraft parameters. Keep these together so real flight test data
 * can replace the estimates without rewriting the recovery controller.
 */
#define AUTONOMOUS_AIRCRAFT_MASS_KG                 0.690f
#define AUTONOMOUS_AIRCRAFT_DIAGONAL_M              0.230f
#define AUTONOMOUS_AIRCRAFT_PROP_DIAMETER_IN        5.15f
#define AUTONOMOUS_AIRCRAFT_EST_MAX_THRUST_TO_WEIGHT 9.0f
#define AUTONOMOUS_AIRCRAFT_HOVER_THROTTLE          0.30f
#define AUTONOMOUS_AIRCRAFT_MIN_THROTTLE            0.18f
#define AUTONOMOUS_AIRCRAFT_ATTITUDE_MIN_THROTTLE   0.04f
#define AUTONOMOUS_AIRCRAFT_CONVERGENCE_MIN_THROTTLE 0.00f
#define AUTONOMOUS_AIRCRAFT_MAX_RECOVERY_THROTTLE   0.65f
#define AUTONOMOUS_AIRCRAFT_LEVEL_RECOVERY_TWR      1.25f
#define AUTONOMOUS_AIRCRAFT_BRAKE_TWR               2.70f

#define AUTONOMOUS_MODE_ALT_P_PER_M              0.0f
#define AUTONOMOUS_MODE_DESCENT_D_PER_MPS        0.58f
#define AUTONOMOUS_MODE_CLIMB_D_PER_MPS          0.70f
#define AUTONOMOUS_MODE_CEILING_MARGIN_CM        5.0f
#define AUTONOMOUS_MODE_CEILING_LOOKAHEAD_S      0.0f
#define AUTONOMOUS_MODE_BRAKE_DESCENT_MPS        0.45f
#define AUTONOMOUS_MODE_DESCENT_SEEN_MPS         0.30f
#define AUTONOMOUS_MODE_DROP_ASSIST_START_M       0.05f
#define AUTONOMOUS_MODE_DROP_ASSIST_BRAKE_M       0.15f
#define AUTONOMOUS_MODE_DROP_ASSIST_MAX_M         0.30f
#define AUTONOMOUS_MODE_DROP_ASSIST_P_PER_M       0.80f
#define AUTONOMOUS_MODE_HOLD_TARGET_BIAS_CM       2.0f
#define AUTONOMOUS_MODE_HOLD_ASSIST_START_M       0.02f
#define AUTONOMOUS_MODE_HOLD_ASSIST_BRAKE_M       0.08f
#define AUTONOMOUS_MODE_HOLD_ASSIST_MAX_M         0.16f
#define AUTONOMOUS_MODE_HOLD_ASSIST_P_PER_M       1.10f
#define AUTONOMOUS_MODE_HOLD_DESCENT_P_PER_M      0.90f
#define AUTONOMOUS_MODE_HOLD_CLIMB_D_PER_MPS      1.10f
#define AUTONOMOUS_MODE_HOLD_DESCENT_BRAKE_WINDOW_M 0.15f
#define AUTONOMOUS_MODE_SETTLE_ALT_ERROR_CM      0.0f
#define AUTONOMOUS_MODE_SETTLE_VEL_CM_S          12.0f
#define AUTONOMOUS_MODE_BRAKE_FAST_THROTTLE      0.75f
#define AUTONOMOUS_MODE_BRAKE_SETTLE_CONFIRM_US   40000
#define AUTONOMOUS_MODE_BRAKE_EXIT_MPS           1.0f
#define AUTONOMOUS_MODE_BRAKE_START_MPS          0.30f
#define AUTONOMOUS_MODE_BRAKE_START_DROP_M       0.05f
#define AUTONOMOUS_MODE_BRAKE_FULL_DROP_M        0.80f
#define AUTONOMOUS_MODE_BRAKE_TILT_DEG           5.0f
#define AUTONOMOUS_MODE_CAPTURE_CONFIRM_US       20000
#define AUTONOMOUS_MODE_CAPTURE_DESCENT_MARGIN_MPS 0.05f
#define AUTONOMOUS_MODE_CAPTURE_MAX_CLIMB_MPS    0.50f
#define AUTONOMOUS_MODE_HOVER_STABLE_CONFIRM_US  200000
#define AUTONOMOUS_MODE_HOVER_STABLE_TILT_DEG    5.0f
#define AUTONOMOUS_MODE_HOVER_STABLE_ALT_ERROR_CM 10.0f
#define AUTONOMOUS_MODE_HOVER_STABLE_VEL_CM_S    20.0f

/*
 * 保存一帧释放前GPS速度数据。
 */
typedef struct {
    float velocityDownMps;          // GPS向下速度，单位m/s，向下为正
    float speedAccuracyMps;         // GPS报告的速度精度估计，单位m/s
    uint32_t receivedAtMs;          // 此数据被飞控接收时的系统时间
    uint8_t satellites;             // 该GPS解对应的卫星数量
    bool valid;                     // 当前快照是否可用
} autonomousGpsSnapshot_t;

typedef struct {
    float velocityDownMps;          // 后续用于非静止释放的初始向下速度
    float pitchDeg;                 // 后续用于非水平释放的初始俯仰角
    float rollDeg;                  // 后续用于非水平释放的初始横滚角
    float yawRateDps;               // 后续用于带角速度释放的偏航角速度
    bool valid;                     // 当前阶段仅预留，静止水平释放测试不启用
} autonomousReleaseInitialCondition_t;

typedef enum {
    AUTONOMOUS_MISSION_IDLE = 0,
    AUTONOMOUS_MISSION_DROP_RECOVERY,
    AUTONOMOUS_MISSION_HOVER_READY,
    AUTONOMOUS_MISSION_EXTERNAL_PATH
} autonomousMissionPhase_e;

static autonomousModeState_e state;            // 当前自动解锁状态

static timeUs_t bootStartedAtUs;            // 自主模式模块初始化时刻
static timeUs_t freefallCandidateStartedAtUs; // 释放瞬间候选时刻
static timeUs_t armDeadlineAtUs;            // 最晚允许提交解锁请求的时刻
static timeUs_t nextAttemptAtUs;            // 下一次允许申请解锁的时刻
static timeUs_t emergencyHoverStartedAtUs;  // 紧急悬停恢复开始时刻
static timeUs_t emergencyHoverSettledStartedAtUs; // 紧急恢复稳定计时起点
static timeUs_t levelRecoveryStartedAtUs;   // 解锁后快速调平开始时刻
static timeUs_t emergencyHoverCaptureStartedAtUs; // captured条件连续成立计时起点
static timeUs_t emergencyHoverStableStartedAtUs;  // 完全悬停稳定计时起点
static timeUs_t emergencyHoverBrakeSettledStartedAtUs; // 急停完成计时起点
static float emergencyHoverEstimatedStopAltitudeCm; // 模型估计的停点高度
static bool emergencyHoverEstimatedStopAltitudeValid; // 停点估计是否有效

static uint8_t attemptCount;                 // 当前已经申请解锁的次数

static autonomousGpsSnapshot_t latestGpsSnapshot;  // 等待释放期间最新有效GPS速度
static autonomousGpsSnapshot_t releaseGpsSnapshot; // 检测到释放瞬间时冻结的GPS快照
static autonomousReleaseInitialCondition_t releaseInitialCondition; // 后续非水平/带速度释放预留
static autonomousMissionPhase_e missionPhase; // 后续STM32路径规划任务阶段预留

static float releaseVelocityDownMps;         // 最终用于计算的释放向下初速度
static float releaseYawDeg;                 // 释放瞬间冻结的偏航角，单位deg
static bool releaseYawValid;                // 是否已冻结释放偏航角

static bool successMarkerLatched;             // 自动解锁成功标志，只锁存一次
static bool hoverRequested;                    // 解锁成功后请求自动悬停
static bool emergencyHoverActive;            // 紧急悬停恢复阶段是否激活
static float emergencyHoverThrottle;        // 紧急悬停阶段当前强制油门
static float emergencyHoverTargetAltitudeCm; // 紧急恢复目标高度
static float releaseControlAltitudeCm;       // 释放确认时控制高度坐标系的局部基准
static float emergencyHoverLowestLocalAltitudeCm; // 释放后恢复过程中的最低局部高度
static float releaseAltitudeCm;              // 释放确认时冻结的高度，用作紧急恢复上限
static bool releaseAltitudeValid;            // 释放高度是否可用
static bool emergencyHoverAltitudeValid;     // 紧急恢复高度闭环是否可用
static bool emergencyHoverDescentSeen;       // 必须先检测到真实下落，才允许判定刹停完成
static bool emergencyHoverStopCaptured;      // 首次刹住下降后，锁定后续悬停目标高度
static bool emergencyHoverStable;            // 姿态/高度/速度连续稳定后才允许外部任务接管
static bool emergencyHoverBrakeSettled;       // 急停脉冲已压到阈值，可切换到capture
static bool brakePulseActive;                // 姿态允许后的快速刹停脉冲是否正在输出
static bool emergencyHoverBrakePulseSeen;    // 必须实际输出过刹停脉冲，才允许进入captured
static float previousDescentVelocityMps;     // captured确认期间用于检测下降速度是否继续增大
static bool autonomousControlAccepted;        // 外部指令已进入自主模式后的锁存
static bool autonomousExitLatched;            // 强制退出后等待外部模式指令复位

static void changeState(autonomousModeState_e newState, timeUs_t nowUs);
static bool autonomousModeCommandActive(void);
static bool autonomousReleaseCommandActive(void);

#if ENABLE_SIMULATOR
static bool autonomousDiagLogEnabled(void)
{
    static int enabled = -1;
    if (enabled < 0) {
        const char *value = getenv("AUTONOMOUS_DIAG_LOG");
        enabled = value && value[0] && strcmp(value, "0") != 0;
    }
    return enabled != 0;
}

static bool autonomousZDiagLogEnabled(void)
{
    static int enabled = -1;
    if (enabled < 0) {
        const char *value = getenv("SITL_Z_DIAG_LOG");
        enabled = value && value[0] && strcmp(value, "0") != 0;
    }
    return enabled != 0;
}
#endif

static void autonomousPrintZDiag(const timeUs_t nowUs)
{
#if ENABLE_SIMULATOR && defined(USE_GPS)
    static timeUs_t nextPrintAtUs = 0;

    if (!autonomousZDiagLogEnabled() ||
        state < AUTONOMOUS_MODE_CONFIRM_RELEASE ||
        state > AUTONOMOUS_MODE_HOVER_ACTIVE ||
        (nextPrintAtUs != 0 && cmpTimeUs(nowUs, nextPrintAtUs) < 0)) {
        return;
    }

    printf(
        "AUTONOMOUS_Z_DIAG t_us=%u state=%d armed=%d alt_valid=%d ctrl_alt_cm=%.3f ctrl_v_cmps=%.3f gps_time_ms=%u gps_alt_cm=%d gps_velD_cmps=%d throttle=%.3f captured=%d stable=%d pulse=%d brake_settled=%d\n",
        (unsigned int)nowUs,
        (int)state,
        ARMING_FLAG(ARMED) ? 1 : 0,
        isAltitudeAvailable() ? 1 : 0,
        (double)getAltitudeCmControl(),
        (double)getAltitudeDerivativeControl(),
        (unsigned int)gpsSol.time,
        (int)gpsSol.llh.altCm,
        (int)gpsSol.velned.velD,
        (double)emergencyHoverThrottle,
        emergencyHoverStopCaptured ? 1 : 0,
        emergencyHoverStable ? 1 : 0,
        brakePulseActive ? 1 : 0,
        emergencyHoverBrakeSettled ? 1 : 0);
    fflush(stdout);
    nextPrintAtUs = nowUs + 10000;
#else
    UNUSED(nowUs);
#endif
}

static void autonomousPrintDiag(const timeUs_t nowUs, const char *event)
{
#if ENABLE_SIMULATOR
    static timeUs_t nextPrintAtUs = 0;
    static autonomousModeState_e lastState = AUTONOMOUS_MODE_DISABLED;
    static armingDisableFlags_e lastFlags = 0;
    static bool lastArmed = false;

    if (!autonomousDiagLogEnabled()) {
        return;
    }

    const armingDisableFlags_e flags = getArmingDisableFlags();
    const bool armed = ARMING_FLAG(ARMED);
    const bool changed = state != lastState || flags != lastFlags || armed != lastArmed;
    if (!changed && cmpTimeUs(nowUs, nextPrintAtUs) < 0) {
        return;
    }

    printf("AUTONOMOUS_DIAG t_us=%u event=%s state=%d armed=%d flags=0x%08x attempts=%u acc=%.3f cmd=%d rel=%d deadline=%u next=%u\n",
        (unsigned int)nowUs,
        event,
        (int)state,
        armed ? 1 : 0,
        (unsigned int)flags,
        (unsigned int)attemptCount,
        (double)acc.accMagnitude,
        autonomousModeCommandActive() ? 1 : 0,
        autonomousReleaseCommandActive() ? 1 : 0,
        (unsigned int)armDeadlineAtUs,
        (unsigned int)nextAttemptAtUs);
    fflush(stdout);

    lastState = state;
    lastFlags = flags;
    lastArmed = armed;
    nextPrintAtUs = nowUs + 200000;
#else
    UNUSED(nowUs);
    UNUSED(event);
#endif
}

static float autonomousAircraftHoverThrottle(void)
{
    return AUTONOMOUS_AIRCRAFT_HOVER_THROTTLE;
}

static float autonomousAircraftMinThrottle(void)
{
    return AUTONOMOUS_AIRCRAFT_MIN_THROTTLE;
}

static float autonomousAircraftAttitudeMinThrottle(void)
{
    return AUTONOMOUS_AIRCRAFT_ATTITUDE_MIN_THROTTLE;
}

static float autonomousAircraftMaxRecoveryThrottle(void)
{
    return AUTONOMOUS_AIRCRAFT_MAX_RECOVERY_THROTTLE;
}

static float autonomousAircraftConvergenceMinThrottle(void)
{
    return AUTONOMOUS_AIRCRAFT_CONVERGENCE_MIN_THROTTLE;
}

static float autonomousModeSmoothStep01(const float value)
{
    const float x = constrainf(value, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

static float autonomousAircraftThrottleForTwr(const float thrustToWeight)
{
    return constrainf(
        autonomousAircraftHoverThrottle() * sqrtf(fmaxf(thrustToWeight, 0.0f)),
        autonomousAircraftMinThrottle(),
        autonomousAircraftMaxRecoveryThrottle()
    );
}

static float autonomousAircraftLevelRecoveryThrottle(void)
{
    return autonomousAircraftThrottleForTwr(AUTONOMOUS_AIRCRAFT_LEVEL_RECOVERY_TWR);
}

static float autonomousEstimateBrakeDecelerationMps2(void)
{
    return fmaxf(
        (AUTONOMOUS_AIRCRAFT_BRAKE_TWR - 1.0f) * DROP_GRAVITY_MPS2,
        DROP_GRAVITY_MPS2 * 0.5f
    );
}

static float autonomousEstimateStopAltitudeCm(const float currentAltitudeCm, const float descentVelocityMps)
{
    if (descentVelocityMps <= 0.0f) {
        return currentAltitudeCm;
    }

    const float brakeDecelerationMps2 = autonomousEstimateBrakeDecelerationMps2();
    const float stopDistanceM = (descentVelocityMps * descentVelocityMps) / (2.0f * brakeDecelerationMps2);
    return currentAltitudeCm + stopDistanceM * 100.0f;
}

static void updateSuccessMarkerDebug(void)
{
#if ENABLE_SIMULATOR
    if (!successMarkerLatched) {
        return;
    }

    debug[0] = AUTONOMOUS_MODE_SUCCESS_MARKER;  // App/黑盒Debug字段中的明显标志
    debug[1] = state;                         // 当前状态，DONE为5
    debug[2] = attemptCount;                  // 解锁申请次数
    debug[3] = ARMING_FLAG(ARMED) ? 1 : 0;    // 当前是否仍处于解锁状态
#endif
}

static void latchSuccessMarker(const timeUs_t nowUs)
{
#if ENABLE_SIMULATOR
    if (successMarkerLatched) {
        updateSuccessMarkerDebug();
        return;
    }

    successMarkerLatched = true;
    printf(
        "[AUTONOMOUS_MODE_SUCCESS] marker=%d, state=%d, attempts=%u, time=%u us\n",
        AUTONOMOUS_MODE_SUCCESS_MARKER,
        (int)state,
        (unsigned int)attemptCount,
        (unsigned int)nowUs
    );
    updateSuccessMarkerDebug();
#else
    UNUSED(nowUs);
#endif
}

static void requestEmergencyHover(const timeUs_t nowUs)
{
    hoverRequested = true;
    emergencyHoverActive = true;
    emergencyHoverStartedAtUs = nowUs;
    emergencyHoverSettledStartedAtUs = 0;
    emergencyHoverCaptureStartedAtUs = 0;
    emergencyHoverStableStartedAtUs = 0;
    emergencyHoverBrakeSettledStartedAtUs = 0;
    emergencyHoverEstimatedStopAltitudeCm = 0.0f;
    emergencyHoverEstimatedStopAltitudeValid = false;
    emergencyHoverAltitudeValid = isAltitudeAvailable();
    emergencyHoverTargetAltitudeCm = (emergencyHoverAltitudeValid && releaseAltitudeValid) ?
        releaseAltitudeCm :
        (emergencyHoverAltitudeValid ? getAltitudeCmControl() : 0.0f);
    emergencyHoverDescentSeen = false;
    emergencyHoverStopCaptured = false;
    emergencyHoverStable = false;
    emergencyHoverBrakeSettled = false;
    brakePulseActive = false;
    emergencyHoverBrakePulseSeen = false;
    previousDescentVelocityMps = 0.0f;
    emergencyHoverThrottle = autonomousAircraftHoverThrottle();
    emergencyHoverLowestLocalAltitudeCm = 0.0f;
    missionPhase = AUTONOMOUS_MISSION_DROP_RECOVERY;
    changeState(AUTONOMOUS_MODE_EMERGENCY_HOVER, nowUs);
    latchSuccessMarker(nowUs);
}

static float getMaxAbsTiltDeg(void)
{
    const float rollDeg = fabsf(attitude.values.roll * 0.1f);
    const float pitchDeg = fabsf(attitude.values.pitch * 0.1f);

    return fmaxf(rollDeg, pitchDeg);
}

static void requestLevelRecovery(const timeUs_t nowUs)
{
    hoverRequested = true;
    emergencyHoverActive = true;
    levelRecoveryStartedAtUs = nowUs;
    emergencyHoverThrottle = autonomousAircraftLevelRecoveryThrottle();
    missionPhase = AUTONOMOUS_MISSION_DROP_RECOVERY;
    changeState(AUTONOMOUS_MODE_LEVEL_RECOVERY, nowUs);
    latchSuccessMarker(nowUs);
}

static void updateLevelRecovery(const timeUs_t nowUs)
{
    emergencyHoverThrottle = autonomousAircraftLevelRecoveryThrottle();

    const timeDelta_t levelTimeUs = cmpTimeUs(nowUs, levelRecoveryStartedAtUs);
    if (levelTimeUs >= AUTONOMOUS_MODE_LEVEL_RECOVERY_MIN_US &&
        getMaxAbsTiltDeg() <= AUTONOMOUS_MODE_LEVEL_RECOVERY_READY_DEG) {
        requestEmergencyHover(nowUs);
    } else if (levelTimeUs >= AUTONOMOUS_MODE_LEVEL_RECOVERY_TIMEOUT_US) {
        setArmingDisabled(ARMING_DISABLED_RUNAWAY_TAKEOFF);
        disarm(DISARM_REASON_RUNAWAY_TAKEOFF);
        changeState(AUTONOMOUS_MODE_ABORTED, nowUs);
    }
}

/*
 * 修改状态机状态。
 *
 * 后续可以在这里加入Blackbox事件或debug输出。
 */
static void changeState(
    const autonomousModeState_e newState,
    const timeUs_t nowUs)
{
    if (newState == AUTONOMOUS_MODE_ABORTED) {
        positionCancelAltitudeStatePreservation();
    }

#if ENABLE_SIMULATOR
    if (state != newState) {                         // 只有状态变化时才打印
        printf(
            "[AUTONOMOUS_MODE] state %d -> %d, time=%u us\n",
            (int)state,                              // 旧状态
            (int)newState,                           // 新状态
            (unsigned int)nowUs                      // 当前仿真时间
        );
    }
#endif

#if !ENABLE_SIMULATOR
    UNUSED(nowUs);
#endif

    state = newState;                                // 保存新状态
}

/*
 * 检查当前GPS速度数据是否可以用于释放速度估计。
 */
static bool gpsVelocityIsUsable(const uint32_t nowMs)
{
#if defined(USE_GPS)

    /*
     * 未启用GPS功能时，不能使用GPS数据。
     */
    if (!featureIsEnabled(FEATURE_GPS)) {
        return false;
    }

    /*
     * 飞控没有检测到GPS传感器时，数据无效。
     */
    if (!sensors(SENSOR_GPS)) {
        return false;
    }

    /*
     * 没有有效GPS定位时，不使用速度数据。
     *
     * 不同Betaflight版本的GPS FIX标志名称可能不同；
     * 如果这里编译失败，需要查看当前版本runtime_config.h。
     */
    if (!STATE(GPS_FIX)) {
        return false;
    }

    /*
     * 卫星数量过少时，速度解可靠性可能不足。
     */
    if (gpsSol.numSat < DROP_MINIMUM_GPS_SATELLITES) {
        return false;
    }

    /*
     * 计算最后一次有效导航数据距当前时间的间隔。
     */
    const uint32_t dataAgeMs =
        nowMs - gpsData.lastNavMessage;

    /*
     * 数据过旧时不能作为释放瞬间速度使用。
     */
    if (dataAgeMs > DROP_MAXIMUM_GPS_AGE_MS) {
        return false;
    }

    /*
     * GPS速度精度字段通常需要从mm/s转换成m/s。
     *
     * 必须根据你使用版本的gpsAccuracy_t定义核对单位。
     */
    const float speedAccuracyMps =
        gpsSol.acc.sAcc * 0.001f;

    /*
     * GPS自己报告的速度误差过大时，不使用该数据。
     */
    if (speedAccuracyMps >
        DROP_MAXIMUM_GPS_SPEED_ACCURACY_MPS) {
        return false;
    }

    return true;                    // 所有检查通过，GPS速度可用

#else

    /*
     * 固件没有编译USE_GPS时，避免未使用参数警告。
     */
    UNUSED(nowMs);

    return false;                   // 没有GPS编译支持，始终返回无效

#endif
}

/*
 * 在WAIT_RELEASE状态中持续保存最后一个有效GPS速度。
 */
static void updateLatestGpsSnapshot(const uint32_t nowMs)
{
#if defined(USE_GPS)

    /*
     * 当前GPS数据不满足可靠性要求时，
     * 保留之前的快照，不覆盖成无效数据。
     */
    if (!gpsVelocityIsUsable(nowMs)) {
        return;
    }

    /*
     * velD通常为NED坐标系中的Down速度。
     *
     * 示例假设原始单位为cm/s，因此乘0.01转换为m/s。
     * 必须核对你使用版本gps.h中的字段注释和数据类型。
     */
    latestGpsSnapshot.velocityDownMps =
        gpsSol.velned.velD * 0.01f;

    /*
     * sAcc示例按mm/s转换为m/s。
     */
    latestGpsSnapshot.speedAccuracyMps =
        gpsSol.acc.sAcc * 0.001f;

    latestGpsSnapshot.receivedAtMs = nowMs;       // 保存本地接收时间
    latestGpsSnapshot.satellites = gpsSol.numSat; // 保存卫星数量
    latestGpsSnapshot.valid = true;               // 标记快照有效

#else

    UNUSED(nowMs);                                // 未编译GPS时避免警告

#endif
}

/*
 * 将水平速度转换为减速用的姿态目标。
 */
bool autonomousModeGetHorizontalVelocityAngleTarget(const int axis, float *angleTargetDeg)
{
#if defined(USE_GPS)
    if (!angleTargetDeg || (axis != FD_ROLL && axis != FD_PITCH)) {
        return false;
    }

    if (state != AUTONOMOUS_MODE_EMERGENCY_HOVER || emergencyHoverStopCaptured) {
        return false;
    }

    const uint32_t nowMs = (uint32_t)(micros() / 1000U);
    if (!gpsVelocityIsUsable(nowMs)) {
        return false;
    }

    const float northMps = gpsSol.velned.velN * 0.01f;
    const float eastMps = gpsSol.velned.velE * 0.01f;
    const float yawRad = DEGREES_TO_RADIANS(attitude.values.yaw * 0.1f);
    const float bodyForwardMps = northMps * cos_approx(yawRad) + eastMps * sin_approx(yawRad);
    const float bodyRightMps = -northMps * sin_approx(yawRad) + eastMps * cos_approx(yawRad);
    const float bodySpeedMps = hypotf(bodyForwardMps, bodyRightMps);

    if (bodySpeedMps < 0.20f) {
        return false;
    }

    const float speedToAngleDegPerMps = 6.0f;
    const float maxBrakeAngleDeg = 18.0f;
    const float targetAngleDeg = axis == FD_PITCH ?
        constrainf(bodyForwardMps * speedToAngleDegPerMps, -maxBrakeAngleDeg, maxBrakeAngleDeg) :
        constrainf(-bodyRightMps * speedToAngleDegPerMps, -maxBrakeAngleDeg, maxBrakeAngleDeg);
    *angleTargetDeg = targetAngleDeg;
    return true;
#else
    UNUSED(axis);
    UNUSED(angleTargetDeg);
    return false;
#endif
}

/*
 * 选择用于截止时间计算的释放向下初速度。
 */
static float selectReleaseDownVelocityMps(void)
{
    /*
     * 优先使用释放瞬间冻结的GPS快照。
     */
    if (releaseGpsSnapshot.valid) {

        /*
         * 为避免低估向下速度，使用：
         *
         * GPS测量值
         * + GPS报告速度误差
         * + 人工配置安全裕量
         */
        const float conservativeVelocity =
            releaseGpsSnapshot.velocityDownMps +
            releaseGpsSnapshot.speedAccuracyMps +
            DROP_GPS_VELOCITY_MARGIN_MPS;

        /*
         * 如果平台正在向上运动，velD可能为负。
         *
         * 第一版将负值限制为0，确保不会把向上速度
         * 直接当作更长的安全时间来源。
         *
         * 更保守的版本也可以直接取配置的最坏值。
         */
        return fmaxf(0.0f, conservativeVelocity);
    }

    /*
     * GPS不可用时使用配置的最坏向下速度。
     *
     * 绝不能默认使用0m/s，否则可能高估剩余时间。
     */
    return DROP_WORST_CASE_DOWN_VELOCITY_MPS;
}

/*
 * 计算停止申请解锁的截止高度。
 */
static float getArmCutoffHeightM(void)
{
    return
        DROP_MINIMUM_FLIGHT_HEIGHT_M +  // 最低安全飞行高度
        DROP_ARM_HEIGHT_MARGIN_M;       // 再加一段提前停止申请的高度裕量
}

/*
 * 计算从释放高度到解锁截止高度之间可使用的下降距离。
 */
static float getAvailableDropDistanceM(void)
{
    const float distanceM =
        DROP_RELEASE_HEIGHT_M -         // 预设释放高度
        getArmCutoffHeightM();          // 解锁申请截止高度

    /*
     * 如果参数设置错误导致距离为负，返回0。
     */
    return fmaxf(0.0f, distanceM);
}/*
 * 根据下降距离和释放瞬间向下速度，
 * 计算允许申请解锁的时间窗口。
 */
static timeDelta_t calculateDeadlineOffsetUs(
    const float initialDownVelocityMps)
{
    const float distanceM =
        getAvailableDropDistanceM();     // 获取释放到截止高度的距离

    /*
     * 没有可用高度空间时，立即判定无法继续。
     */
    if (distanceM <= 0.0f) {
        return 0;
    }

    /*
     * 判别式：
     *
     * v0² + 2*g*h
     */
    const float discriminant =
        initialDownVelocityMps *
        initialDownVelocityMps +
        2.0f *
        DROP_GRAVITY_MPS2 *
        distanceM;

    /*
     * 求方程正时间根：
     *
     * t = (-v0 + sqrt(v0² + 2gh)) / g
     */
    const float fallTimeSeconds =
        (-initialDownVelocityMps +
        sqrtf(discriminant)) /
        DROP_GRAVITY_MPS2;

    /*
     * 将秒转换为微秒。
     */
    const int64_t fallTimeUs =
        (int64_t)(fallTimeSeconds * 1000000.0f);

    /*
     * 如果理论时间连安全裕量都不足，
     * 表示没有可靠的解锁申请窗口。
     */
    if (fallTimeUs <= DROP_DEADLINE_RESERVE_US) {
        return 0;
    }

    /*
     * 从理论下落时间中扣除安全时间裕量。
     */
    return (timeDelta_t)(
        fallTimeUs -
        DROP_DEADLINE_RESERVE_US
    );
}

/*
 * 检查是否可以进入等待释放状态。
 *
 * 这里只检查自主模式模块自身依赖的基本条件。
 * 完整Betaflight解锁安全条件仍由tryArm()检查。
 */
static bool systemReady(void)
{
    /*
     * 功能未启用时不能继续。
     */
    if (!AUTONOMOUS_MODE_ENABLED) {
        return false;
    }

    /*
     * 飞机已经解锁时，不需要再次运行自动解锁流程。
     */
    if (ARMING_FLAG(ARMED)) {
        return false;
    }

#if defined(USE_ACC)

    /*
     * 没有检测到加速度计时，无法检测自由落体。
     */
    if (!sensors(SENSOR_ACC)) {
        return false;
    }

    /*
     * 加速度计从未产生过一次有效更新时，不能开始检测。
     *
     * 此成员名称可能随版本变化。
     * 如果编译失败，请核对acceleration.h中的acc_t结构。
     */
    if (!acc.isAccelUpdatedAtLeastOnce) {
        return false;
    }

    /*
     * 加速度计校准未完成时，继续等待。
     *
     * 此函数名需要按你的Betaflight版本核对。
     */
    if (!accIsCalibrationComplete()) {
        return false;
    }

    if (!isfinite(acc.accMagnitude)) {               // 合加速度必须是有效浮点数
        return false;
    }

#else

    /*
     * 固件未编译加速度计支持时，功能不能工作。
     */
    return false;

#endif

    return true;                     // 自主模式模块基本条件满足
}
/*
 * 判断是否出现应立即停止自动解锁的永久故障。
 */
static bool permanentFailurePresent(void)
{
#if defined(USE_ACC)

    /*
     * 运行过程中丢失加速度计，立即终止。
     */
    if (!sensors(SENSOR_ACC)) {
        return true;
    }

#else

    /*
     * 没有加速度计编译支持，属于永久故障。
     */
    return true;

#endif

    /*
     * 第一版暂时不细分全部arming-disable flags。
     *
     * 后续可以将硬件故障、配置错误等分类为永久故障，
     * 将倾角过大、短暂校准等分类为临时故障。
     */
    return false;
}

void autonomousModeInit(void)
{
    /*
     * 上电后先等待系统和传感器稳定。
     */
    state = AUTONOMOUS_MODE_WAIT_READY;

    /*
     * 记录模块初始化时间，用于上电稳定延时。
     */
    bootStartedAtUs = 0;

    /*
     * 清除各类时间点。
     */
    freefallCandidateStartedAtUs = 0;
    armDeadlineAtUs = 0;
    nextAttemptAtUs = 0;
    emergencyHoverStartedAtUs = 0;
    emergencyHoverSettledStartedAtUs = 0;
    levelRecoveryStartedAtUs = 0;
    emergencyHoverCaptureStartedAtUs = 0;
    emergencyHoverStableStartedAtUs = 0;
    emergencyHoverBrakeSettledStartedAtUs = 0;
    emergencyHoverEstimatedStopAltitudeCm = 0.0f;
    emergencyHoverEstimatedStopAltitudeValid = false;

    /*
     * 清除解锁申请次数。
     */
    attemptCount = 0;

    /*
     * 上电时GPS快照都设置为无效。
     */
    latestGpsSnapshot.valid = false;
    releaseGpsSnapshot.valid = false;
    releaseInitialCondition.valid = false;
    releaseInitialCondition.velocityDownMps = 0.0f;
    releaseInitialCondition.pitchDeg = 0.0f;
    releaseInitialCondition.rollDeg = 0.0f;
    releaseInitialCondition.yawRateDps = 0.0f;
    missionPhase = AUTONOMOUS_MISSION_IDLE;

    /*
     * 默认释放速度使用最坏情况参数。
     */
    releaseVelocityDownMps =
        DROP_WORST_CASE_DOWN_VELOCITY_MPS;
    releaseYawDeg = 0.0f;
    releaseYawValid = false;

    /*
     * 清除上一次仿真的成功标志。
     */
    successMarkerLatched = false;
    hoverRequested = false;
    emergencyHoverActive = false;
    emergencyHoverThrottle = 0.0f;
    emergencyHoverTargetAltitudeCm = 0.0f;
    releaseControlAltitudeCm = 0.0f;
    emergencyHoverLowestLocalAltitudeCm = 0.0f;
    releaseAltitudeCm = 0.0f;
    releaseAltitudeValid = false;
    emergencyHoverAltitudeValid = false;
    emergencyHoverDescentSeen = false;
    emergencyHoverStopCaptured = false;
    emergencyHoverStable = false;
    emergencyHoverBrakeSettled = false;
    brakePulseActive = false;
    emergencyHoverBrakePulseSeen = false;
    previousDescentVelocityMps = 0.0f;
    autonomousControlAccepted = false;
    autonomousExitLatched = false;
}

static bool updateEmergencyHoverClosedLoop(const timeUs_t nowUs)
{
    if (!emergencyHoverAltitudeValid || !isAltitudeAvailable()) {
        emergencyHoverThrottle = autonomousAircraftHoverThrottle();
        emergencyHoverSettledStartedAtUs = 0;
        return false;
    }

    const float currentAltitudeCm = getAltitudeCmControl();
    const float localAltitudeCm = currentAltitudeCm - releaseControlAltitudeCm;
    if (!emergencyHoverStopCaptured) {
        emergencyHoverLowestLocalAltitudeCm = fminf(
            emergencyHoverLowestLocalAltitudeCm,
            localAltitudeCm
        );
    }
    const float verticalVelocityCmS = getAltitudeDerivativeControl();
    const float descentVelocityMps = fmaxf(0.0f, -verticalVelocityCmS * 0.01f);
#if ENABLE_SIMULATOR
    const float descentVelocityDeltaMps = descentVelocityMps - previousDescentVelocityMps;
#endif
    const float climbVelocityMps = fmaxf(0.0f, verticalVelocityCmS * 0.01f);
    const float altitudeDropM = fmaxf(0.0f, (emergencyHoverTargetAltitudeCm - currentAltitudeCm) * 0.01f);

    if (descentVelocityMps >= AUTONOMOUS_MODE_DESCENT_SEEN_MPS ||
        altitudeDropM >= AUTONOMOUS_MODE_DROP_ASSIST_BRAKE_M) {
        emergencyHoverDescentSeen = true;
    }

    const bool attitudeReadyForBrake =
        getMaxAbsTiltDeg() <= AUTONOMOUS_MODE_BRAKE_TILT_DEG;
    const bool brakeShouldStart =
        descentVelocityMps >= AUTONOMOUS_MODE_BRAKE_START_MPS ||
        altitudeDropM >= AUTONOMOUS_MODE_BRAKE_START_DROP_M;
    const bool descentNearlyStopped =
        descentVelocityMps <= AUTONOMOUS_MODE_BRAKE_EXIT_MPS;
    const bool noLongerDescending = verticalVelocityCmS >= 0.0f;

    if (!emergencyHoverStopCaptured && !emergencyHoverBrakeSettled) {
        if (attitudeReadyForBrake && brakeShouldStart) {
            brakePulseActive = true;
            emergencyHoverBrakePulseSeen = true;
            if (descentNearlyStopped || noLongerDescending) {
                if (emergencyHoverBrakeSettledStartedAtUs == 0) {
                    emergencyHoverBrakeSettledStartedAtUs = nowUs;
                }
                if (cmpTimeUs(nowUs, emergencyHoverBrakeSettledStartedAtUs) >= AUTONOMOUS_MODE_BRAKE_SETTLE_CONFIRM_US) {
                    emergencyHoverBrakeSettled = true;
                    brakePulseActive = false;
                    emergencyHoverCaptureStartedAtUs = 0;
                }
            } else {
                emergencyHoverBrakeSettledStartedAtUs = 0;
            }
        } else {
            brakePulseActive = false;
            emergencyHoverBrakeSettledStartedAtUs = 0;
        }
    }

    const float predictedStopAltitudeCm = autonomousEstimateStopAltitudeCm(currentAltitudeCm, descentVelocityMps);
    const float captureConfirmSeconds = AUTONOMOUS_MODE_CAPTURE_CONFIRM_US * 1e-6f;
    const float predictedStopMovementLimitCm = fmaxf(
        1.0f,
        descentVelocityMps * captureConfirmSeconds * 100.0f
    );
    const bool predictedStopEstimateValid = emergencyHoverBrakePulseSeen && attitudeReadyForBrake;
    const bool predictedStopEstimateStable = emergencyHoverEstimatedStopAltitudeValid &&
        fabsf(predictedStopAltitudeCm - emergencyHoverEstimatedStopAltitudeCm) <= predictedStopMovementLimitCm;
    const bool descentNotIncreasing =
        descentVelocityMps <= previousDescentVelocityMps + AUTONOMOUS_MODE_CAPTURE_DESCENT_MARGIN_MPS;
    const bool climbNotExcessive =
        climbVelocityMps <= AUTONOMOUS_MODE_CAPTURE_MAX_CLIMB_MPS;
    const bool captureCandidate =
        !emergencyHoverStopCaptured &&
        emergencyHoverBrakeSettled &&
        emergencyHoverDescentSeen &&
        emergencyHoverBrakePulseSeen &&
        attitudeReadyForBrake &&
        climbNotExcessive &&
        descentNotIncreasing &&
        predictedStopEstimateStable;

    if (predictedStopEstimateValid) {
        emergencyHoverEstimatedStopAltitudeCm = predictedStopAltitudeCm;
        emergencyHoverEstimatedStopAltitudeValid = true;
    } else {
        emergencyHoverEstimatedStopAltitudeValid = false;
    }

    if (captureCandidate) {
        if (emergencyHoverCaptureStartedAtUs == 0) {
            emergencyHoverCaptureStartedAtUs = nowUs;
        }
        if (cmpTimeUs(nowUs, emergencyHoverCaptureStartedAtUs) >= AUTONOMOUS_MODE_CAPTURE_CONFIRM_US) {
            brakePulseActive = false;
            emergencyHoverTargetAltitudeCm = predictedStopAltitudeCm;
            emergencyHoverStopCaptured = true;
            emergencyHoverStableStartedAtUs = 0;
#ifdef USE_ALTITUDE_HOLD
            setAltitudeHoldTarget(emergencyHoverTargetAltitudeCm);
#endif
        }
    } else if (!emergencyHoverStopCaptured) {
        emergencyHoverCaptureStartedAtUs = 0;
    }
    previousDescentVelocityMps = descentVelocityMps;

    if (emergencyHoverStopCaptured) {
        brakePulseActive = false;
    }

    const float brakeVelocityBlend = descentVelocityMps > AUTONOMOUS_MODE_BRAKE_EXIT_MPS ? 1.0f : 0.0f;
    const float brakeDropBlend = autonomousModeSmoothStep01(
        (altitudeDropM - AUTONOMOUS_MODE_BRAKE_START_DROP_M) /
        (AUTONOMOUS_MODE_BRAKE_FULL_DROP_M - AUTONOMOUS_MODE_BRAKE_START_DROP_M)
    );
    const bool brakeAllowed =
        !emergencyHoverStopCaptured &&
        attitudeReadyForBrake &&
        !noLongerDescending;
    const float brakeBlend = brakeAllowed ?
        fmaxf(brakeVelocityBlend, brakeDropBlend) :
        0.0f;

    const float activeAltitudeDropM = fmaxf(0.0f, (emergencyHoverTargetAltitudeCm - currentAltitudeCm) * 0.01f);
    const float activeAltitudeErrorM = (emergencyHoverTargetAltitudeCm - currentAltitudeCm) * 0.01f;
    const float hoverThrottle = autonomousAircraftHoverThrottle();
    float throttle = hoverThrottle;

    if (!emergencyHoverStopCaptured) {
        if (!emergencyHoverBrakeSettled) {
            throttle = brakePulseActive ?
                AUTONOMOUS_MODE_BRAKE_FAST_THROTTLE :
                AUTONOMOUS_MODE_BRAKE_FAST_THROTTLE * brakeBlend;

            if (!attitudeReadyForBrake) {
                throttle = fmaxf(throttle, autonomousAircraftMinThrottle());
                if (getMaxAbsTiltDeg() > AUTONOMOUS_MODE_LEVEL_RECOVERY_GUARD_DEG) {
                    throttle = fmaxf(throttle, autonomousAircraftLevelRecoveryThrottle());
                }
            }
        } else {
            throttle = AUTONOMOUS_MODE_BRAKE_FAST_THROTTLE * brakeBlend;

            if (brakeBlend > 0.0f && activeAltitudeDropM >= AUTONOMOUS_MODE_DROP_ASSIST_MAX_M) {
                throttle = fmaxf(throttle, autonomousAircraftMaxRecoveryThrottle());
            }

            if (climbVelocityMps > AUTONOMOUS_MODE_CAPTURE_MAX_CLIMB_MPS) {
                throttle = fminf(
                    throttle,
                    hoverThrottle - climbVelocityMps * AUTONOMOUS_MODE_CLIMB_D_PER_MPS
                );
            }
        }
    } else {
        const float altitudeAssistM = fmaxf(activeAltitudeErrorM, 0.0f);
        const float altitudeAboveTargetM = fmaxf(-activeAltitudeErrorM, 0.0f);
        const float climbSuppressionM = climbVelocityMps > AUTONOMOUS_MODE_SETTLE_VEL_CM_S * 0.01f ?
            altitudeAboveTargetM :
            0.0f;
        const float descentBrakeMps = activeAltitudeErrorM >= -AUTONOMOUS_MODE_HOLD_DESCENT_BRAKE_WINDOW_M ?
            descentVelocityMps :
            0.0f;
        throttle = hoverThrottle +
            altitudeAssistM * AUTONOMOUS_MODE_HOLD_ASSIST_P_PER_M -
            climbSuppressionM * AUTONOMOUS_MODE_HOLD_DESCENT_P_PER_M +
            descentBrakeMps * AUTONOMOUS_MODE_DESCENT_D_PER_MPS -
            climbVelocityMps * AUTONOMOUS_MODE_HOLD_CLIMB_D_PER_MPS;

        if (currentAltitudeCm >= emergencyHoverTargetAltitudeCm - AUTONOMOUS_MODE_CEILING_MARGIN_CM &&
            verticalVelocityCmS > AUTONOMOUS_MODE_SETTLE_VEL_CM_S) {
            const float climbBlend = autonomousModeSmoothStep01(
                (climbVelocityMps - AUTONOMOUS_MODE_SETTLE_VEL_CM_S * 0.01f) /
                AUTONOMOUS_MODE_BRAKE_EXIT_MPS
            );
            throttle = fminf(
                throttle,
                hoverThrottle * (1.0f - climbBlend) +
                    autonomousAircraftConvergenceMinThrottle() * climbBlend
            );
        }
    }

    const bool needAttitudeAuthority = getMaxAbsTiltDeg() > AUTONOMOUS_MODE_HOVER_STABLE_TILT_DEG;
    const bool capturedAboveTargetAndClimbing = emergencyHoverStopCaptured &&
        currentAltitudeCm >= emergencyHoverTargetAltitudeCm - AUTONOMOUS_MODE_CEILING_MARGIN_CM &&
        climbVelocityMps > AUTONOMOUS_MODE_SETTLE_VEL_CM_S * 0.01f;
    const float capturedMinThrottle = needAttitudeAuthority ?
        autonomousAircraftAttitudeMinThrottle() :
        autonomousAircraftConvergenceMinThrottle();
    const float minThrottle = emergencyHoverStopCaptured ?
        (capturedAboveTargetAndClimbing ? autonomousAircraftConvergenceMinThrottle() : capturedMinThrottle) :
        autonomousAircraftConvergenceMinThrottle();
    const float maxThrottle = (!emergencyHoverStopCaptured && !emergencyHoverBrakeSettled) ?
        1.0f :
        autonomousAircraftMaxRecoveryThrottle();
    emergencyHoverThrottle = fminf(fmaxf(throttle, minThrottle), maxThrottle);

#if ENABLE_SIMULATOR
    static timeUs_t nextEmergencyHoverDebugAtUs;
    if (nextEmergencyHoverDebugAtUs == 0 || cmpTimeUs(nowUs, nextEmergencyHoverDebugAtUs) >= 0) {
        printf(
            "[AUTONOMOUS_HOVER] t=%u alt=%.1fcm target=%.1fcm pred=%.1fcm vv=%.1fcm/s tilt=%.1f drop=%.2f dV=%.2f throttle=%.3f raw=%.3f min=%.3f captured=%d stable=%d pulse=%d brkDone=%d seen=%d att=%d start=%d stop=%d noDesc=%d notInc=%d climbOk=%d cand=%d\n",
            (unsigned int)nowUs,
            (double)currentAltitudeCm,
            (double)emergencyHoverTargetAltitudeCm,
            (double)predictedStopAltitudeCm,
            (double)verticalVelocityCmS,
            (double)getMaxAbsTiltDeg(),
            (double)altitudeDropM,
            (double)descentVelocityDeltaMps,
            (double)emergencyHoverThrottle,
            (double)throttle,
            (double)minThrottle,
            emergencyHoverStopCaptured ? 1 : 0,
            emergencyHoverStable ? 1 : 0,
            brakePulseActive ? 1 : 0,
            emergencyHoverBrakeSettled ? 1 : 0,
            emergencyHoverDescentSeen ? 1 : 0,
            attitudeReadyForBrake ? 1 : 0,
            brakeShouldStart ? 1 : 0,
            descentNearlyStopped ? 1 : 0,
            noLongerDescending ? 1 : 0,
            descentNotIncreasing ? 1 : 0,
            climbNotExcessive ? 1 : 0,
            captureCandidate ? 1 : 0
        );
        nextEmergencyHoverDebugAtUs = nowUs + 200000;
    }
#endif

    const bool minimumRecoveryTimePassed =
        cmpTimeUs(nowUs, emergencyHoverStartedAtUs) >= AUTONOMOUS_MODE_MIN_RECOVERY_US;
    const bool verticalMotionStopped =
        fabsf(verticalVelocityCmS) <= AUTONOMOUS_MODE_SETTLE_VEL_CM_S;

    const float hoverAltitudeErrorCm = emergencyHoverTargetAltitudeCm - currentAltitudeCm;
    const bool hoverStableCandidate =
        emergencyHoverStopCaptured &&
        minimumRecoveryTimePassed &&
        fabsf(hoverAltitudeErrorCm) <= AUTONOMOUS_MODE_HOVER_STABLE_ALT_ERROR_CM &&
        fabsf(verticalVelocityCmS) <= AUTONOMOUS_MODE_HOVER_STABLE_VEL_CM_S &&
        getMaxAbsTiltDeg() <= AUTONOMOUS_MODE_HOVER_STABLE_TILT_DEG;

    if (hoverStableCandidate) {
        if (emergencyHoverStableStartedAtUs == 0) {
            emergencyHoverStableStartedAtUs = nowUs;
        }
        if (cmpTimeUs(nowUs, emergencyHoverStableStartedAtUs) >= AUTONOMOUS_MODE_HOVER_STABLE_CONFIRM_US) {
            emergencyHoverStable = true;
#ifdef USE_ALTITUDE_HOLD
            setAltitudeHoldTarget(emergencyHoverTargetAltitudeCm);
#endif
            missionPhase = AUTONOMOUS_MISSION_HOVER_READY;
        }
    } else {
        emergencyHoverStableStartedAtUs = 0;
        emergencyHoverStable = false;
        if (emergencyHoverStopCaptured) {
            missionPhase = AUTONOMOUS_MISSION_DROP_RECOVERY;
        }
    }

    if (emergencyHoverDescentSeen && emergencyHoverStopCaptured && minimumRecoveryTimePassed && verticalMotionStopped) {
        if (emergencyHoverSettledStartedAtUs == 0) {
            emergencyHoverSettledStartedAtUs = nowUs;
        }
        if (cmpTimeUs(nowUs, emergencyHoverSettledStartedAtUs) >= AUTONOMOUS_MODE_SETTLE_CONFIRM_US) {
            missionPhase = AUTONOMOUS_MISSION_HOVER_READY;
            return emergencyHoverStable;
        }
    } else {
        emergencyHoverSettledStartedAtUs = 0;
    }

    return false;
}

static bool autonomousModeCommandActive(void)
{
    return autonomousControlAccepted;
}

static bool autonomousReleaseCommandActive(void)
{
    return rcData[DROP_RELEASE_COMMAND_CHANNEL] > DROP_RELEASE_COMMAND_THRESHOLD;
}

static bool autonomousModeEntryCommandRawActive(void)
{
    return rcData[DROP_MODE_COMMAND_CHANNEL] > DROP_MODE_COMMAND_THRESHOLD;
}

static bool autonomousModeExternalExitRequested(void)
{
    return autonomousModeOwnsFlightControl() &&
        failsafeIsReceivingRxData() &&
        !autonomousReleaseCommandActive();
}

static void autonomousModeReleaseControl(void)
{
    positionCancelAltitudeStatePreservation();
    autonomousControlAccepted = false;
    autonomousExitLatched = true;
    hoverRequested = false;
    emergencyHoverActive = false;
    emergencyHoverThrottle = 0.0f;
    emergencyHoverTargetAltitudeCm = 0.0f;
#ifdef USE_ALTITUDE_HOLD
    clearAltitudeHoldTarget();
#endif
    emergencyHoverAltitudeValid = false;
    emergencyHoverDescentSeen = false;
    emergencyHoverStopCaptured = false;
    emergencyHoverStable = false;
    emergencyHoverBrakeSettled = false;
    emergencyHoverCaptureStartedAtUs = 0;
    emergencyHoverStableStartedAtUs = 0;
    emergencyHoverBrakeSettledStartedAtUs = 0;
    emergencyHoverEstimatedStopAltitudeCm = 0.0f;
    emergencyHoverEstimatedStopAltitudeValid = false;
    brakePulseActive = false;
    emergencyHoverBrakePulseSeen = false;
    previousDescentVelocityMps = 0.0f;
    missionPhase = AUTONOMOUS_MISSION_IDLE;
}

void autonomousModeUpdate(const timeUs_t nowUs)
{
#if ENABLE_SIMULATOR
   static uint32_t cnt = 0;                                 // 调试计数器
   if ((cnt++ % 1000) == 0) {                              // 大约每1000次打印一次
        printf(
            "state=%d, accSensor=%d, accUpdated=%d, accCalDone=%d, armed=%d, accMag=%.3f\n",
            (int)state,                                      // 当前状态机状态
            sensors(SENSOR_ACC) ? 1 : 0,                    // 是否检测到加速度计
            acc.isAccelUpdatedAtLeastOnce ? 1 : 0,          // 加速度计是否至少更新过一次
            accIsCalibrationComplete() ? 1 : 0,             // 加速度计校准是否完成
            ARMING_FLAG(ARMED) ? 1 : 0,                     // 当前是否已经解锁
            (double)acc.accMagnitude                         // 当前三轴合加速度模长
        );

    }
#endif


    {
    if (bootStartedAtUs == 0) {      // 第一次进入状态机更新
        bootStartedAtUs = nowUs;     // 记录模块真正开始运行的时刻
    }

    autonomousPrintZDiag(nowUs);
    
    /*
     * 功能关闭时直接进入DISABLED。
     */
    if (!AUTONOMOUS_MODE_ENABLED) {
        state = AUTONOMOUS_MODE_DISABLED;
        return;
    }

    if (!autonomousModeEntryCommandRawActive()) {
        autonomousExitLatched = false;
    }

    if (!autonomousControlAccepted && autonomousModeEntryCommandRawActive() && !autonomousExitLatched) {
        autonomousControlAccepted = true;
    }

    const bool autonomousFlightState =
        state == AUTONOMOUS_MODE_LEVEL_RECOVERY ||
        state == AUTONOMOUS_MODE_EMERGENCY_HOVER ||
        state == AUTONOMOUS_MODE_HOVER_ACTIVE;
    if (autonomousFlightState && !ARMING_FLAG(ARMED)) {
        changeState(AUTONOMOUS_MODE_ABORTED, nowUs);
        updateSuccessMarkerDebug();
        return;
    }

    if (autonomousModeExternalExitRequested()) {
        autonomousModeReleaseControl();
        changeState(AUTONOMOUS_MODE_WAIT_READY, nowUs);
        updateLatestGpsSnapshot((uint32_t)(nowUs / 1000U));
        return;
    }

    /*
     * DONE和ABORTED为锁存状态。
     *
     * 一旦成功或终止，本次上电不再重新触发，除非收到明确强制退出。
     */
    if (state == AUTONOMOUS_MODE_HOVER_ACTIVE ||
        state == AUTONOMOUS_MODE_ABORTED) {
        updateSuccessMarkerDebug();
        return;
    }

    /*
     * 投放模式由外部指令显式选择。
     * 未进入投放模式时，本状态机不检测释放，也不尝试自动解锁。
     */
    if (!autonomousModeCommandActive()) {
        if (state != AUTONOMOUS_MODE_WAIT_READY) {
            changeState(AUTONOMOUS_MODE_WAIT_READY, nowUs);
        }
        updateLatestGpsSnapshot((uint32_t)(nowUs / 1000U));
        return;
    }

    /*
     * 如果飞机已通过其他方式解锁，
     * 自主模式状态机也认为任务完成。
     */
    if (ARMING_FLAG(ARMED) &&
        state != AUTONOMOUS_MODE_LEVEL_RECOVERY &&
        state != AUTONOMOUS_MODE_EMERGENCY_HOVER) {
        requestLevelRecovery(nowUs);
        return;
    }

    /*
     * 获取毫秒时间，供GPS数据年龄检查使用。
     */
    const uint32_t nowMs =(uint32_t)(nowUs / 1000U);       // 把微秒转换为毫秒


    switch (state) {

    case AUTONOMOUS_MODE_DISABLED:
        /*
         * 功能关闭状态不执行任何动作。
         */
        break;

    case AUTONOMOUS_MODE_WAIT_READY:

        /*
         * 系统或传感器还未准备好时继续等待。
         */
        if (!systemReady()) {
            return;
        }

        /*
         * 上电后必须经过设定的稳定时间。
         */
        if (cmpTimeUs(
                nowUs,
                bootStartedAtUs
            ) < DROP_STARTUP_STABLE_US) {
            return;
        }

        /*
         * 系统准备完成，进入等待释放状态。
         */
        changeState(
            AUTONOMOUS_MODE_WAIT_RELEASE,
            nowUs
        );
        break;

    case AUTONOMOUS_MODE_WAIT_RELEASE:

       /*
       * 未收到释放指令前，不检测自由落体。
       * 这样没有 Gazebo/FDM 输入导致 accMag=0 时，也不会误触发。
       */
      if (!autonomousReleaseCommandActive()) {
          updateLatestGpsSnapshot(nowMs);
          break;
      }

      /*
       * 收到释放指令后，才开始缓存GPS并检测自由落体。
       */
      
        updateLatestGpsSnapshot(nowMs);

#if defined(USE_ACC)

        /*
         * acc.accMagnitude表示三轴合加速度模长，
         * 通常以1g的倍数表示。
         *
         * 例如：
         * 静止时约为1.0
         * 自由落体时接近0
         *
         * 必须核对当前版本accMagnitude的实际单位。
         */
        if (acc.accMagnitude <
            DROP_FREEFALL_ENTER_G) {

            /*
             * 这里就是“释放瞬间候选时刻”。
             *
             * 后续确认释放成功后，
             * 截止时间仍从此时刻开始计算。
             */
            freefallCandidateStartedAtUs = nowUs;

            /*
             * 冻结释放前最后一个有效GPS速度。
             *
             * 进入确认状态后，不再让后续GPS数据
             * 覆盖释放前速度快照。
             */
            releaseGpsSnapshot =
                latestGpsSnapshot;

            /*
             * 进入释放持续时间确认状态。
             */
            changeState(
                AUTONOMOUS_MODE_CONFIRM_RELEASE,
                nowUs
            );
        }

#endif
        break;

    case AUTONOMOUS_MODE_CONFIRM_RELEASE:

#if defined(USE_ACC)

        /*
         * 如果合加速度重新高于退出阈值，
         * 说明低加速度没有连续保持。
         *
         * 可能是瞬时冲击、振动或快速移动，
         * 因此取消本次释放候选。
         */
        if (acc.accMagnitude >
            DROP_FREEFALL_EXIT_G) {

            /*
             * 丢弃本次冻结的GPS速度快照。
             */
            releaseGpsSnapshot.valid = false;

            /*
             * 返回等待释放状态。
             */
            changeState(
                AUTONOMOUS_MODE_WAIT_RELEASE,
                nowUs
            );
            break;
        }

        /*
         * accMagnitude持续低于阈值达到确认时间，
         * 认定无人机已经被释放。
         */
        if (cmpTimeUs(
                nowUs,
                freefallCandidateStartedAtUs
            ) >= DROP_FREEFALL_CONFIRM_US) {

            releaseAltitudeValid = isAltitudeAvailable();
            releaseAltitudeCm = releaseAltitudeValid ? getAltitudeCmControl() : 0.0f;
            releaseControlAltitudeCm = releaseAltitudeCm;
            emergencyHoverLowestLocalAltitudeCm = 0.0f;

            releaseInitialCondition.velocityDownMps = 0.0f;
            releaseInitialCondition.pitchDeg = 0.0f;
            releaseInitialCondition.rollDeg = 0.0f;
            releaseInitialCondition.yawRateDps = 0.0f;
            releaseInitialCondition.valid = false;
            releaseYawDeg = attitude.values.yaw * 0.1f;
            releaseYawValid = true;

            /*
             * 根据冻结的GPS快照或最坏值，
             * 选择释放瞬间向下初速度。
             */
            releaseVelocityDownMps =
                selectReleaseDownVelocityMps();

            /*
             * 根据释放高度、截止高度和初速度，
             * 计算从释放瞬间到截止的允许时间。
             */
            const timeDelta_t deadlineOffsetUs =
                calculateDeadlineOffsetUs(
                    releaseVelocityDownMps
                );

            /*
             * 没有足够安全窗口时立即终止。
             */
            if (deadlineOffsetUs <= 0) {
                changeState(
                    AUTONOMOUS_MODE_ABORTED,
                    nowUs
                );
                break;
            }

            /*
             * 最晚解锁申请时刻必须从
             * “首次检测到低加速度”的时刻开始计算。
             *
             * 不能从确认完成的nowUs开始，
             * 否则会多计算180ms。
             */
            armDeadlineAtUs =
                freefallCandidateStartedAtUs +
                deadlineOffsetUs;

            /*
             * 进入重试状态后立即允许第一次申请。
             */
            nextAttemptAtUs = nowUs;

            /*
             * 清零申请次数。
             */
            attemptCount = 0;

            /*
             * 进入有限解锁重试窗口。
             */
            changeState(
                AUTONOMOUS_MODE_AUTO_ARM,
                nowUs
            );
        }

#endif
        break;

    case AUTONOMOUS_MODE_AUTO_ARM:

        /*
         * 如果已经解锁成功，进入DONE。
         */
        if (ARMING_FLAG(ARMED)) {
            requestLevelRecovery(nowUs);
            break;
        }

        /*
         * 到达最晚解锁时刻后停止所有申请。
         */
        if (cmpTimeUs(
                nowUs,
                armDeadlineAtUs
            ) >= 0) {
            changeState(
                AUTONOMOUS_MODE_ABORTED,
                nowUs
            );
            break;
        }

        /*
         * 达到最大申请次数后停止。
         */
        if (attemptCount >=
            DROP_MAXIMUM_ATTEMPTS) {
            changeState(
                AUTONOMOUS_MODE_ABORTED,
                nowUs
            );
            break;
        }

        /*
         * 出现永久性故障时立即停止。
         */
        if (permanentFailurePresent()) {
            changeState(
                AUTONOMOUS_MODE_ABORTED,
                nowUs
            );
            break;
        }

        /*
         * 尚未到下一次允许申请的时间，
         * 本周期不调用tryArm()。
         */
        if (cmpTimeUs(
                nowUs,
                nextAttemptAtUs
            ) < 0) {
            break;
        }

        /*
        * 先安排下一次申请时间。
        *
        * 这样即使tryArm()立即失败，
        * 也不会在同一主循环中连续调用。
        */
        nextAttemptAtUs =
         nowUs +
          DROP_RETRY_INTERVAL_US;          // 设置下一次允许申请解锁的时刻

        /*
        * 记录本次申请次数。
        */
        attemptCount++;                      // 测试阶段用于确认每150ms增加一次

#if ENABLE_SIMULATOR
        printf(
            "[AUTONOMOUS_MODE] attempt=%u, acc=%.3f, deadline=%u us\n",
            (unsigned int)attemptCount,                      // 当前申请次数
            (double)acc.accMagnitude,                        // 当前三轴合加速度
            (unsigned int)armDeadlineAtUs                    // 最晚申请时刻
        );                                                   // 输出到SITL终端
#endif

        /*
         * 投放模式使用专用解锁路径。
         * 常规模式的tryArm()限制保持不变；这里仅旁路飞手/RC相关限制。
         */
        autonomousPrintDiag(nowUs, "before_try_autonomous_arm");
        if (releaseAltitudeValid && isAltitudeAvailable()) {
            positionPreserveAltitudeStateOnNextArm();
        } else {
            positionCancelAltitudeStatePreservation();
        }
        tryAutonomousArm();
        autonomousPrintDiag(nowUs, "after_try_autonomous_arm");

        /*
         * 检查飞机是否已经通过其他方式解锁。
         */
        if (ARMING_FLAG(ARMED)) {
            requestLevelRecovery(nowUs);
        }

        /*
         * tryArm()返回后检查实际解锁状态。
         */
        if (ARMING_FLAG(ARMED)) {
            requestLevelRecovery(nowUs);
        }
        break;

    case AUTONOMOUS_MODE_LEVEL_RECOVERY:
        updateLevelRecovery(nowUs);
        updateSuccessMarkerDebug();
        break;

    case AUTONOMOUS_MODE_EMERGENCY_HOVER:
        if (updateEmergencyHoverClosedLoop(nowUs)) {
            emergencyHoverActive = false;
            emergencyHoverThrottle = 0.0f;
            missionPhase = AUTONOMOUS_MISSION_HOVER_READY;
            changeState(AUTONOMOUS_MODE_HOVER_ACTIVE, nowUs);
        }
        updateSuccessMarkerDebug();
        break;

    case AUTONOMOUS_MODE_HOVER_ACTIVE:
        /*
         * 成功状态已在函数开头锁存，持续刷新调试标志。
         */
        updateSuccessMarkerDebug();
        break;

    case AUTONOMOUS_MODE_ABORTED:
        /*
         * 终止状态已在函数开头锁存。
         */
        break;

    default:
        /*
         * 理论上不应进入未知状态。
         *
         * 为安全起见，未知状态直接终止。
         */
        changeState(
            AUTONOMOUS_MODE_ABORTED,
            nowUs
        );
        break;
    }
    }
}

autonomousModeState_e autonomousModeGetState(void)
{
    return state;                   // 返回当前状态
}

bool autonomousModeShouldHoldArmed(void)
{
    return autonomousModeCommandActive() &&
        (state == AUTONOMOUS_MODE_LEVEL_RECOVERY ||
         state == AUTONOMOUS_MODE_EMERGENCY_HOVER ||
         state == AUTONOMOUS_MODE_HOVER_ACTIVE);
}

bool autonomousModeShouldForceHover(void)
{
    return autonomousModeCommandActive() && ARMING_FLAG(ARMED) && hoverRequested;
}

bool autonomousModeShouldForcePositionHold(void)
{
    return autonomousModeCommandActive() &&
        ARMING_FLAG(ARMED) &&
        hoverRequested &&
        (emergencyHoverStable || state == AUTONOMOUS_MODE_HOVER_ACTIVE);
}

bool autonomousModeOwnsFlightControl(void)
{
    return autonomousModeCommandActive() &&
        (state == AUTONOMOUS_MODE_AUTO_ARM ||
         state == AUTONOMOUS_MODE_LEVEL_RECOVERY ||
         state == AUTONOMOUS_MODE_EMERGENCY_HOVER ||
         state == AUTONOMOUS_MODE_HOVER_ACTIVE);
}

bool autonomousModeShouldSuppressRunawayTakeoff(void)
{
    return autonomousModeCommandActive() &&
        state == AUTONOMOUS_MODE_LEVEL_RECOVERY;
}

bool autonomousModeShouldBypassRxLossFailsafe(void)
{
    return autonomousModeOwnsFlightControl();
}

uint8_t autonomousModeGetAttemptCount(void)
{
    return attemptCount;             // 返回当前解锁申请次数
}

float autonomousModeGetReleaseVelocityDownMps(void)
{
    return releaseVelocityDownMps;   // 返回用于计算的释放向下速度
}

bool autonomousModeHasEmergencyThrottleOverride(void)
{
    return autonomousModeCommandActive() && ARMING_FLAG(ARMED) && emergencyHoverActive;
}

float autonomousModeGetEmergencyThrottle(void)
{
    if (!autonomousModeCommandActive() || !ARMING_FLAG(ARMED) || !emergencyHoverActive) {
        return 0.0f;
    }

    return emergencyHoverThrottle;
}


bool autonomousModeIsHoverStable(void)
{
    return autonomousModeCommandActive() && ARMING_FLAG(ARMED) && emergencyHoverStable;
}

void autonomousModeNotifyExternalNavigationActive(void)
{
    if (!autonomousModeCommandActive() || !ARMING_FLAG(ARMED) || !emergencyHoverStable) {
        return;
    }

    missionPhase = AUTONOMOUS_MISSION_EXTERNAL_PATH;
}

static float wrapYawErrorDeg(const float errorDeg)
{
    float wrapped = errorDeg;
    while (wrapped > 180.0f) {
        wrapped -= 360.0f;
    }
    while (wrapped < -180.0f) {
        wrapped += 360.0f;
    }
    return wrapped;
}

bool autonomousModeGetAttitudeRateSetpoint(const int axis, float *rateSetpointDps)
{
    if (!rateSetpointDps ||
        !autonomousModeCommandActive() ||
        !ARMING_FLAG(ARMED) ||
        (state != AUTONOMOUS_MODE_LEVEL_RECOVERY &&
         state != AUTONOMOUS_MODE_EMERGENCY_HOVER)) {
        return false;
    }

    if (axis == FD_YAW) {
        if (!releaseYawValid) {
            return false;
        }
        const float currentYawDeg = attitude.values.yaw * 0.1f;
        const float yawErrorDeg = wrapYawErrorDeg(releaseYawDeg - currentYawDeg);
        *rateSetpointDps = constrainf(
            yawErrorDeg * AUTONOMOUS_MODE_YAW_HOLD_P_DPS_PER_DEG,
            -AUTONOMOUS_MODE_YAW_HOLD_LIMIT_DPS,
            AUTONOMOUS_MODE_YAW_HOLD_LIMIT_DPS
        );
        return true;
    }

    /*
     * Roll/pitch now use the official Angle/Horizon path in pid.c.
     * Autonomous mode only keeps yaw anchored during recovery.
     */
    UNUSED(axis);
    return false;
}

