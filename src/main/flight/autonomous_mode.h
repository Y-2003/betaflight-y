#pragma once

#include <stdbool.h>
#include <stdint.h>                 // 提供uint8_t等固定宽度整数类型
#include "common/time.h"            // 提供timeUs_t和Betaflight时间比较接口

/*
 * 自主模式状态。
 */
typedef enum {
    AUTONOMOUS_MODE_DISABLED = 0,     // 功能关闭
    AUTONOMOUS_MODE_WAIT_READY,       // 等待系统准备
    AUTONOMOUS_MODE_WAIT_RELEASE,     // 等待释放
    AUTONOMOUS_MODE_CONFIRM_RELEASE,  // 确认释放
    AUTONOMOUS_MODE_AUTO_ARM,          // 空中自动解锁
    AUTONOMOUS_MODE_LEVEL_RECOVERY,    // 解锁后快速调平
    AUTONOMOUS_MODE_EMERGENCY_HOVER,   // 紧急悬停恢复
    AUTONOMOUS_MODE_HOVER_ACTIVE,      // 普通悬停已接管
    AUTONOMOUS_MODE_ABORTED           // 解锁终止
} autonomousModeState_e; 

/*
 * 初始化自主模式状态机。
 */
void autonomousModeInit(void);

/*
 * 周期更新自主模式状态机。
 *
 * currentTimeUs：Betaflight当前时间，单位为微秒。
 */
void autonomousModeUpdate(timeUs_t currentTimeUs);

/*
 * 以下查询函数用于调试、模式接入和Blackbox记录。
 */
autonomousModeState_e autonomousModeGetState(void);
bool autonomousModeShouldHoldArmed(void);
bool autonomousModeShouldForceHover(void);
bool autonomousModeShouldForcePositionHold(void);
bool autonomousModeOwnsFlightControl(void);
bool autonomousModeShouldSuppressRunawayTakeoff(void);
bool autonomousModeShouldBypassRxLossFailsafe(void);
uint8_t autonomousModeGetAttemptCount(void);
float autonomousModeGetReleaseVelocityDownMps(void);
bool autonomousModeHasEmergencyThrottleOverride(void);
float autonomousModeGetEmergencyThrottle(void);
bool autonomousModeIsHoverStable(void);
void autonomousModeNotifyExternalNavigationActive(void);
bool autonomousModeGetHorizontalVelocityAngleTarget(int axis, float *angleTargetDeg);
bool autonomousModeGetAttitudeRateSetpoint(int axis, float *rateSetpointDps);
