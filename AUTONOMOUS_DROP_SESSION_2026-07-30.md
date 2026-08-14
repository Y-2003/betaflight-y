# Autonomous Drop Session - 2026-07-30

这份文档用于重启后的会话恢复。继续工作前先完整读取本文件和
`AUTONOMOUS_DROP_SESSION_2026-07-29.md`。

## 最高优先级原则

- 最终目标是提高仿真真实性，不是为了让单次仿真结果好看。
- 飞控代码不能迁就仿真；优先修正动力学、传感器、时序和测试夹具。
- 不要调整快速刹车脉冲 `0.75`。
- 不要调整刹车退出阈值 `1.0 m/s`。
- 每次代码修改前必须向用户说明问题、文件、逻辑、预期结果和验证方法，等待明确批准。
- 一次只处理一个问题。
- 工作区有大量已有修改和日志，禁止 reset、checkout、覆盖或删除。

## 仓库状态

- 仓库：`/home/y/betaflight-y`
- 分支：`master`
- HEAD：`69caa0ba2 Add autonomous drop hover mode`
- 与 `origin/master` 一致，但工作区有 13 个已跟踪源码文件修改以及大量未跟踪日志和脚本。
- 本次审查没有修改飞控或仿真代码。
- `git diff --check` 通过。
- Python 仿真脚本 `py_compile` 通过。
- `make -B TARGET=SITL -j2` 强制全量编译通过，输出：
  - `obj/main/betaflight_SITL.elf`
  - `obj/betaflight_2026.6.0-alpha_SITL`
- 尚未编译指定真机 target，因为当前会话没有确认具体 target。

## 已确认正确的边界

以下修改目前没有发现让飞控迁就仿真的问题：

- `autonomous_mode.c::systemReady()` 已恢复真实加速度计首次更新要求：
  `acc.isAccelUpdatedAtLeastOnce`。
- `position_estimator.c` 已移除 GPS `velD` 对 Z Kalman 速度的直接融合。
- `gpsVelDownCmS` 只用于 `POSITION_Z_DIAG` 日志。
- Z 诊断均受 `ENABLE_SIMULATOR` 或环境变量保护。
- 自主解锁前仅在释放高度有效且当前高度仍可用时调用
  `positionPreserveAltitudeStateOnNextArm()`；否则取消保持。
- 普通手动解锁仍执行原来的 Z 状态重置。

## 2026-07-30 完整审查发现

### 1. 高风险：刹车速度插值浮点除零

文件：`src/main/flight/autonomous_mode.c`，约 1076 行。

当前公式：

```c
(descentVelocityMps - AUTONOMOUS_MODE_BRAKE_EXIT_MPS) /
(AUTONOMOUS_MODE_BRAKE_FULL_MPS - AUTONOMOUS_MODE_BRAKE_EXIT_MPS)
```

但两个常量都是 `1.0f`，分母恒为零。大多数样本会得到正负无穷并经
`constrainf()` 退化成突变开关；恰好在阈值处可能产生 `NaN`。

下一步应优先单独修复此问题，但保持用户指定的：

- 快速脉冲油门 `0.75`
- 脉冲退出阈值 `1.0 m/s`

修改前必须先提出具体方案并等待批准。

### 2. 高风险：自主接管期间关闭 runaway-takeoff 保护

文件：`src/main/fc/core.c`，约 1372 行。

`!autonomousModeOwnsFlightControl()` 使自主接管期间完全跳过 Betaflight
runaway-takeoff 自动断电检测。这是真机行为，不是 SITL 专用代码。

空中解锁和快速调平可能使原保护误报，因此不能简单恢复；但当前没有
自主模式专用的失控检测替代。需要单独设计并验证：姿态发散、电机顺序错误、
陀螺仪方向错误或持续饱和时如何安全退出。不能为了仿真不断电而关闭保护。

### 3. 高风险：闭环动力模型反推飞控公式

文件：`src/test/sitl/drop_auto_arm_closed_loop.py`，约 81-85 行。

模型按注释直接反算飞控的 `sqrt(TWR)` 关系：

```python
twr = min((effective_motor / hover_throttle) ** 2, max_twr)
```

这形成循环验证，属于仿真迁就飞控。后续应换成独立于控制器的执行器模型：

- 实测或厂家数据形成的油门/RPM/推力曲线；
- ESC、电机和桨的启动/响应延迟；
- 电池电压和压降；
- 怠速与停转行为；
- 机体质量和阻力数据。

当前新增的一阶电机滞后和阻力比瞬时模型更好，但仍不能作为真实控制性能证明。

### 4. 中风险：虚拟 GPS 仍有跨线程撕裂帧

文件：`src/main/io/gps_virtual.c`，约 58-95 行。

写线程逐字段修改 `gpsVirtualData`，读线程直接复制整个结构体。原子
`updateCount` 只能发布一次完成的更新，不能阻止下一帧写入与当前读取重叠。
需要 seqlock、双缓冲或互斥机制。

### 5. 中风险：SITL X 轴加速度符号改动影响所有桥接器

文件：`src/platform/SIMULATOR/sitl.c`，约 410-414 行。

X 轴从原来的取反改为不取反，而 Y/Z 仍取反。若这是 Gazebo 坐标修正，
应受 `ENABLE_GAZEBO_BRIDGE` 控制；当前也改变 Legacy/X-Plane/RealFlight 路径。

### 6. 中风险：虚拟磁场东/西方向不一致

文件：`src/platform/SIMULATOR/sitl.c`，约 470-475 行。

注释写 `2-degree east declination`，但 NWU 坐标中的 `fieldW` 使用正值
`71.5f`，代表 West 分量。该值还影响非 Gazebo 路径，存在航向回归风险。

### 7. 中风险：SITL 强制 motorIdle 为零

文件：`src/main/config/config.c`，约 295-297 行。

此改动受 `ENABLE_SIMULATOR` 保护，不影响真机固件，但降低仿真真实性。
正确方向是让执行器模型处理真实怠速、停转和重新启动，而不是在飞控配置层清零。

### 8. 低风险：真机路径存在未保护的 printf

文件：`src/main/flight/autonomous_mode.c`。

约 490、1299、1665 行的状态、周期和解锁尝试打印未受
`ENABLE_SIMULATOR` 保护，会进入真机控制代码并影响时序/固件体积。

### 9. 低风险：dV 诊断始终接近零

`previousDescentVelocityMps` 在打印前已被赋成当前值，因此日志中的
`descentVelocityMps - previousDescentVelocityMps` 基本恒为零。只影响诊断，
但会妨碍 capture 趋势分析。

## 最新闭环仿真

文件：

- `session_artifacts_2026-07-30/step7_closed_loop_lagged_sitl.log`
- `session_artifacts_2026-07-30/step7_closed_loop_lagged_feed.log`
- `session_artifacts_2026-07-30/step7_closed_loop_lagged_truth.csv`

模型参数变化：

- 电机一阶滞后 `motor_tau=0.12 s`
- 最大推重比默认值从 9 降为 4
- 线性阻力 `0.12 1/s`
- 二次阻力 `0.04 1/m`

对比旧模型，新模型消除了油门变化后瞬时约 5.25g 净上加速度：

- 旧 `step6_closed_loop_stable9` 最大净上加速度约 `51.48 m/s^2`
- 新 `step7_closed_loop_lagged` 最大净上加速度约 `29.62 m/s^2`
- 新模型最低高度约 `3.217 m`（释放高度 `5 m`）
- 最大有效电机量约 `0.705`

但此次运行没有证明稳定悬停：

- 有效真值记录结束前状态一直是 state 6，未进入 state 7。
- 估计高度和速度出现持续大幅上下振荡。
- 真值 feeder 在约 `15.8 s` 结束，SITL 继续运行到约 `24 s`。
- feeder 结束后的日志没有新 FDM/GPS/气压计输入，不能用于控制效果判断。

## 下一次会话的执行顺序

1. 读取本文件和 7 月 29 日留档。
2. 查看 `git status --short`，确认没有用户在重启期间新增冲突修改。
3. 不改代码，先向用户说明第 1 项除零问题的单步修复方案。
4. 等待用户明确批准。
5. 修复时保持 `0.75` 和 `1.0 m/s` 不变，并增加边界测试或可验证日志。
6. 编译和闭环验证后汇报，再询问是否继续处理 runaway-takeoff 安全边界。
7. 后续优先修仿真执行器和传感器模型，不以调飞控参数美化结果。

## 环境注意事项

- 普通沙箱命令经常失败：`bwrap: loopback: Failed RTM_NEWADDR: Operation not permitted`。
- 只读和构建命令可能需要用户批准后在沙箱外执行。
- 此前 `apply_patch` 在该环境可能因相同 bwrap 问题失败；不要用危险命令规避。
- 不要删除现有 BFL、CSV、图片、日志或归档目录。
