# Autonomous Drop Session - 2026-07-29

这份文档是下一次会话的直接入口。明天先完整读取本文件，再继续工作。

## 最高优先级协作规则

- 必须一步一步修改。
- 每一次代码修改前，先向用户说明：
  - 本次只修改什么问题；
  - 涉及哪些文件；
  - 具体逻辑如何变化；
  - 预期结果；
  - 编译和仿真验证方法。
- 必须等待用户明确批准后才能修改。
- 完成当前一步并汇报结果后，下一步再次询问。
- 不要把多个控制问题合并到一次修改中。
- 只读检查和日志分析可以先进行，但不能借此顺带修改代码。

## 仓库状态

- 仓库：`/home/y/betaflight-y`
- 分支：`master`
- 当前 HEAD：`69caa0ba2335b8a6ee0d1e853433970486c53c8c`
- remote：`git@github.com:Y-2003/betaflight-y.git`
- 工作区有大量未提交修改，不能 reset、checkout 或覆盖。
- 当前已跟踪源码差异 patch（不包含未跟踪文件）：
  - `session_artifacts_2026-07-29/current_worktree.patch`
- 未跟踪的仿真日志、CSV 和图片已作为独立文件保存在同一归档目录。
- 当前 git status：
  - `session_artifacts_2026-07-29/current_git_status.txt`
- 不要再次同步官方源码，除非用户明确要求。
- 不要删除现有日志、CSV、图片或 BFL 文件，除非用户明确要求。

## 今天开始时的代码基线

当前控制功能来自此前生成四合一图像时的版本，主要参数：

- 脉冲油门：`0.75`
- 脉冲减速结束阈值：`1.0 m/s`
- 调平完成角度：`5 deg`
- 调平最短时间：`100 ms`
- 脉冲结束确认：`40 ms`
- capture 确认：`20 ms`
- 悬停稳定确认：`200 ms`
- roll/pitch 使用官方 Angle 逻辑。
- state 6 capture 前有自定义 GPS 水平速度闭环。
- state 7 强制官方 ALT HOLD / POS HOLD 接管。

状态定义：

- state 1：等待系统准备；
- state 2：等待释放；
- state 3：确认自由落体；
- state 4：自动解锁；
- state 5：快速调平；
- state 6：紧急悬停和脉冲减速；
- state 7：普通悬停接管；
- state 8：终止。

## 今天确认的核心问题

### 1. 解锁时 Z 坐标被重置

释放确认发生在未解锁状态，记录高度约 `1005.5 cm`。自动解锁后，
`calculateEstimatedAltitude()` 调用 `positionEstimatorResetZ()`，将 Kalman
高度和竖直速度清零，但紧急悬停目标仍保留解锁前的高度。

修复前日志出现：

```text
alt=-10.3cm target=1005.5cm vv=-116.1cm/s
alt=5.4cm   target=1005.5cm vv=89.9cm/s
```

这证明控制器混用了释放前绝对高度和解锁后局部高度。

### 2. 飞控竖直速度与 Gazebo 真值严重不一致

修复 Z 连续性后，坐标问题消失，但速度误判仍存在：

```text
state 6 first sample:
alt=992.5cm target=1001.1cm vv=-71.5cm/s throttle=0.750

about 200ms later:
alt=994.1cm target=990.5cm vv=-4.9cm/s captured=1
```

飞控认为下降基本停止并 capture，但 Gazebo 真值仍继续加速下落。

### 3. state 7 仍然过早

修复后的仿真结果：

- Gazebo 最大下沉速度：`-2.061 m/s`
- 最大下沉速度发生在 5 mm trigger 后约 `1.876 s`
- 最低点：相对释放高度 `-1.995 m`
- 最低点发生在 5 mm trigger 后约 `2.216 s`
- 飞控在达到真实最大下沉速度前就已经 capture 并进入 state 7。
- state 7 后仍向上失控，Gazebo 最终因位置数值过大触发 ODE assertion。

因此现在不能继续调 `0.75` 或 `1.0 m/s`；必须先解决速度信息错误。

## 今天已完成的第一步修改

目标：仅让自主解锁保持 Z 高度和竖直速度连续，不影响普通手动解锁。

修改文件：

- `src/main/flight/position.c`
- `src/main/flight/position.h`
- `src/main/flight/autonomous_mode.c`

实现：

- 新增一次性 `preserveAltitudeStateOnNextArm` 标志。
- 自主解锁调用 `tryAutonomousArm()` 前置位。
- 真正发生 disarmed -> armed 时消费该标志，跳过：
  - `positionEstimatorResetZ()`
  - `positionResetAltitudeState()`
- 普通手动解锁仍执行原来的重置。
- 自主流程 abort 或外部退出时取消未消费标志，防止影响后续普通解锁。

验证：

- `make -C /home/y/betaflight-y TARGET=SITL -j2` 成功。
- 10 m 水平静止释放仿真完成。
- 高度从修复前的 `-10.3 / 1005.5 cm` 坐标混用变成
  `992.5 / 1001.1 cm`，证明 Z 连续性修复生效。
- 此步不能回退，除非新的证据证明设计有问题。

## 持久化仿真文件

归档目录：

`/home/y/betaflight-y/session_artifacts_2026-07-29`

修复前基线：

- `baseline_before_preserve_z_sitl.log`
- `baseline_before_preserve_z_release.log`
- `baseline_before_preserve_z_truth.csv`
- `0729-1809(0;0,0)-baseline.png`

第一步修复后：

- `step1_preserve_z_sitl.log`
- `step1_preserve_z_release.log`
- `step1_preserve_z_truth.csv`

原始世界文件：

`session_artifacts_2026-07-26/autonomous_drop_brake_tuning/mark5_level_10m_brake090_lowconv_noground.sdf`

## 后续修改规划

以下每一步都必须单独向用户说明并得到批准。

### 第二步：定位竖直速度错误，只增加 SITL 诊断

计划：

- 暂不修改任何控制参数和状态转换。
- 同时记录同一 SITL 时间下的：
  - 原始虚拟 GPS `velD`；
  - GPS 高度；
  - 原始气压计高度；
  - Kalman Z 高度和速度；
  - autonomous 使用的高度和速度；
  - 油门、state、capture 标志。
- 将 SITL 状态事件与 Gazebo CSV 使用明确事件对齐。
- 确定误差进入点是 `gps_virtual.c`、位置估计融合、传感器时间戳，还是仅日志对时。

这一步是下一次会话首先需要询问用户批准的内容。

### 第三步：只修复已定位的速度数据源

- 若 GPS 单位、符号或时间戳错误，只修 `gps_virtual.c`。
- 若 Kalman 融合延迟或数据有效性错误，只修位置估计器。
- 若传感器输入正确而控制读取了错误字段，只修改控制读取路径。
- 修改方案必须根据第二步证据决定，不能提前猜测。

### 第四步：修复脉冲结束、capture 和 state 7 判定

- 只有经过验证的下降速度真正降到可控范围后才能结束脉冲。
- capture 必须确认速度趋势和停点估计稳定。
- state 7 必须发生在真实止跌和稳定悬停之后。
- 不使用针对单次 10 m 仿真的特值补丁。

### 第五步：实现无扰悬停接管

- state 6 到官方 ALT HOLD / POS HOLD 的目标、油门和积分状态应连续。
- 在官方控制输出准备好之前不能直接清除紧急油门覆盖。
- 检查 capture 后水平速度闭环和 yaw 保持是否中断。

### 第六步：校准执行器模型后再调参数

- 记录油门命令之外的真实电机转速或等效推力响应。
- 核对 Gazebo 电机从静止到有效推力的时间。
- 校准 hover throttle、最大推重比和脉冲油门。
- 在数据源和状态切换正确前，不调整 `0.75`、`1.0 m/s`。

### 第七步：逐项回归

- 10 m，静止，pitch=0，roll=0。
- 10 m，静止，pitch=10，roll=0。
- 不同释放速度和姿态。
- 对比最低掉高、最大下沉速度、稳定时间、水平位移和 state 7 时刻。

## 图像输出规则

- 文件名：`日期-时间(释放速度;pitch,roll).png`
- 四张图纵向排列：
  1. 相对高度；
  2. roll/pitch/yaw；
  3. 水平位移；
  4. 竖直速度。
- 时间以夹具释放为 `t=0 s`，显示完整绝对秒数。
- 高度和竖直速度 Y 轴限制为 `-10..10`，超出部分裁剪。
- 关键虚线必须区分真实记录和估算值。
- 不要把跨进程估算时刻标成精确事件。

## 明天开始时的操作

1. 读取本文件。
2. 读取 `step1_preserve_z_sitl.log` 中的 state 4 到 state 7。
3. 确认没有遗留 Gazebo/SITL 进程。
4. 向用户重新说明第二步诊断计划并等待批准。
5. 未获批准前不要修改代码。

STM32 路径规划和“已进入悬停”指令继续延后，直到 state 7 确实代表稳定悬停。
