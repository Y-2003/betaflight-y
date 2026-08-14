# Autonomous Drop Session - 2026-07-31

## 工作区

- 仓库：`/home/y/betaflight-y`
- 分支：`master`
- 工作区原本已有大量用户修改、未跟踪日志、BFL 和历史存档。
- 禁止 reset、checkout、覆盖或删除这些现有内容。
- 本次结束时没有残留 `betaflight_SITL` 或 `drop_auto_arm_closed_loop.py` 进程。
- `git diff --check` 通过。

## 今天完成的代码与结论

### 1. 虚拟 GPS 多线程帧一致性

文件：`src/main/io/gps_virtual.c`

- 在 `ENABLE_SIMULATOR_MULTITHREAD` 下增加静态 pthread 互斥锁。
- 同一把锁保护完整 GPS 帧写入和读取复制。
- `updateCount` 语义保持不变。
- SITL 编译及正常姿态、固定 15 deg 回归通过。

### 2. Gazebo 加速度 X 轴符号

文件：`src/platform/SIMULATOR/sitl.c`

- Gazebo 分支不再对加速度 X 轴取反。
- X-Plane/RealFlight legacy 分支继续取反。
- `TARGET=SITL` 和 `CONFIG=SITL_X_PLANE` 均强制编译通过。
- 正常姿态进入 state 6；固定 15 deg 约 800 ms 后进入 state 8。

### 3. 虚拟磁场 East/West 符号

文件：`src/platform/SIMULATOR/sitl.c`

- `fieldW` 恢复为 `-71.5f`，与注释中的 2 deg East 和 NWU West-positive 定义一致。
- level 实测 RAW IMU mag 为 `(2047,-72,-3547)`。
- level 实测 MSP yaw 为 `358.00 deg`。
- 正常姿态和固定 15 deg 保护回归通过，数值无 NaN/Inf。

### 4. 删除 SITL 专用 motorIdle 清零

文件：`src/main/config/config.c`

已删除此前的临时实验覆盖：

```c
#if ENABLE_SIMULATOR
    motorConfigMutable()->motorIdle = 0;
#endif
```

该实验只略微降低过旧 Gazebo 模型的爬升，没有解决根因。当前闭环 plant 已按每个电机命令平方计算推力，并包含 `motor_tau=0.12 s`，因此应接收飞控真实怠速。

注意：删除后 `src/main/config/config.c` 与 Git 基线一致，所以该文件不再显示为 modified。这是今天已批准并完成的预期结果，不要重新加入覆盖。

## motorIdle 验证结果

### 编译

- `make -B TARGET=SITL -j2`：通过。
- `make -B CONFIG=SITL_X_PLANE -j2`：通过。
- Makefile 不允许同时指定 `TARGET` 和 `CONFIG`；正确的 X-Plane 命令只指定 `CONFIG`。

### 干净默认配置

在独立 `/tmp/betaflight-idle-check.W61v9o` 目录、没有仓库 EEPROM 的情况下查询：

```text
motor_idle = 550
```

仓库 `eeprom.bin` 未被 SITL 打开或改写。测试前后 SHA-256 均为：

```text
19b94a4ccae53a15c8440b6cc537ff8bb22ffe13271ccbf0d806f7f963608290
```

### 普通 AUX 解锁零油门

仅在 `/tmp` EEPROM 副本中加入标准 AUX1 ARM 映射，实测：

```text
disarmed=0.000000,0.000000,0.000000,0.000000
armed_idle=0.055000,0.055000,0.055000,0.055000
disarmed_after=0.000000,0.000000,0.000000,0.000000
```

这确认默认 `motor_idle=550` 最终作为 5.5% 电机命令发送给 plant。

### 正常姿态闭环

- state 4 -> 5：`11827780 us`
- state 5 -> 6：`11927780 us`
- 调平阶段：`100.000 ms`
- 结束时：state 6，`armed=1`
- CSV 行数：360
- 最低高度：`3.652674 m`
- 最大高度：`6.741374 m`
- 电机范围：`0.000000 .. 0.763000`
- NaN/Inf：0

恢复真实怠速后最大电机值从旧基线约 0.750 变为 0.763，属于预期输出映射变化。不要为了保持旧曲线回调飞控参数。

### 固定 15 deg 闭环保护

- state 4 -> 5：`11834012 us`
- state 5 -> 8：`12634520 us`
- 超时保护间隔：`800.508 ms`
- 随后 `armed=0`，四电机持续为 0。
- CSV 行数：360
- 电机范围：`0.000000 .. 0.480000`
- NaN/Inf：0

## 持久化测试产物

目录：`session_artifacts_2026-07-31/`

- `step11_motor_idle_normal_sitl.log`
- `step11_motor_idle_normal_feed.log`
- `step11_motor_idle_normal_truth.csv`
- `step11_motor_idle_pitch15_sitl.log`
- `step11_motor_idle_pitch15_feed.log`
- `step11_motor_idle_pitch15_truth.csv`
- `step11_motor_idle_armed_idle_sitl.log`
- `step11_motor_idle_armed_idle_feed.log`

关键 SHA-256：

```text
fbfbb6f0884e89e8b5e7e66bd3ae4d7ff764e27b0b3862aeb4ad267861d01c55  step11_motor_idle_normal_sitl.log
53934fdb130f1ec5d510a341e5bf2005c127fd3755c1f777a8ea751ceb1dab71  step11_motor_idle_normal_truth.csv
ea7d44e53a4ff7c81c3d79c92d39e2c37ac0ea0684f2a3f0e95f6f09a7e57457  step11_motor_idle_pitch15_sitl.log
fe1447996a72ab155e0e534f234ad6c56aae923bd7a310bb8094153595875624  step11_motor_idle_pitch15_truth.csv
bdf4c8e6b0eaf51d990c6166b232c5e1e1037ed5ce040d1b4875c197ce23e9bd  step11_motor_idle_armed_idle_sitl.log
63cefae014e4d5bdd84282aabeaccf7e9ec7cccb482086feeb26ed4fd841b02f  step11_motor_idle_armed_idle_feed.log
```

## 明天从这里继续

### 下一项：真机路径未保护的 printf

只读诊断已经完成，尚未获批，尚未修改代码。

文件：`src/main/flight/autonomous_mode.c`

已定位三处会进入真机实时路径的直接打印：

1. `changeState()` 中的状态迁移 `printf`，当前约 492 行。
2. `autonomousModeUpdate()` 中每约 1000 次循环的浮点状态 `printf` 及 `cnt`，当前约 1298 行。
3. 自动解锁重试路径中的 attempt `printf`，当前约 1674 行。

其他诊断打印已有 `#if ENABLE_SIMULATOR` 保护。

拟议的最小改动：

- 只用 `#if ENABLE_SIMULATOR` 包住上述三段和调试计数器。
- 不改变日志文本、状态机、控制参数或调用顺序。
- SITL 保留当前日志；真机编译时完全移除这些格式化和输出调用。

拟议验证：

- `make -B TARGET=SITL -j2`
- `make -B CONFIG=SITL_X_PLANE -j2`
- `make -B CONFIG=SPEEDYBEEF405V4 -j2`
- 正常姿态与固定 15 deg 闭环回归
- `git diff --check`

明天必须先向用户重新说明这一单项并获得明确批准，然后才能改代码。

## 后续排队问题

按一次一个问题处理：

1. dV 日志更新顺序。
2. 飞控竖直估计与闭环真值失配。

## 继续遵守的约束

- 每次只处理一个问题。
- 改代码前说明问题、文件、逻辑、预期和验证，并等待明确批准。
- 不调整快速刹车油门 `0.75`。
- 不调整退出阈值 `1.0 m/s`。
- 飞控不能迁就仿真；优先提高执行器、传感器和 plant 的真实性。
- 不删除现有日志、BFL、CSV、历史存档或仓库 EEPROM。
- 普通命令可能因 `bwrap: loopback: Failed RTM_NEWADDR` 失败，需要获准在沙箱外运行。
- `apply_patch` 也可能被同一错误拦截；已批准改动可使用等价 `git apply -` 备用流程。

## 当前关键文件哈希

```text
bef149a9992d8025866927c14f346f8a956f6d5090a18c71444c4f109dd82290  src/main/io/gps_virtual.c
0a5bc14c358030e7bd05a96e4f8635e7a4b58f0bf6b1333f24620a8d61034aa5  src/platform/SIMULATOR/sitl.c
7586e45b3261745e193d44ae712b03298acff604974acf5f322c66654cbab902  src/main/config/config.c
26ef21098bfc05463947b27cd0b3fd7b1a39b334afbb9e0825621f0d6e634a5a  src/main/flight/autonomous_mode.c
228abbf3bdad13c43d152d86ea08105da6a7fbea9cb4c734f0a7b71e134a507c  src/test/sitl/drop_auto_arm_closed_loop.py
19b94a4ccae53a15c8440b6cc537ff8bb22ffe13271ccbf0d806f7f963608290  eeprom.bin
```
