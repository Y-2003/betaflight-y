# Autonomous Drop Session - 2026-07-30 Night Checkpoint

明天先读取本文件，再读取 AUTONOMOUS_DROP_SESSION_2026-07-30.md 和
AUTONOMOUS_DROP_SESSION_2026-07-29.md。仓库是 /home/y/betaflight-y。

## 本轮已完成

### 1. 刹车插值除零

- 快速刹车油门仍为 0.75。
- 退出阈值仍为 1.0 m/s。
- 零宽度插值已改成显式阈值判断。
- SITL 编译和闭环日志无 NaN/Inf。

### 2. runaway-takeoff 安全边界

- 仅 state 5 快速调平期间抑制官方 runaway 检测。
- 800 ms 内未调平至 5 deg 以内，按 runaway 原因断电并进入 state 8。
- state 6/7 恢复官方保护。
- 自主飞行意外失去 armed 后锁存 ABORTED。
- 正常 0 deg：约 101 ms 后 state 5 -> 6，保持 armed。
- 固定 15 deg：约 800.085 ms 后 state 5 -> 8，armed=0，电机归零。
- 旧验证日志前缀：session_artifacts_2026-07-30/step9_runaway_。

相关源文件：

- src/main/flight/autonomous_mode.c
- src/main/flight/autonomous_mode.h
- src/main/fc/core.c
- src/test/sitl/drop_auto_arm_closed_loop.py

### 3. 闭环动力模型取消循环验证

只修改了未跟踪测试脚本 src/test/sitl/drop_auto_arm_closed_loop.py。

已删除：

- --hover-throttle
- --max-twr
- (effective_motor / hover_throttle) ** 2 反推公式

当前 plant 参数来自现有 Gazebo MARK5 模型：

- 质量 0.690 kg
- 4 个旋翼
- 满输出角速度 1500 rad/s
- 单旋翼推力系数 7.6e-6，F = k * omega^2
- 四个电机分别一阶滤波后按角速度平方求和
- 电机时间常数仍为 0.12 s
- 线性/二次阻力仍为 0.12 1/s 和 0.04 1/m

独立推导结果：

- 悬停电机输出 0.314526
- 满输出最大推重比 10.108491

这消除了与飞控 0.30 悬停油门的代数自证循环。但 Gazebo 参数仍是第一版
机型估算，不等于 SPEEDX2 2107.5 + Gemfan 5136-3 + 6S 的真实推力台数据。

静态验证：py_compile 通过；悬停点为 1g；满输出 TWR 一致；非均匀四电机
按各自平方求和；旧参数和旧公式无残留。

有效正常姿态日志：

- session_artifacts_2026-07-30/step10_plant_normal_clean_sitl.log
- session_artifacts_2026-07-30/step10_plant_normal_clean_feed.log
- session_artifacts_2026-07-30/step10_plant_normal_clean_truth.csv

正常结果：state 5 约在 8.815 s 进入，随后进入 state 6，直到结束始终
armed=1；真值最低高度约 3.620 m，最大电机均值 0.750，数值全部有限。

有效固定 15 deg 日志：

- session_artifacts_2026-07-30/step10_plant_pitch15_sitl.log
- session_artifacts_2026-07-30/step10_plant_pitch15_feed.log
- session_artifacts_2026-07-30/step10_plant_pitch15_truth.csv

固定 15 deg 结果：state 5 为 8.829740 s，state 8 为 9.630620 s，间隔
800.880 ms；随后 armed=0，电机归零，数值全部有限。

不要把 normal、normal_retry、normal_sync 前缀的 step10 日志当成代码失败证据。
它们是进程未重叠、输出缓冲或 TCP 5761 残留造成的启动诊断。有效日志带
normal_clean 前缀。

关键 SHA-256：

228abbf3bdad13c43d152d86ea08105da6a7fbea9cb4c734f0a7b71e134a507c  drop_auto_arm_closed_loop.py
53dec65af9f6e802e87878bb408138eecb0e8d25e8c4b3a82bc469bdfbb5949c  normal_clean_sitl.log
9fc59c16298d5721c8bec2ef22c960e9947348ba508f8ef117e21f173f762252  normal_clean_truth.csv
01bfdb74ea8fcdd2145efdd30a2d528b40b1623a208da101d81ac324f942d45c  pitch15_sitl.log
585989d229848ee197412deb4d3165b9021b61049f07c6017c4c84ed95ecbf39  pitch15_truth.csv

## 明天从这里继续

当前下一项是虚拟 GPS 跨线程撕裂帧，尚未获得修改批准。

已确认问题：src/main/io/gps_virtual.c 中，SITL UDP 线程逐字段写
gpsVirtualData，飞控主循环同时复制整个结构体。updateCount 的 release/acquire
只保证已完成写入可见，不能阻止复制期间开始写下一帧，因此经纬度、高度和
速度可能混帧。裸 seqlock 对非原子字段仍是 C 数据竞争，不采用。

已提出的最小方案：

- 只修改 src/main/io/gps_virtual.c。
- 沿用虚拟陀螺、加速度计和 IMU 已使用的 ENABLE_SIMULATOR_MULTITHREAD +
  pthread_mutex_t 模式。
- 同一个互斥锁包住整帧写入和整帧复制。
- updateCount 仍只负责新鲜度。
- 不改接口、不改 gps_virtual.h、不新增源文件、不改真机路径。

修改前必须再次向用户说明并取得明确批准。验证计划：SITL 强制编译、
git diff --check、并发高频 FDM 压力检查（可用则加 ThreadSanitizer）、正常
0 deg 与固定 15 deg 闭环回归、检查无 NaN/Inf。

## 后续顺序

1. SITL X 轴加速度符号影响所有桥接器。
2. 虚拟磁场东西方向符号错误。
3. SITL 强制 motorIdle=0。
4. 真机路径未保护的 printf。
5. dV 日志更新顺序导致恒近零。
6. 估计竖直速度与真值失配、无法稳定进入 state 7。
7. 完整回归和指定真机 target 编译；当前仍未指定真机 target。

## 环境约束

- 工作区已有大量用户修改、未跟踪日志和留档，禁止 reset、checkout、覆盖或删除。
- 一次只处理一个问题；每次改代码前说明问题、文件、逻辑、预期和验证并等批准。
- 普通命令常因 bwrap loopback 失败，需要提权。
- apply_patch 也可能失败；已批准后才可用 git apply 安全回退。
- 飞控不能迁就仿真，优先提高仿真真实性。
