# 两个 Lua 脚本的实现过程与验证方法

2026-11-22 已检查实际脚本、Lua 绑定、参数存储和 C++ 混控器，并完成主机 Lua 行为测试及三次不解锁的 SITL 启动验证。

## 1. 哪些新增参数参与矩阵

只有 `VT8_` 这一组进入当前 Lua 矩阵计算：1 个 `VT8_CFGREV`，加 8 台电机各 6 项 `X/Y/Z/ROT/TE/YE`，合计 49 个。`Q_ENABLE`、`Q_FRAME_CLASS=15`、`SCR_ENABLE` 决定是否启用该路径。`CAN_D1_UC_TLT_*` 用于角度映射、控制盒发送和锁止，不由这个脚本拿来生成矩阵。

```mermaid
flowchart TD
    A[Lua 注册 49 个 VT8_ 参数] --> B[AP_Param 载入已保存值或使用默认值]
    B --> C[Lua 校验几何、旋向、效能和偏航平衡]
    C --> D[Lua 计算八台电机的 R/P/Y 原始因子]
    D --> E[Lua 绑定调用 C++ add_motor_raw]
    E --> F[C++ init 8 并归一化因子]
    F --> G[C++ 每周期进行混控、限幅及输出]
```

## 2. vt8_parameterized_matrix.lua 如何实现

源码路径为 `ROMFS_custom/scripts/vt8_parameterized_matrix.lua`。

1. `param:add_table(91, "VT8_", 49)` 创建脚本参数组，`add_param()` 注册各项，`Parameter(name)` 绑定句柄。
2. C++ 的 [AP_Param.cpp](../libraries/AP_Param/AP_Param.cpp) 中 `AP_Param::add_param()` 调用 `set_default()` 和 `load()`，因此有保存值时使用保存值。XML 只补地面站描述，不创建参数，也不执行计算。
3. 脚本调用 `handle:get()` 读取参数并先验证全部电机：坐标上限、X/Y 非同时近零、ROT 为 ±1、TE/YE 在 0.05～2.0、存在 X/Y 力臂，以及 `abs(sum(ROT×YE)) <= 0.05`。无效时发 `VT8 CONFIG ERROR` 并抛错。
4. FRD 坐标为 X 前、Y 右、Z 下，单位 mm。每台电机的原始系数为：

```text
Roll_i     = -(Y_i / max_j(abs(Y_j))) * TE_i
Pitch_i    =  (X_i / max_j(abs(X_j))) * TE_i
Yaw_i      = ROT_i * YE_i
Throttle_i = 1.0
```

X/Y 表示 FRD 坐标，Yaw 表示偏航系数。Z 仅登记和校验，未参与此静态垂直推力矩阵。TE/YE 是控制效能，基础油门因子仍为 1。

5. `MotorsMatrix:add_motor_raw(i-1, R, P, Y, i)` 通过 [bindings.desc](../libraries/AP_Scripting/generator/description/bindings.desc) 的 `AP_MotorsMatrix` 绑定，写入真实 C++ 对象；`i-1` 是逻辑电机索引，`i` 是电机测试顺序。它们不直接指定实体 SERVO 输出口。
6. `set_throttle_factor(i-1, 1)` 设置油门因子，`MotorsMatrix:init(8)` 确认电机数并调用 C++ `normalise_rpy_factors()`。每个控制轴按其最大绝对值归一化到 ±0.5。最终数组和示例结果见 [矩阵核对](matrix.md)。
7. 设置机架字符串 `VT8-PARAM-R1` 并发出 `VT8 Matrix R1 loaded: FRD mm, equal base PWM`。脚本没有定时回调，至此结束。后续 [AP_MotorsMatrix.cpp](../libraries/AP_Motors/AP_MotorsMatrix.cpp) 的 `output_armed_stabilizing()` 使用这些数组完成实时混控。

因此该方案是“Lua 启动时计算、C++ 持续使用”的静态矩阵。修改参数要重启；飞行中没有按空速、倾转角或故障自动重算矩阵的功能。不要用 Lua 脚本重启代替整机重启，已经初始化的 Matrix 会拒绝重新添加电机/设置油门因子。

电机输出口必须单独设置 `SERVOx_FUNCTION=Motor1～Motor8` 并核对。`Q_FRAME_CLASS=15` 在 QuadPlane 中跳过默认通道分配，不能假定注册八个逻辑电机就已经配置好八路实体输出。

脚本的范围与平衡检查也不等于验证真实机体动力学、控制分配矩阵秩、重心、实测推力和倾转后的控制效能。这些需要独立验证。

## 3. vtol_flight_status.lua 做什么

源码为 [vtol_flight_status.lua](../ROMFS_custom/scripts/vtol_flight_status.lua)。它持续运行，每次请求 500 ms 后再次调度；模式、解锁状态和推断阶段发生变化时立即发地面站文本，每 60 次回调发一条汇总，标称间隔约 30 s。

| 功能 | 实现 |
|---|---|
| 模式报告 | 读取 `vehicle:get_mode()`，转换为 MANUAL、FBWA、AUTO、QLOITER 等名称；未列出的编号显示 UNKNOWN |
| 解锁报告 | 读取 `arming:is_armed()`，发送 ARMED/DISARMED |
| 阶段推断 | 综合模式、`get_likely_flying()`、当前任务命令和倾转输出 PWM，标记起飞、悬停、前后转换、固定翼或降落等阶段 |
| 任务识别 | AUTO 中将任务号 84 识别为 VTOL 起飞、85 识别为 VTOL 降落 |
| 周期汇总 | 发出模式、阶段、是否解锁、是否可能在飞、估计空速及倾转 PWM；缺少空速或倾转输出时显示 NA |

`SRV_Channels:get_output_pwm(41)` 中的 41 是 MotorTilt 功能号，不是 SERVO41。文本前缀为 `VTOL:`，严重级别为 INFO（6）。

脚本只使用状态读取和 `gcs:send_text()`；没有参数写入、切换模式、解锁、电机/舵机命令、任务修改或机械锁止功能，也不读取 ServoAUX 的四路反馈。它能辅助观察流程，不能作为转换完成或机械锁止的判据。

阶段标签有以下限制：

- PWM 阈值硬编码为 1250 和 1850，默认方向是假设 PWM 越大越向前；没有按实际 SERVO MIN/MAX/REVERSED 校准。
- 中间 PWM 小于上次读数时标记回转换，否则标记正转换。已复现：`1900 → 1600 → 1600` 会依次显示固定翼、回转换、正转换，暂停变化会丢失原方向。
- Q 模式或 AUTO 的 VTOL 任务分支优先，阶段名称是启发式显示；它不直接读取 Plane 内部的 transition 完成状态或四路机械角度。
- 约 30 s 是 60 次回调累计；调度延迟时实际时间会更长。空速来自估计值，不保证是真实空速传感器读数。

## 4. 验证流程与历史问题记录

从仓库根目录执行：

```bash
./waf plane -j2
python3 m9_docs/verify_docs.py
```

主机侧应运行生产 Lua 脚本，检查参数注册、几何和旋向校验、错误配置拒绝及混控 API 调用；测试替身不能代替 C++/HAL 集成检查。

构建 SITL 后应保持未解锁，先检查矩阵初始化和参数回读，再覆盖默认配置、保存参数后的重启及非法矩阵配置。记录错误时区分脚本报错、矩阵初始化失败和状态报告脚本是否继续运行。2026-11-22 的历史检查曾覆盖 49 个参数、8 台电机、参数保存重启和非法 ROT 拒绝；这些旧结果只用于说明曾采用的检查流程，最终代码状态应在后续仿真中重新核实。

启动检查只证明地面软件初始化链，不代表 M9 飞行动力学、矩阵实机效果或板级构建通过。旧的临时日志和机器可读结果不随本过程说明保留。

## 5. 还需要怎样验证最终输出

上述检查已证明实际 Lua 注册参数、持久化读参、调用 C++ 初始化和拒绝错误配置的链路；还没有在运行中的 C++ 对象上采样最终归一化数组，也没有让 M9 飞行或连接机构。

要直接核对最终数组，可在另一个调试构建中使用 GDB：在 `AP_MotorsMatrix::normalise_rpy_factors()` 处断下，执行 `finish` 后检查当前对象的 `_roll_factor[0]@8`、`_pitch_factor[0]@8`、`_yaw_factor[0]@8` 和 `_throttle_factor[0]@8`，与矩阵表逐项比对。必须在完成初始化之后检查，而不是只在 add_motor_raw 后取值。原始数组没有现成的 MAVLink 参数或 Lua getter，看到 Matrix loaded 不能代替数组采样。

在已确认匹配的 M9 SITL 模型上，再测试悬停、各轴正负输入、过渡和固定翼推进；记录姿态、控制输入及 RCOU/电机输出，排除限幅和输出配置造成的误判。当前缺失历史 tiltocta 入口的问题仍见 [M9-003](issues_and_validation.md)。最后在无桨实机逐台核对电机顺序、方向、输出口及机构反馈；这些仍为待验证。
