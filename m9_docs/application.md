# ZeroOneM9 应用层改动说明

本文档由根目录 readme.md 归并，2026-11-22 按当前工作区核对并修订。硬件定义、Bootloader 和 IMU 驱动暂不展开。维护入口见 [资料索引](README.md)，差异及验证范围见 [问题与验证记录](issues_and_validation.md)。

## 一、整体控制链

```text
Plane / QuadPlane 飞行状态
        │
        ├─ 八电机 VT8 Matrix（M1～M8）
        ├─ Plane 原生倾转输出（MotorTilt）
        └─ 一个 SERVO 输出作为倾转角度源
                 │
                 └─ AP_DroneCAN
                      ├─ 发送 2025 TiltServoCommand
                      ├─ 接收 2026 TiltServoFeedback
                      ├─ 自动锁止/解锁
                      ├─ MAVLink named float 遥测
                      └─ SAXC/SAXF 日志
```

这套改动面向八电机 QuadPlane：M1～M4 为固定垂直电机，M5～M8 为可倾转电机。固定翼阶段由翼面控制姿态，M5～M8 倾转后参与前飞推进。

## 二、DroneCAN ServoAUX 倾转控制

### 1. 自定义协议

新增 DSDL 文件：

- `libraries/AP_DroneCAN/dsdl/com/servoaux/2025.TiltServoCommand.uavcan`
- `libraries/AP_DroneCAN/dsdl/com/servoaux/2026.TiltServoFeedback.uavcan`

2025 命令包含四路位置和四路锁止字节；2026 反馈包含四路位置、电流、状态、故障和公共供电电压。

### 2. 参数和角度映射

相关参数位于 `AP_DroneCAN`：

- `CAN_Dx_UC_OPTION` bit11：启用 ServoAUX 倾转功能
- `TLT_MN` / `TLT_MX`：PWM 输出对应的 CAN 角度范围，单位 0.01°
- `TLT_RT`：倾转命令发送频率
- `TLT_BM`：指定一个 SERVO 输出作为角度源；为 0 时自动寻找 `MotorTilt`
- `TLT_RV`：四路角度反向位掩码
- `TLT_LK`：自动、强制解锁、强制锁止
- `TLT_P0`～`TLT_P3`：四路前向 90°位置反馈目标
- `TLT_ET`：90°位置允许误差；大于 0 时启用反馈到位检查

驱动读取一个 SERVO 输出的当前 PWM，根据该输出的 MIN/MAX 归一化，再映射到 `TLT_MN`～`TLT_MX`。四个控制盒通道默认发送相同角度，`TLT_RV` 只对指定通道取负，不会自动把行程反向成 `90° → 0°`。

### 3. 自动锁止状态机

`AP_Vehicle` 增加了 `servoaux_tilt_flight_state()`，Plane 中返回：

- `-1`：QuadPlane 或倾转功能不可用
- `0`：VTOL、辅助飞行或正在过渡
- `1`：过渡完成且软件倾转进度完全前向，允许自动锁止；这不是机械位置测量
- `2`：其他固定翼状态

自动模式下的策略是：

- VTOL 和过渡阶段发送解锁
- 完全前向的固定翼巡航阶段发送锁止
- 配置了 `TLT_ET` 时，必须等待四路反馈都新鲜、无故障、状态有效且到达各自目标位置
- 每次锁止状态变化发送 5 帧命令
- 反馈超过 500 ms 未更新时使反馈无效并告警；下一次反馈到达时，若此前没有反馈或间隔超过 500 ms，则清除已知锁止状态，并按当前状态重新决策锁止/解锁

巡航时若启用了端点检查但条件未满足，代码抑制新的锁/解锁决策，保留先前推断状态；不能解释为故障时主动解锁。已推断锁止且有历史发送角度时，命令保持先前角度。代码不等待“已解锁”反馈后才改变角度，实物动作需要单独验证。

这一逻辑由 Plane 和 `AP_DroneCAN` 直接完成，Lua 状态报告脚本不参与锁止决策。

### 4. 反馈、遥测和日志

2026 反馈处理包括：

- 位置换算为 mm
- 电流换算为 A
- 电压换算为 V
- 记录 `SAXF` 反馈日志
- 发送 `TLT00POS`～`TLT03POS`、`TLTVLT`、状态和故障等 MAVLink named float
- 反馈超过约 500 ms 未更新时发送超时警告
- 故障变化时发送地面站告警

2025 命令记录在 `SAXC` 日志中。地面站字段刷新频率低于 CAN 命令频率，不能用地面站显示刷新速度反推实际命令发送率。

## 三、八电机 VT8 Matrix

`ROMFS_custom/scripts/vt8_parameterized_matrix.lua` 在启动时创建并读取 `VT8_` 参数，然后生成八电机静态 Matrix。

脚本使用：

- FRD 坐标，单位 mm
- 每台电机的 X/Y/Z 位置
- 旋向 `ROT`
- Roll/Pitch 控制效能 `TE`
- Yaw 控制效能 `YE`

脚本会检查坐标有效性、旋向、控制效能范围和偏航平衡，然后调用 `MotorsMatrix:add_motor_raw()` 初始化矩阵。Z 坐标目前只保存，不参与垂直推力混控。`TE/YE` 是控制效能修正，不是基础油门 PWM 系数。

参数修改后需要重启。脚本中的坐标和效能是验证机示例，不能直接作为客户飞机最终定值。

### 计算结果在哪里、结果是什么

矩阵没有以一个单独的静态 `.cpp` 文件保存。它在 Lua 启动时由以下代码实时计算并写入 C++ 的 `AP_MotorsMatrix` 对象：

```text
ROMFS_custom/scripts/vt8_parameterized_matrix.lua:118-132
    roll_factor  = -(Y / max_abs_y) * TE
    pitch_factor =  (X / max_abs_x) * TE
    yaw_factor   =  ROT * YE
    MotorsMatrix:add_motor_raw(...)
```

写入后的实际存储位置是 `AP_MotorsMatrix` 内部的各电机 `_roll_factor[]`、`_pitch_factor[]`、`_yaw_factor[]` 等数组，相关实现位于：

```text
libraries/AP_Motors/AP_MotorsMatrix.cpp
libraries/AP_Motors/AP_MotorsMatrix.h
```

导入 [01 机架参数示例](parameters/01_ZeroOneM9_自定义机架矩阵示例.parm) 后（M5～M8 的 TE/YE 为 0.667；Lua 未配置时默认均为 1.0）：`max_abs_x=780 mm`、`max_abs_y=920 mm`，`THROTTLE_FACTOR=1.0`。因此 `add_motor_raw()` 得到的矩阵结果为：

| 电机 | Roll | Pitch | Yaw | Throttle | testing_order |
|---:|---:|---:|---:|---:|---:|
| M1 | +1.000 | +0.512821 | +1.000 | 1.000 | 1 |
| M2 | -1.000 | +0.512821 | -1.000 | 1.000 | 2 |
| M3 | -1.000 | -0.512821 | +1.000 | 1.000 | 3 |
| M4 | +1.000 | -0.512821 | -1.000 | 1.000 | 4 |
| M5 | +0.290 | +0.667 | -0.667 | 1.000 | 5 |
| M6 | -0.290 | +0.667 | +0.667 | 1.000 | 6 |
| M7 | -0.290 | -0.667 | -0.667 | 1.000 | 7 |
| M8 | +0.290 | -0.667 | +0.667 | 1.000 | 8 |

这张表是传给 `add_motor_raw()` 的原始混控因子，不是初始化结束后的数组值，也不是最终 PWM。`MotorsMatrix:init(8)` 会调用 `normalise_rpy_factors()`，分别将 Roll/Pitch/Yaw 按各轴最大绝对值归一化到 ±0.5，Throttle 按最大值归一化到 1。示例的归一化结果见 [矩阵核对表](matrix.md)。飞行时 C++ 混控器再把 collective、roll、pitch、yaw 输入按这些因子合成为每台电机输出。修改 `VT8_` 参数后，表中数值会随参数变化；必须重启脚本才能重新生成。

## 四、Lua 飞行状态报告

`ROMFS_custom/scripts/vtol_flight_status.lua` 是只读监视脚本，报告：

- 当前 Plane 模式
- 解锁/上锁状态
- VTOL、过渡、固定翼等阶段
- 空速
- MotorTilt PWM

它只发送地面站文本消息，不控制模式、电机、舵机、任务或锁止。自动锁止状态应以 `AP_DroneCAN` 的命令和 `SAXC/SAXF` 日志为准。

## 五、SITL 支持

原 README 记载曾新增 `tiltocta` 机架，并支持 `-tiltocta`，用于 M1～M4 固定、M5～M8 倾转的流程验证。这是历史描述。

2026-11-22 当前工作区的 `SIM_Frame.cpp`、`SIM_QuadPlane.cpp` 和 `vehicleinfo.py` 未检出 `tiltocta`，可见的是 DF200 模型及尚未提交的 SITL 改动。当前二进制也未证明对应此工作区源码，不能据此认定 M9 的仿真流程仍可复现。详见 [问题与验证记录](issues_and_validation.md)。

SITL 模型布局与 Lua 实机矩阵仍需分别核对电机序号、旋向和几何参数。

2026-12-08 追加：已核对源仓库和本仓库的 DF200 核心物理模型一致，更新参数并修复跨版本 GPS 注册问题。
当前 DF200 使用 `Q_FRAME_CLASS=15` 的静态八电机脚本；下文第八节动态混控比较仍是历史资料。
启动入口和验证结果见 [DF200 迁移说明](../docs/df200_sim_transfer.md) 与
[问题记录](issues_and_validation.md)，不代表历史 tiltocta 或 M9 实机已经验证。

## 六、配置和现场核对要点

1. `CAN_D1_UC_TLT_BM` 只能选择一个角度源。
2. `Q_TILT_MASK` 是电机掩码，不是 CAN 舵机掩码。
3. CAN Node ID、Himark Servo ID、通道号和 Data Type ID 是不同概念。
4. 四路同步命令不代表四路机械位置相同，必须逐路校准反馈目标。
5. 收到 2026 反馈不代表控制盒已经执行当前命令，还要结合机构动作和状态位确认。
6. `TLT_ET` 启用后，代码依赖状态字 `0x08` 等厂家协议定义，应通过实测确认。
7. 需要确认 `fully_fwd()`、`transition->complete()` 与实际机械 90°位置完全对应。
8. `AP_DRONECAN_SERVOAUX_SUPPORT` 受程序容量条件编译控制，功能是否生成取决于目标板容量。

## 七、主要文件

| 文件 | 作用 |
|---|---|
| `libraries/AP_DroneCAN/AP_DroneCAN.cpp/.h` | ServoAUX 命令、反馈、锁止、遥测和日志 |
| `libraries/AP_DroneCAN/dsdl/com/servoaux/` | 2025/2026 自定义 DroneCAN 数据类型 |
| `ArduPlane/Plane.h` | 向 DroneCAN 提供倾转飞行状态 |
| `ROMFS_custom/scripts/vt8_parameterized_matrix.lua` | 八电机参数化 Matrix |
| `ROMFS_custom/scripts/vtol_flight_status.lua` | VTOL 状态只读报告 |
| `libraries/SITL/SIM_Frame.cpp` | 历史 `tiltocta` 八电机仿真布局索引，当前工作区未检出 |
| `libraries/SITL/SIM_QuadPlane.cpp` | 历史 `-tiltocta` 识别入口，当前工作区未检出 |
| `参数/`、`说明书/` | 参数示例、Mission Planner 描述和现场测试流程 |

## 八、与 DF200 配置的比较（历史资料）

本节保留原 README 的设计对照，不代表当前工作区与外部 DF200 仓库均已验证；绝对路径为原环境索引。当前 SITL 状态以前述第五节和验证记录为准。

对比目录：`/home/codyqin/Desktop/git/ardupilot_1028/`。DF200 的应用层重点是大尺寸八旋翼倾转机的动力、气动和动态混控仿真；ZeroOneM9 的重点是实机控制盒协议、自动锁止和现场配置交付。

| 对比项 | ZeroOneM9 | DF200 |
|---|---|---|
| 主要目标 | 实机八电机 QuadPlane + 四路 ServoAUX 倾转控制盒 | DF200 八旋翼倾转机的 SITL、动力和飞行控制研究 |
| 电机矩阵 | `Q_FRAME_CLASS=15`，Lua 启动时一次性建立静态矩阵 | `Q_FRAME_CLASS=17`，使用 `Motors_dynamic`，Lua 可运行时反复更新系数 |
| 矩阵来源 | `vt8_parameterized_matrix.lua` 读取 `VT8_Mn_X/Y/Z/ROT/TE/YE` | `df200_motor_matrix.lua` 使用预先拟合的 BASE 系数和油门系数 |
| 动态调节 | 不按空速改变矩阵，主要依赖 Plane 原生倾转逻辑 | 按空速对 Roll/Pitch/Yaw 混控因子做线性 fade，并支持电机失效注入 |
| 倾转执行器 | 新增 2025/2026 自定义 DroneCAN 协议，四路同步位置和锁止命令 | 主要使用 ArduPilot 原生 `MotorTilt`/SERVO 输出，仓库文档重点是 Himark 翼面舵机 UAVCAN 2018/2019 协议 |
| 锁止机制 | 根据 Plane 状态和四路反馈到位情况自动发送 0x55/0xAA 锁止字节 | 关注过渡和动力分配，没有 ZeroOneM9 这套 ServoAUX 四路反馈锁止状态机 |
| SITL 模型 | 新增通用 `tiltocta` 八电机模型，几何较简化 | 有专门 `df200.json`、`SIM_DF200_OuterBench.h`、电机/动力/气动数据和大量试验文档 |
| 参数化程度 | 参数表由 Lua 创建，适合换机体几何后重新填写 | 主要使用 DF200 已标定的几何、惯量、推力和气动数据库 |
| 运行时可靠性 | 静态矩阵初始化成功后不依赖 Lua 持续运行 | 动态矩阵依赖 Lua 持续刷新；脚本停止后会冻结在最后一次混控系数 |

### 1. 矩阵设计差异

ZeroOneM9 采用静态 `MotorsMatrix`。脚本只在启动时检查参数并调用 `add_motor_raw()`，因此适合“几何和控制效能确定后固定运行”的实机配置。它把坐标、旋向和效能参数暴露给用户，强调重新装机时可标定。

DF200 使用 `MOTOR_FRAME_DYNAMIC_SCRIPTING_MATRIX`。其 Lua 脚本通过 `motor_factor_table()` 和 `Motors_dynamic:load_factors()` 更新 C++ 混控表，以实现随空速衰减控制轴权限。混控计算本身仍在 C++ 的 `AP_MotorsMatrix` 中完成，Lua 只负责更新系数表；但动态方案更依赖脚本线程、脚本路径和运行时调度。

### 2. 倾转控制差异

ZeroOneM9 将“角度命令”和“机械锁止”都纳入 DroneCAN 应用协议。一个 SERVO PWM 被映射为四路 CAN 角度，四路反馈再用于判断是否允许固定翼阶段锁止。这解决的是控制盒有独立协议、独立反馈和刹车/锁止状态的实机问题。

DF200 的资料主要围绕电机倾转几何、动力标定、过渡时的混控衰减、气动系数和 SITL 验证。它更关注飞行器在过渡过程中的动力分配和姿态控制，不包含 ZeroOneM9 的四路控制盒反馈闭环。

### 3. SITL 和验证深度差异

ZeroOneM9 的 `tiltocta` 是面向应用流程的通用仿真机架，足以验证模式切换、倾转输出和基本起飞/过渡/巡航流程；Lua 矩阵中的示例几何仍需根据实机替换。

DF200 则是一个数据驱动的专用模型：`df200.json` 描述质量、惯量、桨盘和电压，`SIM_Plane.cpp` 还包含固定翼气动系数，文档中有动力链、空速 fade、过渡油门凹陷、电机失效和外场/台架数据。它更适合控制律和参数研究，不能直接当成 ZeroOneM9 的控制盒实现参考。

### 4. 可以互相借鉴的部分

- ZeroOneM9 可以借鉴 DF200 的电机数据库、矩阵生成脚本、失效注入和 SITL 回归测试方法。
- DF200 如果以后接入真实四路倾转控制盒，可以借鉴 ZeroOneM9 的 DSDL、反馈超时、到位确认和锁止重发机制。
- 两个项目都应保持“电机编号、几何坐标、旋向、SITL 模型和参数文件”一致，否则仿真成功不能说明实机输出顺序正确。
- 如果 ZeroOneM9 将来需要按空速动态削弱 VTOL 混控，建议先明确是否真的需要动态矩阵；若需要，可参考 DF200 的 `Motors_dynamic`，但要额外处理脚本生命周期和失效安全。

总体上，DF200 是“动力/气动和动态混控仿真工程”，ZeroOneM9 是“实机倾转执行器协议和安全锁止工程”。二者都使用 ArduPilot QuadPlane，但解决的问题层次不同，不能只按“都是八电机倾转”直接合并参数或代码。

## 九、代码位置索引

以下路径相对仓库根目录；涉及 `tiltocta` 的索引为历史记录，当前工作区不存在对应入口。

### ZeroOneM9 当前仓库

| 功能 | 代码位置 |
|---|---|
| ServoAUX 参数、发送循环、角度映射和锁止状态机 | `libraries/AP_DroneCAN/AP_DroneCAN.cpp`，重点函数 `SRV_send_servoaux_tilt()` |
| ServoAUX 成员、参数声明和反馈接口 | `libraries/AP_DroneCAN/AP_DroneCAN.h` |
| 倾转命令 DSDL（2025） | `libraries/AP_DroneCAN/dsdl/com/servoaux/2025.TiltServoCommand.uavcan` |
| 倾转反馈 DSDL（2026） | `libraries/AP_DroneCAN/dsdl/com/servoaux/2026.TiltServoFeedback.uavcan` |
| 反馈接收、日志和 MAVLink named float | `libraries/AP_DroneCAN/AP_DroneCAN.cpp`，重点函数 `handle_servoaux_tilt_feedback()` |
| Plane 向 DroneCAN 提供倾转飞行状态 | `ArduPlane/Plane.h`，成员函数 `servoaux_tilt_flight_state()` |
| 车辆通用状态接口 | `libraries/AP_Vehicle/AP_Vehicle.h`，虚函数 `servoaux_tilt_flight_state()` |
| 八电机参数化矩阵 | `ROMFS_custom/scripts/vt8_parameterized_matrix.lua` |
| VTOL 阶段只读报告脚本 | `ROMFS_custom/scripts/vtol_flight_status.lua` |
| SITL 八电机机架定义 | `libraries/SITL/SIM_Frame.cpp`，数组 `tiltocta` |
| SITL `-tiltocta` 机架识别 | `libraries/SITL/SIM_QuadPlane.cpp` |
| 新增 IMU/硬件相关内容（本文暂不展开） | `libraries/AP_InertialSensor/AP_InertialSensor_ZeroOnex.*`、`libraries/AP_HAL_ChibiOS/hwdef/ZeroOneM9/` |
| 参数示例 | `参数/01_ZeroOneM9_自定义机架矩阵示例.parm`、`参数/02_ZeroOneM9_翼面单舵机RC1示例.parm`、`参数/03_ZeroOneM9_倾转控制盒RC1空载全正向示例.parm`、`参数/04_ZeroOneM9_倾转Plane自动全正向示例.parm` |
| Mission Planner 参数描述 | `参数/ArduPlane.apm.pdef.xml` |
| 应用层说明 | `说明书/ZeroOneM9飞控 控制与参数说明.md` |

### DF200 对照仓库

| 功能 | 代码位置 |
|---|---|
| DF200 动态电机矩阵脚本 | `/home/codyqin/Desktop/git/ardupilot_1028/scripts/df200_motor_matrix.lua` |
| DF200 静态/实验矩阵脚本 | `/home/codyqin/Desktop/git/ardupilot_1028/scripts/df200_motor_matrix.copy.lua`、`df200_motor_matrix_px4_m5.lua` 等 |
| DF200 默认 QuadPlane 参数 | `/home/codyqin/Desktop/git/ardupilot_1028/Tools/autotest/default_params/quadplane-df200.parm` |
| DF200 SITL 物理模型 | `/home/codyqin/Desktop/git/ardupilot_1028/Tools/autotest/models/df200.json` |
| DF200 SITL 电机定义 | `/home/codyqin/Desktop/git/ardupilot_1028/libraries/SITL/SIM_Frame.cpp`，搜索 `df200_motors` 或 `Frame("df200")` |
| DF200 专用 SITL 辅助模型 | `/home/codyqin/Desktop/git/ardupilot_1028/libraries/SITL/SIM_DF200_OuterBench.h` |
| DF200 机型入口 | `/home/codyqin/Desktop/git/ardupilot_1028/Tools/autotest/pysim/vehicleinfo.py` |
| DF200 UAVCAN/Himark 协议说明 | `/home/codyqin/Desktop/git/ardupilot_1028/docs/df200-uavcan.md` |
| DF200 矩阵脚本原理 | `/home/codyqin/Desktop/git/ardupilot_1028/docs/df200_motor_matrix_scripting.md` |
| DF200 机型与飞行控制说明 | `/home/codyqin/Desktop/git/ardupilot_1028/docs/vtol_df200.md` |
| DF200 动力/过渡/标定资料 | `/home/codyqin/Desktop/git/ardupilot_1028/docs/df200_*` |

### 按功能追代码的建议顺序

1. 先看 `ArduPlane/Plane.h` 的 `servoaux_tilt_flight_state()`，明确自动锁止所依据的飞行状态。
2. 再看 `AP_DroneCAN.cpp` 的 `loop()`，确认反馈监视和命令调度周期。
3. 进入 `SRV_send_servoaux_tilt()`，跟踪 PWM 到角度、反馈到位判断和锁止字节生成。
4. 查看 `handle_servoaux_tilt_feedback()`，确认 2026 报文单位、状态位和遥测字段。
5. 最后看 `vt8_parameterized_matrix.lua` 与 `SIM_Frame.cpp`，核对电机编号、旋向和 SITL 机架。

DF200 对照时则从 `scripts/df200_motor_matrix.lua` 开始，再结合 `df200.json`、`SIM_Frame.cpp` 和 `quadplane-df200.parm` 检查动态矩阵、物理模型和参数是否一致。
