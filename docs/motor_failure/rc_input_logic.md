# RC 输入、通道映射与控制逻辑

依据：当前仓库 Plane 代码，以及 `logs/00000037.BIN` 的 PARM。日志版本为 ArduPlane V4.6.3；参数不能直接套用于其他飞行。

## 1. 输入来源与优先级

```text
接收机 / SITL RC 输入 ──────────┐
                             ├→ 每通道选择输入 → RCIN → 校准/反向/死区 → 模式控制器
QGC Joystick → MAVLink override ┘
```

`RC_Channel::update()` 优先选有效的 MAVLink override，否则读取接收机/SITL 输入。选择按通道进行，不是整套 RC 一起替换。`RC_OPTIONS` 可以禁止其中一种输入。

QGC 若使用 `MANUAL_CONTROL`，Plane 将 y 映射到滚转、x 取反后映射到俯仰、z 映射到油门、r 映射到偏航；这些都是映射后的主控制通道，并非固定写死 CH1～CH4。轴值按对应通道的 MIN/MAX 换算为等效 PWM。若发送 `RC_CHANNELS_OVERRIDE`，则直接指定通道的等效 PWM。

37 号日志 `RC_OVERRIDE_TIME=3`：停止发送覆盖后，通常在最后一次覆盖约 3 秒后回退到底层输入；显式释放可更早发生。关闭 Joystick 不等于关闭 SITL 的 RC。BIN 中 RCIN 可确认最终通道值，但不能单独证明某条输入来自哪个发送端。

## 2. 本次通道配置

| 输入通道 | 参数 | 当前作用 |
|---|---|---|
| CH1 | RCMAP_ROLL=1 | 滚转杆 |
| CH2 | RCMAP_PITCH=2 | 俯仰杆 |
| CH3 | RCMAP_THROTTLE=3 | 油门杆；含义随模式变化 |
| CH4 | RCMAP_YAW=4 | 偏航杆 |
| CH5 | FLTMODE_CH=5 | 六段模式开关 |
| 其他通道 | RCn_OPTION | 辅助功能，须逐项检查对应参数；不能按通道编号猜功能 |

RCn_MIN/MAX 定义杆量端点，RCn_TRIM 定义姿态杆中位，RCn_REVERSED 定义反向，RCn_DZ 定义死区。37 号日志 CH1～CH4 均未反向，死区均为 30。CH3 为 1000～2000。

CH5 模式分段（有效 PWM 范围内）：

| CH5 PWM | 参数 | 本次配置 |
|---|---|---|
| <1231 | FLTMODE1=10 | AUTO |
| 1231～1360 | FLTMODE2=11 | RTL |
| 1361～1490 | FLTMODE3=12 | LOITER（固定翼） |
| 1491～1620 | FLTMODE4=5 | FBWA |
| 1621～1749 | FLTMODE5=19 | QLOITER |
| ≥1750 | FLTMODE6=5 | FBWA |

模式开关有去抖，通常由档位变化触发；不是每个周期都把 GCS 指定的模式覆盖回开关模式。GCS 模式命令是另一条入口。输入源切换若改变 CH5 档位，可能触发模式变化；必须查 MODE 原因确认。不能将此前所有 FBWA 切换都归因于 failsafe。

## 3. 同一杆量在不同模式的意义

| 模式 | 滚转、俯仰杆 | 油门杆 | 偏航杆 |
|---|---|---|---|
| QSTABILIZE | 姿态角目标 | 推力请求，经过油门曲线等处理 | 偏航角速度请求 |
| QHOVER | 姿态角目标；不保持水平位置 | 垂直速度请求，中位保持高度 | 偏航角速度请求 |
| QLOITER | 水平加速度请求，经位置控制生成姿态目标；松杆刹停并保持位置 | 垂直速度请求，中位保持高度 | 偏航角速度请求 |
| GUIDED 垂直起飞 | 自动导航控制 | 起飞阶段由自动高度/速度目标控制 | 受该阶段导航与偏航逻辑控制 |
| QLAND / QRTL | 由对应着陆/返航逻辑处理，可有受限人工调整 | 由着陆/返航状态机决定垂直运动，不能套用 QHOVER 的杆量含义 | 受对应模式逻辑约束 |

固定翼 MANUAL、FBWA、AUTO 的含义也不同：MANUAL 主要为手动输出，FBWA 的滚俯杆生成姿态目标、油门主要由人控制，AUTO 主要由导航与自动油门控制。不要把 Q 模式的“中位定高”推广到所有模式。

### QHOVER / QLOITER 的油门细节

`QuadPlane::get_pilot_desired_climb_rate_cms()` 直接使用油门通道 PWM，并以 `(RC3_MIN+RC3_MAX)/2` 为中位；这里不是用 RC3_TRIM。

本次中位 1500、死区 30，约 1470～1530 对应零升降请求。高于中位请求上升，低于中位请求下降。`Q_PILOT_SPD_UP=1`、`Q_PILOT_SPD_DN=0`（下降上限沿用上升设置），因此两端约为 ±1 m/s。控制器还会施加速度、加速度等限制，目标不是瞬间跳到终值。

```text
CH3=1000 → 请求约 −1 m/s → 高度目标随时间降低
         → 高度/速度/加速度控制 → 总推力请求
CH1/2/4 → 姿态/角速度控制 → 滚转、俯仰、偏航差动请求
         → 电机混控 → 各电机输出 → 飞机响应 → 估计器反馈
```

CH3=1000 在这些模式下不代表立即将电机清零。下降过程中仍需要推力来维持姿态并控制下降速度。CH3=1500 也不代表固定输出 50% 推力，而是请求零垂直速度，实际推力由闭环计算。

## 4. 输入通道不等于输出通道

`RCMAP_*` 决定“哪个输入通道控制哪个轴”；`SERVOx_FUNCTION` 决定“哪个输出接口执行哪个功能”。二者是独立映射。

37 号日志：SERVO1/2/4 分别为副翼/升降舵/方向舵功能，SERVO3 为前向油门功能；SERVO5～12 分别为 Motor1～8，SERVO13/14 为倾转功能。因此 RCIN.C3 是操纵输入，RCOU.C3 是前向油门输出，八个垂起电机应看 RCOU.C5～C12。

## 5. 低油门与 RC 失效的区别

本次 `THR_FAILSAFE=1`、`THR_FS_VALUE=950`，CH3 未反向。正常输入 1000 高于失效阈值，所以可以是一条有效的最低油门指令。SITL 继续供给输入时，关闭 QGC Joystick 本身不会使 RC 必然失效。

如果 `has_valid_input()` 为 false，Q 模式上述爬升率函数明确返回 −50 cm/s，即 0.5 m/s 下降；随后是否切换模式，还要经过 RC failsafe 计时及动作配置。不能把“有效低杆输入导致下降”与“无有效输入后的保护下降”混为一谈。

37 号日志在 QHOVER/QLOITER 中 CH3 持续为 1000，QTUN.DCRt（目标）与 CRt（实际）均达到约 −1 m/s，符合有效低油门指令导致的下降。日志不记录 QGC 关闭开关的操作时刻，不能据此精确确定 Joystick 释放时间。此前把 CRt 称为目标值不准确，应以 DCRt 为目标。

## 6. SITL 测试建议与代码入口

关闭 QGC Joystick 后，可在 MAVProxy 设置 `rc 3 1500`，确认 RCIN.C3 已回到中位，再切 QHOVER/QLOITER。若仍有其他客户端持续覆盖，需要先停止它；命令发出不等于最终输入已改变。RC failsafe 测试则应停止所有 GCS 操纵覆盖，再注入 SIM_RC_FAIL，并核对失效消息和 MODE 原因。

代码入口：

- `libraries/RC_Channel/RC_Channel.cpp`：update、has_override、read_6pos_switch。
- `ArduPlane/GCS_Mavlink.cpp`：handle_manual_control_axes。
- `libraries/GCS_MAVLink/GCS_Common.cpp`：manual_override、handle_manual_control。
- `ArduPlane/radio.cpp`：set_control_channels、control_failsafe。
- `ArduPlane/RC_Channel.cpp`：has_valid_input。
- `ArduPlane/quadplane.cpp`：get_pilot_desired_climb_rate_cms。
- `ArduPlane/mode_qstabilize.cpp`、`mode_qhover.cpp`、`mode_qloiter.cpp`：各模式对操纵量的解释。
- `ArduPlane/Log.cpp`：QTUN 字段定义。
