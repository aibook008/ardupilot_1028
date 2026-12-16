# Tilt 倾转发送逻辑与参数解读

2026-11-22 按当前源码走读，并对照提交 `2496f98cba72e66a034dc3508355cd17d76ae2f8` 与其父提交 `7c9873033463a42cbfdd427165f8da01c75ea414`。本次不编译、不运行仿真，仅整理代码逻辑。

## 1. 这些参数是不是新增的

**你在提交 2496f98c 中新增了 ServoAUX 倾转控制盒的整组 `CAN_Dx_UC_TLT_*` 参数及发送、反馈、锁止实现。Plane 原生 `Q_TILT_*` 参数在父提交中已经存在。** 不能把所有名字含 TILT/TLT 的参数都当成这次新增。

| 内容 | 相对该提交父版本的结论 |
|---|---|
| `CAN_Dx_UC_TLT_MN/MX/LK/RT/BM/P0/P1/P2/P3/ET/RV` | 新增，共 11 项；位于 AP_DroneCAN 参数表的索引 25～35 |
| `CAN_Dx_UC_OPTION` | 参数原来已有；新增 bit11 `UseServoAUXTilt`，数值 2048 |
| `Q_TILT_ENABLE/MASK/TYPE/RATE_UP/RATE_DN/MAX` | 父版本已存在的 Plane 倾转功能参数 |
| `CAN_P1_DRIVER/BITRATE`、`CAN_D1_PROTOCOL`、`CAN_D1_UC_NODE/SRV_BM/SRV_RT`、`SERVOx_*` | 既有配置项；此次使用这些配置项接入新协议 |
| 2025 命令、2026 反馈 DSDL | 此提交新增两个文件 |
| `SRV_send_servoaux_tilt()`、对应调度和反馈处理 | 此提交新增 |
| `AP_Vehicle::servoaux_tilt_flight_state()` 和 Plane 重载 | 此提交新增，给驱动提供自动锁止依据 |
| `vt8_parameterized_matrix.lua`、`vtol_flight_status.lua` | 此提交新增，但不负责发送这条 CAN 倾转命令 |

当前工作区的上述 DroneCAN、Plane 状态接口和 DSDL 文件与 2496f98c 对应文件无差异。因此本篇分析包含的就是你该提交中的新增逻辑；该提交不是需要排除的“上游原有代码”。

`x` 是 DroneCAN 驱动实例号，下面用驱动 1 的完整参数名举例。参数由 C++ `AP_GROUPINFO` 注册，不是 Lua 创建的动态参数；XML 仅提供地面站描述。该功能受 `AP_DRONECAN_SERVOAUX_SUPPORT` 控制，默认要求 `HAL_PROGRAM_SIZE_LIMIT_KB > 1024`，目标固件必须编入这部分功能才能使用。

## 2. 整条控制链

```mermaid
flowchart TD
    A[Plane 原生倾转计算] --> B[MotorTilt 功能 41 的 SERVO PWM]
    C[台架 RC1 功能 51] --> B
    B --> D[TLT_BM 选择唯一逻辑输出]
    D --> E[PWM 归一化并映射 MN/MX 角度]
    E --> F[飞行状态及可选端点反馈决定锁字节]
    F --> G[RV 对选中通道角度取负]
    G --> H[按 TLT_RT 广播 2025 四路命令]
    I[2026 四路反馈] --> F
    I --> J[SAXF 日志与地面站数值]
    H --> K[SAXC 命令日志]
```

RC1 台架和 Plane 自动配置是两种角度源方案，实际只能选一个 SERVO 输出。四路控制盒共用该角度源，各通道仅支持符号反向，锁字节四路相同；不是四路独立的角度控制器。

Lua Matrix 负责电机 R/P/Y 分配；这里的倾转协议负责把一个角度源转换为控制盒命令。状态报告 Lua 只发文本，自动锁止依据来自 C++。

## 3. 新增的 11 个 TLT 参数

下表默认值来自 [AP_DroneCAN.cpp](../libraries/AP_DroneCAN/AP_DroneCAN.cpp) 的参数注册。默认值不覆盖飞控已有保存值；刷固件后仍需回读。

| 参数全名 | 默认值 / 单位 | 意义与代码行为 |
|---|---|---|
| `CAN_D1_UC_TLT_MN` | 0；0.01° | 源 SERVO PWM 等于该输出 MIN 时的命令角度；0 表示 0° |
| `CAN_D1_UC_TLT_MX` | 9000；0.01° | 源 PWM 等于 MAX 时的命令角度；9000 表示 90°。必须严格大于 MN，否则本次发送被拒绝 |
| `CAN_D1_UC_TLT_LK` | 0；枚举 | 0 自动；1 强制解锁；2 强制锁止。强制锁止没有四路到位门槛；锁止推断成立后保持此前发送角度 |
| `CAN_D1_UC_TLT_RT` | 20；Hz | 2025 消息调度频率，20 Hz 对应标称每 50 ms 一次；不是机械运动角速度。参数描述范围为 1～200，代码仅在值大于 0 时调度 |
| `CAN_D1_UC_TLT_BM` | 0；输出位掩码 | 非零时必须只选一个逻辑 SERVO；bit0=SERVO1，bit12=SERVO13，因此 1 选 SERVO1、4096 选 SERVO13。0 表示自动查找唯一功能 41 的输出；不是禁用开关 |
| `CAN_D1_UC_TLT_P0` | -32768；0.01 mm | 控制盒 ch0 在机械前向终点的实测反馈位置；-32768 为未标定 |
| `CAN_D1_UC_TLT_P1` | -32768；0.01 mm | ch1 前向终点反馈位置 |
| `CAN_D1_UC_TLT_P2` | -32768；0.01 mm | ch2 前向终点反馈位置 |
| `CAN_D1_UC_TLT_P3` | -32768；0.01 mm | ch3 前向终点反馈位置；四个 P 要各自测量，不能只复制 ch0 |
| `CAN_D1_UC_TLT_ET` | 0；0.01 mm | 0：自动锁止只看软件飞行状态，不检查机械位置。正值：四路都在各自 P±ET 内，且反馈新鲜、状态含 0x08、无故障，才允许巡航自动锁止。描述范围 0～1000 |
| `CAN_D1_UC_TLT_RV` | 0；四通道位掩码 | bit0～3 对应控制盒 ch0～3；选中通道的发送角度取负。0=全正向；3=ch0/ch1 取负；15=全部取负。初始化时锁存，修改后必须重启 |

MN/MX 描述范围是 −18000～18000（±180°），但应按控制盒及机构的实际协议行程设置。参数元数据范围不是每次发送都会执行的完整校验；发送函数实际检查的是 MX>MN。

例如地面站 POS 显示 12.34 mm，若这就是对应通道的前向终点，则 P 应填 1234；容差 0.50 mm 对应 ET=50。**P/ET 是直线位置单位，MN/MX 是角度单位，不能互相代填。** 若 ET>0 而任一 P 仍为 -32768，会阻止四路到位判定。

`RV` 是 `angle → -angle`，不是 `angle → 9000-angle`。设置 RV 后，0°仍发 0°，90°会发 −90°，不会变成 90→0°的反行程。

## 4. 相关的既有参数

| 参数 | 本项目示例与意义 |
|---|---|
| `CAN_P1_DRIVER=1` | CAN1 物理接口使用驱动实例 1；TLT 参数的 D1 指驱动实例，不直接指物理接口 |
| `CAN_P1_BITRATE=1000000` | CAN1 速率 1 Mbps，须与控制盒一致 |
| `CAN_D1_PROTOCOL=1` | 驱动 1 使用 DroneCAN |
| `CAN_D1_UC_NODE=10` | 飞控发送节点地址；不是控制盒 Node ID，也不会替控制盒改号 |
| `CAN_D1_UC_OPTION` bit11 | 启用新增 ServoAUX 路径；只启用该位为 2048。既有 Himark bit6=64，两者同时开启为 2112；保留其他需要的位 |
| `CAN_D1_UC_SRV_BM` | 普通/Himark 舵机输出掩码；12 台翼面使用 SERVO1～12 时为 4095。代码会从普通舵机发送路径排除倾转源输出 |
| `CAN_D1_UC_SRV_RT` | 普通/Himark 舵机命令频率；不控制 2025，倾转另由 TLT_RT 调度 |
| `SERVO13_FUNCTION=41` | SERVO13 作为原生 MotorTilt 输出；逻辑槽位不等于实体插针 13 |
| `SERVO1_FUNCTION=51` | RCIN1，台架由 RC1 产生 SERVO1 输出，供 TLT_BM=1 使用 |
| `SERVOx_MIN/MAX` | 用于将该路实际 PWM 归一化，直接影响 CAN 角度映射；TRIM 不作为此函数的分段映射中点 |
| `SERVOx_REVERSED` | 在上游输出计算中影响 PWM；CAN 映射读取最终 PWM，再叠加 TLT_RV 的各通道符号 |
| `Q_TILT_ENABLE=1` | 开启 Plane 原生倾转功能；标记为需重启 |
| `Q_TILT_MASK=240` | 电机 bit4～7，即 M5～M8 参与倾转；不是 SERVO 掩码或控制盒通道掩码 |
| `Q_TILT_TYPE=0` | 连续倾转；其他原生类型不等于四路独立控制盒角度支持 |
| `Q_TILT_RATE_UP=40` | 从前向回到垂直的倾转速率，单位 °/s |
| `Q_TILT_RATE_DN=0` | 从垂直转前向的速率，0 时沿用 UP；不等于零速或停发 |
| `Q_TILT_MAX=60` | 示例的多旋翼控制参与角度阈值；不是 CAN 发送角度上限，不能替代 TLT_MX |

`Q_TILT_RATE_*` 调整上游倾转进度，`TLT_RT` 调整消息发送间隔，二者不同。[tiltrotor.cpp](../ArduPlane/tiltrotor.cpp) 的 `tilt_max_change()` 在部分手动/固定翼状态还允许至少 90°/s 的快速倾转，因此不能把配置的 Q_TILT_RATE 当作任何模式下都有效的机械限速保护。

## 5. 发送函数按步骤走读

主要代码在 [AP_DroneCAN.cpp](../libraries/AP_DroneCAN/AP_DroneCAN.cpp)：`init()`、`SRV_push_servos()`、`loop()`、`SRV_send_servoaux_tilt()`。

### 5.1 初始化和允许发送的条件

`init()` 在参数加载后锁存 RV 的低四位，并把 2025 发布器优先级设为 `0x14`，发送超时配置为 2 ms。2 ms 是发布器发送超时设置，不是 2 ms 发一条消息；实际调度由 TLT_RT 决定。

`SRV_push_servos()` 收集非零 SERVO 输出，按 TLT_BM 或 MotorTilt 功能找出源输出，并应用安全开关及安全输出掩码。普通舵机掩码排除倾转源，避免同一路再被当作翼面命令发送。

`loop()` 只有在下列条件满足时才调度 2025：已启用 OPTION bit11、当前安全条件下倾转源掩码非零、TLT_RT>0，并到达 `1000000/TLT_RT` 微秒周期。

这里没有“必须解锁才发送”的统一判断，主要门槛是安全开关/输出掩码和源输出有效性；未解锁也可能发送角度命令。`_SRV_armed_mask` 这个变量名也不能直接理解为飞控解锁状态。

### 5.2 确认唯一源输出并取得角度

发送函数持有 `SRV_sem`，再次确认源掩码恰好只有一个 bit。`mask & (mask-1)` 非零表示选择了多路；无源、多源、MX≤MN、无效 SERVO 或 MIN≥MAX 时会返回、不广播。多种错误共用 `ServoAUX: assign one tilt output` 提示，不能只按提示字面判断原因。

读取源 SERVO 当前 PWM 后计算：

```text
fraction = clamp((PWM − SERVO_MIN)/(SERVO_MAX − SERVO_MIN), 0, 1)
angle    = round(TLT_MN + fraction × (TLT_MX − TLT_MN))
```

在 MIN=1000、MAX=2000、MN=0、MX=9000 时：1000→0°，1500→45°，2000→90°；超出 PWM 端点会夹在角度范围内。中间值只按 MIN/MAX 线性映射，不读取 TRIM 作为第二段端点。

源输出改变时，代码清除历史角度有效标志、已知锁状态和五帧计数，重新决策。

### 5.3 确定自动锁止是否允许

[Plane.h](../ArduPlane/Plane.h) 新增接口返回下列软件状态：

| flight_state | 条件 | 自动模式的目标 |
|---|---|---|
| -1 | QuadPlane/倾转不可用或 transition 不存在 | 请求解锁 |
| 0 | VTOL、辅助飞行、正转换或转换未完成 | 请求解锁 |
| 1 | 转换完成且 `fully_fwd()` 成立 | 请求锁止；ET>0 时还要通过四路端点门槛 |
| 2 | 其他非完全前向的固定翼状态 | 请求解锁 |

`fully_fwd()` 读取 Plane 内部倾转进度，不是控制盒机械位置；接口也没有要求必须处于名为 CRUISE 的模式。文档中的“巡航锁止”应理解为满足这组条件的固定翼状态，而不是单看模式名。

ET>0 时要求：2026 整帧反馈有效且不超过 500 ms；四路 P 均已标定；每路 status 含 0x08、fault=0；每路原始位置误差不大于 ET。位置检查没有用角度换算推断到位。

巡航等待端点时，代码抑制新的锁/解锁状态决策，并取消尚待发送的锁止 burst；它不自动发解锁以响应端点丢失。其余情况下，根据 LK 和 flight_state 选择目标锁状态。

### 5.4 生成锁字节、保持角度并广播

| 锁字节 | 意义与发送方式 |
|---|---|
| `0xAA`（170） | 解锁；自动模式在推断目标状态变化/未知时发五次，LK=1 时持续发 |
| `0x55`（85） | 锁止；自动模式在允许锁止且推断状态变化/未知时发五次，LK=2 时持续发 |
| `0x00` | 不触发新的锁动作；自动 burst 结束或等待端点时通常发此值 |

在 20 Hz 且连续成功入发送队列时，五条命令标称覆盖约 250 ms。广播失败不扣五帧计数，下一次调度继续尝试；五次成功广播不等于控制盒已经执行五次。

软件推断为锁止、且有历史成功发送角度时，继续发送历史角度，避免在锁住时追随新的 PWM。首次进入锁止时也可能保持上一条角度，而不是本轮刚计算的新角度。转为解锁目标后解除这种保持。代码不等待“已解锁”反馈后才改变角度。

随后 RV 给选中通道的角度取负；四路角度和四个相同锁字节装入 [2025.TiltServoCommand.uavcan](../libraries/AP_DroneCAN/dsdl/com/servoaux/2025.TiltServoCommand.uavcan)。这是 DroneCAN 广播，不用控制盒 Node ID 作为目的地址；同一驱动总线若接多个接收此类型的控制盒，会收到同类命令。

`broadcast(msg)<=0` 时增加失败计数并返回；成功后才递减 burst、保存发送角度与时间，并写 SAXC。内部 `_servoaux_mech_locked` 是根据期望命令建立的推断状态，不是收到机械锁止确认后才置位。

源节点为 10、优先级 0x14 时，2025 消息预期 29 位 CAN ID 为 `0x1407E90A`。这只是由消息类型/优先级/发送节点推导的 ID，不是本次实物抓包结果。

## 6. 反馈如何影响发送

[2026.TiltServoFeedback.uavcan](../libraries/AP_DroneCAN/dsdl/com/servoaux/2026.TiltServoFeedback.uavcan) 一帧包含四路位置、电流、状态、故障及公共电压。`handle_servoaux_tilt_feedback()` 保存原始位置供端点判定，并按位置×0.01→mm、电流×0.01→A、电压×0.2→V 输出遥测。

反馈超时超过 500 ms：驱动将反馈无效、告警，并发送 TLTxxLCK=0 的显示值；这不是物理解锁命令。收到首帧反馈或断流超过 500 ms 后恢复时，清除已知锁止推断和 burst，让后续发送按当前条件重新决策。

`TLTxxLCK=1` 的显示条件是 status 含 0x08、不含 0x10 且无故障；端点允许锁止检查仅要求含 0x08，没有相同的 0x10 排除条件。两者不是同一个判据，状态位的物理意义需以厂家协议确认。

当前回调没有按某个配置的控制盒 source_node_id 过滤反馈，仅把来源节点记录到 SAXF。同一驱动收到多个发送 2026 的节点时，反馈缓存会被最新帧覆盖。因此该实现应按单个四路控制盒使用，不能把多个节点的反馈自动理解为同一个机构的独立确认。

## 7. 两份现有参数示例如何使用

| 项目 | [03 RC1 空载示例](parameters/03_ZeroOneM9_倾转控制盒RC1空载全正向示例.parm) | [04 Plane 自动示例](parameters/04_ZeroOneM9_倾转Plane自动全正向示例.parm) |
|---|---|---|
| 源 | SERVO1_FUNCTION=51，RC1 | SERVO13_FUNCTION=41，Plane MotorTilt |
| TLT_BM | 1 | 4096 |
| TLT_LK | 1，持续请求解锁 | 0，按软件状态自动锁止 |
| 共同设置 | MN/MX=0/9000、RV=0、RT=20 | 相同 |
| 端点门槛 | P0～P3=-32768、ET=0 | 相同，尚未启用机械到位判定 |
| 普通舵机输出 | SRV_BM=0，示例明确关闭 | 文件不改写 SRV_BM，旧值仍保留 |

两份文件不是顺序叠加的整机配置。03→04 切换后，要处理残留的 SERVO1 RC1 功能和 SRV_BM，保证整机翼面配置正确。RV 修改需重启；CAN 驱动、协议、输出功能等结构性配置更改后也应重启并回读。MN/MX、RT、LK、P/ET 在函数中按当前参数读取，但不应把在线改变机构方向/行程当成正常调试手段。

### 7.1 Mission Planner 手动测试锁止

`desired_locked` 是函数内的布尔变量，不是可直接写入的飞控参数，也不是 CAN 报文字节。手动测试应通过 `CAN_D1_UC_TLT_LK=2` 让它为 true；不要把 LK 设成 1，1 的含义是强制解锁。

```cpp
const bool desired_locked = lock_mode == 2 || (lock_mode == 0 && flight_state == 1);
```

在已经确认正常发出 2025 命令的台架配置下，拆桨、固定机构并确认控制盒允许在当前机械位置测试锁止，然后：

1. Mission Planner → 配置/调试 → 完整参数表或完整参数树，搜索 `CAN_D1_UC_TLT_LK`。
2. 先写入 `1` 并回读，保持解锁；用现有角度源将机构移动至厂家允许锁止的位置并停止。可沿用 03 的 RC1 台架方案，不需要改飞行模式来伪造巡航。
3. 将 LK 改为 `2`，点击写入并回读。此参数在每次发送函数中读取，无需重启；下一次正常发送周期将 desired_locked 置 true，四路发送 `0x55`，之后强制模式持续发送该锁字节。
4. 观察实际制动及新鲜的四路反馈；日志 SAXC.Lock 应为 85（0x55）。TLT00LCK～TLT03LCK 是根据收到的状态计算的指示，不能仅凭它确认命令已经发出。未解锁时若需生成 BIN 证据，应事先确认日志启用并按测试需要设置 LOG_DISARMED=1。
5. 完成后先将角度源保持在当前角度，再将 LK 改回 `1` 并回读，四路应发 `0xAA`（十进制 170）。因为锁止时代码保持旧发送角度，解锁后会恢复跟随角度源，测试期间不要把源指令留在另一位置。确认解锁后再动作；正式自动配置恢复 LK=0。

LK=2 绕过自动模式的飞行状态和 ET 端点门槛，会作用于四路，而不是单通道。它仍受 CAN 配置、OPTION bit11、有效唯一角度源、安全开关/输出掩码和 TLT_RT>0 等发送条件限制。强制锁止不是飞控 ARM（电机解锁），无需为了改变 desired_locked 特意解锁电机；也不能用关闭安全功能替代正确的输出条件检查。

## 8. 本次核对范围与后续定位

本次完成提交差异、参数定义、调度、安全门槛、角度映射、锁止及反馈处理的源码核对。相关工作区文件与该提交一致；没有改动倾转控制代码，也没有新增编译或实物验证。

发令看 `SAXC.A0～A3`（0.01°整数）及 `Lock`；反馈看 SAXF 的 P/C/S/F/Node。SAXF 的 Volt 仍是原始计数，要乘 0.2；地面站 TLTVLT 已换算为 V。倾转地面站字段最多约 0.5 s 一组，不代表 2025 命令率；CAN ID、真实发送频率和机械锁止执行情况仍需结合抓包及实际机构确认。

## 9. ESC 槽 0～7 与 SERVO14～21 的关系

“ESC 槽”是 CAN ESC 命令数组的索引，从 0 开始。`SERVO14` 等是飞控逻辑输出名，从 1 开始。`CAN_D1_UC_ESC_OF=13` 的作用是跳过前 13 个逻辑输出，把 SERVO14 对应的值放在 CAN 命令数组的第 0 项。

```text
CAN ESC 槽索引 = (SERVO 编号 − 1) − ESC_OF
SERVO 编号    = ESC 槽索引 + ESC_OF + 1
```

| 逻辑电机（计划） | 飞控逻辑输出 | SERVOx_FUNCTION | ESC_BM 位号 | CAN 命令槽索引 |
|---|---|---:|---:|---:|
| M1 | SERVO14 | 33（Motor1） | 13 | 0 |
| M2 | SERVO15 | 34（Motor2） | 14 | 1 |
| M3 | SERVO16 | 35（Motor3） | 15 | 2 |
| M4 | SERVO17 | 36（Motor4） | 16 | 3 |
| M5 | SERVO18 | 37（Motor5） | 17 | 4 |
| M6 | SERVO19 | 38（Motor6） | 18 | 5 |
| M7 | SERVO20 | 39（Motor7） | 19 | 6 |
| M8 | SERVO21 | 40（Motor8） | 20 | 7 |

`CAN_D1_UC_ESC_BM=2088960` 选择的是逻辑输出对应的 bit13～20，即 `sum(2**i, i=13..20)`；它不会因为 OF=13 就改成 255。OF 改变命令数组的起点，BM 决定哪些逻辑输出走 ESC 发送，两者作用不同。

源码 `SRV_send_esc()` 从内部输出索引 i=ESC_OF 开始，CAN 数组索引 k 从 0 开始逐个递增；不会按 BM 中的有效位跳过空洞。本例连续启用八路，因此得到八个连续槽。电调必须配置为使用相应的 CAN ESC 命令索引；配置工具可能把索引 0 显示为“电机 1”，需按设备协议核对。CAN Node ID 与命令槽索引是两套编号，Node ID=14 不代表使用 SERVO14 或槽 14。

如果设备工具所称的 `Servo ID` 就是标准 DroneCAN ESC 的 `esc_index`，则 M1～M8 的 ID 依次填 0～7；M1 取 `cmd[0]`，对应 SERVO14。标准 [RawCommand](../modules/DroneCAN/DSDL/uavcan/equipment/esc/1030.RawCommand.uavcan) 广播的是命令数组，每项没有单独的设备地址；[Status](../modules/DroneCAN/DSDL/uavcan/equipment/esc/1034.Status.uavcan) 明确规定 `esc_index=0` 是第一台，且应与 `cmd[]` 下标一致。飞控收标准反馈时按 `内部输出索引 = esc_index + ESC_OF` 反查。若两台设备都使用同一命令索引，都会取同一个槽的油门值，所以应逐台确认分配。

如果设备使用 Hobbywing 私有协议，飞控的 `handle_hobbywing_GetEscID()` 将设备回报的油门通道按 **1 起算**处理，再用 `thr_channel-1` 转换为数组下标。厂家工具里的 `Servo ID` 是否等同于标准 `esc_index`、是否需要勾选 OPTION bit7，应按具体电调型号和协议确认。翼面 Himark 的 Servo ID 也与 ESC 命令槽各自独立。

因此 SERVO14～21 的规划是将前 12 个逻辑输出留给翼面、SERVO13 留给倾转角度源，再将八台电机功能放到后续逻辑输出，通过偏移打包为 ESC 槽 0～7。这仍是候选配置，现有四份参数没有完整启用该八路 ESC 输出规划；并不要求 M9 板上存在实体 PWM 插针 14～21。

## 10. BMS 手册的 SRV_BM=16777216

2026-11-23 阅读外部 `BMS_CONTROL_SERVO25_2026-11-20/BMS_CONTROL_SERVO25_2026-11-20/客户操作与交接手册.md`。其中 `16777216=2^24`，只选择逻辑 SERVO25。该方案借用标准 DroneCAN actuator 命令传递 BMS 控制事件；不是第 25 台实体舵机，也不是 BMS Node ID。手册要求 SERVO25_FUNCTION=0、SERVO_32_ENABLE=1、OPTION bit4=0（UNITLESS），POGO 匹配 actuator_id=25。

标准发送函数 `SRV_send_actuator()` 使用 `actuator_id=starting_servo+1`，因此 SERVO25（内部索引24）确实生成 actuator_id=25。若同一驱动上还要选择 SERVO1～12，位掩码数学合并为 `4095 | 16777216 = 16781311`；TLT_BM 和 ESC_BM 是独立参数，保持各自规划。

**但当前 M9 固件不能仅通过合并 SRV_BM 同时发送 Himark 翼面与该 BMS 标准 actuator 命令。** `loop()` 启用 OPTION bit6 时走 `SRV_send_himark()`，跳过 `SRV_send_actuator()`；Himark 发送函数又只处理 SERVO1～17，因此 SERVO25 不会从这条路径发出。手册仅要求 bit4=0，不足以避免当前 M9 bit6 路径冲突。若要整合，需另行设计协议分流或使用独立驱动实例及相应物理总线连接；本次仅记录问题，没有修改发送逻辑或外部手册。

### 旧 pogo_10.lua 与 SERVO17 实测的关系

同目录 `pogo_10.lua` 第11行设置 ACTUATOR_ID=17，第121行调用 `dronecan.get_actuator_ArrayCommand(FC_NODE_ID, i)`，第122行筛选 aid=17，第123行检查 UNITLESS；启动时启用的也是 ArrayCommand 接收。`pogo_10_change.lua` 同样使用标准 ArrayCommand，没有 Himark ServoCmd 解码分支。

因此旧 SERVO17 方案在飞控使用标准 actuator 发送路径时可以工作，与用户此前实测成功一致。此前“改到17不可以”的说法仅适用于同一驱动仍启用 Himark bit6、且飞控使用当前互斥发送分支的条件，不是 SERVO17 通道本身不能用于 BMS。

这里的循环 i=0～15 是读取 POGO 缓存的命令条目位置，aid=17 是该条目中的设备编号；并不要求用 i=16 才能读到 actuator_id=17。Himark 的 cmd[16] 则是另一种消息的数组下标，不能混为一谈。

尚未取得历史成功测试时的完整 OPTION 参数、驱动/接线配置和飞控固件版本，不能据当前源码断言旧台架当时开启了 Himark。若当时同驱动确实启用了 bit6 且翼面/BMS 同时正常工作，应继续比对当时飞控固件是否已有协议分流；旧 POGO 脚本本身不能证明这一点。本次保留实测反馈，未推翻旧方案的可用性。

2026-11-23 继续核对用户明确指出的已联调包 `BMS控制外发/BMS控制外发`：

- `missionplanner/BmsPowerControl.cs` 标注版本 `0.13-servo17`，`SendServoPulse()` 直接发送 `DO_REPEAT_SERVO, 17, value, 1, 0.6`，即 SERVO17 的单周期脉冲。
- `pogo/pogo.lua` 与上述 `pogo_10.lua` 的 SHA-256 完全相同：`f6c55c70b71525a94816c50631ee7df7141bbb869258518038075e267284ad47`；接收的是标准 ArrayCommand、actuator_id=17、UNITLESS，转换为 BMS 原生帧。
- 已阅读 `操作手册.pdf` 的提取文本：SRV_BM=65536、SERVO17_FUNCTION=0、OPTION bit4 清零；前16路不参与本项目 BMS 控制。手册没有列出 OPTION 整值或要求开启 Himark bit6，也未证明翼面 Himark 与 BMS 同驱动同时联调。
- 包内存在 `400V-BMS-control.mp4`，本次未解码观看，不将其作为独立抓包或参数记录。用户明确确认该包已经完成 POGO/BMS 实际联调，记录为已知历史实测结果。

结论：该外发包的 SERVO17 标准协议链路是已有实测依据的方案，并非不能发送。与 M9 整合时另需确认同一驱动启用 Himark 后的协议选择；不能用“17路上限”解释旧包的成功，也不能仅凭手册的 bit4 要求推断当时 bit6 的实际值。

### SERVO25 新包为何可能失败：bit4 与 bit6 的实际关系

2026-11-23 继续静态核对 `BMS_CONTROL_SERVO25_2026-11-20/BMS_CONTROL_SERVO25_2026-11-20`。新包内部的主要控制约定一致：`BmsPowerControl.cs:40,230` 发送 DO_REPEAT_SERVO 到 SERVO25；`pogo.lua:11,151–170` 只接收来源 Node 10 的标准 ArrayCommand、actuator_id=25、command_type=0，并要求启动后先看到中立值。同目录的 `pogo_10.lua` 和 `pogo_10_change.lua` 仍是 ID17 旧版，部署时不能与新版插件混用。

飞控标准发送换算为 `value=(PWM-1500)/500`，不以 SERVO25_MIN/MAX 重新归一化：

| 插件 PWM | UNITLESS | 新版 POGO 判定 |
|---|---|---|
| 1500 | 0 | 启动中立确认，复位命令边沿 |
| 1900 | +0.8 | ≥+0.70，上高压 |
| 1100 | −0.8 | ≤−0.70，下高压 |
| 1700 | +0.4 | +0.30～+0.65，负载未断开 |
| 1300 | −0.4 | −0.65～−0.30，负载已断开 |

因此没有发现上述 PWM/阈值配对错误。尚未取得失败现场的完整参数和抓包，不能把具体故障直接判定为 bit6；但**当前源码、同一驱动且 bit6=1 时，不会发出该包所需的标准 BMS 控制消息**，这是确定的阻断条件。包内六行 `.param` 不设置 OPTION，导入不会清除原来已经开启的 bit6；而且它直接写 SRV_BM=16777216，会覆盖原来的翼面选择，不能原样当作整机配置使用。

| OPTION 位（从 bit0 起算） | 数值 | 当前代码实际影响 |
|---|---|---|
| bit4 | 16 | 只在 `SRV_send_actuator()` 中选择 PWM/UNITLESS；0 为 BMS 要求的 UNITLESS，1 为 PWM。不会改变 Himark、ServoAUX 或 ESC 编码 |
| bit6 | 64 | 在 `loop()` 中选择 Himark 舵机发送、跳过标准 actuator 发送；同时启用 Himark 反馈超时检查。不能理解成仅在现有标准发送之外再增加 Himark |
| bit7 | 128 | ESC 选择 Hobbywing 私有发送路径；仅对应设备确实使用该协议时开启 |
| bit11 | 2048 | 独立启用 ServoAUX 倾转命令调度及相关反馈处理 |

源码入口为 [OPTION 定义](../libraries/AP_DroneCAN/AP_DroneCAN.h)、[发送调度与消息构造](../libraries/AP_DroneCAN/AP_DroneCAN.cpp)：重点看 `loop():716–725`、`SRV_send_actuator():903–958`、`SRV_send_himark():965–991`、`SRV_push_servos():1239–1297`。逻辑可缩写为：

```text
当前普通舵机周期：
    如果 bit6 开启：发送 Himark
    否则：发送标准 ArrayCommand（这时 bit4 才决定类型）
    清除所有 servo_pending

另行调度：bit11 → ServoAUX 倾转；ESC_BM → ESC 发送
```

**bit4=0 与 bit6=1 本身可以同时设置，2112=64+2048 就满足这两位和倾转要求；但 bit4=0 并不会使被跳过的标准发送函数重新执行。** Himark 最大17个数组槽是其专有消息限制；标准 ArrayCommand 每条消息最多15个命令、可分批发送，不限制 actuator_id 只能到15或17，SERVO25 可以走标准路径。

### 四类设备共用同一 CAN 总线的调整方向（尚未实现）

四个函数的逐段走读见本文末尾“发送调用链代码走读”。

倾转、ESC 已各有独立发送入口，当前需要补的是 **Himark 与标准 actuator 按输出通道分流，并在同一个周期分别发送**。建议增加明确的 Himark 通道掩码（目前没有这个参数），将现有有效 SRV_BM 拆成 Himark 子集和标准子集：

```text
有效普通输出 = SRV_BM ∩ 有效PWM通道 ∩ 安全允许通道 − 倾转源通道
Himark输出 = 有效普通输出 ∩ Himark专用掩码
标准输出   = 有效普通输出 − Himark输出
分别用各自掩码发送 Himark 和 ArrayCommand，再清除 pending
```

同时应让 Himark 反馈期望掩码使用 Himark 子集；不应简单删掉 `else` 后让两个函数都使用整个 SRV_BM，否则会把两类通道重复编码到另一种协议。Himark 是按位置的数组，未选槽仍可能作为零值出现在数组中，设备 ID 规划也要保持连续、明确。

下表是采用上述分流后的整机规划，**不是当前固件仅修改参数就能完成的配置**：

| 用途 | 逻辑输出 | 对应配置/消息 |
|---|---|---|
| Himark 翼面 | SERVO1～12 | Himark 子集 4095；ServoCmd 槽0～11 |
| 四路倾转角度源 | SERVO13，FUNCTION=41 | TLT_BM=4096；由 ServoAUX 消息承载四路角度 |
| 八电机 | SERVO14～21，FUNCTION=33～40 | ESC_BM=2088960、ESC_OF=13；标准 ESC 槽0～7 |
| BMS 事件 | SERVO25，FUNCTION=0 | 标准子集 16777216；ArrayCommand ID25、UNITLESS |
| 普通输出总选择 | SERVO1～12 加 SERVO25 | SRV_BM=16781311=4095+16777216 |

OPTION 在仅需 Himark+ServoAUX、标准 ESC、标准 BMS 的前提下为2112；其他已用选项仍按实际需要保留，bit4必须清零。SERVO25 还要求支持32通道的固件及 SERVO_32_ENABLE=1、重启回读。POGO 部署新版 `pogo.lua`，其 FC_NODE_ID 要匹配飞控；启动后必须收到1500对应的0值再接收控制脉冲。

如果暂不改代码，可在单独的 BMS 标准协议测试中清除 bit6、保持 bit4=0，观察 ID25 消息；这会停止当前驱动的 Himark 命令及其超时监控，不能作为整机四类设备同时工作的最终方案。另一方案是按协议使用独立驱动和相应的物理 CAN 总线连接。

验证时先看原始消息能否同时出现：Himark ServoCmd/反馈、ServoAUX 倾转命令/反馈、标准 ArrayCommand ID25 type0，以及 ESC 命令/反馈；再核对上表五种 BMS 数值、启动中立门槛及 POGO 转出的 BMS 原生控制帧。能看到 BatteryInfo 遥测或 MP 显示“已发送”，均不能证明标准控制下行已送到 POGO。本次只执行源码/包内约定核对及文档自检，未改控制代码、未编译、未做总线或设备验证。

### 发送调用链代码走读

建议按以下路径顺序打开源码。路径均相对仓库根目录；行号为2026-11-23工作区快照，后续以函数名搜索为准。

| 阅读顺序 | 文件路径 | 入口及关键位置 | 本步要确认什么 |
|---|---|---|---|
| 1 | `libraries/AP_DroneCAN/AP_DroneCAN.cpp` | 参数表：112 SRV_BM、119 ESC_BM、127 SRV_RT、134 OPTION、149 ESC_OF、196 TLT_RT、203 TLT_BM | 参数对应哪个成员变量 |
| 2 | `libraries/AP_DroneCAN/AP_DroneCAN.h` | 147 Options；163 option_is_set；274附近输出缓存结构 | bit4/6/11 定义、按位判断及 pulse/pending 缓存 |
| 3 | `libraries/SRV_Channel/SRV_Channels.cpp` | 486 SRV_Channels::push；520–530 遍历 CAN 驱动并调用 SRV_push_servos | 输出如何进入 DroneCAN 驱动 |
| 4 | `libraries/AP_DroneCAN/AP_DroneCAN.cpp` | 1239 SRV_push_servos；1247读取PWM；1262普通掩码；1278保存结果 | 采集与筛选，此时没有 Himark/BMS 分流 |
| 5 | 同上 | 708–725 loop 普通调度；716–721 if/else；724清除pending | bit6 为什么使标准发送被跳过 |
| 6 | 同上 | 905 SRV_send_actuator；930选择通道；931 ID；933–938类型/数值；948广播 | 标准 ID25、UNITLESS 与PWM换算 |
| 7 | 同上 | 965 SRV_send_himark；971只搜索0～16；985数值转换；991广播 | Himark 17槽限制以及不同的消息编码 |
| 8 | 同上 | 730–735倾转独立调度；1282–1290 ESC独立发送 | 倾转和ESC为什么不受普通舵机二选一影响 |

```text
SRV_Channels::push()                     [SRV_Channel/SRV_Channels.cpp]
  └─ AP_DroneCAN::SRV_push_servos()      [AP_DroneCAN/AP_DroneCAN.cpp]
       ├─ 缓存 pulse / pending
       ├─ 计算普通、倾转、ESC 三类有效掩码
       └─ ESC 有效 → SRV_send_esc[_hobbywing]()

AP_DroneCAN::loop()                      [另一个周期执行路径]
  ├─ SRV_RT 到期
  │    ├─ bit6 开 → SRV_send_himark()
  │    ├─ 否则   → SRV_send_actuator() → bit4 决定 PWM/UNITLESS
  │    └─ 清除全部 servo_pending
  └─ bit11 开且 TLT_RT 到期 → SRV_send_servoaux_tilt()
```

以下行号对应本次工作区，`SRV_Channels.cpp:530` 调用 `SRV_push_servos()`。输出采集与 CAN 线程周期发送分开执行，由 `SRV_sem` 保护共享输出缓存。这里的 `armed_mask` 是筛选后可用于发送的通道集合，不能仅凭名字把它等同于飞控已经解锁。

**1. OPTION 定义：AP_DroneCAN.h:147–164**

`1U<<4` 是数值16，`1U<<6` 是64，`1U<<11` 是2048。`option_is_set()` 用按位与判断某一位是否非零，各位可以同时成立。后续函数的 if/else 才决定这些选项怎样影响实际执行顺序。

**2. SRV_push_servos：AP_DroneCAN.cpp:1239–1293，采集与筛选**

| 行号 | 执行内容 | 对整机规划的含义 |
|---|---|---|
| 1241 | 获取共享缓存锁 | 避免发送线程读到正在修改的数据 |
| 1243–1256 | 遍历输出；读取最终 PWM 到 `_SRV_conf[i].pulse`；置两个 pending；PWM>0 则设置 non_zero_channels 对应位 | 数组下标 i=24 对应 SERVO25；`>=k_none` 包含 FUNCTION=0。pending 表示有新采集数据，不表示数值一定改变，也不是设备 ACK |
| 1258–1261 | bit11 开启时计算倾转掩码：TLT_BM 非零就用它，否则按 motor_tilt 功能查找；再与非零输出取交集 | TLT_BM=4096 对应 SERVO13；关闭 bit11 则倾转掩码为0 |
| 1262 | `servo_armed_mask = _servo_bm & non_zero_channels & ~servoaux_tilt_mask` | SRV_BM 选中的普通输出必须有 PWM，且排除倾转源。此处尚未区分 Himark 与 BMS |
| 1263 | `esc_armed_mask = _esc_bm & non_zero_channels` | ESC 有独立掩码，不经普通舵机协议二选一 |
| 1264–1277 | 若硬件安全状态为 SAFETY_DISARMED，则再按板级 safety_mask 筛选；取不到板级对象时禁止这些输出 | 这里是安全开关状态判断，不是直接读取飞控 soft-armed |
| 1278–1280 | 保存三份实际发送掩码 | 后续分别给普通舵机、倾转、ESC 使用 |
| 1282–1291 | ESC 有可发通道就调用标准 ESC 或 bit7 选中的 Hobbywing 函数 | ESC 在 push 路径发；不等待 SRV_RT 的普通舵机周期 |

例如输出有效且安全允许，SRV_BM=16781311、TLT_BM=4096 时，普通掩码仍包含 SERVO1～12 和 SERVO25；SERVO25 在这里没有因为编号大而被丢弃。

**3. loop：AP_DroneCAN.cpp:708–737，决定调用哪个发送函数**

708行检查普通或倾转掩码是否非零。711–714行按 SRV_RT 计算周期：`period_us=1000000/max(1,rate)`，到期才进入普通发送调度。

716–722行在编译支持 Himark 的前提下执行互斥选择：bit6=1 且普通掩码非零，调用 `SRV_send_himark()`；否则普通掩码非零才调用 `SRV_send_actuator()`。`#if/#endif` 是编译开关，718行的 `else` 与720行的 `if` 在编译后形成 else-if，不是两个独立发送步骤。若固件未编译 Himark 支持，该分支不存在。

723–725行无条件清除全部普通输出的 servo_pending，包括没有被 Himark 编码的 SERVO25。即使 Himark 函数内部没找到通道直接返回，也不会回退调用标准函数。下一次 push 会重新置 pending，但下一周期 bit6 仍开启时会重复同一选择，所以 BMS 不会靠“等到下次”得到发送。

730–735行是另一个独立 if，使用 TLT_RT 和独立时间戳调用 ServoAUX 倾转发送，不受上述 else-if 的协议选择支配。

**4. SRV_send_actuator：AP_DroneCAN.cpp:905–959，标准协议组包**

907行 `starting_servo=0` 是扫描的输出下标；918行 `i` 是当前 ArrayCommand 内已装入的命令数量。这两个索引不同：扫描到 SERVO25 时 starting_servo=24，但它可能是消息中的第一个条目 i=0。

930行要求通道 pending 且被有效普通掩码选中。931行写 `actuator_id=starting_servo+1`，因此 SERVO25 就是 ID25。933–938行才读取 bit4：开启时 command_type=PWM、value=原 PWM；关闭时 type=UNITLESS、value 限制在[-1,1]，计算等价于 `(PWM-1500)/500`。例如1900得到+0.8，1500得到0。

941–946行追加条目并记录数量；没有条目就不广播。948–952行广播并统计入队成功/失败，这不是 POGO/BMS 的执行确认。每条 ArrayCommand 最多15个命令；满15个后继续从下一个输出下标扫描，故15是消息容量，不是 actuator_id 上限。一条 DroneCAN 消息也可能拆成多个物理 CAN 帧，源码的“one frame”注释不宜按单个 CAN 数据帧理解。

**5. SRV_send_himark：AP_DroneCAN.cpp:965–992，Himark 专有组包**

970–976行仅从数组下标16向0查找最高的有效 pending 输出，即仅搜索 SERVO1～17。找不到则977–979行直接返回。SERVO25 的下标24不会被查看。

981行零初始化 ServoCmd；983–988行从槽0写到最高槽，选中通道编码为 `constrain(PWM-1000,0,1000)`。例如 PWM1500 编码为500，与标准 UNITLESS 的0是两种不同协议表达。这里没有独立 actuator_id 字段，数组位置就是通道位置；中间未选槽保留0，不能把掩码简单理解成设备一定不会收到该槽。

989行设置数组长度为最高槽+1，991行广播。若选择 SERVO1～12 和 SERVO25，最高可搜索通道仍是 SERVO12，因此发出12槽 Himark 数组，SERVO25完全未编码。若只选择 SERVO25，则函数直接返回，甚至没有 Himark 消息发出。

**用 BMS 命令贯穿上述流程：** SERVO25 PWM1900 → 缓存 pulse=1900、pending=true → SRV_BM bit24 使其进入普通掩码 → 周期到期 → bit6=1 选择 Himark → Himark 不搜索下标24 → loop 清除 pending。bit4 的判断位于未被调用的标准函数中，因此 bit4=0 在这条执行路径上不起作用。关闭 bit6 后才会走标准函数，构造 ID25/type0/value+0.8，交给 POGO 接收。

本节为2026-11-23实际源码静态走读；未改控制代码，未编译或进行硬件验证。文档自检命令为 `python3 m9_docs/verify_docs.py`。

### 电机和舵机是否可以分到不同 CAN 网络

这不是设备根据“舵机号/电机号”自动判断网络。网络由 **物理接线 + CAN 端口到驱动实例的参数映射 + 每个驱动实例自己的掩码**共同决定。

先看 `CAN_Px_DRIVER`：它把物理 CAN 口 `P1/P2...` 绑定到 DroneCAN 驱动实例编号。例如 `CAN_P1_DRIVER=1` 表示物理 CAN1 使用 DroneCAN driver 1；因此这个实例的参数前缀是 `CAN_D1_UC_*`。如果 `CAN_P2_DRIVER=2`，物理 CAN2 使用 driver 2，对应 `CAN_D2_UC_*`。`D1` 不是永远等于物理插座1，必须读取实际 `CAN_Px_DRIVER`。

每个 DroneCAN 驱动实例独立保存 `SRV_BM`、`ESC_BM`、`OPTION`、`TLT_BM` 等参数。`SRV_Channels::push()` 遍历每个 CAN driver，并分别调用其 `SRV_push_servos()`；因此可以配置成：

```text
物理 CAN1 → driver 1：CAN_D1_UC_SRV_BM=翼面/BMS，CAN_D1_UC_ESC_BM=0
物理 CAN2 → driver 2：CAN_D2_UC_SRV_BM=0，CAN_D2_UC_ESC_BM=电机通道
```

但要注意，`SRV_BM` 和 `ESC_BM` 的 bit 仍然指向**飞控逻辑 SERVO 输出**，不是 CAN 线上设备的 Node ID 或槽位。比如 SERVO14～21 的 ESC 掩码仍是 bit13～20；把它写到 D2 的 `ESC_BM`，只是让 driver 2 发送这些逻辑输出。`ESC_OF=13` 再决定 ESC RawCommand 数组从槽0如何排列。

同一个逻辑通道如果同时出现在 D1 和 D2 的相同掩码中，两个驱动都会读取同一个 PWM 并各发一份，可能造成重复控制；分网时必须保证掩码互斥。反过来，若只在 D2 设置 ESC_BM，D1 不会因为物理上接了电机而自动发送 ESC。

CAN 总线上的设备收到的是广播帧，通常由协议类型、actuator ID、数组槽位或 Node ID 过滤。物理上把设备接到某条 CAN 线，只决定它能看到该线上的帧；飞控不会根据线上的设备自动把 SERVO14 识别成“电机网络”。因此分网后必须同时核对：`CAN_Px_DRIVER`、对应 `CAN_Dx_PROTOCOL/BITRATE`、D1/D2 的掩码、设备 Node/Servo ID、终端电阻和实际接线。

如果只有一条物理 CAN 总线，那么 D1/D2 不能凭参数制造两条隔离网络；两个驱动若映射到同一物理总线，帧仍会在同一总线上出现，且可能重复发送。要实现真正隔离，需要两个物理 CAN 接口（或外部网桥/隔离设备），并按上述方式分别配置。

#### 示例：CAN1 放翼面/倾转，CAN2 放 ESC/BMS

假设物理映射为 `CAN_P1_DRIVER=1`、`CAN_P2_DRIVER=2`，并且所有输出都已经配置好：SERVO1～12 为翼面，SERVO13 为倾转角度源，SERVO14～21 为八个电机，SERVO25 为 BMS。

```text
CAN1 / Driver 1：Himark 翼面 + ServoAUX 倾转
  CAN_D1_UC_SRV_BM    = 4095       # SERVO1～12
  CAN_D1_UC_TLT_BM    = 4096       # SERVO13
  CAN_D1_UC_OPTION    = 2112       # bit6 Himark + bit11 ServoAUX
  CAN_D1_UC_ESC_BM    = 0

CAN2 / Driver 2：标准 ESC + 标准 BMS
  CAN_D2_UC_SRV_BM    = 16777216   # SERVO25
  CAN_D2_UC_ESC_BM    = 2088960    # SERVO14～21，即 bit13～20
  CAN_D2_UC_ESC_OF    = 13         # SERVO14 映射到 ESC 槽0
  CAN_D2_UC_OPTION    = 0          # bit4=0，标准 BMS 使用 UNITLESS
  CAN_D2_UC_TLT_BM    = 0
```

这个拆分的关键是：D1 只看到 SERVO1～12 的普通掩码，D2 只看到 SERVO25 的普通掩码；因此 D2 的 bit6 不开启，SERVO25 会走 `SRV_send_actuator()`，生成标准 `actuator_id=25` 的 UNITLESS 命令。D1 的 bit6 开启后只负责 Himark，D1 的 bit11 另行负责倾转。两边的 ESC 掩码也互斥，避免同一个电机命令被两个驱动重复发送。

如果希望电机也放在 CAN1，只需把 bit13～20 加到 `CAN_D1_UC_ESC_BM`，但必须同时确认 CAN1 的 ESC 与翼面共线、速率和协议兼容；不能只改物理线而不改对应 D1 掩码。反过来，把翼面放 CAN2 就把相应位写入 `CAN_D2_UC_SRV_BM`，但若仍需 Himark，D2 的 bit6 必须开启。
