# ZeroOneM9 双 CAN 总线配置说明

本文对照 `说明书/ZeroOneM9飞控 控制与参数说明.md`、同名 PDF 以及当前 ZeroOneM9 源码，说明原说明书的配置边界和将翼面、倾转、ESC、BMS 分到两条 CAN 总线时的改法。

## 原说明书当前写了什么

原说明书覆盖八电机 VT8 Matrix、Himark 翼面和 ServoAUX 四路倾转。它的 CAN 示例是单总线方案：

```text
CAN_P1_DRIVER=1
CAN_D1_PROTOCOL=1
CAN_P1_BITRATE=1000000
```

翼面使用 `CAN_D1_UC_SRV_BM`，倾转使用 `CAN_D1_UC_TLT_BM`，`CAN_D1_UC_OPTION=2112` 表示 Himark bit6 加 ServoAUX bit11。原表中 SERVO14～21 的 ESC 只是候选规划，说明明确写着现有参数文件没有启用 ESC；BMS 也没有纳入原有的翼面掩码方案。

同名 PDF 是 2026-11-11 生成的 22 页交付说明，内容与这套单 CAN1 配置一致。它不能作为当前双 CAN、SERVO25 BMS 配置已经完成的证据。

## 当前源码和默认参数的实际状态

ZeroOneM9 的 `hwdef.dat` 定义了两组物理 CAN 引脚：CAN1 和 CAN2。因此源码默认允许两个 CAN 接口和两个协议驱动实例；`HAL_MAX_CAN_PROTOCOL_DRIVERS` 在没有板级覆盖时等于 `HAL_NUM_CAN_IFACES`。

但是当前板级默认参数是：

```text
CAN_P1_DRIVER 1
CAN_P2_DRIVER 1
```

这表示 CAN1 和 CAN2 都挂到 Driver1。两个物理接口会共用 `CAN_D1_UC_*` 参数，不能按 D1/D2 分别配置。它也可能使同一条输出在两个接口上被同一个 Driver 重复发送。

代码路径如下：

1. `AP_CANManager::init()` 遍历物理接口，读取 `CAN_Px_DRIVER`。
2. `CAN_P2_DRIVER=2` 时，CAN2 的内部驱动索引变为1，即 Driver2。
3. `CAN_D2_PROTOCOL=1` 使 Driver2 创建 `AP_DroneCAN(1)`。
4. `CANDriver_Params` 的 `UC_` 子组与 `AP_DroneCAN::var_info` 合并，生成 `CAN_D2_UC_SRV_BM`、`CAN_D2_UC_ESC_BM` 等参数。
5. 每个 DroneCAN 驱动独立调用 `SRV_push_servos()`，使用自己的 SRV/ESC 掩码。

对应源码：

```text
libraries/AP_CANManager/AP_CANManager.cpp:145–206
libraries/AP_CANManager/AP_CANManager.cpp:234–251
libraries/AP_CANManager/AP_CANManager_CANDriver_Params.cpp:25–40
libraries/AP_DroneCAN/AP_DroneCAN.cpp:102–159
libraries/SRV_Channel/SRV_Channels.cpp:520–531
```

## 推荐的双总线分配

假设逻辑输出已经规划为：

```text
SERVO1～12   Himark 翼面
SERVO13      ServoAUX 倾转角度源
SERVO14～21  八个 ESC
SERVO25      BMS 标准 actuator
```

物理接线和驱动映射设置为：

```text
CAN_P1_DRIVER=1
CAN_P2_DRIVER=2
CAN_D1_PROTOCOL=1
CAN_D2_PROTOCOL=1
CAN_P1_BITRATE=1000000
CAN_P2_BITRATE=1000000
```

CAN1/Driver1 放 Himark 和倾转：

```text
CAN_D1_UC_SRV_BM=4095
CAN_D1_UC_TLT_BM=4096
CAN_D1_UC_OPTION=2112
CAN_D1_UC_ESC_BM=0
```

CAN2/Driver2 放 ESC 和 BMS：

```text
CAN_D2_UC_SRV_BM=16777216
CAN_D2_UC_ESC_BM=2088960
CAN_D2_UC_ESC_OF=13
CAN_D2_UC_OPTION=0
CAN_D2_UC_TLT_BM=0
```

掩码含义：

| 参数 | 数值 | 选择的逻辑输出 |
|---|---:|---|
| `CAN_D1_UC_SRV_BM` | 4095 | SERVO1～12，bit0～11 |
| `CAN_D1_UC_TLT_BM` | 4096 | SERVO13，bit12 |
| `CAN_D2_UC_ESC_BM` | 2088960 | SERVO14～21，bit13～20 |
| `CAN_D2_UC_SRV_BM` | 16777216 | SERVO25，bit24 |

`SERVOx_FUNCTION` 仍是全局逻辑输出功能号，不带 D1/D2 前缀。推荐同时确认：

```text
SERVO13_FUNCTION=41       # TiltMotorsFront
SERVO14～SERVO21_FUNCTION=33～40  # Motor1～Motor8
SERVO25_FUNCTION=0        # BMS 事件通道
SERVO_32_ENABLE=1
```

## 为什么这个方案能避开当前 BMS 问题

D1 的 `OPTION=2112` 开启 Himark 和 ServoAUX；D2 的 `OPTION=0` 不开启 Himark，也保持 bit4=0。这样：

```text
D1 普通输出 → SRV_send_himark() → SERVO1～12
D1 倾转输出 → SRV_send_servoaux_tilt() → SERVO13
D2 ESC输出  → SRV_send_esc() → SERVO14～21
D2 普通输出 → SRV_send_actuator() → actuator_id=25
```

SERVO25 在 D2 上会进入标准 `SRV_send_actuator()`，生成 `command_type=UNITLESS` 的 ID25 命令；不会被 D1 的 Himark 分支跳过。这个方案利用了现有两个 Driver 的独立掩码，暂时不需要修改 Himark/标准舵机协议分流代码。

## Mission Planner 修改顺序

1. 先保存完整参数。
2. 设置 `CAN_P2_DRIVER=2`、`CAN_D2_PROTOCOL=1`、`CAN_P2_BITRATE=1000000`。
3. 写入并重启。三个参数中，驱动映射和协议启用都需要重启。
4. 重新下载完整参数，搜索 `CAN_D2_UC_SRV_BM`、`CAN_D2_UC_ESC_BM`、`CAN_D2_UC_OPTION`。
5. 按上表写入 D1/D2 参数，再重启一次。
6. 无桨、机构固定、解除安全输出后，分别抓包确认 Himark、ServoAUX、ESC 和标准 ArrayCommand ID25 都出现在正确的物理 CAN 总线上。

如果重启后完全没有 `CAN_D2_PROTOCOL` 或 `CAN_D2_UC_*`，应检查实际刷入的固件是否为当前 ZeroOneM9 构建，以及编译时是否有 `HAL_MAX_CAN_PROTOCOL_DRIVERS > 1`。当前源码默认值支持两个接口，但本次没有取得板上运行固件的参数快照，不能把源码支持等同于板上固件已经启用。

## 不能这样配置

```text
CAN_P1_DRIVER=1
CAN_P2_DRIVER=1
```

这不是 D1/D2 双总线配置，而是两个物理接口共用 Driver1。此时不能使用 `CAN_D2_UC_*` 实现分网。

也不能只移动物理线而不修改掩码；设备不会根据 SERVO 编号自动选择 CAN 总线。每个 Driver 必须有互斥的 `SRV_BM`/`ESC_BM`，否则同一逻辑输出可能被重复发送。

本说明是源码和参数的静态核对，未替用户修改 `hwdef`、未刷写固件、未做板级 CAN 抓包。文档检查使用 `python3 m9_docs/verify_docs.py`。
