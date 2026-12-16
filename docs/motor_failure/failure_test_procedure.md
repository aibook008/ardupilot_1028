# DF-200 SITL 典型失效测试操作

更新：2026-11-10。先做以下典型工况；除已有电机日志外，本次仅整理命令，尚未实跑证明通过。每项独立起飞，不能连续叠加故障。详细设计移至 [验证参考](failure_test_reference.md)。

## 1. 启动 SITL

```bash
./Tools/autotest/sim_vehicle.py -v ArduPlane -f quadplane-df200 \
    --out udpout:127.0.0.1:14552 --console --map
```

需要清空持久化参数、重新从默认配置开始时才加 `-w`；正常重复试验不加。启动后确认 DF-200 混控脚本加载成功。

## 2. 每项试验的共同起飞步骤

下面命令在 MAVProxy 控制台执行。注释中的等待需要人工执行，不要整段一次性粘贴。

```text
param set SIM_MOT_FAIL 0
param set SCR_USER1 0
param set Q_M_LOST_MOTOR 0
mode guided
arm throttle
takeoff 10
# 等待到达约 10 m、爬升结束，再执行下一条
mode qloiter
# 稳定悬停至少 10 s，再执行所选用例
```

## 3. 单电机物理失效：验证闭环补偿

起飞前只查询并记录，不强制改动 boost 配置：

```text
param show Q_TLOSS_ENABLE
```

完成第 2 节后执行：

```text
param set SIM_MOT_FAIL 2             # M2 物理失效
# 观察 20 s，记录姿态、角速度、高度与 boost
param set SIM_MOT_FAIL 0             # 恢复
# 等待恢复稳定
mode qland
```

| 单个失效电机 | M1 | M2 | M3 | M4 | M5 | M6 | M7 | M8 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| SIM_MOT_FAIL | 1 | 2 | 4 | 8 | 16 | 32 | 64 | 128 |

**有效判据**：参数确已生效，故障桨被物理累加路径排除；MOTT 指令仍可非零。检查 ATT、RATE、QTUN 是否收敛，逐桨输出是否饱和。`MOTB.FailFlags & 1` 才是 boost；值 2 表示 boost 关闭、输出平衡标志为真。悬停稳住不等于 boost 已验证。

注意：当前 rotor 逐桨记录含失效归零前的值，不能用其中非零 RPM/推力否定物理注入，也不能用其直接求故障后功率。

## 4. RC 丢失：验证自动故障处置

起飞前：

```text
param set SIM_RC_FAIL 0
param set THR_FAILSAFE 1
param set FS_SHORT_TIMEOUT 1.5
param set FS_LONG_TIMEOUT 5
param show Q_OPTIONS
```

完成第 2 节后：

```text
param set SIM_RC_FAIL 1              # 接收机无脉冲
# 观察约 6 s；允许飞控自动处置，不要手动切模式
param set SIM_RC_FAIL 0
# 记录恢复后的模式
mode qland
```

### 当前配置与预期结果

2026-11-10 核对：默认参数文件 `Tools/autotest/default_params/quadplane-df200.parm` 和最新本地日志 `logs/00000022.BIN` 的 PARM 均为 **`Q_OPTIONS=10485760`（0xA00000）**，00000021 也相同。这是已核对的配置，不代表在线 SITL 参数不会改变；起飞前用 `param show Q_OPTIONS` 确认一致。参数名是 `Q_OPTIONS`，不是 `Q_OPTION`。

| 位（从 0 起） | 当前值 | 含义 |
|---|---:|---|
| bit5：FS_QRTL | 0 | 未选择失效时 QRTL |
| bit20：FS_RTL | 0 | 未选择失效时 RTL |
| bit21：DISARMED_TILT_UP | 1 | 非 MANUAL 下未解锁/安全开关条件满足时倾转桨朝上，与链路失效模式选择无关 |
| bit23：ALIGN_HDG_BEFORE_TRANS | 1 | 起飞后前向转换前对齐航向，与链路失效模式选择无关 |

10485760 = 2²¹ + 2²³。当前 bit5/bit20 均为 0，故本例从 **QLOITER 丢失 RC 后应自动进入 QLAND（就地垂直降落），不是 QRTL 或 RTL**。源码依据：`ArduPlane/quadplane.h` 的 OPTION 枚举及 `ArduPlane/events.cpp` 的 `failsafe_short_on_event()` / `failsafe_long_on_event()`。

最新日志同时记录 `THR_FAILSAFE=1`、`FS_SHORT_TIMEOUT=1.5`、`FS_LONG_TIMEOUT=5`、`FS_SHORT_ACTN=0`、`FS_LONG_ACTN=0`。从 QLOITER 进入故障分支时，后两项为 0 不会阻止上述 QLAND；它们不是该分支的模式选择条件。

**有效判据**：无脉冲输入经检测/超时后出现 RC failsafe，并自动 QLOITER→QLAND；不要在注入后手动切 QLAND 冒充自动动作。1.5 s/5 s 是配置超时，实际注入到动作时间还含接收机检测和调度延迟。进入 QLAND 后不要求长失效再切一次模式。短失效恢复且模式仍由 RC failsafe 设置时，代码可恢复原模式；已升级成长失效后，清除故障不会在该清除函数中自动恢复 QLOITER，应记录实际结果。

低油门故障另飞一次，将注入值换为 `SIM_RC_FAIL=2`。**先关闭 QGC Virtual Joystick 和任何持续发送 `RC_CHANNELS_OVERRIDE` 的输入源。** `RC_Channel::update()` 在有 override 时优先使用 override 值，故障注入的底层 PWM 不一定是飞控最终采用的 RC 值。运行后同时检查 `RCI2.OMask` 和 `RCIN.C3`：本测试要求 override mask 为 0，且 C3 降至配置阈值（本次为 950 μs）。

### 4.1.1 低油门测试复核（00000030 / 00000031）

| 日志 | 注入与 RC 证据 | 结果 |
|---|---|---|
| `00000030.BIN` | `SIM_RC_FAIL=2`；`RCI2.OMask=15` 持续成立（通道 1–4 被覆盖），`RCIN.C3` 一直为 1500 μs；C5–C8 已被故障注入中位化 | 油门没有到 `THR_FS_VALUE=950`，所以无油门 failsafe、无模式变化。此前据此认为参数注入无效是错误的：注入代码已运行，但 QGC Virtual Joystick 的持续 override 覆盖了油门输入。日志不能单独识别 override 的发送进程；用户确认关闭 QGC Virtual Joystick 后测试正常。 |
| `00000031.BIN` | `SIM_RC_FAIL=2` 于 124.040 s；`RCI2.OMask=0` 全程成立；`RCIN.C3` 从 1000 降至 950 μs；`FLTMODE_CH=5`、`FLTMODE4=19` | 124.239 s 出现 `Throttle failsafe on` 和 `RC Short Failsafe: switched to QLAND`；MODE 从 QLOITER(19) 切到 QLAND(20)，原因码 3（`RADIO_FAILSAFE`）。129.405 s 记录长 RC failsafe，模式仍为 QLAND。低油门 failsafe 路径验证有效。 |

`SIM_RC_FAIL=2` 会把未被 override 的通道置中，并将通道 3 置为 950 μs；中位模式通道是否导致切模式，取决于 `FLTMODE_CH` 对应档位配置。`00000028.BIN` 的中位档配置为 FBWA，因此该日志中的中位切档及原因码 1（`RC_COMMAND`）只说明模式开关切换，不是 failsafe 动作；不能把它推广成所有 `SIM_RC_FAIL=2` 测试的固定结果。

**本次分析复盘**：

1. 最关键的错误是没有在分析开始时隔离并核对控制输入源。QGC Virtual Joystick 持续发送 RC override，直接干扰了被测的 RC 通道；`RCI2.OMask=15` 已能给出这个信号，我却先沿参数注入代码和模式切换做推断，导致真实原因最后才被发现。
2. 把 UDP 代码写入 950 μs 当成飞控最终收到 950 μs，漏掉 `RC_Channel::update()` 中 override 优先级。应沿信号完整路径核对：注入值 → override 后的 `RCIN` → `RCI2` flags/mask → failsafe 状态 → `MODE` 原因码。
3. 把 `00000028` 的 FBWA 切档现象推广成 `SIM_RC_FAIL=2` 的普遍行为，忽略中位档依赖当次 `FLTMODE` 参数。不同 BIN 必须按各自 PARM 和事件独立判断。
4. 应先分析最新日志中的输入源状态和关键字段，再形成因果解释；证据不足时标明未知项，不用猜测代替可直接读取的日志证据。

## 5. GCS 心跳丢失：验证数传故障处置

只保留 MAVProxy 为心跳源，断开 QGC 及其他 GCS 的发送连接；确认 MAVProxy 的源系统 ID 与飞控监控对象一致。

起飞前：

```text
param set FS_GCS_ENABL 1
param set FS_LONG_TIMEOUT 5
set heartbeat 1
```

完成第 2 节后：

```text
set heartbeat 0                    # 停止 MAVProxy 心跳，仍保留控制台
# 等待超过 5 s，观察自动模式变化
set heartbeat 1
param set FS_GCS_ENABL 0            # 本例结束，恢复本例前配置（若原值非 0，改回原值）
mode qland
```

**当前配置与预期结果**：00000022 的 `FS_GCS_ENABL=0`，原配置不启用 GCS 失效保护；本例显式设置为 1 后才验证此功能。保持第 4 节的 `Q_OPTIONS=10485760`，从 QLOITER 丢失被监测心跳超过配置的 5 s 后，应出现 GCS failsafe，并自动 **QLOITER→QLAND**（含检查周期延迟）。恢复心跳应清除 GCS 故障，但不要求自动恢复 QLOITER。如果没有动作，先检查是否仍有其他心跳源续命。

## 6. GPS 丢失：验证 EKF 降级/位置保持能力

起飞前记录原值：

```text
param show SIM_GPS_DISABLE
param show SIM_GPS2_DISABLE
param show FS_EKF_THRESH
```

完成第 2 节后：

```text
param set SIM_GPS_DISABLE 1
param set SIM_GPS2_DISABLE 1        # 本例关闭两路 GPS
# 观察 20 s；记录 GPS 状态、位置漂移、EKF 和模式
param set SIM_GPS_DISABLE 0
# SIM_GPS2_DISABLE 恢复起飞前值；默认未启用的备用 GPS 不要额外开启
# 等待 GPS/EKF 恢复
mode qland
```

**有效判据**：GPS 数据/定位状态确实失效，记录 EKF 方差和实际降级时间。短时惯性保持、没有立即切模式是可能结果；不能据此宣称故障未注入。`FS_EKF_THRESH=0` 时不能验收 EKF failsafe 触发。

## 7. 高度地理围栏：验证越界提示与动作

高度按 AHRS 相对 Home 高度（m）判断，`FENCE_TYPE=1` 仅选择最大高度围栏。关闭 Virtual Joystick，保持其他故障注入关闭。`00000034.BIN` 已验证 15 m 最大高度围栏触发及 QRTL 自动降落，见下方结果。

```text
# 未解锁时配置；关闭 QGC Virtual Joystick
param set FENCE_TYPE 1
param set FENCE_ALT_MAX 15
param set FENCE_ACTION 1             # Plane RTL 动作
param set FENCE_AUTOENABLE 0
param set FENCE_ENABLE 1             # 在 TYPE 等配置完成后设置
param show Q_RTL_MODE               # 00000034 为 3：RTL 立即转 QRTL
mode guided
arm throttle
takeoff 20
# 等待高度越过 15 m，观察围栏触发及自动处置，不手动切模式
```

以上为本次已验证配置；若只验证告警，另次飞行设置 `FENCE_ACTION=0`，该工况的无告警问题尚未由本次试验解释。无需把 `fence disable/enable` 作为已验证流程的必需步骤；它们保留为运行时使能排查工具。

`fence enable` 发送 `MAV_CMD_DO_FENCE_ENABLE`，直接调用运行时 `AC_Fence::enable()`，而不是只写参数。若启用位图由禁用变成高度启用，BIN 应记录 `EV.Id=41`（FENCE_ENABLE）及 `76`（FENCE_ALT_MAX_ENABLE）。参数变化路径不一定记录这两个事件，因此仅缺事件不能证明围栏未启用。`FENCE_ACTION=0` 时 SYS_STATUS 的 fence enabled 位按设计为假，不能据此认定没有执行检测，也不应等待 `auto-enabled` 文本（本例没有启用自动使能）。

越界后应有高度围栏 `breached` 文本及 `ERR` 的 FAILSAFE_FENCE 记录；动作 0 不切模式，动作 1 进入 Plane RTL 路径，后续行为还需结合 QuadPlane 的 RTL 配置判断，不能直接承诺最终自动降落。检测在 Plane 约 3 Hz 执行，使用 `POS.RelHomeAlt` 对照边界，不能用 GPS 海拔直接对比 10 m。

### 00000034.BIN：高度围栏触发及自动降落有效

本次固件日志标识为 `ArduPlane V4.6.3 (59329489)`。实际 PARM：`FENCE_ENABLE=1`、`FENCE_TYPE=1`、`FENCE_ALT_MAX=15 m`、`FENCE_ACTION=1`、`FENCE_AUTOENABLE=0`、`Q_RTL_MODE=3`；RC override mask 全程为 0。用户说明本次直接用 `param set FENCE_ENABLE 1` 启用，日志起始快照已为 1，没有记录该命令的执行时刻。

| 飞控启动后时间（s） | 原始日志证据 | 含义 |
|---:|---|---|
| 250.326 | `POS.RelHomeAlt=15.007 m` | 首个达到 15 m 的 POS 采样 |
| 250.393 | `Max Alt fence breached`；`ERR.Subsys=9,ECode=1` | 最大高度围栏越界检测触发 |
| 250.393 | `MODE=21,Rsn=44` | QRTL；原因是 QRTL_INSTEAD_OF_RTL |
| 250.396 | `Land descend started` | 进入垂直着陆下降流程 |
| 251.626 | 最高相对 Home 高度 `15.848 m` | 触发后的爬升惯性超调约 0.85 m |
| 284.723 | `Land complete`、`Throttle disarmed` | 自动降落完成并解除解锁 |

代码链为最大高度越界 → Plane 围栏 ACTION=1 请求 RTL → `Q_RTL_MODE=3` 在 RTL 进入时立即改为 QRTL → 垂直降落。因立即发生内部模式转换，MODE 中不要求单独出现 RTL 或原因码 FENCE_BREACHED；本次 QRTL 原因码 44、越界文本、ERR 和降落事件共同构成证据。越界首个 POS 采样至告警约 0.067 s，仅为本次采样时序，不是精确控制延迟。

结论：本次最大高度围栏的检测、提示、自动处置到落地链路有效；围栏是越界后响应，不能保证实际高度绝不超过 15 m。此结论适用于本次参数与飞行状态，不覆盖水平围栏或其他 ACTION。与 00000033 相比 ACTION 从 0 变为 1、上限从 10 m 变为 15 m，且使能操作时序未完整记录，因此不能只凭本次成功断言旧日志无告警的唯一原因已查清。

### 00000032 / 00000033 日志复核（2026-11-11 更正）

- `00000032.BIN`：首次飞行约 10.16 m，初始上限 15 m。289.309 s 把上限降为 5 m 时仍在约 10.10 m 悬停，310.554 s 才由 GCS 切 QLAND；380.470 s 再次解锁，后段达到约 19.93 m。全程未记录围栏 breach。此前“降上限时已落地、后段没有重新解锁”的解释错误，已撤回。
- `00000033.BIN`：`FENCE_ENABLE=1`、`FENCE_TYPE=1`、`FENCE_ALT_MAX=10`、`FENCE_ACTION=0`、`FENCE_AUTOENABLE=0`；GUIDED 飞行最高 `POS.RelHomeAlt=19.77 m`，无 breach 文本、ERR 或围栏模式变化。唯一 `EV.Id=62` 是 EKF_YAW_RESET，不是围栏启用事件。RC override mask 为 0。这次明确越过高度参数，但未记录预期告警；动作 0 下无模式变化本身符合配置。

当前日志没有直接记录 `_enabled_fences`，不足以确认运行时使能状态，也不能确定缺告警的根因。代码 `AC_Fence::update()` 只在 ENABLE/AUTOENABLE 参数变化时重建位图，TYPE 在线修改不直接刷新是一个可能原因；PARM 的 Default=4 只表示默认值，不证明本次飞行的修改顺序。此前将此可能性写成已确认根因不准确。以上直接命令使能流程用于取得明确的命令确认与运行时事件，若事件确认后仍越界无告警，再定位检测调用和使用中的固件。

## 8. 空速冻结：验证传感器注入

起飞前：

```text
param show SIM_ARSPD_FAIL           # 记下原值，恢复时使用
param show ARSPD_USE
```

完成第 2 节后：

```text
param set SIM_ARSPD_FAIL 30         # 固定模拟空速为 30 m/s
# 观察 10 s，对照 ARSP 与仿真真实运动
# param set SIM_ARSPD_FAIL <起飞前原值>（替换后执行）
mode qland
```

**有效判据**：ARSP 明显偏离静止悬停的真实空速，恢复后读数正常。本例只证明空速故障注入有效，不证明 TECS 回退或转换中止；后两项需要另做固定翼/转换工况。

## 9. 罗盘故障：验证冗余/估计器响应

起飞前：

```text
param show SIM_MAG1_FAIL
param show COMPASS_USE
param show COMPASS_USE2
```

完成第 2 节后：

```text
param set SIM_MAG1_FAIL 1
# 观察 20 s，记录 MAG、EKF 航向源/创新、ATT.Yaw 和 RATE.Y
param set SIM_MAG1_FAIL 0            # 本例要求起飞前原值为 0
# 等待恢复稳定
mode qland
```

**有效判据**：确认故障实例的实际数据/健康状态改变，并记录备用罗盘或其他航向源是否接替。若该实例原本未使用，只证明注入成功，不能证明冗余切换。

## 10. 本轮覆盖与结果记录

| 工况 | 本轮验证的功能 | 不能据此证明 |
|---|---|---|
| 单桨失效 | 物理失效后的高度/姿态闭环 | boost 必定触发、所有工况安全 |
| RC 丢失 | 接收机失效检测和模式处置 | GCS 失效 |
| GCS 丢失 | 心跳超时和模式处置 | 无线电硬件可靠性 |
| GPS 丢失 | EKF 间接响应与恢复 | 全传感器失效可控 |
| 空速冻结 | 传感器故障注入 | 固定翼/转换保护 |
| 罗盘故障 | 航向估计器故障响应 | 所有 IMU/EKF 故障覆盖 |

每次只记录：BIN 编号、注入/恢复时刻、故障是否实际生效、告警/模式、ATT/RATE 峰值、掉高、恢复结果。ATT 姿态是度，不乘 180/π；实际 Pitch 与目标 DesPitch 分开统计。

电池、倾转卡滞、舵面失效、转换保护等见参考文档，待确认实际注入接口及指定工况后再给独立命令流程；不能用未核实的参数命令冒充覆盖。
