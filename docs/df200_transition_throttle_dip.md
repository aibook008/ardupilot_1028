# DF-200 倾转转换初期油门凹陷分析

**日志**: `logs/00000014.BIN`、`logs/00000015.BIN`（SITL，ArduPlane V4.6.3 (7d33d229)，QuadPlane Frame: DF-200 dyn 8x fade-PYk）

**与代码版本对应关系**: 分支 `qhz/plane_4.6.3`，行号以本仓库当前代码为准（已逐条验证）。

---

## 1. 现象

两次 AUTO 任务 VTOL takeoff → 转换过程中，倾转初期（Tilt 0°→10° 左右）四旋翼电机油门出现短暂下降：

| 日志 | 转换开始 | 油门凹陷 | 谷底 | 回升到峰值 |
|---|---|---|---|---|
| 00000014 | t≈63.0s, AS=1.3 | 0.63 → 0.55 (−8%) | Tilt≈10° | 0.66~0.68 @ Tilt 45° 保持段后段 |
| 00000015 | t≈254.0s, AS=0.9 | 0.60 → 0.53 (−7%) | Tilt≈8° | 0.64 @ Tilt≈32° |

凹陷时间均 < 1.5 s，随后油门爬升，再随空速建立单调衰减（机翼接管）。

## 2. 关键数据

### 2.1 00000015 转换段（QTUN / TILT / PSCD 对齐）

PSCD 字段为 NED 系（Z 向下为正）：`TPD/PD` 目标/实际位置（负值=高度），`TVD/VD` 目标/实际垂直速度（负=爬升），`TAD/AD` 目标/实际垂直加速度。

| t(s) | Tilt | ThI | TVD | VD | TAD | 释义 |
|---|---|---|---|---|---|---|
| 253.4 | 0° | 0.60 | −1.00 | −1.00 | 0.00 | 爬升段，目标 1 m/s 爬升 |
| 254.1 | 1° | 0.58 | −0.98 | −1.01 | **+0.50** | 转换开始，z 目标冻结 |
| 254.8 | 8° | **0.53** | −0.43 | −0.51 | **+0.80** | 油门谷底，TAD 钳在加速度上限 |
| 255.5 | 15° | 0.57 | +0.05 | +0.19 | +0.20 | 爬升刹停 |
| 257.2 | 32° | **0.64** | +0.04 | +0.12 | −0.02 | 油门峰值（cosθ 损失最大点） |
| 258.5 | 45° | 0.64 | — | — | — | 空速继续建立 |
| 270→290 | 45° | 0.68→0.52 | ≈0 | ≈0 | ≈0 | 机翼升力 ∝v² 接管 |

注：PSCD 的 TVD/VD/TAD 符号与 QTUN 惯例相反（NED），表中已按 NED 列出。

### 2.2 MOTT 细节

谷底附近 M1/3/5/7（~0.62）与 M2/4/6/8（~0.55）不对称，为自定义 fade-PYk 混控的力矩补偿；判定油门水平应看均值。

## 3. 力账分析

垂直方向力账（NED z 轴）：

```
T·cosθ + L(v) = mg + m·a_z
```

- **转换前**（悬停爬升）：θ=0，L≈0，`T = mg + m·a_climb`。油门 0.60 = 悬停油门 + 爬升推力余量。
- **刹爬升段**（凹陷期）：控制律要求 `a_z = +0.8 m/s²`（向下加速），对应推力减少 `m·0.8`，即 **0.8/9.8 ≈ 8% 油门**——与实测凹陷深度（7–8%）吻合。此阶段倾转的 cosθ 损失（8° 时仅 ~1%）是小项。
- **保持高度 + 继续倾转段**（15°→32°）：`T·cosθ = mg − L(v)`，θ 增大、v 尚小，净需求上升，油门爬到全程峰值——这与"有前飞、有倾转时油门应该上升"的直觉一致。
- **45° 后**：`L = ½ρv²SC_L` 随空速平方兑现，油门沿 0.68→0.52 平滑衰减，机翼接管，符合正账。

**结论**：凹陷是**命令侧的减速指令**（把爬升刹停），不是推力不足或控制失稳——PSCD 全程 VD 紧贴 TVD、PD 紧贴 TPD，控制收敛良好。

## 4. 代码实现链（为什么转换瞬间有向下加速度需求）

调用链（非简单相减，是 jerk-limited 输入整形器的输出）：

1. **目标切换**：转换开始，z 轴外部目标从"爬向 WP 高度"变为"保持当前高度"。
   - VTOL takeoff 完成时调 `QuadPlane::set_alt_target_current()`（quadplane.cpp:3707 `verify_takeoff()` 内）。
2. **速度指令入口**：`QuadPlane::set_climb_rate_cms(0)` → `pos_control->input_vel_accel_z(0, 0, false)`（quadplane.cpp:1120）。
3. **输入整形**：`AC_PosControl::input_vel_accel_z()`（libraries/AC_AttitudeControl/AC_PosControl.cpp:877）调用 `shape_vel_accel(vel=0, accel=0, _vel_desired.z≈−100 cm/s, _accel_desired.z, ...)`。整形器内部状态 `_vel_desired.z` 仍是上一阶段的 −1 m/s（NED），速度误差 `+1.0 m/s` 经 `sqrt_controller`（libraries/AP_Math/control.cpp）放大为加速度需求，被 `constrain_float(accel_target, accel_min, accel_max)` 削顶：
   ```cpp
   accel_target = constrain_float(accel_target, accel_min, accel_max);
   ```
   加速度上限来自 `set_max_speed_accel_z(-dn, up, pilot_accel_z*100)`（quadplane.cpp:3289）。日志 TAD 恒为 +0.8 m/s² = 需求撞上限 → 匀减速斜坡 1.25 s（= 1.0 m/s ÷ 0.8 m/s²），与 TVD 线性收敛时间吻合。
4. **加速度环减油门**：`AC_PosControl::update_z_controller()`（AC_PosControl.cpp:1024–1043）据 `accel_target` 输出油门，减去刹车所需的 8%。

即：**向下 0.8 m/s² 是整形器为"把 −1 m/s 爬升收敛到 0"给出的、贴着 Q_ACCEL 配置上限的减速度，不是显式指令。**

## 5. 倾转开始的触发链（AUTO 模式）

| 步骤 | 机制 | 代码位置 | 相关参数 |
|---|---|---|---|
| ① 助飞判定 | 空速 < 阈值 → `assisted_flight = true` | VTOL_Assist.cpp:59 `should_assist()`，quadplane.cpp:1507 调用 | **Q_ASSIST_SPEED**（ Parameters.cpp:111，`AP_GROUPINFO("ASSIST_SPEED", 24, ...)`），滞回 Q_ASSIST_DELAY |
| ② 转换状态机 | 进入 TRANSITION_AIRSPEED_WAIT，打 "Transition started" | quadplane.cpp:1516 | — |
| ③ 起飞门 | 高度达 WP 高度 + （可选）航向对齐 → `transition->restart()` 放行 | quadplane.cpp:3686 `verify_takeoff()` | 见下节 |
| ④ 倾转走角 | WAIT 阶段：FW 油门→倾角映射；TIMER 阶段：直接全前 | tiltrotor.cpp:401 `continuous_update()`，映射在 520 行附近 | **Q_TILT_MAX**（限幅）、**Q_TILT_RATE_UP**（限速，默认 40°/s，日志 0→45° 用 4.4 s 吻合） |
| ⑤ 空速达标 | 进 TRANSITION_TIMER，throttle fade 开始 | quadplane.cpp:1640 `TRANSITION_TIMER` 分支 | Q_TRANSITION_MS（日志 "airspeed reached 50.0"） |

另：自定义 corridor gate（tiltrotor.cpp:309 `corridor_gate_tilt`）可在 WAIT 阶段按空速门控倾转推进（TILT 日志的 `Crd` 字段）。

## 6. 航向对齐功能（参数实现）

本分支新增 **Q_OPTIONS bit 23（ALIGN_HDG_BEFORE_TRANS）**，定义于 quadplane.h:639：

```cpp
ALIGN_HDG_BEFORE_TRANS=(1<<23),
```

配套参数（均声明在 quadplane.cpp）：

| 参数 | 含义 | 默认 | 代码 |
|---|---|---|---|
| `Q_OPTIONS` bit 23 | 开启"起飞后先对齐再转换" | 关 | quadplane.h:639 |
| `Q_TF_YAW_ERR` | 对齐容差（航向误差小于该值才放行转换），Range 1–45° | 15° | `AP_GROUPINFO("TF_YAW_ERR", 40, ...)` quadplane.cpp:563 |
| `Q_TF_YAW_TMO` | 等待对齐时向 GCS 告警的间隔（s），0=每 5 s；只告警不强转 | 0 | `AP_GROUPINFO("TF_YAW_TMO", 41, ...)` quadplane.cpp:572 |

流程（quadplane.cpp:3688–3720）：

1. 起飞高度达标（`current_loc.alt >= next_WP_loc.alt`）后，若 bit23 开启：
2. `get_takeoff_align_yaw_cd()`（quadplane.cpp:3735）取**下一个 NAV 航点**的方位角作为目标航向；无位置航点则直接放行（避免纯起飞任务死锁）。
3. `takeoff_yaw_aligned()`（quadplane.cpp:3745）比较 `wrap_180(target − yaw)` 与 `Q_TF_YAW_ERR`；未对齐则保持悬停、按 `Q_TF_YAW_TMO` 间隔告警，返回 false 阻止 `transition->restart()`。
4. 对齐后打印 "VTOL takeoff: yaw aligned, transitioning" 放行。
5. 姿态环侧：对齐期间用 `input_euler_angle_roll_pitch_yaw(..., takeoff_yaw_target_cd, true)` 指令绝对航向（quadplane.cpp:3388–3400）。

日志验证：00000015 中 254.03 s `yaw aligned, transitioning` 与 `Transition started airspeed 0.9` 同刻，说明对齐门是转换放行链的最后一环。

## 7. 结论与改进方向

- 油门凹陷 = **爬升需求归零（输入整形器刹爬升，贴 Q_ACCEL 上限的匀减速）** 与 **倾转 cosθ 损失开始累积** 在同一秒内叠加；前者是主项（~8%），后者此时是小项。
- 随后 15°→35° 油门升至峰值、45° 后随空速平方衰减，完整复现 `T·cosθ + ½ρv²SC_L ≈ mg` 的力账。
- PSCD 显示跟踪良好（VD/TVD、PD/TPD 全程贴合），行为是**受控且收敛的**，非故障。
- 改进方向：
  1. 转换开始时 z 目标先保持当前爬升率 1–2 s 再收敛（`input_vel_accel_z(-100, 0)` 过渡），避免"边倾转边刹车"叠加，可消掉大部分凹陷；
  2. fade 曲线改为按力账反推（`mg − ½ρv²SC_L`）而非按空速线性衰减，避免"升力真空期"。
