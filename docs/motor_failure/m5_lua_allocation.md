# M5 失效后的受控下降：Lua 仿真流程

更新：2026-11-11。当前目标是失效后保持滚转/俯仰可控并下降着陆，不要求七桨持续定高、不要求锁定航向。仅用于当前 350 kg、DH40 MAX 静态内桨表的 DF-200 垂直飞行；本版未飞行验证。

## 42 号日志说明

- 起飞前 SIM_MOT_FAIL=16、SCR_USER3=5、SCR_USER4=0.30；日志 Q_M_BAT_VOLT_MAX 实际为 420，与原矩阵计算时关闭电压补偿的口径不一致。
- 最高约 9.987 m，证明比上一版有改善；但 RATE.Y 最低约 −380.47 °/s。117～122 s 实际高度仍为 9.70～9.99 m，而偏航速率从约 −290 增长至 −356 °/s。
- 122 s 后失高，触地前 Roll/Pitch 峰值约 17.81°/19.31°；130.550 s 以模型记录的约 1.43 m/s 触地。MODE 保持 GUIDED，没有进入 QLAND；这次是失高，不是完成了受控降落。
- RATE.YOut 最高约 8.98，但 profile=5 的 yaw 分配系数为零，不能将该控制器请求直接当作实际偏航差动。实际旋转仍会改变机体耦合和各桨来流。

![42 号日志响应](figures/log42_yaw_response.png)

## 新方案：profile=6

保留旧 profile=5 便于对比，新增 SCR_USER3=6：

1. 重分配承载基准，在静态设计点减小偏航反扭矩偏置；允许健康 M6 增加承载，不将它关停。
2. 滚俯差动仍只交给四个小桨，SCR_USER4=0.30 保持不变。
3. 根据 gyro.z 加入有限偏航角速度阻尼；不使用原航向 PID 的累计输出、不增加积分、不要求重新对准原航向。偏航阻尼可以小幅改变大小桨的 collective 比例。
4. 先保留当前滚俯请求余量，再限制偏航修正。50 Hz 更新分配，约 2 Hz 输出 YDAMP 与 YR_DPS 便于观察；这两项是地面站 named-float 遥测，不保证写入 BIN。

当前矩阵（每行的前两列再乘 SCR_USER4）：

| 电机 | roll | pitch | yaw | 基准 throttle |
|---|---:|---:|---:|---:|
| M1 | −0.50000000 | +0.50000000 | 0 | 1.00000000 |
| M2 | +0.47799503 | −0.47799503 | 0 | 0.47975592 |
| M3 | +0.50000000 | +0.35330046 | 0 | 1.00000000 |
| M4 | −0.35330046 | −0.50000000 | 0 | 1.00000000 |
| M5 | 0 | 0 | 0 | 0 |
| M6 | 0 | 0 | 0 | 0.29265243 |
| M7 | 0 | 0 | 0 | 0.82933332 |
| M8 | 0 | 0 | 0 | 1.00000000 |

偏航阻尼通过 throttle 系数增量叠加，未恢复 yaw 列。方向向量为：

```text
M1         M2          M3   M4          M5  M6          M7           M8
-0.305407  -0.561778    1    0.745554    0   0.134940   -0.607387    -0.357726
```

该方向在设计点一阶不改变升力和滚俯力矩，正幅值产生正偏航力矩。幅值请求为 clamp(−0.08×gyro.z, ±SCR_USER5)，gyro 单位 rad/s；SCR_USER5 默认 0 对应 0.10，正值上限 0.12，负值关闭阻尼。随后按估计的各电机剩余余量进一步缩小。修正量是混控坐标，不是 PWM 百分比或实际推力比例。

设计假设：rho=1.16 kg/m³、零来流、350 kg、EXPO=.3、SPIN=.15/.95、电压补偿关闭。profile=6 的静态升力/滚俯仍满足平衡，偏航偏置从 profile=5 设计点约 −108.7 N·m 减至 −80 N·m（试验设计值，未验证安全），设计 collective 约 0.8322。仍存在偏航偏置，所以不保证零转速。

## 推荐流程：健康起飞，再故障降落

更新实际加载的 scripts/df200_motor_matrix.lua 后重启 SITL；Q_FRAME_CLASS=17，停用冲突的 JT_1 矩阵脚本。关闭 QGC Virtual Joystick，核对实际 RCIN.C3 中位。42 号日志 FENCE_ENABLE=0、FENCE_ALT_MAX=100 m，若改变了围栏配置，应避免其先行触发干扰本试验。

```text
# 解锁前：健康八桨，准备本次阻尼和动力映射
param set SCR_USER1 0
param set SCR_USER3 0
param set SCR_USER4 0.30
param set SCR_USER5 0.10
param set SIM_MOT_FAIL 0
param set Q_M_THST_EXPO 0.3
param set Q_M_SPIN_MIN 0.15
param set Q_M_SPIN_MAX 0.95
param set Q_M_BAT_VOLT_MAX 0
rc 3 1500
arm throttle
mode guided
takeoff 20
# 高度约 20 m 且爬升结束，再切 QLOITER 稳定约 5 s
mode qloiter

# 下面三条连续执行；不等待七桨悬停
param set SIM_MOT_FAIL 16
param set SCR_USER3 6
mode qland
# 确认：DF200 alloc p=6 smallRP=0.30 ydamp=0.100
# 持续记录至 Land complete / Throttle disarmed
```

两条参数命令与模式命令有先后时差，这是“已知 M5 失效后的分配/降落验证”，不验证自动识别时效。不要提前设置 profile=6 后仍将八桨阶段称为健康基线，因为它已将 M5 的分配归零。

必须确认 Q_M_BAT_VOLT_MAX=0。否则偏航阻尼会禁用并提示 DF200 yaw damping OFF；不能把禁用状态的结果当作本方案验证。结束后解除武装，再恢复 SCR_USER3=0、SIM_MOT_FAIL=0 和原电压补偿参数（当前默认 420）。

若需要补充“从起飞前只有七桨”的试验，可另开一次，在解锁前设置 SIM_MOT_FAIL=16、SCR_USER3=6；离地到适当高度后尽早 QLAND，不要求先完成长期定高。但它不能替代空中故障后的下降试验。

## 判据与限制

- MODE 应进入 QLAND；看 QTUN.DCRt 是否给出负目标、CRt 是否跟随。按 42 号参数，12 m 以上常规目标约 −0.8 m/s，6～12 m 逐渐过渡至 −0.5 m/s，最后阶段约 −0.5 m/s；模式状态和人工覆盖可改变目标。
- 看实际 Roll/Pitch 和 RATE.R/P 是否收敛、RATE.Y 是否停止持续增长；能下降但持续加速旋转或倾倒不算通过。QTUN.Alt 下降本身不是成功证据。
- 看 RCOU.C5～C12、MOTB.FailFlags 和失推告警。触地前的响应与触地冲击分开统计；告警或 boost 标志不代表已恢复。
- 本版只在局部线性模型中解耦。有限修正、旋转来流、密度变化、现有 C++ 统一限幅，以及其实际 collective 与 Lua 估计值的差别，都可能破坏解耦和余量估计。没有实现 C++ 级硬优先级，也没有保证受控下降已经成功。

## 验证与复现

生成：python3 docs/scripts/df200_m5_small_rp_matrix.py。计算结果见 [m5_small_rp_design.json](figures/m5_small_rp_design.json)，原 profile=5 保留在独立矩阵中。

本版通过静态基准/增量矩阵检查与实际 Lua 5.3 接口替身执行检查：模式切换、阻尼方向/限幅、滚俯余量优先、低油门和电压条件禁用、持续刷新、恢复八桨。未运行本版飞行仿真。
