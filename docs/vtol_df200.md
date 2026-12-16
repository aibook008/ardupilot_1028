# DF-200 八旋翼倾转旋翼：当前 SITL 实现说明

本文记录当前仓库中的实现和可复现操作。旧分支中的试飞编号、临时增益、已撤销的
AC_PosControl 改动和历史故障分析不作为当前配置依据。

当前模型采用 ZeroOneM9 电机顺序：M1～M4 为外侧 60 in 固定垂直桨，M5～M8 为内侧 40 in
倾转桨。2026-12-08 实际验证通过：用户指定命令自动编译成功；45 秒只读检查收到 48 个未解锁心跳，全部 151 项有效 DF200 参数回读一致，八电机混控初始化成功，GPS fix_type=6、10 颗模拟卫星，Home 已建立，AHRS 切入 EKF3（flags=831）。运行进程二进制 SHA-256 与本次构建产物一致。
详细证据见 [启动回读](../m9_docs/validation/results/20261208_df200/startup_final.json)。

## 1. 当前代码入口

| 位置 | 当前职责 |
|---|---|
| Tools/autotest/pysim/vehicleinfo.py | 注册 quadplane-df200，绑定 df200.json 和默认参数 |
| Tools/autotest/models/df200.json | 质量、惯量、每个电机的位置、推力方向、旋向和动力参数 |
| Tools/autotest/default_params/quadplane-df200.parm | QuadPlane、倾转、空速、控制增益和 VT8_Mn_* 参数 |
| scripts/df200_motor_matrix.lua | 建立 Q_FRAME_CLASS=15 的八电机静态混控矩阵 |
| libraries/SITL/SIM_QuadPlane.cpp | -df200 选择 Frame("df200")，设置质量和动力记账 |
| libraries/SITL/SIM_Frame.cpp | df200_motors[]、JSON 装载、r×F 力矩、外/内桨推力表 |
| libraries/SITL/SIM_Motor.cpp | PWM、倾转、电机位置、推力和反扭矩计算 |
| libraries/SITL/SIM_Plane.cpp | -df200 固定翼气动几何、导数和舵面力矩 |
| libraries/SITL/SIM_DF200_OuterBench.h | 外侧 60 in 实测推力/转矩表 |
| docs/scripts/df200_*.py | 日志分析、推力校准、过渡和力矩预算 |

-df200 判断必须放在 -jt20 判断之前，否则字符串匹配可能把 DF-200 识别成 JT-20。

## 2. 构型、坐标和编号

df200.json 使用 APM 机体系：X 向前、Y 向右、Z 向下，原点为垂起质心。三维位置已经写入
JSON，仿真代码直接使用，不再由电机角度推算。

| 电机 | 用途 | 位置 (x,y,z) m | 旋向 | 倾转 |
|---|---|---:|---|---|
| M1（数据库⑦） | 外 60 in，固定垂直 | (1.150,-2.732,-0.270) | CCW | 否 |
| M2（数据库③） | 外 60 in，固定垂直 | (1.150,2.732,-0.270) | CW | 否 |
| M3（数据库④） | 外 60 in，固定垂直 | (-1.150,2.732,-0.270) | CCW | 否 |
| M4（数据库⑧） | 外 60 in，固定垂直 | (-1.150,-2.732,-0.270) | CW | 否 |
| M5（数据库⑤） | 内 40 in，倾转 | (1.725,-1.315,-0.409) | CW | 是 |
| M6（数据库①） | 内 40 in，倾转 | (1.725,1.315,-0.409) | CCW | 是 |
| M7（数据库②） | 内 40 in，倾转 | (-1.715,1.315,-0.944) | CW | 是 |
| M8（数据库⑥） | 内 40 in，倾转 | (-1.715,-1.315,-0.944) | CCW | 是 |

SIM_Frame.cpp 的 df200_motors[] 电机角度：

~~~text
M1 -67.16°   M2  67.16°   M3 112.84°   M4 -112.84°
M5 -37.32°   M6  37.32°   M7 142.52°   M8 -142.52°
~~~

角度是倾转轴和舵机映射参数，不是电机位置。M5～M8 使用 pitch_min=0、pitch_max=-90；
SERVO13/14_FUNCTION=41 负责统一倾转，current_tilt=0 对应垂直。

## 3. SITL 力和力矩

vehicleinfo.py 绑定的模型字符串是：

~~~text
quadplane-df200:Tools/autotest/models/df200.json
~~~

Frame::init() 读取 motorN_position、motorN_vector、motorN_yaw，再传给
Motor::setup_params()。所以当前 SITL 并非只定义角度，每个电机的三维安装位置已经进入
动力学。

SIM_Motor.cpp::calculate_forces() 的过程为：

1. PWM 转成电机指令，并由倾转舵机得到旋转角；
2. M1～M4 查外侧 60 in 表，M5～M8 查内侧 40 in 表；
3. 旋转推力方向 [0,0,-1]；
4. 按电机倾转舵机位置旋转推力轴，并计算桨盘局部机体速度 `velocity_air_bf - position % gyro`；
5. 计算 `velocity_in = max(0, motor_vel · motor_thrust_axis)`，将同一轴向来流用于内桨推力、功率和反扭矩查表；
6. 计算 F_i = thrust_vector_i * T_i，以及 M_geom_i = r_i × F_i。

Frame::calculate_forces() 汇总八个电机的力和力矩。QuadPlane 再把固定翼气动力矩除以惯量，
与旋翼角加速度相加。

当前 JSON 关键值：

| 字段 | 当前值 | 说明 |
|---|---:|---|
| mass | 253.333 kg | QuadPlane 初始化后乘 1.5，飞行质量约 380 kg |
| moment_inertia | [783.6,464.3,1052.3] kg·m² | 当前垂起惯量 |
| num_motors | 8 | M1～M8 |
| diagonal_size | 5.93 m | 模型尺度参数 |
| disc_area | 10.54 m² | 四个 60 in 加四个 40 in |
| refVoltage/maxVoltage | 400 V | 高压动力系统 |
| propExpo | 0.65 | 通用模型参数 |
| hoverThrOut | 0.30 | 动量模型保留参数 |

SIM_Frame.cpp 对 df200 覆盖推力模型，并打印：

~~~text
DF-200: thrust model = prop tables (M1-4 outer 60in, M5-8 inner 40in)
~~~

## 4. VT8 混控矩阵、TE 和 YE

scripts/df200_motor_matrix.lua 由 SCR_ENABLE=1 加载，读取 .parm 中的 VT8_Mn_* 参数并调用
MotorsMatrix:add_motor_raw()。计算式：

~~~text
max_abs_x = 1725 mm
max_abs_y = 2732 mm
roll_factor  = -(y / max_abs_y) * TE
pitch_factor =  (x / max_abs_x) * TE
yaw_factor   =  ROT * YE
~~~

列顺序为 roll、pitch、yaw，未列公共 throttle 列。当前矩阵结果：

| 电机 | roll | pitch | yaw |
|---|---:|---:|---:|
| M1 | +1.000 | +0.667 | +1.000 |
| M2 | -1.000 | +0.667 | -1.000 |
| M3 | -1.000 | -0.667 | +1.000 |
| M4 | +1.000 | -0.667 | -1.000 |
| M5 | +0.321 | +0.667 | -0.667 |
| M6 | -0.321 | +0.667 | +0.667 |
| M7 | -0.321 | -0.663 | -0.667 |
| M8 | +0.321 | -0.663 | +0.667 |

TE/YE 是人为设置的控制权重，不是 SITL 从力矩方程自动反解的量。外侧桨为 1.0，内侧
桨为 0.667；ROT 只决定旋向符号。z 坐标不进入 Lua 矩阵，只在 SITL 的 r×F 物理力矩中
生效。因此矩阵是“控制分配”，JSON 和 SIM_Motor 是“被控对象”；改变 TE/YE 会改变八路
PWM 如何分配，不会改变电机安装位置或 r×F 公式。

## 5. 固定翼气动模型

SIM_Plane.cpp 的 -df200 分支当前主要值：

| 参数 | 当前值 |
|---|---:|
| S / b / c | 5.28846 m² / 7.5 m / 0.70513 m |
| CL0 / CLa | 0.311 / 6.023 rad⁻¹ |
| CD0 | 0.03195 |
| Cm0 / Cma / Cmq | -0.0069 / -0.487 / -19.287 |
| Clp | -0.5873 |
| Clβ / Cnβ / CYβ | -0.093 / 0.015 / -0.44 |
| 舵面项 | Clδa=0.25，代码中的 Cmδe=1.21，Cnδr=0.069 |
| CGOffset | (-0.054, 0, 0) m |

这些系数只影响固定翼气动力和气动力矩，不改变八电机混控矩阵。

## 6. 参数文件关键项

Tools/autotest/default_params/quadplane-df200.parm 当前关键项：

| 参数 | 值 | 作用 |
|---|---:|---|
| Q_ENABLE | 1 | QuadPlane |
| Q_FRAME_CLASS | 15 | MotorsMatrix 脚本矩阵 |
| Q_TILT_MASK | 240 | M5～M8 倾转 |
| Q_TILT_TYPE | 0 | 统一倾转 |
| Q_TILT_MAX | 60 | 最大倾转参数 |
| Q_ASSIST_SPEED | 10 | VTOL 辅助空速门限 |
| AIRSPEED_CRUISE/MIN/MAX | 48.6/40/60 | 175 km/h 设计巡航目标及当前 SITL 运行设置 |
| Q_M_THST_HOVER | 0.80 | 源目录 A/B 参数中的悬停推力估计值，非直接电机指令 |
| Q_M_THST_EXPO | 0.65 | 参数文件油门曲线 |
| SERVO5～12_FUNCTION | 33～40 | 电机 1～8 |
| SERVO13/14_FUNCTION | 41 | 统一倾转 |
| SCR_ENABLE | 1 | 加载 DF-200 Lua |
| SCR_DIR_DISABLE | 1 | DF-200 禁用 ROMFS_custom 的通用 VT8 脚本，避免与 DF-200 Lua 重复初始化 |

2026-12-08 同步源目录当前工作区参数（含厂商 BIN 对比配置），不把旧悬停参数当作当前值。
当前 `Q_M_PWM_MIN/MAX=1100/1900`、`Q_TRANSITION_MS=5000`、`Q_TILT_RATE_UP/DN=5`，
`Q_TRAN_PIT_MAX=5`、`TECS_TIME_CONST=4`、`TECS_PTCH_DAMP=0.7`。
目标 Plane 4.7 将 `ARMING_CHECK=0` 适配为 `ARMING_SKIPCHK=-1`（仅 SITL）；源专有
`Q_TF_YAW_*`、`Q_TILT_CRD_*` 在目标控制器不存在，保留为注释，不参与加载。源 CRD_EN=0。
本次迁移物理模型和启动配置，不代表两个分支的转换控制器或飞行表现完全相同。

VT8_M1_* 到 VT8_M8_* 与 df200.json 的坐标、旋向同步。修改位置必须同时检查 JSON、Lua
默认值和 .parm，否则控制分配和 SITL 物理位置会不一致。

## 7. 编译、启动和检查

~~~bash
./waf configure --board sitl --debug
./waf plane -j2
~~~

标准入口自动绑定模型和参数：

~~~bash
./Tools/autotest/sim_vehicle.py \
    -v ArduPlane -f quadplane-df200 -w --no-mavproxy
~~~

`--no-mavproxy` 不会自动连接地面站；出现 `Waiting for connection ....` 时，用地面站连接
`TCP 127.0.0.1:5760`，SITL 会继续初始化。可在另一个终端运行只读启动检查（不会解锁）：

~~~bash
python3 m9_docs/validation/check_df200_startup.py --output /tmp/df200_startup.json
~~~

不要在 -f quadplane-df200 后重复追加 JSON。只检查模型加载可以运行：

~~~bash
build/sitl/bin/arduplane -w \
  -M 'quadplane-df200:Tools/autotest/models/df200.json' \
  --defaults Tools/autotest/default_params/quadplane.parm,Tools/autotest/default_params/quadplane-df200.parm \
  --base-port 5770
~~~

应看到 Loaded model params from .../df200.json 和上面的 DF-200 推力表提示。若随后出现
socket failed - Operation not permitted，是运行环境的 UDP 限制，不是编译或模型解析错误。

## 8. 日志、脚本和任务

当前代码按约 20 Hz 追加写入：

| 文件 | 位置 | 内容 |
|---|---|---|
| /tmp/df200_rotor.log | SIM_Frame.cpp | 总推力、总力矩、Mgeom=Σ(r×F)、桨反扭及逐电机数据 |
| /tmp/df200_aero.log | SIM_Plane.cpp | 空速、攻角/侧滑角、气动力和气动力矩 |
| /tmp/df200_mix.log | AP_MotorsMatrix.cpp | 混控输入、姿态分配和八路输出 |
| /tmp/df200_dyn.log | SIM_QuadPlane.cpp | 固定翼/旋翼角加速度和陀螺前后值 |

日志为追加模式。配套分析工具：

~~~bash
python3 docs/scripts/df200_transition_log.py logs/00000NNN.BIN
python3 docs/scripts/df200_force_budget.py logs/00000NNN.BIN
python3 docs/scripts/df200_throttle_calibration.py ...
python3 docs/scripts/df200_corridor.py ...
~~~

任务文件位于 Tools/autotest/Generic_Missions/：

~~~text
DF200_hover.txt
DF200_hover_gqc.txt
DF200_transition.txt
DF200_fw_cruise.txt
DF200_full.txt
DF200_brake.txt
~~~

建议先 QHOVER/QLOITER 检查八路输出、悬停推力和姿态力矩，再运行 transition，最后运行
完整任务。

## 9. 当前状态和限制

1. 当前实现包含三维电机位置，几何力矩不是由电机角度近似得到的。
2. Lua 矩阵是静态归一化分配，不根据空速自动衰减，也不使用 z 坐标。
3. M1～M4 与 M5～M8 使用不同实测推力模型，但共享通用 Motor 框架。
4. JSON 的 mass 是 QuadPlane 乘 1.5 之前的值，修改质量时不能只看 JSON 数字。
5. 已验证 SITL 编译、初始化及完整任务飞行；详见第 10 节。验证结论限于记录的参数、
   模型、海拔、质量和任务，不等于台架或实机性能验证。
6. 修改 AC_PosControl、SITL.h 等公共接口时，应保持当前基线兼容性，不要直接覆盖旧 DF200
   分支的整套控制器改动。

## 10. 2026-12-08 转换飞行追加验证

用户20米航线在30°/s前倾下坠落。100米自动航线对照支持将前倾放慢到5°/s，给增速和纠偏留时间；只改速率/合法30000ms参考两组均完成起飞到降落上锁。正转换仍掉高约8.5米，回转换最高约208米，尚非调参完成。历史500000ms实际不能按500秒解释。

详见 [日志分析与同航线对照](test_data/20261208_df200_transition/report.md)。历史参考参数保存为 `Tools/autotest/default_params/quadplane-df200-transition-reference.parm`。

后续按设计巡航 175 km/h 完成前转换/固定翼交接对照，主默认值现为巡航 48.6、MIN 40、MAX 60 m/s；转换俯仰 5°、退推 5000 ms、UP/DN 5°/s，TECS 时间常数 4 s、俯仰阻尼 0.7。100 米任务两次完成自动起飞至着陆上锁，最终组转换高度 98.41～102.44 米，交接后 25 秒约 96.43～100.55 米。回转换仍上冲至约 115.47 米，低高度/风扰/实机仍待验证；见 [能量与交接报告](test_data/20261208_df200_transition/energy_report.md)。第 9 节启动验证是此前阶段记录，飞行结论以本节追加证据为准。

## 11. 2026-12-15 轴向来流修正与 380 kg 全流程验证

`SIM_Motor.cpp` 两个 `Motor::calculate_forces` 重载现在都按实际推力轴计算轴向来流，并将结果用于内桨推力、功率和扭矩查表。主参数文件中的 `AIRSPEED_CRUISE/MIN/MAX=48.6/40/60` 与本次运行参数一致；模型基础质量 253.333 kg 经 QuadPlane ×1.5 后为 380 kg。

本次 100 m AGL、海平面起点、约 40 km 往返任务完成垂直起飞、正转换、固定翼航点、回转换、VTOL 降落和解除武装。GPS 积分距离 38.667 km；300～700 s 平均空速 48.599 m/s，内桨平均轴向来流 48.928 m/s。正转换 22.098 s，最大掉高约 1.10 m。完整复现命令、参数副本、日志、BIN 哈希和阶段分析见 [全流程验证记录](test_data/20261208_df200_transition/inflow_full_380kg_175kmh_40km_20261215_corrected/README.md)。

本次巡航轴向来流低于 50 m/s，因此没有验证 50～60 m/s 推力敏感性项；也没有执行旧/新算法受控 A/B。BAT 累计值存在明显尺度异常，本次不以该字段报告 SOC、耗电或续航。台架、实机和其它高速包线仍待验证。
