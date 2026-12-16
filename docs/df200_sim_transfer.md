# DF-200 SITL 仿真工作交接

更新时间：2026-12-08
目标仓库：`/home/codyqin/Desktop/git/ArduPlane_ZeroOneM9_20261111/ardupilot`

2026-11-16 的历史同步记录：本目录已从 DF-200 工作仓库同步 DF-200 ZeroOneM9 构型的 SITL 仿真代码、参数、混控分配律、任务文件、分析脚本、台架数据和相关文档。同步范围为 149 个文件，另补齐了与新版 SITL 参数定义配套的 `libraries/SITL/SIM_config.h`。

## 2026-12-08 兼容修复

源目录当前模型核心与本仓库逐字节一致，证据见
[模型核对](../m9_docs/validation/results/20261208_df200/source_audit.json)。
本次同步源工作区默认参数，保留 `SCR_DIR_DISABLE=1`，适配 Plane 4.7 的 `ARMING_SKIPCHK`；
源专有、目标不支持的 Q_TF_YAW/Q_TILT_CRD 参数保留为注释。
恢复当前 GPS 后端所需的参数子组注册和默认初始化，解决启动无定位问题。
实际验证状态见 [问题与验证记录](../m9_docs/issues_and_validation.md)。

用户指定的无 MAVProxy 入口：

```bash
./Tools/autotest/sim_vehicle.py -v ArduPlane -f quadplane-df200 -w --no-mavproxy
```

连接 `TCP 127.0.0.1:5760` 后完成飞控初始化；没有地面站连接时停在等待连接是正常状态。

## 启动仿真

从目标仓库根目录运行：

```bash
./Tools/autotest/sim_vehicle.py \
  -v ArduPlane \
  -f quadplane-df200 \
  --out udpout:127.0.0.1:14552 \
  --console --map -w
```

`quadplane-df200` 由 `Tools/autotest/pysim/vehicleinfo.py` 绑定到：

- 模型：`Tools/autotest/models/df200.json`
- 默认参数：`Tools/autotest/default_params/quadplane-df200.parm`
- SITL 机架：`libraries/SITL/SIM_Frame.cpp` 中的 `df200_motors`

首次运行或切换代码后，`-w` 会清除 SITL 参数并重新加载默认参数。确认启动日志包含 `df200` 模型和 `quadplane-df200.parm`。

## 构型和混控分配律

当前 ZeroOneM9 电机编号为：M1～M4 外侧 60 英寸固定垂起桨，M5～M8 内侧 40 英寸倾转桨。编号、位置、旋向和倾转舵机映射在以下文件中保持一致：

- `Tools/autotest/models/df200.json`
- `libraries/SITL/SIM_Frame.cpp`
- `scripts/df200_motor_matrix.lua`
- `Tools/autotest/default_params/quadplane-df200.parm` 中的 `VT8_M1_*`～`VT8_M8_*`

默认使用 `Q_FRAME_CLASS=15` 的位置生成静态混控矩阵，`Q_TILT_MASK=240` 表示 M5～M8 为倾转桨。分配律说明和校核工具：

- `docs/df200_motor_matrix_scripting.md`
- `docs/motor_failure/m5_lua_allocation.md`
- `docs/allocation_comparison_apm_px4.md`
- `docs/scripts/gen_motor_matrix.py`
- `docs/scripts/verify_motor_matrix.py`

启动 Lua 脚本前确认 `SCR_ENABLE=1`，且 `scripts/` 下不要同时加载会争用 `MotorsMatrix` 的其他机架混控脚本。

## SITL 动力学和电机模型

- `libraries/SITL/SIM_Plane.cpp`：DF-200 固定翼气动系数、气动诊断和扰动参数。
- `libraries/SITL/SIM_QuadPlane.cpp`：`-df200` 入口和 DF-200 功率统计开关。
- `libraries/SITL/SIM_Frame.cpp`：八电机位置、旋向、倾转角和旋翼日志。
- `libraries/SITL/SIM_Motor.cpp`、`SIM_MotorTable.h`：40 英寸/60 英寸桨的推力、功率和反扭矩查表模型。
- `libraries/SITL/SIM_DF200_OuterBench.h`：外桨台架数据查表实现。
- `libraries/SITL/SITL.cpp`、`SITL.h`、`SIM_config.h`：SITL 参数和 DF-200 偏差/电机失效注入支持。
- `libraries/AP_Motors/AP_MotorsMatrix.cpp`：DF-200 混控诊断日志（`/tmp/df200_mix.log`）。
- `libraries/AC_AttitudeControl/AC_PosControl.cpp`：当前 SITL 垂向加速度目标限幅和 `DZAL` 诊断日志。

运行时可配合查看：

```bash
/tmp/df200_rotor.log
/tmp/df200_aero.log
/tmp/df200_mix.log
/tmp/df200_dyn.log
```

这些日志由 SITL 追加写入；每次独立试验应先归档并记录边界，避免多次飞行数据混在一起。

## 默认参数和任务

默认参数集中在 `Tools/autotest/default_params/quadplane-df200.parm`，其中包含：

- QuadPlane、倾转和空速/TECS 参数；
- M1～M8 的位置、旋向、推力/偏航有效性参数；
- M5～M8 的统一倾转舵机映射（SERVO13/14）；
- 电池、电机推力线性化和脚本参数。

可直接用于 SITL 任务的文件位于 `Tools/autotest/Generic_Missions/`：

`DF200_hover.txt`、`DF200_transition.txt`、`DF200_fw_cruise.txt`、`DF200_brake.txt`、`DF200_full.txt`、`DF200_hover_gqc.txt`。

## 分析脚本和资料

- `docs/scripts/df200_power_analysis.py`：按旋翼转速/入流和当前电机表估算八桨功率。
- `docs/scripts/df200_force_budget.py`：旋翼、气动和混控力矩对账。
- `docs/scripts/df200_transition_log.py`、`df200_corridor.py`：转换过程和功率走廊分析。
- `docs/scripts/df200_case_run.py`、`df200_mission_run.py`、`df200_sitl_restart.sh`：批量任务运行辅助脚本。
- `docs/df200_working_context.md`、`docs/vtol_df200.md`：当前实现和运行入口总览。
- `docs/df200_sim_database/`、`docs/df_original_documents/`：电机/螺旋桨台架数据、气动数据库和原始资料。
- `docs/df200_power_analysis/`、`docs/df200_power_imgs/`、`docs/df200_00000015/`：已有日志分析结果和图表。
- `docs/motor_failure/`：停桨/失效仿真、M5 分配律及测试记录。

功率分析示例：

```bash
python3 docs/scripts/df200_power_analysis.py \
  logs/00000006.BIN \
  --rotor /tmp/df200_rotor.log \
  --report docs/df200_power_corridor.md
```

模型查表功率是 SITL 估算值，不是实机电功率测量；`thrmag` 是单桨推力大小，不能直接当作体轴垂直升力。

## 本次验证（2026-12-08）

2026-12-08 实际验证通过：用户指定命令自动编译成功；45 秒只读检查收到 48 个未解锁心跳，全部 151 项有效 DF200 参数回读一致，八电机混控初始化成功，GPS fix_type=6、10 颗模拟卫星，Home 已建立，AHRS 切入 EKF3（flags=831）。运行进程二进制 SHA-256 与本次构建产物一致。

实际启动使用无图形终端环境（取消 DISPLAY/TMUX/STY/ZELLIJ），命令参数不变。
通过 TCP5760 连接检查后 SITL 继续运行，可由地面站重新连接。
[命令输出](../m9_docs/validation/results/20261208_df200/sim_vehicle_host.log)、
[运行结果](../m9_docs/validation/results/20261208_df200/startup_final.json)、
[完整记录](../m9_docs/validation/results/20261208_df200/README.md)。
完整飞行、台架及实机测试均未执行。

## 历史编译记录（2026-11-16）

目标仓库已完成：

```bash
./waf configure --board sitl --debug
```

该配置阶段成功并生成了 `build/sitl`。随后执行 `./waf plane` 时已开始增量编译；本次会话中该命令被手动中断，因此当前文档不把 Plane 编译标记为已通过。继续工作时可从目标仓库根目录重新运行：

```bash
./waf plane
```

编译成功后，产物应为 `build/sitl/bin/arduplane`。

## 启动验证之后的飞行调查

2026-12-08 已补充用户日志分析及四组有效自动航线SITL对照；两个慢倾转组完成降落上锁，回转换仍有明显高度上冲。当前仿真已按用户要求关闭。参见 [转换调查](test_data/20261208_df200_transition/report.md)，本页先前“继续运行”只描述启动验证结束时状态。
