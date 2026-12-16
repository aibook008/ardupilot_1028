# 交付文件与配置边界

原说明书记录的交付版本为 2026-11-11、ZeroOneM9、board ID 5610、Plane 4.7.0-dev。当前仓库的 `libraries/AP_HAL_ChibiOS/hwdef/ZeroOneM9/` 可作为板级定义的源码入口；这些文字不能代替待刷固件的元数据核对。

| 文件 | 本资料集位置与状态 |
|---|---|
| 01 机架参数 | [自定义机架矩阵示例](parameters/01_ZeroOneM9_自定义机架矩阵示例.parm)，49 个 `VT8_` 参数及 Q/SCR 开关；M5～M8 的 TE/YE 为 0.667 |
| 02 单台翼面 | [翼面单舵机 RC1 示例](parameters/02_ZeroOneM9_翼面单舵机RC1示例.parm)，Servo ID 0、OPTION=64、SRV_BM=1、SERVO1_FUNCTION=51 |
| 03 空载倾转 | [倾转控制盒 RC1 示例](parameters/03_ZeroOneM9_倾转控制盒RC1空载全正向示例.parm)，OPTION=2112、SRV_BM=0、TLT_BM=1、LK=1 |
| 04 Plane 自动 | [倾转自动示例](parameters/04_ZeroOneM9_倾转Plane自动全正向示例.parm)，TLT_BM=4096、SERVO13_FUNCTION=41、LK=0、Q_TILT_MASK=240 |
| Mission Planner 参数说明 | [ArduPlane.apm.pdef.xml](parameters/ArduPlane.apm.pdef.xml)，仅影响参数显示，不创建 Lua 参数或写入飞控 |
| 原交付 PDF | [ZeroOneM9 控制与参数说明](reference/ZeroOneM9飞控%20控制与参数说明.pdf)，历史原件，未随本次文档修订重新生成 |
| `固件/ZeroOneM9_ArduPlane_20261111.apj` | 本次来源目录未提供，原说明书的刷机步骤需先取得并核对对应固件 |
| `ZeroOneM9_ArduPlane_20261111_源码.tar.gz` | 本次来源目录未提供；当前工作区不能等同于原交付压缩包 |

四份参数是不同用途的示例，不能按编号连续导入。03 与 04 均为 MN/MX=0/9000、RV=0、RT=20、P0～P3=-32768、ET=0；后两项表示没有启用机械到位反馈门槛。04 不覆盖旧的 `SERVO1_FUNCTION` 和 `CAN_D1_UC_SRV_BM`，从台架切换时必须回读并处理旧值。

规划的 12 台翼面为 SERVO1～12/Servo ID 0～11，SRV_BM=4095；倾转共用 SERVO13，TLT_BM=4096。候选电机逻辑输出 SERVO14～21、功能号 33～40、ESC_OF=13、ESC_BM=2088960 尚未由这些参数文件启用。实体输出口、舵面分组、ESC 协议、Node ID 和旋向仍需装机核对。

归档文件与旧目录逐字节一致，来源及哈希见 [sources.json](sources.json)。后续修改参数时先同步旧目录与归档副本，再更新哈希并核对实际含义；单独更新哈希不构成参数验证。
