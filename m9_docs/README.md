# ZeroOneM9 项目资料

这里是 M9 相关信息的统一维护入口。2026-11-22 从根目录小写 `readme.md`、`说明书/`、`说明书/assets/` 和 `参数/` 归并。仓库中未发现名为 `assest` 的目录，本次按实际存在的 `说明书/assets/` 整理。大写 `README.md` 是上游 ArduPilot 介绍，继续保留。

| 资料 | 内容 |
|---|---|
| [应用层与代码索引](application.md) | ServoAUX、锁止、八电机 Matrix、状态报告、SITL 和历史 DF200 对照 |
| [控制与参数说明书](manual.md) | 完整装机流程、翼面、倾转控制盒、遥测字段与现场排查；已修正图片和参数链接 |
| [矩阵核对](matrix.md) | Lua 默认值与参数示例的差异、初始化归一化及最终系数 |
| [Tilt 发送与参数](tilt.md) | 2496f98c 新增项、11 个 TLT 参数、角度映射、发送调度、锁止和反馈逻辑 |
| [双 CAN 总线配置](can_dual_bus_configuration.md) | 原单 CAN1 说明、当前默认 Driver 映射，以及翼面/倾转/ESC/BMS 的 D1/D2 分配方案 |
| [两个 Lua 脚本的实现与验证](lua_implementation_and_validation.md) | 参数到 C++ 的调用链、状态报告功能、可重复检查及三次 SITL 启动结果 |
| [交付文件与配置边界](delivery_status.md) | 四份参数、XML、PDF、未随仓库提供的固件和源码包 |
| [图片资料索引](assets.md) | 六份原始图像、截图读数及历史验证范围 |
| [DF200 启动迁移](../docs/df200_sim_transfer.md) | DF200 模型、Plane 4.7 参数适配、GPS 兼容修复和无 MAVProxy 入口 |
| [问题与验证记录](issues_and_validation.md) | 当前差异、未完成的验证、修复闭环与本次检查记录 |
| [归档校验清单](sources.json) | 图片、参数、XML 和 PDF 的来源路径与 SHA-256 |

Plane/QuadPlane 产生八电机和翼面输出；Himark 2018/2019 负责翼面命令/反馈，ServoAUX 2025/2026 负责四路倾转命令/反馈。自动锁止由 C++ 的 Plane 状态和 DroneCAN 驱动决策，Lua 状态脚本只报告状态。

后续发现问题时，先在问题记录中写明现象与证据，修复后更新对应说明、参数或图片，再执行验证并记录结果。运行 `python3 m9_docs/verify_docs.py` 可检查本资料集的本地文件链接、归档一致性、图片格式及 XML 结构；飞控行为还需按改动范围做编译、SITL 或台架验证。

目前已完成资料归并、静态核对、实际 Lua 脚本的主机行为测试、当前源码 SITL 编译，以及三次不解锁的 SITL 启动验证。完整 M9 飞行回归、运行中最终矩阵数组采样、ZeroOneM9 板级构建和四路机构实测仍待验证。历史说明书中的“已完成”不自动适用于当前工作区。
