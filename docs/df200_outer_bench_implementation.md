# DF-200 外桨台架动力模型落地

更新：2026-11-04，对应本工作树 Plane SITL。内桨继续使用原有风洞推力、功率、扭矩表及原有PWM映射；飞控默认参数未调整。

## 已修改

- 外桨M5～M8：command = clamp((PWM−pwmMin)/(pwmMax−pwmMin), 0, 1)，不再减去模型spin_min。
- 两个calculate_forces重载均改为按command查台架RPM、推力与电功率。推力仍乘空气密度/1.225；电流仍按功率/电压计算。原有倾转/力矩/动量阻力计算保留。
- 新表位于 `libraries/SITL/SIM_DF200_OuterBench.h`，由 `docs/scripts/df200_generate_outer_table.py` 从 `df200_throttle_calibration/165M20_zero_max.csv` 生成。数据整理口径和原始文件哈希见 [标定报告](df200_throttle_calibration.md) 与 [零起点拟合](df200_throttle_zero_fit.md)。
- 外桨反扭矩暂按查得RPM调用原有165M20 RPM扭矩表；尚未重新提取油门扭矩标定，因此不宣称反扭矩精确复现本次扫描。

## 边界与日志变化

- 外桨command现在是全PWM范围比例；内桨仍是原spin范围归一化值。日志中的两组cmd不能作为相同物理口径直接比较。
- 零点至14%首个有效合并点采用线性连接，是未验证的低端假设。实际起转死区、维持转动与起转迟滞尚未建模；此版本不用于判定SPIN_ARM/MIN。
- 90%以上仅有1份测试支持；最大100%之外钳位。模型仍是约399 V静态扫描标定，未新增电压响应或电机惯量动态，既有command变化率限制保留。
- 外桨功率现在依赖command，而非旧RPM功率表。`docs/scripts/df200_power_analysis.py` 保留历史口径并已加版本警示，不能用于新模型日志的功率结论。后续应显式选择模型版本并使用外桨cmd重放，避免破坏历史日志复算。
- 同PWM下输出已变化，既有EXPO/HOVER不得视为已验证适配；本次只实施动力模型。

## 验证

- 使用已有sitl构建配置运行 `./waf plane`，成功。
- 独立编译新C++查表函数，在−1%至110%共1111点，对照Python按CSV插值：RPM/推力/功率一致，单调性及上下界钳位通过。
- 1000～2000 μs范围下，1680 μs：2604.82 rpm，756.34 N（77.125 kgf，标准密度），15087.58 W。
- 尚未进行整机SITL飞行、飞控参数适配或实飞验证。

复现生成：

```bash
python3 docs/scripts/df200_throttle_calibration.py
python3 docs/scripts/df200_throttle_zero_fit.py
python3 docs/scripts/df200_generate_outer_table.py
./waf plane
```
