# Tolerance-rs：基于 Drafton 几何能力的公差分析引擎

目标是独立开发对标 EZtol 的尺寸链计算器，并逐步实现无 PMI STEP 的自动公差分析。项目以 Drafton 的 CAD-IR / OCCT 精确 B-Rep、装配实例与稳定拓扑 ID 为几何基础，不另写 CAD 格式解析器或网格近似公差求解器。

**当前状态：第一批基础代码，不是已实现的全自动工业公差系统。**

## 第一批实现
- 不对称正负偏差、增减环、最坏情况上/下界与功能限值判断。
- 显式提供每一项独立正态工艺标准差后，才允许 RSS/概率与误差贡献分析；无分布时返回“未评估”。
- 尺寸关系图，双向边符号转换、无环路径枚举与候选数量限制。
- Drafton 精确几何适配契约：装配实例、GeometryId、TopologyId、OCCT 映射见证；单位不明或仅 Mesh 时拒绝计算。支持已转换到世界坐标毫米的平行平面距离、同轴圆柱径向名义间隙。
- 可复现 Monte Carlo：独立正态、均匀、三角分布，固定随机种子与 Wilson 置信区间。
- 在明确工艺上下限、尺寸灵敏度和成本代理模型条件下，执行反向 RSS 公差分配。
- CLI 测试、示例和 Linux/Windows CI。

## 使用
```bash
cargo test --workspace --all-targets
cargo run -p tolerance-cli -- --example
cargo run -p tolerance-cli -- --csv examples/axial_gap.csv --limits 0 1
```

## 尚未完成
未直接读取 STEP，未真正绑定 Drafton 运行时，未实现自动寻找装配关系、AI 工程语义推理、标准公差数据库、自动功能基准、二维/三维求解、GD&T、真实制造质量预测、公差成本优化。完整计划见 [docs/ROADMAP.md](docs/ROADMAP.md)。

**原则：名义几何 ≠ 公差，AI 推荐 ≠ 原始设计标注，统计假设 ≠ 实测质量。**

## Drafton 依赖方式
对接 Drafton `cad-ir-consumer::ConsumedScene`、`ConsumedExactGeometry` 与 `src/exact_geometry.rs` 中的精确实体能力。目前 Drafton 主 crate 是桌面二进制程序，并非可直接链接的库；因此本次先建立解耦、版本化的桥接数据结构，下阶段实现 Drafton 侧数据转换。禁止公差项目独立重新解析 STEP。

## 许可证
仓库现有 AGPL-3.0；Drafton 使用 PolyForm-Noncommercial-1.0.0。直接静态链接和分发前须专项核查许可证兼容性，本批未声称已完成许可证审查。
