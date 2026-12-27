# Tolerance-rs：基于 Drafton 几何能力的公差分析引擎

目标是独立开发对标 EZtol 的尺寸链计算器，并逐步实现无 PMI STEP 的自动公差分析。项目以 Drafton 的 CAD-IR / OCCT 精确 B-Rep、装配实例与稳定拓扑 ID 为几何基础，不另写 CAD 格式解析器或网格近似公差求解器。

**当前状态：基础计算器 + 精确几何交换 / ARG 候选 / 确认式轴向链；不是全自动工业公差系统。**

## 开发边界
Tolerance 独立开发，不对接 DFM、DFM-rs、制造可行性评估、CAM 或其他无关分析模块。Drafton 仅作为精确几何、装配身份与显示基础。用户明确提供的过程分布、实测记录和公差分配成本，仅用于本系统内部的公差统计和优化。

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

## 第二批实现

- 版本化 JSON：CAD-IR 实例与局部解析面、世界刚体矩阵、单位、拓扑映射；拒绝单位不明、剪切和歧义映射。
- 有界 ARG 候选搜索：平行面、近共面、同轴圆柱。仅支持曲面证据，不视为实体接触或确定孔轴。
- 工程师确认几何链与每条偏差后，沿共同轴自动提取名义尺寸、枚举带符号路径并计算闭合和偏差。
- Drafton 侧源适配模块已提供在 integrations/drafton（尚未集成编译）。
- 合成数据端到端示例，不是实际 STEP 导入验证。

```bash
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --axial examples/assembly.axial.json
```

## 尚未完成
未直接读取 STEP，未真正绑定 Drafton 运行时，未实现有限修剪面接触与装配约束验证、AI 工程语义推理、标准公差数据库、自动功能基准、二维/三维求解、GD&T、真实制造质量预测、公差成本优化。完整计划见 [docs/ROADMAP.md](docs/ROADMAP.md)。

**原则：名义几何 ≠ 公差，AI 推荐 ≠ 原始设计标注，统计假设 ≠ 实测质量。**

## Drafton 依赖方式
对接 Drafton `cad-ir-consumer::ConsumedScene`、`ConsumedExactGeometry` 与 `src/exact_geometry.rs` 中的精确实体能力。目前 Drafton 主 crate 是桌面二进制程序，并非可直接链接的库；因此采用解耦、版本化的桥接数据与 Drafton 侧导出源模块；接线补丁待在 Drafton 原生环境审查、应用、编译与真实 STEP 回归。禁止公差项目独立重新解析 STEP。

## 许可证
仓库现有 AGPL-3.0；Drafton 使用 PolyForm-Noncommercial-1.0.0。直接静态链接和分发前须专项核查许可证兼容性，本批未声称已完成许可证审查。

## 第三批：有限接触、配合候选与名义尺寸链
```bash
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --contacts examples/assembly.trim.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --fits examples/assembly.cylinders.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --propose examples/assembly.trim.json examples/assembly.target.json
cargo run -p tolerance-cli -- --brep examples/assembly.exchange.json --radial examples/assembly.radial.json
```
平面接触需要精确凸直边外环、外法向及正面积重叠；圆柱候选需要完整圆柱带、
材料侧、有限轴向重叠，不能仅根据同轴判定。自动尺寸链仅输出名义候选，
工程确认与明确公差之后才计算偏差。示例为合成数据，真实 Drafton 修剪域导出、
装配自由度验证及 AI 推理仍未完成。

## 本批新增（仅开发）
- AI 语义加权尺寸链搜索，弃权接触不进入路径，审核端按实际路径逐边复核。
- 自动发现有限平面间隙候选（不推断功能上下限，不保证无遮挡）。
- 共享轴向尺寸变量、反向符号处理、跨功能目标最坏情况区间及联合公差分配建议。
- 新命令：`--discover-targets`、`--shared-stackup`、`--optimize-shared`。详见 [模型草稿说明](docs/MODEL_DRAFT.md)。
本批未编译、未运行测试。

## 孔轴和空间公差模型（仅开发）
- 有限孔轴配合识别、语义排序与独立孔径/轴径公差目录。
- 径向尺寸链审核计算、正负间隙分类、轴线位置度草稿。
- 精确有限平面交叠测量点、约束独立坐标和相关约束通道自动建模。
- 新命令：`--draft-radial`、`--approved-radial`、`--draft-spatial`。详见 [接口说明](docs/RADIAL_SPATIAL_DRAFT.md)。
本批未编译、未测试，工程语义、GD&T 和制造分布仍须审核或显式提供。

## 联合空间公差与制造质量场景（仅开发）
- 多装配约束共享变量，孔径/轴径与轴线偏移共同传播。
- 有限修剪平面目标、名义重叠段的径向间隙与轴线位置联合分析。
- 显式相关高斯或完整联合实测记录，多功能目标合格比例与模型范围外未知统计。
- 保守混合约束成本分配；优化后重新计算全部最坏情况裕量。
- 新命令：`--joint-fit`、`--optimize-joint-fit`。详见 [接口说明](docs/JOINT_FIT.md)。本批未编译、未测试。

## 独立桌面工作台（仅开发）
新增 tolerance-workbench 与 tolerance-desktop，使用 Rust / egui / eframe / wgpu。包含版本化项目、Drafton STEP 导入、实例与拓扑树、有限修剪线框示意视口、13 类分析入口、后台执行、摘要绑定、结果关联高亮、审核模板编辑和 JSON 报告导出。尚无完整实体渲染或 Windows EXE，未编译测试。详见 [桌面工作台](docs/DESKTOP.md)。

## 实体显示与图形化审核（开发中）
复用 Drafton 已放置三角网格，新增独立显示契约与深度缓冲着色、拾取关联；提供轴向/径向公差审核表、尺寸链示意、最坏区间与功能裕量/过程统计图表。显示网格不参与公差分析。尚未接入完整 Drafton GPU 渲染器，未编译测试。

## AI 统一分析和选面建链（仅开发）
新增 `--auto-model`：共享语义排名、装配实例关系网络/连通分量/候选闭环、自动功能间隙、轴向和径向模型草稿。桌面端支持关系图和闭环浏览、精确选面、名义尺寸标注及目标导出。闭环不代表物理约束已闭合，所有推荐仍须工程审核。详见 [统一模型接口](docs/AUTO_MODEL.md)。本批未编译测试。

### 装配约束审计与自动基准草稿

新增 `--constraint-audit`：在显式确认有限几何证据支撑的理想约束后，计算独立约束、冗余方程及剩余无穷小运动基。统一 AI 模型新增按装配实例生成的三正交平面基准草稿、名义 GD&T 候选及空白审核模板。桌面支持约束诊断、基准框架与精确面联动，以及确认后的 GD&T 计算。新增固定名义平面轮廓样点区间及轴线平行度线段判定。未推断真实设计公差、实际位移或整特征合格结论。本轮只开发，未编译测试。

### 孔阵列与联合位置度

自动模型新增精确全圆柱内孔组推荐（线性等距、矩形网格、等角圆周及未分类组），复用 AI 配合排序和基准候选。新增 `--pattern-position`：用户确认的实际轴线观测与公差输入，固定上层位置区间和共享平移的下层位置区间，联合求解各孔的径向最大超差，并支持显式 MMC/LMC 奖励公差。桌面支持名义孔阵列平面示意、实际观测残差向量（注明放大倍数）与三维选面联动。此为有限段轴线数学模型，非完整标准复合位置度检验。本批未编译测试。

### 共享旋转与三维刚体装配偏差

孔阵列位置度支持显式审核的共用平面旋转及平移范围，使用精确三角运动与有界角度区间搜索，报告实际可行见证及目标差距估计。统一 AI 模型新增按关系网络连通分量生成的非线性刚体装配草稿，桌面接通既有 SE(3) 局部求解器，并基于已加载的 Drafton 显示网格呈现求解姿态下刚体位移量云图（毫米、1×姿态、未建模实例灰色）。该图不是弹性变形、有限元或全实体干涉证明。未编译测试。

### 非线性联合制造质量预测

新增 `--rigid-quality`，复用有限 B-Rep 装配约束模型，按显式相关高斯过程或完整联合实测记录施加平面偏移、孔轴横向偏移和半径误差，逐条记录求解刚体姿态并计算功能测量。输出合格率与工作流拒绝 PPM 区间、测量均值/样本标准差、完整记录时的描述性 Cp/Cpk、Pearson 关联及可选局部中心差分。确定径向尺寸不足单独记录，局部求解未验证及超域样本保留未知；不可当作实际生产废品率。桌面支持直方图、结果审核及代表样本刚体位移云图。仅源码开发，未编译测试。

### 制造成本与公差方案联合优化

新增 `--optimize-rigid`：审核后的工艺、公差区间、偏差变换与报价选项有限枚举，复用同一批联合制造样本，输出加工成本、合格率/PPM 区间、每合格件成本区间、相对基准方案配对变化、保守 Pareto 前沿及可能有效前沿。满足指定合格率下限时推荐上界合格件成本最低的枚举方案，仍须工程确认。新增基于完整样本协方差及有效局部差分梯度的有符号线性化公差贡献；不是实际非线性独立贡献率。桌面支持 Pareto 方案点选与方案导出。未编译测试。


### 原生实体干涉验证与工程证据闭环

- Drafton 原生集成分支 `tolerance-native-integration` 对应提交 `b7a97e20fb03f1eea6008560a5b63d20357620c3`；主分支未修改。需使用包含该版本原生接口的 Drafton 可执行文件，并通过工作台重新导入原 STEP，建立源文件、Drafton/CLI 可执行文件及交换数据 SHA-256 溯源链。
- 保持原生接口 schema v1，新增 contract_revision=2：请求标识、零件姿态与配对预算回显、有效实例及所属实体、预计跨实体配对数量。严格校验覆盖范围，禁止将遗漏、错误或超预算配对等价为无干涉；即使覆盖不完整也保留已发现的干涉。
- 支持名义姿态、已验证刚体姿态、仅供代表性诊断的刚体姿态三种范围。刚体姿态验证只针对明确覆盖的实例；不等同于完整形变 B-Rep 或全概率工况干涉验证。阈值需显式输入。
- 桌面工作台提供独立 Native check 入口、覆盖统计、干涉配对列表与整实例高亮（不是求交面的精确高亮）；可导出带输入溯源与当前分析结果的工程证据 JSON，过期结果不作为现行证据。
- 本次仅开发，不执行编译、测试或回归；尚未进行工程验收。所有自动推断及计算证据仍需工程人员批准。
