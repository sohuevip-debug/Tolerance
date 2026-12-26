# 无 PMI 自动公差模型草稿

```sh
tolerance --brep exchange.json --draft-model planar-trim.json cylinder-trim.json request.json model.json catalog.json context.json
```
request.json: document_key 与几何版本相同；targets 为 1 至 100 个对象，每个含 id、source、target（既有 start/end/direction 格式）、可选 acceptance_limits_mm。模型与目录及制造上下文使用现有 schema。输出每个目标的路径、语义评分、低分弃权、目录规则出处、缺失值及 approval_template。目标须显式给定；草稿不是设计意图或 PMI。审核人员须核查每条关系、填充缺失公差及功能上下限，填写审核者再确认每条边；对低分候选有独立工程依据时才确认。将单个 target 和 approval_template 分离为各自 JSON 后交给 --approved-stackup。暂不支持 AI 自动选择替代路径、生成实际制造分布或全自动批准。
