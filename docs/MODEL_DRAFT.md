# 无 PMI 自动公差模型草稿

```sh
tolerance --brep exchange.json --draft-model planar-trim.json cylinder-trim.json request.json model.json catalog.json context.json
```
request.json: document_key 与几何版本相同；targets 为 1 至 100 个对象，每个含 id、source、target（既有 start/end/direction 格式）、可选 acceptance_limits_mm。模型与目录及制造上下文使用现有 schema。输出每个目标的路径、语义评分、低分弃权、目录规则出处、缺失值及 approval_template。目标须显式给定；草稿不是设计意图或 PMI。审核人员须核查每条关系、填充缺失公差及功能上下限，填写审核者再确认每条边；对低分候选有独立工程依据时才确认。将单个 target 和 approval_template 分离为各自 JSON 后交给 --approved-stackup。暂不支持 AI 自动选择替代路径、生成实际制造分布或全自动批准。

## AI-weighted paths, functional gap hypotheses and shared axial variables

`--draft-model` now selects a positive-cost Dijkstra path: one cost unit
per same-occurrence dimension and `2 - tanh(raw_score)` per accepted
finite contact. Missing or abstained contact links are excluded. This is a
heuristic ranking, not calibrated probability or real design intent.
`--approved-stackup` revalidates any explicitly approved simple connected
path against the current exact geometry and catalog. Legacy shortest paths
are still accepted when valid. No AI-selected path is automatically approved.

```sh
tolerance --brep exchange.json --discover-targets planar-trim.json cylinder-trim.json model.json target-policy.json
tolerance --brep exchange.json --shared-stackup planar-trim.json catalog.json context.json shared-scenario.json
tolerance --brep exchange.json --optimize-shared planar-trim.json catalog.json context.json shared-scenario.json allocation-policy.json
```

Target policy fields: document_key, min_gap_mm, max_gap_mm, min_overlap_mm2,
max_pair_checks (1..200000), max_path_checks (1..128), max_targets (1..100
and no larger than max_path_checks). Output is opposed planar gap hypotheses
with finite overlap and a viable ranked contact/dimension path; the caller
can extract draft_request for --draft-model. No obstruction checks or
automatic functional limits. Truncated candidate and path search is reported.

Shared scenario fields: document_key, reviewer, sharing_source, targets.
Each target has id, target (existing Target schema), approval (existing
Approval schema), variable_ids (one explicit ID for each approved path edge).
Repeated physical IDs must match canonical occurrence-specific face endpoints,
exact normalized direction modulo sign, signed bounds, edge kind and origin.
The same canonical dimension cannot be given different independent IDs.
Different occurrences of the same definition are not silently merged.
Outputs include a shared signed Jacobian and worst-case intervals; no yield.
For optimization, reuse the existing multi_allocation policy, with variables
in report order and mm units. The policy supplies the cost and process
bounds. Proposed symmetric intervals are independently checked against all
functional limits and are not applied to reviewed approvals.

Development-only delivery: source was not compiled or tested.
