# 本轮结果与论文数据定义

所有正式观测必须标记 `Origin=NEW_EXECUTION`。预实验与正式实验分别保存在
Stage2_Pilot、Stage2_Formal，不与历史315次数据或selftest样例合并。

- `record.json`：实际原生调用和公共适配阶段的原始记录；其中
  IndependentAuditPending记录保存时尚须认证；审计后不改写原始记录，实际认证
  状态看audit.json、All_Results.csv和completion.json。不能把CorePhysicalPassed当作最终成功。
- `result.mat`：保存任务、全部实际配置、地图、原生结构r、路径各阶段、参考时间
  轨迹、实际跟踪、QP及EFS实际内部日志。保存后不进行结果修饰。
- `audit.json`和`All_Results.csv`：冻结独立评价器的逐次结果，包括完整车辆矩形
  的连续认证上下界、运动学与终点检查、预算状态和失败原因。
- `tables/<phase>/All_Observed_Results.csv`：进一步提取原生已保存的组件工作量和
  计时口径，保留全部原始观测。物理通过状态不被论文后处理更改。
- `tables/<phase>/All_Paired_Path_Responses.csv`：论文使用的完整反事实分析。
  只要S0路径存在，即使新地图没有返回路径，也计算该S0路径的反事实净空。
  早期批次收集器的Paired_Responses_vs_S0.csv只在两条路径都存在时计算部分字段，
  因此最终反事实判断使用本文件；该补充不改变原生实验，也不需要重复规划。

## 成功与缺失

`FullPassed`严格保留最新冻结的公共适配后完整流程定义，包括0.17 m规划认证、
0.15 m跟踪认证、运动学、终点、时间轨迹和计算预算等要求。
`NativePlanningSuccess`及原生控制器状态分别报告，不能由公共跟踪成功反推。
`NativePlanningAndPublicFullPassed`仅指同时满足NativePlanningSuccess与FullPassed，
不表示所有原生控制阶段均通过。NativeTrackingAttempted/ReportedSuccess及
NativeTiming相关标志单独保留，不适用的原生控制阶段保持N/A。
没有路径、时间轨迹或实际跟踪时，相关连续指标为NaN/N/A，不用0代替。
计算预算采用120 s标称值和1 s冻结的统计宽限。原生函数可能在内部调用返回后
才检查预算，真实超时耗时不截断，超时任务按失败保留。

## 统计样本

完整流程成功率分母为全部实际派发的任务。规划时间包括失败任务的真实有限
计时。空间路径质量使用通过相应规划空间/运动学验收的路径；时间指标使用
实际生成且通过时间标定的任务；跟踪指标使用真实存在的跟踪记录。
所有连续统计给出有效N、均值、样本SD、中位数及最小/最大值。
N=1时样本SD缺失，不能填0；绘图仅展示该观测点，不添加虚构误差棒。
配对质量显著性检验要求两项完整流程均通过且指标存在。不同有效N下的条件
质量均值不能解读为无条件总体优劣。

## 净空与反事实

LB为保守连续最小车身净空下界，UB为已评估位姿的最小车身净空上界。
LB达到阈值才认证通过；UB低于阈值证明净空不足；UB=0表示观测到几何碰撞。
阈值处于[LB,UB]内时标为未解决，不能直接当作碰撞。

`CounterfactualFullLB/UB_m`：配对S0物理路径置于新地图完整几何下的认证。
`CounterfactualAddedLB/UB_m`：同一路径只对新增障碍物的认证。
`ActualFullLB/UB_m`和`ActualAddedLB/UB_m`：真实新地图候选路径的对应认证。
`EligibleS0Baseline`表示S0路径通过规划验收。主要恢复分析以此作为有效基准，
未通过验收的S0候选仍保留反事实诊断，不能冒充原本有效的规划路径。
`SafetyRecovered`指在有效S0基准下，原反事实低于0.15 m而新路径恢复0.15 m几何净空。
`CandidateClearanceRecovered`另保留所有候选的纯几何变化，不用于主恢复成功次数。
`PlanningRecovery`还要求新路径通过规划验收；`CompleteProcessRecovery`还要求
完整公共流程通过。三者不得混用。新路径缺失时其净空保持缺失，S0反事实
仍可用于识别受约束而未恢复的任务。

归一化弧长路径偏移和Hausdorff距离属于几何路径响应，不是横向跟踪误差。
反事实净空恢复量由真实认证结果相减，另保留上下界和原状态。

## 计时及搜索工作量

`PlanningTime_s`为原生调用耗时减去已分开记录的原生时间标定和原生控制耗时。
`AccountingWallCompute_s`为原生调用与公共适配/重放实际执行的墙钟时间。
`ComparableEndToEndCompute_s`为规划耗时、公共评价耗时及独立审计耗时之和；
原生控制与公共重放不被再次作为同一阶段重复相加。

首次可行解发现时刻没有完整日志，保持N/A，不以最终规划时间替代。
`ExpandedNodes`仅保留可证明的原生计数；`LoggedSearchWork`补充实际日志中的
参考搜索节点、RRT节点或目标树位姿查询。`SearchWorkScope`逐次说明口径。
这些工作量不是各方法可互换的整体计算量，嵌套日志可能重复，不能盲目求和。
B05/B08的ObjectiveEvaluations是其进化优化器实际记录的fitness调用数，
不宣称包括算法其他所有阶段的目标调用。

## 内部机制及图片

风险向量8维的语义和单位由实际riskFeatures.m给定，归一化/极化/传输直接来自
实际transport日志。方向压力与监督前后参数直接来自supervisor；可行性投影后
的最终有效参数另存effective字段。EFS预测规则权重与更新后规则数量分开。
每个任务冷启动EFS，因此不能把这批结果解释为跨任务持续学习证据。

所有路径及机制图固定正式Repeat 1，机制图固定5.5 m；缺失时明确标注，不
替换为更有利的重复。data/Representative_Paths.csv区分原始、优化、物理路径、
参考与实际轨迹，并分别保存原生记录和重新计算的误差。

QP每段保存最后一次包络及最近一次成功求解器候选。二者的Trial分别记录，
后续求解器失败时可能不属于同一试验；不得强行当作配对快照。
包络由实际A/b中的局部边界还原，不是连续车辆安全认证区域。
图片目录仅依赖自身MAT/CSV/helpers，批量渲染时恢复默认MATLAB路径并在独立
工作目录运行，保存并重新打开FIG检查可编辑对象，再核对600 DPI与矢量PDF。

## 三模型范围及复用来源

本版本正式模型仅B03/B08/B00，目标900项，20组配对初始条件不变。
RecordReuse区分“adopted identical input”和“new reduced-batch execution”。
前者原始MAT/JSON/CSV逐文件不改写，原配置与新入口配置经MATLAB比较一致；
仅忽略可变的顶层outputDir。完整来源/哈希见protocol/Adopted_Records.json。
Timing_By_Record_Source.csv按来源分层给出实际规划计时N、均值、样本SD及中位数，
以披露原批次与新进程/JIT调度上下文，不宣称完全CPU隔离或隐藏原始耗时。
Stage2_Pilot为原189项筛选，Superseded_Partial_Formal为已停止的原部分批次；
均不与本900项的正式样本混算。原中断任务是范围调整，不作为算法失败。
