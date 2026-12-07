# 输出字段与统计分母

## 原始执行与独立结论

每任务目录保留started.json、record.json、result.mat和实际保存的路径/参考/跟踪CSV。没有任何阶段数据时不创建假轨迹。record.json记录原生和公共执行事实，IndependentAuditPending表示还没有最终结论；原始记录不预填最终FullPassed。

audit.json和All_Results.csv中的FullPassed才是独立验收合取结果。CorePhysicalPassed是原公共0.15物理验收结果；PlanReserve017Certified、TrackPhysical015Certified、运动约束、端点、预算与异常分别保留，不混称一个“规划成功”。NativeDiagnosticReasons保留原生嵌套reason/failure/status字段；完整原生结构在MAT中。

## 安全、碰撞和缺失

- PlanClearanceLB/UB_m：规划物理路径对全部障碍的连续完整车身净空上下界。
- TrackClearanceLB/UB_m：实际公共闭环对全部障碍的相同指标。
- AddedPlanLB/UB_m、AddedTrackLB/UB_m：只对新增障碍；S0没有新增障碍时为NaN，不填∞或0。
- PlanObservedCollision、TrackObservedCollision：真实计算到实体相交/接触或线段穿入，净空0；不是根据负下界推断。
- PlanPhysical015Certified、PlanReserve017Certified：规划0.15和0.17分列。
- TrackPhysical015Certified：跟踪0.15认证。
- Plan/TrackObservedBelow015：上界已经低于物理阈值；PlanObservedBelow017：上界已低于预留阈值。
- PlanStatus/TrackStatus：certified、below_threshold、collision、unresolved、missing或invalid_nonfinite。规划status针对0.17，跟踪针对0.15。
- Plan/TrackAvailable及对应Summary的_N：能评估的路径数；缺失并不等于观测碰撞0或认证安全。
- 最小值估计Converged与阈值认证不同；只要保守LB已过阈值即有安全证据，但不能把未收敛的最小值当精确测量。

## 计时和异常

PlanningTime_s是原生规划计算耗时，NativeWallTime_s是原生全调用墙钟，CorePublicEvaluationTime_s和IndependentAuditTime_s分开，不加入原生规划效率排名。NativeTimedOut仅在可测规划时间>121s时为真，NativeBudgetUnknown单列不可测时长。ExceptionPhase/ID/Report与原生算法正常失败区分。

未解决的started代表已派发尝试，计入完整流程失败分母并阻止完成门槛，不补造其耗时。没有started的计划任务不计“已执行”。completion.completed为保存完整record的任务数，audited为成功审查数，attemptedIncludingUnresolved为成功率分母；正式门槛要求189/189且integrityPassed。

## 路径响应

配对键为phase、Map、ID、Width_m、Replicate；只在同阶段与S0配对。缺一方则对应差值为NaN。MeanOffset/MaxOffset_m为u=s/L对齐后的后轴XY偏移；LengthDelta_m、GearSwitchDelta保持有符号变化。Hausdorff_est/LB/UB_m为双向距离估计和界，单位m，加密步长0.002m、界宽最多0.002m。不能将这一数值界内差异解释为真实几何优势。

参考、实际跟踪和原生控制输出不混用。RMSLateral_m从实际闭环对其实际对应参考重算，不将规划偏移当跟踪误差。停车转向由时间转向速率检查，移动空间曲率变化率仅在ds>0处定义。

## 描述与检验

Summary每个模型/地图/宽度给已派发成功率、失败数、观测碰撞/低净空/缺失/超时/异常及连续指标_N、_Mean、_SD、_Median。原可用阶段描述含失败中实际生成的数据；CompleteLength_m_*另为完整成功条件样本，图中路径长度采用后者。n<2的SD缺失。

配对成功差和McNemar按所有已派发配对；连续PlanningTime_s按所有有限执行配对，其他配对质量按双方完整成功且指标有效的条件样本。N与NonzeroPairs分列；符号检验排除零但不从总N删除；配对dz遇SD=0不定义。Holm主家族90项、次家族630项，缺失比较不缩小家族；Wilcoxon另给敏感性校正，不挑选显著方法。

## 自检隔离

selftest所有数据均为历史衍生、反事实或明确标注的单元构造，不写Stage2_Pilot/Formal，不成为新样本。五个真实历史夹具中含可行、碰撞/低净空和原有超时；行政异常构造只是测试分类。图上SELF-TEST文字必须保留。历史衍生CSV中旧FullPassed是来源事实，不按新0.17协议回写或替换旧统计。
