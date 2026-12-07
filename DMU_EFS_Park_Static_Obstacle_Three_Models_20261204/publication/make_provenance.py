from pathlib import Path
import json,difflib,hashlib
R=Path(__file__).resolve().parent.parent;OLD=R.parent/'DMU_EFS_Park_Stage2_PreRun_20261204'
changes=json.loads((R/'provenance/Execution_Source_Changes.json').read_text(encoding='utf8'));diff=[]
for row in changes:
    old=OLD/row['File'];new=R/row['File']
    diff.extend(difflib.unified_diff(old.read_text(encoding='utf8').splitlines(True) if old.exists() else [],new.read_text(encoding='utf8').splitlines(True),fromfile='PreRun/'+row['File'],tofile='Final/'+row['File']))
(R/'provenance/Native_Source_Differences.diff').write_text(''.join(diff),encoding='utf8')
text='''# 本轮实现修复与协议边界

用户已确认：189次七模型筛选预实验仅覆盖S0/N1/N2；900次三模型正式实验覆盖S0/S1/S2/N1/N2。
无需再次确认正式实验。N3禁用，原S3/S4不进入新矩阵。

## 实心矩形表示

原生净空函数能够检测线段穿过车身及障碍端点包含于车身，但仅用矩形四边
无法覆盖“车身整体位于大矩形内部”的情形。新辅助函数从已有连续闭合四边
识别同一轴对齐矩形，不移动、加厚或新增障碍物。在线段相交/包含检查之外，
后轴参考点位于该实心矩形内时返回零净空。参考点处于车辆矩形内部，故该
条件足以补齐整体车身被障碍物包含的漏检；其他相交或互相包含情形继续由
已有边界/端点检查覆盖。单姿态及批量函数均使用同一几何规则。

B04代价地图保留原栅格分辨率和碰撞膨胀设置，仅将同一冻结矩形内部栅格
标记为占据。该工具箱接口在部分原生候选分支中可能不被调用；不能把接口
修复等同于所有B04任务均执行了该搜索分支。实际执行机制以各次MAT日志为准。

规划前完成15组车身/SAT交叉检查、15个冻结地图实例核对及1080项S0/S1/S2
旧新线段净空回归。B04真实占据构造前缀的内部与历史地图回归在预实验结束后、
正式实验之前执行，截断于规划器构造语句之前，不额外运行规划算法。

## 仅观察性日志

QP函数增加实际矩阵A/b、参考点、裕度相关输入、试验收缩量及实际候选路径
日志。求解目标、约束、求解器设置、候选验收和回退逻辑均不改变。
原算法/默认超参数/地图坐标/0.15 m物理阈值/0.17 m规划认证要求保留。

## 保存及解释

NativePlanningSuccess与公共适配后的FullPassed分别报告。公共框架成功不代表
各基线原生控制器成功。AccountingWallCompute记录实际执行的全部调用，可能
包含原生控制和公共重放两次不同调用。比较用的规划耗时剔除已单独记录的
原生时间标定和原生跟踪耗时。首次可行解发现时刻没有完整原生日志时保持
N/A，不能用最终规划时间替代。未完整记录的搜索节点总量保持缺失，原生
各组件已有的工作量日志保留在MAT中，不能直接相加含重复的嵌套计数。

历史自检样例位于selftest，来源为历史反事实，不参与本轮统计。所有新结果
仅来自Stage2_Pilot与Stage2_Formal。预实验和正式结果不混合。绘图固定Repeat 1，
失败时保留失败状态，不挑选较优重复。最终归档须排除node_modules目录链接。

## 安全入口

默认`launch_stage2.py`为dry-run；独立无规划输入检查是`stage2_preflight`。
`matlab_selftest.m`是保留的PreRun拒绝授权门测试：它要求执行许可全部为false，
不适用于已授权运行包，不应在本轮授权状态下调用。请使用新几何自检与
正式入口，不要通过该旧自检入口重跑原生任务。
'''
(R/'SOURCE_CHANGES_AND_LIMITATIONS.md').write_text(text,encoding='utf8')
allchanges=[]
critical=json.loads((R/'protocol/FREEZE.json').read_text(encoding='utf8'))['Files']
files=[R/x['File'] for x in critical]+[p for p in (R/'publication').iterdir() if p.is_file() and p.suffix in ['.py','.m','.mjs','.json']]
for new in sorted(set(files)):
    relative=new.relative_to(R);old=OLD/relative;newsha=hashlib.sha256(new.read_bytes()).hexdigest();oldsha=hashlib.sha256(old.read_bytes()).hexdigest() if old.exists() else None
    if newsha!=oldsha:allchanges.append(dict(File=relative.as_posix(),OldSHA256=oldsha,NewSHA256=newsha,Kind='new independent reporting/validation source' if not old.exists() else 'modified adapter/protocol/source; see native-specific diff for geometry/logging'))
(R/'provenance/All_Code_And_Protocol_Changes.json').write_text(json.dumps(allchanges,ensure_ascii=False,indent=2),encoding='utf8')
print('SOURCE_DIFF_RECORDED',len(changes))
