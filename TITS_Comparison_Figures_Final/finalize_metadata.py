from pathlib import Path
import json
root=Path(__file__).resolve().parent
items=json.loads((root/'audit/figure_manifest.json').read_text(encoding='utf-8'))
for item in items:
 folder=root/item['Folder'];p=folder/'data_source.json';d=json.loads(p.read_text(encoding='utf-8'))
 d['savedMATFields']={'raw':'nativeRaw','optimized':'nativeOptimized','final':'nativeFinal','physical':'physical','reference':'tr.samples','actual':'tracking.samples','sync':'tracking.reference','scene':'sc','vehicle':'validCfg.vehicle','pathMetrics':'detail.metrics','trackingMetrics':'tracking.metrics','timeMetrics':'tr','stageFlagsAndTimes':'row / record.json'}
 d['profileUnitConversions']={'savedPositionAndLateralErrors':'metres; multiplied by 1000 for mm axes','savedHeadingErrors':'radians; multiplied by 180/pi for deg axes','referenceSteering':'atan(saved vehicle.wheelbase * reference curvature), radians converted to degrees','savedTimes':'seconds, unchanged; no stretching or normalization','sampledClearance':'metres, exact saved-pose rectangle/segment geometry'}
 d['offlineFullRecords']='Source_Records_Selected at package root contains all 105 selected original records; B09 copies in Excluded_B09_Records. Independent figure folders use their own data/input_data.mat only.'
 p.write_text(json.dumps(d,ensure_ascii=False,indent=2),encoding='utf-8')
 f=folder/'README.txt'
 with f.open('a',encoding='utf-8') as out:out.write('\nFont requirement: Times New Roman installed. The package root additionally preserves all selected original MAT/CSV/JSON records for Seeds 1, 2 and 3 in Source_Records_Selected; these are not dependencies of this standalone folder.\n')
p=root/'Fig12_Tracking_Error/figure_caption.tex';text=p.read_text(encoding='utf-8');text=text.replace('The implementations are disclosed mechanism adaptations.','The near-15 mm maxima reflect the common initial lateral offset; negligible numerical differences are not interpreted as tracking superiority. The implementations are disclosed mechanism adaptations.');p.write_text(text,encoding='utf-8')
(root/'Figure_Captions.tex').write_text('\n'.join((root/r['Folder']/'figure_caption.tex').read_text(encoding='utf-8') for r in items),encoding='utf-8')
with (root/'README.md').open('a',encoding='utf-8') as out:out.write('''
## 中文使用说明

在 MATLAB 中打开本目录，执行 `run_all_figures` 即可重画全部40张图；也可以只复制任意一个图文件夹，运行其中 `plot_Fig...` 函数。每个文件夹均已按此方式复制到新的临时位置并实际测试。绘图不调用泊车规划、轨迹优化或控制算法，不需要原模型程序包或预先存在的工作区变量。请安装 Times New Roman 字体。

正文主图为Fig01--Fig20，另外四种宽度的时序图分别放在Additional_Width_*文件夹。模型固定按PSRO、HA-NMPC、mCMA-ES-SF、I-RRT、CCDDE-IMCTAs、TT-HA*、DMU-EFS-Park排列，全部代表性轨迹固定使用Seed 2，不以成功种子替换失败。Fig09为大尺寸补充图，保持矢量输出，可放大查看。

Source_Records_Selected保留七模型全部105次原始记录，包含Seeds 1/2/3的原始、原生优化、公共适配路径及实际存在的时间/跟踪轨迹；Excluded_B09_Records另存15次B09记录。缺失阶段没有补造轨迹。单图data/input_data.mat是独立绘图输入，数据来源字段和单位转换见data_source.json。

数据仅有每组3次名义重复，误差棒为样本标准差。确定性重复不构成独立随机场景。公共评价复核不增加规划样本，也不代表基线原生优化或NMPC全部完成。此包可用于呈现已有预实验，不会把尚未完成的正式20组研究变成已完成实验。

Excel实际生成且独立回读核查；导出命令包装器仍返回1，该工具限制如实保留在QA报告中。MATLAB有启动缓存及默认路径区域设置警告，但实际绘图、openfig和独立文件夹运行均已验证。最终校验结果以QA_Figure_Report.txt、audit/output_QA.json及ZIP旁的核查JSON为准。
''')
print('Field provenance, unit conversions, captions and Chinese usage notes finalized')
