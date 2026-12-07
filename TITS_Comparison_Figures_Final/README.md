# Seven-model saved-results plotting package

This package contains 40 independent MATLAB figure folders: Fig01--Fig20 for the primary comparison, plus five profile/tracking figures for each of 5.0, 5.5, 6.0 and 6.5 m. Each folder has its own plotting function, helper functions, immutable data/input_data.mat, point or statistics CSV, editable FIG, vector PDF, 600 DPI PNG, caption and source manifest.

Run `run_all_figures` from MATLAB R2023b or newer. Alternatively copy any single figure folder to another directory and run its `plot_Fig...` function. No original parking program, planner, controller or optimization toolbox is needed for plotting. `test_standalone_figures` copies every folder to a new temporary directory, restores the default MATLAB path and executes it independently.

Models and every comparison table use PSRO, HA-NMPC, mCMA-ES-SF, I-RRT, CCDDE-IMCTAs, TT-HA*, DMU-EFS-Park. Widths use 4.5, 5.0, 5.5, 6.0, 6.5 m. All representative paths/profiles use Seed 2. I-RRT 4.5 m Seed 2 failed with no saved candidate, and is displayed accordingly. No replacement seed is chosen. B09's 15 original records are copied in Excluded_B09_Records, with the reason for exclusion.

The selected batch is public_replay_20261126_191356_b2849cb4 (native source 8405fa59; corrected evaluator b2849cb4). Selection used complete manifest/lineage/independent-physics evidence, not filename dates alone; see audit/batch_selection.json. It contains three nominal repetitions only. Replay is not independent replanning. Native times were retained and public-stage times re-measured; composite full cost is not a fresh whole-run wall time.

Statistics include all executed computation, spatially accepted path quality, successfully parameterized reference duration and all actually attempted tracking with finite errors. Missing metrics stay NaN/blank. Error bars are sample SD and are omitted for n<2. Counts/denominators and missing data are explicit. Source evaluator curvature-rate metrics are retained; stationary steering is not treated as motion over zero distance. Per-sample clearance is computed geometrically from saved trajectories without rerunning a control or planning algorithm and is not a continuous certificate.

Comparison_Results_Summary.csv/xlsx and Comparison_Results_Tables.tex contain all widths. Figure_Captions.tex contains uniquely labelled figure* environments; include graphicx and booktabs as needed. The 35-panel Fig09 is a large supplementary figure. Experimental_Results_Analysis.tex is descriptive and does not claim statistical significance, full source-paper reproduction or completed formal 20-pair testing. Source experiment results remain unchanged.

Actual generation, FIG-object/openfig, independent-folder tests, PDF/PNG and source-preservation results are recorded in QA_Figure_Report.txt and audit/*.json. SHA256.csv covers final deliverables except itself. ZIP checksum is supplied alongside the archive.

## 中文使用说明

在 MATLAB 中打开本目录，执行 `run_all_figures` 即可重画全部40张图；也可以只复制任意一个图文件夹，运行其中 `plot_Fig...` 函数。每个文件夹均已按此方式复制到新的临时位置并实际测试。绘图不调用泊车规划、轨迹优化或控制算法，不需要原模型程序包或预先存在的工作区变量。请安装 Times New Roman 字体。

正文主图为Fig01--Fig20，另外四种宽度的时序图分别放在Additional_Width_*文件夹。模型固定按PSRO、HA-NMPC、mCMA-ES-SF、I-RRT、CCDDE-IMCTAs、TT-HA*、DMU-EFS-Park排列，全部代表性轨迹固定使用Seed 2，不以成功种子替换失败。Fig09为大尺寸补充图，保持矢量输出，可放大查看。

Source_Records_Selected保留七模型全部105次原始记录，包含Seeds 1/2/3的原始、原生优化、公共适配路径及实际存在的时间/跟踪轨迹；Excluded_B09_Records另存15次B09记录。缺失阶段没有补造轨迹。单图data/input_data.mat是独立绘图输入，数据来源字段和单位转换见data_source.json。

数据仅有每组3次名义重复，误差棒为样本标准差。确定性重复不构成独立随机场景。公共评价复核不增加规划样本，也不代表基线原生优化或NMPC全部完成。此包可用于呈现已有预实验，不会把尚未完成的正式20组研究变成已完成实验。

Excel实际生成且独立回读核查；导出命令包装器仍返回1，该工具限制如实保留在QA报告中。MATLAB有启动缓存及默认路径区域设置警告，但实际绘图、openfig和独立文件夹运行均已验证。最终校验结果以QA_Figure_Report.txt、audit/output_QA.json及ZIP旁的核查JSON为准。
