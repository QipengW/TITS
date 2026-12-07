# DMU-EFS-Park: Risk-Aware Scene-Adaptive Hierarchical Planning and Safety-Corridor Trajectory Optimization for Confined-Space Automated Parking

| 目录 | 内容与入口 |
| --- | --- |
| [参数敏感性实验](DMU_EFS_Park_Parameter_Sensitivity_Final/) | `run_sensitivity_all` 运行参数扫描，`plot_parameter_sensitivity` 用附带输入重画图表。 |
| [三模型静态障碍实验](DMU_EFS_Park_Static_Obstacle_Three_Models_20261204/) | `stage2_preflight('formal')` 检查正式实验配置与源码，`runtime/main_model/` 中的 `main_DMU_EFS_Park` 可独立运行主模型。各图目录下的 `plot_*` 可用附带输入重画对应图表。 |
| [七模型对比绘图](TITS_Comparison_Figures_Final/) | `run_all_figures` 用随附输入重画 40 张图，也可运行各图目录下的 `plot_Fig*`。 |

请从对应目录运行入口。实验源码以 MATLAB R2023b 为基准。参数敏感性实验需要 Optimization Toolbox，静态障碍实验还会检查 Navigation Toolbox。Python 分析依赖见各实验目录的 `requirements.txt`。

仓库包含源码、配置和绘图所需数据。完整历史运行记录、逐点 CSV 导出副本、已渲染的图表及原始 ZIP 归档保存在原实验包中。重建历史批次、统计审计及完整出版流程需要对应的原始记录。原有部分 Python 包装脚本使用本机安装路径，换机器运行时需要配置这些路径。
