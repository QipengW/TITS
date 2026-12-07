# 三模型调用关系

```mermaid
flowchart TD
  A[旧189项七模型预实验] --> B[按完整流程计数选B08与B03]
  C[冻结相同配置与原始已完成记录] --> D[validate_adopted_cases MATLAB逐项核验]
  B --> D
  D --> E[execute_three_model_batch.py]
  E --> F[run_stage2_batch 只派发B03/B08/B00]
  F --> G[全部900项独立物理审计]
  G --> H[原生/公共阶段分别统计]
  H --> I[三模型全量图表与正文7图3表]
  I --> J[MATLAB FIG与矢量PDF和600DPI PNG核查]
  J --> K[实际视觉复核与哈希ZIP打包]
```

原生132个MATLAB源码文件与原批次逐字节相同。变更只涉及范围、记录来源验证、
派发/停止控制、统计模型名单和图表布局；原生搜索及公共物理验收数学未改变。
新正式900项包括核验通过的旧相同输入记录；全部来源均明确标注。
