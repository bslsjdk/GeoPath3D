# 第十二阶段：性能实测与安全代价

环境：ARM64，JDK21，`-Xmx512m`，无 Gradle daemon。
原始数据：`reports/benchmark/phase12/{scenarios.csv,results.csv,comparison.md,run.log}`。
固定 seed=20261222，10 预热 + 100 正式。

## 1. 数据

见 comparison.md 完整表。要点：
- 0→500 障碍 P50 0.054→1.63ms，P95 0.18→2.93ms。
- 宽相剔除数随形状/clearance 变化：500 sphere 剔除 356；100 box 剔除 54，
  box+clearance=1.0 剔除 27（保守外接球更大，候选更多）。

## 2. 修复前后对比（诚实）

阶段十一 500 障碍候选 4、P50 0.46ms；阶段十二候选 144、P50 1.63ms。
候选上升 36 倍是安全修复正代价：阶段十一 sweptBounds 忽略身体/偏移/clearance/曲线极值会漏检，
阶段十二全部覆盖，1000 组差分零漏检。不为维持旧数字削弱安全边界。

## 3. 未实测项

静态曲线/动态宽相/动态窄相分项计时（API 一次性返回未插桩）、精确内存（无 JFR）、
云端 x86、恒加速轨迹 benchmark、异步并发。

## 4. 状态

已实测：0/1/10/100/500 障碍 + 形状/clearance 变体 P50/P90/P95/P99、候选/剔除数。
