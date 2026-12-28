# PHASE-45 动态预测 / 路径失效 / 恢复边界补测与修复（v0.4.6 之后）

日期：2026-12-28 · 基线：tag `v0.4.6`（commit `6efbf96`）· 工作：`bootstrap` 上的 post-release
修复（不包含在 `v0.4.6` 发布 tag 内）· 协议 **1.0** · 公开 API 签名无变化

## 1. 失败测试先行（红测 commit `f6a5757`）

在未修改运行时代码时本地 3 项新测试全部失败：

| 用例 | 失败证据 |
|---|---|
| `Phase44DynamicPredictionRecoveryTest.negativeOrInfiniteObservationErrorRateIsRejected` | 负 `errorRatePerTick` 未抛 `IllegalArgumentException`（可把误差包络缩成负数） |
| `Phase19WorldScopeTest.changedPathChunkUnexplainedByRecordsIsConservativeStale` | changed path chunk 的版本变化没有任何记录覆盖，但一条无关变更记录让 gate 返回 `stale=false` |
| `Phase25RuntimeDynamicGateTest.invalidationOutputCarriesCurrentGenerationAndRequestId` | `Output.generation` 期望 2 实际 0（`Output.requestId` 同样为 0） |

修复 commit `abb34d6` 后 3 项用例全绿。

## 2. 修复内容

1. **`EntityObservation` 误差率校验**（`runtime/EntityObservation.java`）：
   构造函数拒绝负值以及非有限（`NaN` 除外）的 `errorRatePerTick`，抛 `IllegalArgumentException`；
   `NaN` 仍作为 UNKNOWN 误差模型的合法标记。防止负误差率让 `errorAt`/`maxErrorOver` 变成负值
   或无穷大被窄相当成合法保守界。
2. **`PathVersionGate` 逐区块要求解释性记录**（`runtime/PathVersionGate.java`）：
   在版本/lifecycle 变化时，先找出所有变化的 path chunk；每个变化区块必须至少有一条完整
   `BlockChange` 的 affected 区域覆盖该区块列（x/z 重叠），否则保守 `STALE`
   （`path chunk version changed but no change records explain it: ...`）。无关区块的变更记录
   不再掩盖另一个 path chunk 的未解释版本变化；空间走廊判定仍按原逻辑执行。
3. **`RecoverySession` 非计划 Output 携带元数据**（`runtime/RecoverySession.java`）：
   原 `Output.of(...)` 固定 generation=0、requestId=0；改为实例 helper，所有 INVALIDATED /
   SNAPSHOT_REFRESH / PLANNING / FAILED 等状态输出都带当前 `transaction.current()` generation
   与 `beginExecution` 的 requestId，便于适配器按 generation 关联/丢弃旧输入。

## 3. 验证

- 本地全量 **725/725** 通过（原 722 + PHASE-45 新增 3 项）。
- 公开 API：`api-compat` 对照 v0.4.1 基线无破坏性变更，且与 `public-api-v0.4.6.txt` 快照逐行一致
  （本轮未增删任何 public/protected 签名）。
- 云端 CI（commit `abb34d6`）六条 workflow 全绿：build `52301675089`、api-compat `52301675179`、
  external-consumer `52301674903`、benchmark-stage8 `52301675113`、benchmark `52301675041`、
  benchmark-phase2 `52301675019`。
- 兼容性注意：`EntityObservation` 构造对负/无限 errorRate 从“静默接受”变为显式 IAE；
  `PathVersionGate` 对未解释的 path chunk 版本变化更保守（可能多报 STALE，不会少报）；
  `RecoverySession` 输出字段值修正（原为 0）。无协议字段、门禁 schema、`Capabilities` 变化；
  `Capabilities` 仍不含 SPRINT/SNEAK（UNSUPPORTED）。
- 制品：本修复在 `v0.4.6` tag 之后完成，已随 **v0.4.7** 发布（tag `v0.4.7` → commit `7f3d51b`，
  release run `52306883270`，`geopath3d-0.4.7.jar` SHA-256 `54266cf4…f22499`）；`v0.4.6`
  发布资产保持不变（`geopath3d-0.4.6.jar` SHA-256 `73895471…87e3`，不包含 PHASE-45/46）。
