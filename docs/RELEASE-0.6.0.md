# GeoPath3D v0.6.0 发布核对记录

日期：2027-01-02（Asia/Almaty）· 协议 **1.0** · 版本 **0.6.0** · 基线 `bootstrap` `d1b1a5c4e61d75ee81dba85dd06aa00536a9e2f6`。

## 1. 合并与发布

- PR：**#1**（`mission/motion` → `bootstrap`），已合并；diff 19 个文件（新增能力矩阵 API/测试/文档/snapshot，修改版本/发布 workflow/README/契约/测试）。
- 合并提交 / release tag 所指 commit：**`bb6a740b92c838e84c864d434fc066cf12cfc94d`**；
  发布核对文档后续 docs-only 合并后 `bootstrap` HEAD 为 `efcbaf5057f428cc66e49d9dddf8a1f887411017`（库代码/发布资产不变）。
- Tag：**`v0.6.0`** → `bb6a740b`。
- Release workflow：run **53202312412**，job **164752059132**，**success**；
  release：https://github.com/bslsjdk/GeoPath3D/releases/tag/v0.6.0 （published 2027-01-01T21:29:45Z）。
- 发布资产（已下载核对）：
  - `geopath3d-0.6.0.jar` 798932 B，SHA-256 **`138f35fae5b0daaa52e5ff39a8f2aa417c567a3293caa9ca2ce181fcd5e9e805`**
  - `geopath3d-0.6.0-sources.jar` 374260 B，SHA-256 **`7239769f4ea57409e15f30ca009b1ef93f030360482a06a852e4696a642e67d5`**
  - `SHA256SUMS` 180 B（与实算一致）
- `tools/check_release_jar.py`：OK（jar entries=427、protocol=1.0、impl=0.6.0、sources=240）。
- API：`tools/check_api_compat.py check` 对照 v0.4.1 基线**无破坏性变更**；与 `api-compat/public-api-v0.6.0.txt` 逐行一致（从发布 jar 重新提取校验）。

## 2. 本版本内容

- 新增 additive API：`CapabilityStatus`、`CapabilityEntry`、`CapabilityMatrix`、`GeoPath3D.capabilityMatrix()`、`Capabilities.supportsRequestMode(MovementMode)`/静态 `requestModeSupported`。
- 内置能力矩阵：`movement.walk/sprint/sneak/step_up/step_down/jump/fall/wait/stop/look_at` = `SUPPORTED`；`movement.swim/climb/fly/lava` 与 `vehicle.boat/minecart/horse` = `UNSUPPORTED` + 非空 reason；request-mode 仅 `WALK/SPRINT/SNEAK`（`STEP_UP/JUMP/FALL/WAIT/STOP/LOOK_AT` 是 action/执行原语，传给 `PlannerRequestBuilder.mode` 会抛 IAE，不静默降级）；未知 capability id 返回 `Optional.empty()`。内置矩阵不声明任何 `UNVERIFIED` 能力。
- 文档：`docs/CAPABILITY-MATRIX.md`（矩阵、证据/限制、SWIM/CLIMB/载具 0.7.0 契约建议）、`docs/INTEGRATION_CONTRACT.md` §12/§18、README、`api-compat/public-api-v0.6.0.txt`。
- 测试：本地全量 `./gradlew test --offline` **742/742**（138 classes，0 fail/err/skip）；PR CI build `53201682977`、api-compat `53201682849`、external-consumer `53201682806` 全 success。
- 未实现且明确 `UNSUPPORTED`：SWIM/CLIMB/FLY/LAVA、载具 boat/minecart/horse；未引入 Minecraft/Fabric/Mojang 依赖；未改 mc-ai 仓库或 pin。

## 3. `bootstrap` push CI（`bb6a740b`）

- **全部 success**：build `53202225151`、api-compat `53202225130`、external-consumer `53202225119`、benchmark `53202225138`、benchmark-stage8 `53202225110`、benchmark-phase2 `53202225102`（bootstrap `bb6a740b` push CI）。

## 4. 兼容性与后续

- 协议仍 **1.0**，公开 API 仅新增类/方法（additive）；旧 v0.5.0 调用方无需改动；`Capabilities.supportedMovementModes`/`motionModel` 行为不变。
- mc-ai 升级 pin 到 `0.6.0` 并做三版本真实客户端回归由 mc-ai 负责人执行（本仓库不改 mc-ai pin）；升级需校验 jar SHA-256 并可使用 `capabilityMatrix()/supportsRequestMode()` 做能力预检。
- SWIM/CLIMB/载具仍 `UNSUPPORTED`：需 0.7.0 契约（流体/可攀爬观察、VehicleObservation/VehicleControl）、Bridge 数据与真实客户端探针后再开表；不提前实现/声称。
