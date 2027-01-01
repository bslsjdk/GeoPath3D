# GeoPath3D 公开 API 兼容性快照

本目录保存 GeoPath3D **public / protected** API 的二进制签名快照（类、字段、方法 + JVM
descriptor，由 JDK `javap -protected -s` 生成），用于拦截破坏性公开 API 变更。

## 文件

| 文件 | 来源 | 说明 |
|---|---|---|
| `public-api-v0.4.1.txt` | 发布 jar `geopath3d-0.4.1.jar`（789495 B，SHA-256 `c2bb02ece0bcfeaeec9f991bad0064345571f559dd12b8f0397e87720777d7e7`） | **兼容性基线**（mc-ai 当前 pin 的版本），只应更新以显式放弃旧兼容性 |
| `public-api-v0.4.5.txt` | 发布 jar `geopath3d-0.4.5.jar`（792503 B，SHA-256 `8188bed237e49754984689ece8d0a801997a76f43a52e3da224a21e03e4e2d64`） | 0.4.5 发布快照（历史） |
| `public-api-v0.4.6.txt` | 发布 jar `geopath3d-0.4.6.jar`（792502 B，SHA-256 `7389547133dbfac666374273e37198059cf8e07550fdd5c15c3e9f41a8bd87e3`；与 v0.4.5 公开 API 逐行一致） | 0.4.6 发布快照（历史） |
| `public-api-v0.4.7.txt` | 发布 jar `geopath3d-0.4.7.jar`（793049 B，SHA-256 `54266cf489b0a6f93445b3394f821e3fbaf5bd74e51efc83ae0800a185f22499`；与 v0.4.6 公开 API 逐行一致） | 0.4.7 发布快照（历史） |
| `public-api-v0.5.0.txt` | 发布 jar `geopath3d-0.5.0.jar`（793076 B，SHA-256 `0b790f7c6b64faa4f5c3ac825770111d0f3df243b4b3c87ddfff5d8ca7ce7b44`；与 v0.4.7 公开 API 逐行一致） | 0.5.0 发布快照（历史） |
| `public-api-v0.6.0.txt` | 发布 jar `geopath3d-0.6.0.jar`（798932 B，SHA-256 `138f35fae5b0daaa52e5ff39a8f2aa417c567a3293caa9ca2ce181fcd5e9e805`；新增 CapabilityMatrix/CapabilityEntry/CapabilityStatus 与 GeoPath3D.capabilityMatrix()/Capabilities.supportsRequestMode 等 additive 方法，相对 v0.4.1 基线无破坏性变更） | **当前公开 API 快照** |

两版 jars 均为 392 class files（其中 public/protected 类型 341 个），协议版本均为 1.0。
从 v0.4.1 到 v0.4.5（以及 0.4.6/0.4.7/0.5.0）公开签名只新增 9 个方法，无类/字段新增、无签名删除或修改：

```
GeoPath3D.planOutput(String, PlannerRequest, long)
GeoPath3D.planOutput(String, PlannerRequest, long, RegionVersion, TimedPath, long)
GeoPath3D.planOutput(String, PlannerRequest, GoalSpec, GoalContext, long)
GeoPath3D.planOutput(String, PlannerRequest, GoalSpec, GoalContext, long, RegionVersion, TimedPath, long)
PlannerRequest.mode()
PlannerRequestBuilder.mode(MovementMode)
PlanningExtension.plan(String, PlannerRequest)   # default method
ConstantVelocityObstacle.isTimeInvariant(double, double)
DynamicObstacle.isTimeInvariant(double, double)   # default method
```

## 工具

`tools/check_api_compat.py`（自测 `tools/test_check_api_compat.py`，不需要 JVM）：

```bash
# 从发布 jar 或编译输出目录提取签名
python3 tools/check_api_compat.py extract --jar geopath3d-0.4.1.jar --out api-compat/public-api-v0.4.1.txt
python3 tools/check_api_compat.py extract --classes build/classes/java/main --out /tmp/current.txt

# 兼容性门禁：相对基线不允许破坏性变更；同时要求当前 API 与快照逐行一致
python3 tools/check_api_compat.py check \
  --baseline api-compat/public-api-v0.4.1.txt \
  --current /tmp/current.txt \
  --snapshot api-compat/public-api-v0.5.0.txt

# 人工查看基线到当前的新增/变化
python3 tools/check_api_compat.py diff \
  --from api-compat/public-api-v0.4.1.txt --to api-compat/public-api-v0.5.0.txt
```

CI 工作流：`.github/workflows/api-compat.yml`（push / PR / 手动触发）。步骤：自测检查器 → 用
javac 编译 `src/main/java` → 提取当前签名 → 对照 v0.4.1 基线检查破坏性变更 + 对照 v0.6.0
快照检查未记录漂移；报告作为 artifact `api-compat-report` 上传。

## 拦截规则

破坏性变更（任一即失败）：

- 删除 public/protected 类、字段或方法（含 descriptor 改变，即参数/返回类型签名变化）；
- 可见性收窄（public → protected）；
- 类由非 final 变 final、由非 abstract 变 abstract、变 sealed、static 修饰变化、kind 变化
  （class/interface/enum/record）；
- 字段 static 修饰变化、非 final 变 final；
- 方法 static 修饰变化、非 final 变 final、非 abstract 变 abstract、varargs 丢失；
- 向已存在的 public interface 新增 abstract 方法（新增 **default** 方法兼容）。

快照规则：当前公开签名必须与 `public-api-v0.5.0.txt` 逐行一致。任何有意的新增公开 API 必须
同时把新签名写入新版本快照文件并更新 CI 引用，避免意外暴露公开面。

## 范围与限制

- 只做**签名级**兼容性检查，不检查行为/语义/门禁变化（语义变更见
  `docs/COMPATIBILITY-0.4.1-TO-0.4.5.md` 与 `docs/INTEGRATION_CONTRACT.md` §18）。
- 不比较泛型签名（使用擦除后的 JVM descriptor）、checked `throws` 子句、注解、类继承层次和
  `default` 方法体；这些变化仍需 code review 与行为测试覆盖。
- 不覆盖 package-private/private 成员；cglib 等运行时代理、反射访问私有成员不在兼容性承诺内。
