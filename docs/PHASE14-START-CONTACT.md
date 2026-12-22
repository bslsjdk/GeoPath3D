# 第十四阶段：起始接触状态与法线修复

## 1. 修复的符号错误

`CollisionDetector.sphereBox` 在球心位于盒外时定义 n=(closest-center)/dist——从球心指向盒。
`sweepSphereBox` 旧代码把 v·n>0（接近）判成 noHit，把 v·n<0（远离）判成碰撞，方向完全反了。

修复：
- v·n > tol（接近）→ hit(0, 0, n)，有限 tPenetration，穿透从 t=0 开始。
- v·n < -tol（远离）→ noHit。
- |v·n| ≤ tol（切向）→ hit(0, NaN, n)，纯相切，无穿透。
- n 为 null/非有限 → UNSUPPORTED。

## 2. 三方向确定性测试（先失败后修复）

`Phase14TangentReproTest`：球心(-1.5,0,0)、r=0.5、盒[-1,1]³。
A 接近(+1,0,0)、B 远离(-1,0,0)、C 切向(0,1,0)——修复前 3 个全失败，修复后全绿。

## 3. 完整状态分类

PENETRATING（初始穿透）→ initialOverlap，绝不与相切混用；
TOUCHING → 按 v·n 三分；SEPARATED → 正常解析 CCD；UNKNOWN → UNSUPPORTED。
初始接触 ≠ 初始穿透，SweepResult.initialOverlap() 只用于真穿透。

## 4. 法线语义审查

面/棱/角接触：球心在盒外时 n 均指向盒，方向一致。
球心在盒内：sphereBox 返回 PENETRATING（非 TOUCHING），走 initialOverlap 分支。
角色交换：flip() 只反转法线，不改时间/接触语义（对称测试验证）。
零速度/零半径：零速度走静态判定；零半径点扫掠仍按解析分区处理。
