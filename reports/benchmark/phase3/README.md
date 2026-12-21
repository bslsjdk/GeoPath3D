# 第三阶段基准前后对照

- `after-cellsize4.txt`：默认 cellSize 8→4 后的本机 aarch64 基准（20 预热/100 测量）。
- `after-run.log`：运行日志。
- 对照基线：`../local/phase2-corrected.txt`（cellSize=8，阶段二修正基准）。

注意：本次同时包含 CCD 穿透修复（不再漏检），COMPLEX/ENDPOINT_BLOCKED 搜索量上升是
正确性提升导致，不能单独归因 cellSize。详见 docs/PHASE3-REPORT.md §2.4。
