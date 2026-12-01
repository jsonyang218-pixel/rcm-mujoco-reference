
## 2026-12-01T09:57:10+08:00 GitHub 最新状态归档校验

- 目的：上传截至 2026-12-01 的源码与轻量实验证据；未启动或重试实验。
- 输出：runs/20261201/latest_state_github_v1/；基线提交 795800ad776b9657091df40c1f8c043b6129ba94。
- 命令：python runs/20261201/latest_state_github_v1/verify_snapshot.py --snapshot-dir runs/20261201/latest_state_github_v1。
- 结果：passed；3857 个清单文件完成 SHA-256、JSON/JSONL 与 Python AST 检查；六个 v5 权重校验与原结果一致。
- 解释：full_start 19/20；120 微米切换仅 G02 两种子 2/2；不得合并为完整20/20。高速度配对未通过推进门，small-gap 未启动，整体尚无最终验收。
- 范围：权重与原始大文件保留本地；只用 CPU 标准库做 I/O 校验。冻结日志截止 7972758 字节；本条为截止后发布记录。
