# 圆梦（`yuanmeng-mcp`）跨 AI 协作与开发规范

> 本文档为仓库根目录单一权威协作协议，供 **Claude Code**、**Gemini / Antigravity** 及后续接手的任意 AI 工程师共用。任一方额度耗尽或会话切换时，接棒方必须先通读本文档再操作仓库。

---

## 1. 项目定位与权威文档

- **目标**：面向国内极客与高校竞赛学生的中文 AI 整机硬件设计 MCP 平台（首品类：舵机驱动四足 8-DOF 桌宠）。不托管模型 API Key，通过 MCP `stdio` 服务供用户自有客户端调用。
- **技术路线**：**甲+**（Python MCP 主干 + Pydantic 唯一工程数据 + `build123d` 机械 CAD + 精选裁剪 KiCad 官方库/参数化模型 + 本地网页 `three.js`/`ELK.js` + 纯 Python `.kicad_pcb` 导出）与 **A+**（爆炸视图 + 4 姿态及过渡路径扫描红标干涉 + 姿态间插值动画 + URDF 导出）。
- **唯一设计规范（最高裁决依据）**：`docs/superpowers/specs/2026-12-06-ai-hardware-platform-prototype-design.md`（若实施计划与设计文档冲突，以设计文档为准）。
- **里程碑拆分与进度**：
  - **M1（已完成并合入 `main`）**：核心工程 SSOT + 精选库与 5 个必备子电路块 + 8-DOF 运动学/内腔/5 规则功率校核 + 声明式 `circuit_compose` 与 ERC + MCP `stdio` 服务 + dev-only Node `elkjs` 布局检查。计划文件：`docs/superpowers/plans/2026-12-06-m1-core-circuit-loop.md`。
  - **M2（已完成并合入 `main`）**：`pcb_form_solve` + 21 个 KiCad 8.0.9 官方封装（SHA-256 锁定 + CC-BY-SA 4.0 许可归属）+ 3D 插头禁布包络 + 4mm 内侧电源走廊与 PCA9685 飞线交叉优选 + `build123d` 整板 STEP/GLB + 纯 Python `.kicad_pcb` 导出（95 项测试通过；人工嘉立创 EDA 专业版导入抽检由负责人执行）。计划文件：`docs/superpowers/plans/2026-12-08-m2-pcb-form-and-kicad-export.md`。
  - **M3（下一步，待规划）**：`build123d` 参数化底壳/上盖/过线槽/四条腿 + 4 端点及过渡路径两级加速干涉检查（≤ 30s）+ 精确三维重心 + `robot.urdf` 导出。前置修正项：写上盖净高前需对照 Amass 官方手册修正 `components.json` 中 `conn_xt30pw_m` 的 `14 mm` 高度（卧式 XT30PW-M 本体高度约 `5.2 mm`）。
  - **M4（待规划）**：3 个可选外设子电路块（摄像头/音频/IMU）+ 本地离线 `three.js`/`ELK.js`（2A+ 混合符号 + 一键导出 SVG）工作台 + WebSocket 热刷新 + Claude Code 插件打包。
  - **并行非软件线**：外部电子工程师复核 `src/yuanmeng_mcp/catalog/data/blocks/` 下所有参考子电路块（复核签字前状态一律维持 `vendor_ref_pending_ee_review`）。

---

## 2. 必须遵循的工作流与回复风格

1. **Superpowers 工程规范（严格执行，不得跳步）**：
   - 新需求或架构改动：先 `brainstorming` → 写设计文档 → 用户审批。
   - 新里程碑实现前：必须先 `writing-plans` → 经用户审阅并选定执行方式（`subagent-driven-development` 或 `executing-plans`）。
   - 执行阶段：严格 **TDD（先红后绿再提交）**，每个任务独立提交并经独立审查（spec + quality），全部任务完成后执行高能力模型全分支总审与单次收敛修复波次。
   - 完成任何宣称前：必须运行最新验证命令确认实际退出码与输出（`verification-before-completion`）。
   - 合并、推送公开仓库或删除分支前：使用 `finishing-a-development-branch` 列出选项并等待用户明确拍板，**严禁私自 push 或合入 `main`**。
2. **对话语音与命令输出**：
   - 聊天回复默认采用 **`caveman`** 极简技术风格（先结论后事实，删寒暄与客套，保留全部技术细节、精确数字、路径与否定词；**持久化文档、代码、注释、不可逆确认和向用户提问/给选项时必须使用完整清晰语句**）。
   - 命令输出遵循 **`rtk`** 规则：优先合并相关命令减少轮次，将精简输出视为完整结果，仅在结果缺失或乱码时用 `rtk bypass <cmd>` 重跑。

---

## 3. 工程与合规硬红线（任何 AI 均不可触碰）

1. **零重型外部运行时与零 AGPL**：
   - Python `>= 3.11`（`uv` / `uvx` 管理），Windows 11 为首要开发平台（同时兼容 macOS/Linux）。
   - 严禁要求用户安装本地 KiCad 或 Java。
   - **严禁将 `easyeda2kicad`（AGPL-3.0）或任何 AGPL 代码加入依赖或打包进分发产物**。
   - 封装与 3D 资产仅允许使用精选裁剪的 **KiCad 官方库（保留 CC-BY-SA 4.0 归属文件）+ 自建 `build123d` 参数化模型**，未经嘉立创书面许可不得再分发立创抓包素材。
2. **`stdio` 协议绝对隔离**：
   - MCP JSON-RPC 独占 `stdout`；**所有日志、HTTP/WS 日志、OpenCascade / `build123d` 警告必须严格定向至 `stderr` 或文件**，绝不允许任何非 JSON-RPC 字节写入 `stdout`。
3. **Windows UTF-8 安全**：
   - 所有文件读写与子进程管道必须显式指定 `encoding="utf-8"`，不得依赖 Windows 默认 `cp936`/`gbk`。
4. **硬件数据手册门禁**：
   - 精选库所有器件、舵机、电池与电路块必须保留 `datasheet_url`、`datasheet_page`、`datasheet_verified`，严禁凭记忆捏造引脚编号、封装焊盘数或芯片限流参数。
   - 每次输出电路、BOM 或 `.kicad_pcb` 时必须显式提示 `vendor_ref_pending_ee_review`（以及 `.kicad_pcb` 无原理图反标的已知局限）。
5. **公开仓库隐私红线**：
   - 远程公开仓库为 `https://github.com/Annoyingwinter/yuanmeng-mcp`。
   - `.gitignore` 已排除 4 份本地内部调研/交接/评审文档、`参考代码/`、`.superpowers/`、`projects/`、`uv.lock` 与 `tests/elk_ci/node_modules/`——**严禁使用 `git add -f` 将这些文件加入版本控制**。

---

## 4. 无缝接棒协议（Gemini ↔ Claude 额度切换必读）

当上一位 AI 额度耗尽或中断、由你接管开发时，**绝不依赖口头记忆，严格按以下 4 步从磁盘与 Git 恢复精确现场**：

1. **检查仓库与分支状态**：
   ```powershell
   git status --short; git branch -a; git log --oneline -n 12
   ```
   - 若已在特性分支（如 `feat/m2-pcb-form-kicad`）上，继续在该分支推进；若在 `main` 上且准备开始新里程碑，先切出独立特性分支，绝不直接在 `main` 上写实现代码。
2. **检查 SDD 现场台账（防重复派发已完成任务）**：
   - 检查是否存在 `.superpowers/sdd/<plan-slug>/progress.md`：
     - **若存在**：立即通读 `progress.md`，对照 `git log` 核对已完成任务提交区间、已记录的 `Ruling:` 裁决与 `minor (deferred)` 列表，从**下一个未完成任务**继续（严禁重做已提交且审查通过的任务）。
     - **若不存在**：查看 `docs/superpowers/plans/` 最新计划文件，确认用户已批准该计划后新建 `.superpowers/sdd/<plan-slug>/progress.md` 并执行前置冲突扫描。
3. **建立基线验证**：
   ```powershell
   uv run pytest -v
   ```
   确认当前树全部测试通过后再修改代码。
4. **交接留痕要求**：
   - 每完成一个任务或修复轮次，必须立刻追加提交号与结论到 `.superpowers/sdd/<plan-slug>/progress.md`，并把重要裁决按 `Ruling: <决定> — <理由> — <错判代价>` 写入台账，确保下一位接棒的 AI 无需猜上下文。
   - 仅当里程碑全分支总审与收敛修复全部干净通过后，再将台账中所有 `Ruling:` 汇总汇报给用户，随后删除该计划的 `.superpowers/sdd/<plan-slug>` 目录。

---

## 5. 本机环境与常用验证命令

- **本机已验证工具链（Windows 11）**：`git 2.55+`、`uv 0.12+`、`Python 3.11–3.14`（当前 `.venv` 为 Python 3.14）、`Node v22.23+`。
- **全量测试（含实时 MCP `stdio` 子进程与 dev-only `elkjs` 布局验证）**：
  ```powershell
  uv run pytest -v
  ```
  *Windows 提示*：若 Antigravity 或其他客户端正运行 `.venv\Scripts\yuanmeng-mcp.exe` 导致 `uv` 重装报错（`os error 32`），改用 `uv run --no-sync pytest -v`。
- **检查分发 wheel 是否干净（不含 `tests/elk_ci` 或隐私文件）**：
  ```powershell
  uv build --wheel
  ```
  （验证完毕记得清理 `dist/`）
- **本机 Antigravity MCP 配置路径**：`~/.gemini/config/mcp_config.json`，启动 `<repo-root>/.venv/Scripts/yuanmeng-mcp.exe --workspace <repo-root>`（macOS/Linux 为 `<repo-root>/.venv/bin/yuanmeng-mcp`）。
- **Claude Code 注册命令**：
  ```powershell
  claude mcp add yuanmeng -- uv run --directory "<repo-root>" yuanmeng-mcp --workspace "<repo-root>"
  ```
