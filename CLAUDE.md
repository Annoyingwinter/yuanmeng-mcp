@AGENTS.md

## Claude Code 接棒补充说明

- 本仓库的唯一协作与交接规范位于根目录 `AGENTS.md`（上方已通过 `@AGENTS.md` 自动引入），与 Gemini / Antigravity 完全同源。
- 接棒继续开发前，先执行 `git status --short; git branch -a; git log --oneline -n 10` 并检查 `.superpowers/sdd/*/progress.md` 是否存在未完结的里程碑台账，再运行 `uv run pytest -v` 核验基线。
- 执行任何新里程碑计划前，确认已加载 `superpowers`、`caveman` 与 `rtk` 规则，严格遵循 TDD、任务级独立审查与全分支总审门禁。
