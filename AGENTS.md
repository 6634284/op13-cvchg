# AGENTS.md — op13-cvchg

本仓库是 `op13-cvchg` 的**唯一代码真源**（不要再建立平行开发副本）。

## 1. Git 工作流与脱敏红线
- **严禁直接向 `main` 提交或自主执行 `git push`**：所有开发与试错必须在功能分支（`feat/<任务>`）或独立 `git worktree` 中完成并保持原子化提交（仅清理无意义的 WIP/fixup 提交）；确认全部验证通过后，由维护者审阅并通过 `git merge --ff-only`（或 rebase 后快进）保留清晰提交历史合入 `main`，发版时在对应 commit 上打版本 tag 触发 CI 发布。
- **纯构建产出不入库**：`产物/cvchg/bin/cvchg`、`产物/cvchg.ko`、`产物/cvchg/bin/cvchg.ko`、`产物/cvchg/bin/ko/*.ko` 与 `产物/*.zip` 均已加入 `.gitignore`，由 `src/build.sh` 或 GitHub Actions 从源码构建，严禁提交编译二进制入库。
- **本地私有数据边界**：实机 issue 日志、本地研究基线、隐私正则黑名单、`.local/build.env` 与打包产物 `产物/*.zip` 仅保存在 `.local/`、`issue/` 等 `.gitignore` 忽略目录中；严禁将本机用户名路径、设备序列号或个人隐私写入源码、脚本或公开文档。
- **Pre-commit 门禁**：仓库已挂载 `.git/hooks/pre-commit`，提交前自动校验 `noreply` 邮箱、禁止目录及暂存区敏感信息。

## 2. 目录与构建环境
- 核心源码：`src/cvchg.c`、`src/rust/`（零依赖 Rust 统一二进制，替代旧版 Shell+C 主控）、`src/build.sh`、`Cargo.toml`、`.cargo/config.toml`
- 历史归档：`src/legacy-shell/`（`v1.24.5` 旧版 Shell + `charger_wait.c` 控制器留档，不参与构建打包）
- 模块打包目录：`产物/cvchg/`（由 `bin/cvchg` 静态二进制、`bin/cvchg.ko`、薄包装 `.sh` 与 `webroot/` 组成）
- 本机外部内核树与含 `pyelftools` 的 Python 路径通过未入库的 `.local/build.env`（`KB`、`PYTHON_ELF`）自动加载，禁止在 `src/build.sh` 中硬编码本机绝对路径；Rust 交叉编译需安装 `rustup target add aarch64-unknown-linux-musl`（内置 `rust-lld` 静态链接，无需外置交叉 gcc）。
- 本地排障日志与基线文档：`/.local/issue/`、`/.local/报告/`（不入库）。

## 3. 常用验证与构建命令
- 仅编译/测试 Rust 静态主控（含 `cargo test` + `clippy -D warnings`）：`./src/build.sh --rust`
- 编译内核模块并校验 ELF/CRC：`./src/build.sh`
- 仅校验打包门禁与生成 zip：`./src/build.sh --pack-only`
- 构建并打包全量（Rust 静态二进制 + `cvchg.ko` + 全部门禁）：`./src/build.sh --all --pack`
