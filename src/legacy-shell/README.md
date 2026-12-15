# Legacy Shell + C 控制器归档（v1.24.5）

本目录保留 `op13-cvchg` 在 `v2.0.0` Rust 单二进制重构前的最后一套完整 Shell + C 控制器源码（基线 `v1.24.5` + `webui.sh` 返回码巡检），仅作历史对照与算法溯源参考，**不再参与当前构建与打包**。

归档清单：
- `cvchg.sh`：旧版恒压 PID / 速度型 PI 温控 / PLC 旁路 / 内核钩子主控脚本
- `common.sh`：旧版公共函数库（配置解析、votable 防盲写封装、battery_log 解析）
- `service.sh`：旧版开机守护与 `FAILSAFE` 锁存保护脚本
- `webui.sh`：旧版 WebUI 后端 Shell CLI
- `charger_wait.c`：旧版零轮询 Netlink USB 插拔监听小程序（已由 `src/rust/netlink.rs` 替代）
- `post-fs-data.sh` / `uninstall.sh`：旧版早期清理与卸载脚本
