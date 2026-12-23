# `cvchg` 多机型差异矩阵与架构重构设计规格

> **历史归档说明**：本文档记录 `v2.2.0 → v2.3.0` 多机型架构重构设计基线，现已全部落地；`v2.4.0` 新增的 SVOOC AP/ADSP 加速、只读 `T_FG` 保护与 `49.5°C` 统一温控收口请以 [README.md](../README.md) 及 [产物/cvchg/README.md](../产物/cvchg/README.md) 为准。

- **工作分支**：`feat/multi-device-refactor`
- **基线提交**：`d96ea10`（基于 `feat/coui-webui`，位于 `v2.2.0` `2a2eb43` 之上 9 个提交）
- **适用范围**：搭载 `oplus_chg_v2` + `/proc/oplus-votable` 的欧加系（一加 / OPPO / 真我）高通与联发科机型（Android 14–17 / Linux 6.1–6.18 / ColorOS 14–17）
- **数据依据**：
  - 离线固件全量审计：**54 款实测硬件模型**（高通 32 款 + 联发科天玑 9300–9600 22 款），对应 `src/rust/device.rs` 中 **59 个内置标定 SKU Profile**（含 5 个同硬件区域/衍生 SKU：`CPH2653`、`CPH2655`、`CPH2745`、`CPH2747`、`RMX6699`）；
  - 全仓源码审计：`src/cvchg.c`、`src/rust/*.rs`、`产物/cvchg/{customize.sh,cvchg.conf,webroot/*}`、`src/build.sh`、`.github/workflows/build.yml`、`abi/*.symvers`。

---

## 1. 背景与重构目标

项目历经「早期 Shell 探索 → 一加 13（`PJZ110`）单机深度 Debug → Rust 零依赖 1:1 重构 → 59 款高通/天玑多机型与多 KMI 扩张 → COUI WebUI 与社区曲线热修」五个阶段后，核心矛盾已从“单个协议或单台机器调不通”演变为**结构性耦合**：

1. **单机隐式基线残留**：一加 13（`PJZ110`，高通 SM8750、2S、4560mV、双协议全节点、`OVER_HIGH=510`）的常量散布在 `Config::default`、`sanitize()`、`validate()`、`control.rs` 门控、`sys.rs` 兜底、`customize.sh` 与 `app.js` 中，与 `DeviceProfile` 割裂。
2. **物理量纲缺乏类型隔离**：电芯电流（`ibat_ma`）与 11V 总线电流（`UFCS_CURR`/`PPS_CURR` IBUS）均用裸 `i64` 表达，在 1S 2:1 电荷泵机型上持续暴露折算遗漏与阈值失真。
3. **内核/执行/控制/前端契约分裂**：平台能力门禁、协议禁用节点与控制节点、内核实际温区上限与用户态交还上限各自独立判断，导致“一处热修、多处漂移”的局部最优循环。

- **重构总原则**：
  - **保留已跨代验证的底层机制**（内核四钩子主干、11 符号最小 GKI 导入契约、零外部 crate 静态 Rust 单二进制、Netlink 零轮询）；
  - **借鉴原厂 `oplus_chg_v2` 四层解耦与 Votable 仲裁思想**：在用户态建立 `PlatformCaps`（运行时节点能力）+ `DevicePolicy`（多机型安全策略单一真源）+ 强类型物理量纲 + **多约束 Min-Vote 仲裁器** + 协议无关电池护栏 / 协议特化执行器解耦；
  - **渐进分阶段交付**：先建虚拟多机型测试矩阵与一加 13 曲线回归基线，再按 4 个独立可验证 Phase 推进，严禁大爆炸式重写。

---

## 2. 多机型硬件不变量与差异矩阵（架构宪法）

> **数据溯源说明**：本节所列 54 款硬件模型（高通 32 款 + 联发科 22 款）、59 个内置 SKU、5 世代 GKI KMI 与 154 个跨代统一 `*_VOTER` 数据，均源自各机型原厂固件三镜像（`boot.img` / `dtbo.img` / `vendor_dlkm.img`）离线全量解包审计及一加 13（`PJZ110`）实机协议/曲线基线测试。

### 2.1 跨机型不变铁律（禁止破坏的硬约束）

| 维度 | 已实证的硬件 / 内核铁律 | 对重构的硬约束 |
| :--- | :--- | :--- |
| **投票电流量纲** | 32/32 高通 + 22/22 天玑实测 DTBO 中，三方 UFCS/PPS 均走 **`11000 mV` VBUS**，`UFCS_CURR` / `PPS_CURR` 均按 **11V 总线 IBUS 口径（`scale = 1/1`）**，1S 与 2S 均不可对写盘电流盲目 `×2`。 | 投票写入值始终为 `BusMa`；1S 2:1 CP 仅在将电芯侧 `ibat_ma`（`CellMa`）与总线目标值比较时做拓扑换算。 |
| **不可依赖传感节点** | 一加 13 实测确认：`usb/current_now`（多为 0）、`battery/power_now`（恒 0）、`battery_log:wired_ibus_ma`（单位/读数异常）不可作控制真源；`power_supply/battery/voltage_max` 在 `oplus_chg_v2` 镜像单芯实时 `vbat_max`（~4.4–4.5V），不可用于推断 1S。 | 严禁用 `wired_ibus_ma` 替代拓扑折算；严禁用 `voltage_max` 判定 1S（仅接受 `oplus,batt_num` 或 `voltage_max_design >= 6000mV`）。 |
| **电压保护层次** | 全机型遵守严格单调序：`FAILSAFE_RECOVER_MV <= WARN_ZONE < STOP_ZONE < SETPOINT <= VOLT_MAX < HARD_RED < FAILSAFE`，且 `FV_TARGET >= SETPOINT`。 | 所有 Profile、自动推导、配置清洗与前端校验必须统一遵守该不变量，且以 `DevicePolicy` 为基准而非 4560mV 常量。 |
| **WARM 温区起点** | 54/54 款实测固件（32 高通 UFCS、31 高通 PPS、22 天玑）的 WARM 阈值均为 **`440`（44.0°C）**。 | `warm_hook` 四重连续字段指纹校验保持有效。 |
| **GKI 11 符号极简契约** | `cvchg.ko` 在 5 个 GKI KMI 世代（`6.1-11` / `6.6-8` / `6.12-5` / `6.12-6` / `6.18-5`）上仅导入 **11 个核心符号**（`module_layout`, `_printk`, `memset`, `memcpy`, `register_kprobe`, `unregister_kprobe`, `__stack_chk_fail`, `alt_cb_patch_nops`, `kstrtoint`, `param_ops_bool`, `param_ops_int`），高通与天玑同世代逐比特等价，`6.1` 与 `6.18` 依赖 `abi/*.symvers` 精确覆盖。 | **严禁向 `src/cvchg.c` 新增未在 5 世代验证过的第 12 个内核导出符号**（例如避免引入 `copy_from_kernel_nofault` 破坏 `6.1`/`6.18` CRC 覆盖契约），安全边界继续由严格指针/值域/状态校验与无锁外 printk 保障。 |
| **四钩子跨代有效性** | 离线扫描实证：高通 32/32 全部 4/4 PASS；天玑 22/22（52 组）`full`/`ladder`/`warm` 52/52 PASS、`pdo` 0/52（MTK 无高通 ADSP）；`warm_hook` 3 级扫描（`monitor_work` → `normal_range` → `init+reset`）覆盖 99/99 组（52 MTK + 47 QCOM）。 | 不推倒重写 kprobe 注入架构，仅做向后兼容的语义补齐与死代码清理。 |

### 2.2 跨机型差异矩阵（7 大可变维度，必须数据驱动）

| 差异维度 | 覆盖范围与精确分布（基于 59 SKU / 54 实测硬件） | 现有代码暴露的问题 |
| :--- | :--- | :--- |
| **1. 电芯串联拓扑** | **1S：32 SKU**（高通 13 + 天玑 19）；**2S：27 SKU**（高通 24 + 天玑 3）。<br>注：离线 DTBO（如 `PKJ110`/`PKU110`）可能包含多板 `dt_id` 条目，运行期 `/sys/firmware/devicetree/base` 已由 bootloader 选定当前单板值。 | 仅 `d96ea10` 局部补修了 `ibat_to_ibus_ma`；`TERM_CURR`、未知机型默认兜底（回退 2S）、`CELL_SERIES` 热重载与 WebUI 口径展示仍未闭环。 |
| **2. 单芯 FV 耐压梯度** | 跨越 **4470–4560 mV** 共 7 档标定 `setpoint`：<br>• `4470mV`（4 款：`PJD110`/`PHY110`/`RMX3888`/`PHZ110`）<br>• `4485mV`（2 款：`OPD2409`/`OPD2413`）<br>• `4500mV`（6 款：`OPD2401`/`OPD2404`/`RMX5060`/`PKB110`/`PKC110`/`PKC130`）<br>• `4520mV`（2 款：`PKH110`/`PKH120`）<br>• `4540mV`（6 款：`PJX110`/`RMX3800`/`OPD2506`/`OPD2601`/`PKT110`/`PLB110`）<br>• `4550mV`（18 款：含 `PKX110`/`PKG110`/`PLZ110`/`PLG110` 等）<br>• `4560mV`（21 款：含 `PJZ110`/`PLK110`/`PLC110`/`PMB110`/`PYB110` 等） | `Config::default()`、`sanitize()`、内置 `产物/cvchg/cvchg.conf`、未知机型回退均默认 4560mV；低 FV 机型一旦配置缺项或 `init-conf` 失败即存在过压风险。 |
| **3. PPS 无钩子末档 (`pps_no_ladder_clamp_mv`)** | 实测三方 PPS 末档横跨 **4470–4580 mV**，标定安全钳位分布：<br>• `< 4480mV`（**14 SKU**：`4450` 10 款、`4470` 4 款）<br>• `= 4480mV`（**30 SKU**）<br>• `> 4490mV`（**15 SKU**：`4500` 4 款、`4530` 7 款、`4550` 4 款）<br>其中 **`pps_setpoint < 4500mV` 共 12 SKU**，**`setpoint < 4500mV` 共 6 SKU**。 | `control.rs:1434` 硬编码 `eff.setpoint >= 4500` 才开 `ladder_hook`，导致 12 款低 FV 机型 PPS 下不开钩子却又跳过降压钳位；`config.rs:323,454` 硬编码 `4490/4480` 双向误伤。 |
| **4. 协议支持子集与功率上限** | • `PJX110`（Ace 3 Pro）DTBO 无三方 PPS 策略表；<br>• `pps_cap_max`：**9 SKU 为 `3000mA`**（`PKR110`/`PLC110`/`PJD110`/`PHY110`/`PJX110`/`OPD2401`/`OPD2404`/`PHZ110`/`PLF110`），其余 50 SKU 为 `5000mA`；<br>• DTBO UFCS 电流横跨 **`3000`–`10950 mA`**（33W–120W 级）。 | `check_platform_support` 允许 `UFCS_CURR \|\| PPS_CURR`，但 `service.rs` 死等 `UFCS_CURR`、`control.rs:check_nodes` 强制 9 节点全存在；`Timer Reset` 死卡 `5800mA` 门槛，≤65W 适配器永不触发；3A PPS 机型温控反饱和门槛（`600mA`）占比过高。 |
| **5. SoC 厂商与 `OVER_HIGH` 红线** | • 高通 37 SKU（有 ADSP `pdo_hook`）；天玑 22 SKU（无 `pdo_hook`）；<br>• 5 款天玑 9500（MT6993：`PLG110`/`PLG120`/`PLJ110`/`PMB110`/`PME110`）原厂 **`OVER_HIGH = 500`**（内核 `warm_hook` 自适应写 `495` = 49.5°C），其余 49 款实测模型为 `510/530`（写 `500` = 50.0°C）。 | 用户态 `ENGAGE_MAX_TEMP` / `FULL_HOOK_MAX_TEMP` 仍默认 `500`，在 `OVER_HIGH=500` 机型形成 **49.5–50.0°C 冲突带**，先触发内核 `SWITCH_TEMP_RANGE` 掉 5V；WebUI 写死 `"50.0°C"` / `"51°C"`。 |
| **6. GKI KMI 与 ELF ABI** | 5 世代：<br>• `6.1-android14-11-4k`：`tm=0x440`，`puc2=desc+0x38`<br>• `6.6-android15-8-4k`：`tm=0x600`，`puc2=desc+0x38`<br>• `6.12-android16-5-4k`：`tm=0x640`，`ext_modver`，`puc2=desc+0x40`<br>• `6.12-android16-6-4k`：`tm=0x640`，`ext_modver`，`puc2=desc+0x40`<br>• `6.18-android17-5-4k`：`tm=0x680`，`ext_modver`，`puc2=desc+0x48` | 本地 `src/build.sh:353` 打包旧 `bin/cvchg.ko` 时硬编码 `0x600`；CI 对 `6.1`/`6.18` 设 `continue-on-error: true` 且 `pack-universal` 不汇报缺失状态。 |
| **7. 运行期路径与可选节点** | `oplus_chg` sysfs 存在 `virtual` / `class` / `platform` 多路径；部分机型无 `PLC_FORCE_BUCK` 或无 `shell_back/emul_temp`；早启动期驱动节点尚未创建。 | `SysEnv::from_env()` 在 `main()` 早于驱动就绪时固定回退 `candidates[0]`；`get_device_model()` 失败回退并可能缓存 `"PJZ110"`；`OnceLock` 时区早启动易锁死 UTC。 |

### 2.3 原厂 `oplus_chg_v2` 四层电源管理体系与安全责任边界

对 5 个世代代表固件（`PJD110` 6.1 Qcom、`PJZ110` 6.6 Qcom、`PKT110` 6.6 MTK、`PLG110` 6.12 MTK、`PMX110` 6.18 MTK）的 `oplus_chg_v2.ko`（各 6,000+ 函数、154 个跨 5 世代统一 `*_VOTER`）与 `dtbo.img` 解剖确认，原厂已形成成熟的四层电源管理架构：
- **L1 硬件与虚拟 IC 层**：`virtual_buck` / `virtual_cp` / `virtual_gauge` / `virtual_pps` / `virtual_platufcs` 屏蔽芯片差异并执行微秒–毫秒级硬件 OVP / OCP / UVP / Watchdog 硬保护；
- **L2 MMS 主题总线层**：`oplus_chg_comm` / `oplus_mms_gauge` / `oplus_mms_wired` / `oplus_cpa` 将“公共电池安全策略（过压、双芯压差、老化降 FV、温度分区、总超时、截止电流 `iterm`）”与“具体快充协议”彻底解耦；
- **L3 Votable 仲裁层**：154+ 跨代统一 `*_VOTER` 通过 `Min`（`*_CURR`/`FV_MAX`/`*_NOT_ALLOW`）与 `Set_any`（`*_DISABLE`/`CHG_DISABLE`）聚合实现“多源投票、最严胜出”，互不覆写；
- **L4 协议与 DTBO 策略层**：`oplus_ufcs_charge` / `oplus_pps_charge` / `oplus_vooc` 仅执行握手与查表并向 L3 投票，机型参数全部外置到 DTBO。

#### 借力原厂 vs `cvchg` 自担边界表

| 保护项 | `cvchg` 接管期原厂是否仍生效 | 架构定位与重构要求 |
| :--- | :---: | :--- |
| **硬件 CP/Buck OVP/OCP/Watchdog、BTB/USB 过温、`CP_ERR`、`BAD_VOLT`、2S 压差** | **完全生效**（`full_hook` 严格白名单仅拦 `CHG_FULL*`，且 `*_CURR` 的 `force_active` 不覆盖 `*_DISABLE` / `CHG_DISABLE` 硬断） | **直接借力原厂，严禁破坏**；绝不扩大 `full_hook` 拦截面。 |
| **`FV_MAX` 硬件浮充钳位** | **被 `force_active=1` 覆写为 `FV_TARGET`**（同时压掉原厂 `AGING` 老化降压票） | **高危自担**：严格按机型 DTBO 标定 `FV` 与启动期原厂实读 `FV_MAX` 护栏约束。 |
| **快充末档退出与满充判定（`sw_full` / `hw_full` / `puc_strategy`）** | **被 `full_hook` + `ladder_hook` 主动延后** | **核心自担**：建立按机型标定的多级电压护栏、CV 尾段软棘轮与温和满充交还机制。 |
| **44.0°C WARM 退快充** | **被 `warm_hook` 抬升至 `49.5°C` / `50.0°C`** | **与原厂 `OVER_HIGH` 强联动**：用户态交还门槛必须 `<= min(500, warm_target)`，保留原厂 `OVER_HIGH`（500/510/530）作为最终物理熔断。 |
| **输入/电芯电流安全限流（`ADAPTER_IMAX` / `BTB_TEMP_OVER` / `SUB_BTB` / `USBTEMP` / `IBAT_OVER`）** | `*_CURR` 被 `force_active=1` 接管后会覆盖同 votable 的其他 `Min` 降流票 | **主动读回尊重原厂安全票**：除 `ADAPTER_IMAX_VOTER` 外，持续读取 `*_CURR/status` 中的原厂硬件/热安全类 voter 并作为用户态仲裁上限之一。 |

### 2.4 原厂体系对本次重构的直接启发与机制借鉴评估

#### A. 4 条直接架构启发（纳入本次重构核心设计）
1. **引入用户态「多约束 Min-Vote 仲裁器」替代嵌套 `if/else` 改写 `target_current`**：借鉴原厂 Votable `Min` 聚合，把功率上限（`CapVote`）、闭环温控（`ThermalVote`）、PPS 步进包络（`PpsEnvelopeVote`）、恒压 PID（`PidVoltageVote`）、过压急降（`OverVoltCutVote`）以及从 `*_CURR/status` 读回的原厂安全票（`KernelSafetyVote`）各自独立出票，最终写入电流 = `min(所有活跃票)`，逻辑正交、可追溯且天然防冲突。
2. **严格解耦「公共电池护栏 (`BatteryGuard`)」与「协议特化驱动 (`UfcsDriver` / `PpsDriver`)」**：借鉴原厂 `oplus_chg_comm` 与 `oplus_{ufcs,pps}_charge` 分层，将 1S/2S 拓扑换算、过压/高温/旁路/满充终止全部收敛至协议无关层；将 UFCS（50mA 量化 + Timer Reset + `pdo_hook`）与 PPS（±40mV 步进感知包络 + 慢刷保护）隔离为独立协议状态，彻底消除 `PROTO_SWITCH` 脏状态。
3. **动态读取原厂已算好的实时安全基线作为多机型护栏**：除静态 `BUILTIN_PROFILES` 外，在 `force_active=0` 初态或解析 `status` 非 `DEBUG_FORCE_CLIENT` 行时，实时读取原厂 `FV_MAX`（含老化/温区修正）、`*_CURR/status` 安全 voter 与内核 `warm_stat`（实读 `target_temp`/`over_high`），既减少静态猜数又为未知机型提供动态底线。
4. **机型表边界纪律**：仅保留已完整验证的 **54 款实测硬件模型 / 59 SKU**，不引入未经完整校验的衍生镜像；未知机型统一走 `DevicePolicy` 动态探测 + 保守安全护栏。

#### B. 原厂协议层关键机制的借鉴判断（双级满充/过压、棘轮退出、PPS `±40mV` + `±80mV` 死区）

| 原厂机制 | 原厂行为本质 | 对 `cvchg` 的参考价值判断 | 重构落地策略（采纳 / 改造 / 摒弃） |
| :--- | :--- | :--- | :--- |
| **1. 双级满充/过压退出 (`sw_full` + `hw_full` + `iterm`)** | `sw_full` 配合去抖（如 LCF 连续 7×500ms）柔和退出快充，`hw_full`（高 10–40mV）作硬顶快退；`oplus_comm` 另按温区 `iterm` 判定真正满充。 | **高参考价值**。`cvchg` 现已有 `VOLT_MAX` / `HARD_RED` / `FAILSAFE`（新鲜度 3 拍去抖 + `+25mV` 瞬锁）雏形，但缺“柔和满充交还”与 `hw_full` 锚定。 | **采纳并体系化**：<br>• 保留“软去抖 + 硬瞬锁”两级过压保护，使 `HARD_RED` / `FAILSAFE` 间距与机型 `fv_default` 严格相对化；<br>• 补齐“双条件温和满充交还”：常规 `ui_soc >= TERM_SOC && ibat_ibus <= term_curr`（连续 `term_count` 拍）+ 兜底防挂死收尾（`cv_only && ui_soc >= 98 && vbat >= setpoint - 15 && ibat_ibus <= 350` 持续 30s 温和释放交还原厂 Buck 涓流收尾）。 |
| **2. 棘轮退出 (`puc_strategy` 只降不升 + 末档 `curve exit` 踢 5V)** | `cur_level` 严格只增不减（电流只降不升），即使负载/波动致 `vbat` 回落也不升流；末档越界直接 `curve exit` 踢回 5V。 | **分场景评估：尾段极有价值，前中段与踢 5V 不可照搬**。前中段只降不升会因一次瞬态抖动锁死全程功率（违背恒压快充与 `TIMER_RESET` 初衷）；但高 SOC 恒压尾段若无棘轮会导致 4.55–4.56V 锯齿拉扯与 ADSP 频繁刷写。 | **局部改造采纳**：<br>• **高 SOC / CV 尾段**：坚持严格单向棘轮（`cv_only` 只降不升），杜绝尾段锯齿震荡；<br>• **低/中 SOC 过压事件 (`EMERG`/`HARD_RED`)**：改为“带滞回恢复的软棘轮”——压低当前目标并建立临时升流封顶，待电压回落且新鲜帧稳定后再平缓释放；<br>• **明确摒弃 `curve exit` 踢 5V**：保持高压直充平滑衰减至 `TERM_CURR` 再交还原厂。 |
| **3. 三方 PPS `±40mV` 步进 + `±80mV` 死区 (`oplus_third_pps_target_voltage_check`)** | 内核每 500ms 在 `now_curr == target_curr` 门控下按 `Vtarget = batt_num × Vbat × cp_mode + 0.35 × Itarget` 以 `±40mV` 步进调 VBUS，死区 `±80mV`（电流死区 `±200mA`）。 | **极高参考价值，但须区分层级**：用户态无直写 `VBUS` 权，**不是照搬 `±40mV` 到用户态，而是将其作为被控对象物理模型 + 借鉴死区防抖思想**。同时公式证明 1S（`1×2=2`）与 2S（`2×1=2`）的 `dVbus/dVbat` 同为 2，`±40mV` VBUS 步进等效单芯约 `±20mV`。 | **两层落地**：<br>• **PPS 写入节拍适配被控对象**：保持 `pps_hold` 稳态窗口，避免每拍微改 `PPS_CURR` 打断内核 `now_curr == target_curr` 门控与 `-100mV` 快降通道；高压尾段维持比 UFCS 更宽的提前减速裕量；<br>• **恒压区引入轻量电压死区**：在 `[eff.setpoint - 5mV, eff.setpoint]` 内抑制无意义升流微抖，结合 UFCS 50mA 量化与 PPS 保持窗大幅减少稳态刷写次数。 |

---

## 3. 现存全局历史遗留与局部最优缺陷台账

> 以下每条均已在 `feat/multi-device-refactor` (`d96ea10`) 源码中逐行核实。

### P0（多机型安全边界 / 核心链路阻断）

1. **`ladder_hook` 启用门禁硬编码 `>= 4500mV` 且与 `config.rs` 校验撕裂**
   - 位置：`src/rust/control.rs:1432-1436, 2222-2230`、`src/rust/config.rs:323-325, 454-456`
   - 表现：12 款 `pps_setpoint < 4500mV` 的机型在 `control.rs:2222` 被判定 `ladder_available = true`（不降压钳位），但 `sync_kernel_hooks` 因 `eff.setpoint >= 4500` 拒绝开启 `ladder_hook`；同时 `config.rs` 写死 `4490/4480`，对 `pps_clamp > 4490`（15 SKU）误拦截、对 `pps_clamp < 4480`（14 SKU）误放行。
2. **OP13（4560mV / 2S / `PJZ110`）隐式基线渗透配置默认、清洗与安装升级**
   - 位置：`src/rust/config.rs:70-125, 243-371, 812-885`、`src/rust/sys.rs:1284`、`src/rust/device.rs:561`、`产物/cvchg/customize.sh:14-18, 47-50`、`产物/cvchg/cvchg.conf`
   - 表现：`sanitize()` 越界统一回落 4560mV；`get_device_model()` 失败兜底 `"PJZ110"`；未知拓扑回退 2S；`customize.sh` 静默忽略 `init-conf` 失败且覆盖升级保留旧配置时不校验新机型 FV 上限。
3. **早启动探测过早锁定 `SysEnv` 路径、设备信息与进程时区**
   - 位置：`src/rust/main.rs:46`、`src/rust/service.rs:393-466`、`src/rust/sys.rs:122-183, 519-549`
   - 表现：`env_path_candidates` 在驱动就绪前按 `Path::exists()` 永久落入 `candidates[0]`；`boot_completed` 前调用 `resolve_device()` 与 `local_tz_offset_secs()`（`OnceLock`）。
4. **平台能力契约在 `device.rs`、`service.rs`、`control.rs` 三处互相矛盾**
   - 位置：`src/rust/device.rs:608-612`、`src/rust/service.rs:434, 452, 461`、`src/rust/control.rs:1203-1218`
   - 表现：`check_platform_support` 允许单协议（`UFCS_CURR || PPS_CURR`），但 `service.rs` 只等 `UFCS_CURR`，`control.rs:check_nodes` 要求全部 9 个 `VOT_NODES` 齐全，缺任意节点即每 60s 崩退重启循环。

### P1（跨机型控制退化 / 内核钩子边界 / 状态机缺陷）

5. **MT6993 `OVER_HIGH=500` 49.5–50.0°C 冲突带与 `cvchg.c` `warm_hook` 遗留问题**
   - 位置：`src/cvchg.c:1597, 1615, 1640-1641, 1706-1707, 1803-1804, 1824-1854`、`src/rust/config.rs:83, 100`
   - 表现：内核自动写 `495` 但用户态仍以 `500` 交还；`warm_stat` 不导出 `target_temp`/`over_high`；`warm_handle:1706` 早返回导致 `1640-1641` 自愈分支死代码；`orig_nh` 字段从未读取；`warm_hook_set:1803` 重应用日志硬编码打印 `500`。
6. **`cvchg.c` `ladder_vbat` 单向只升不降与 `vote` 裸回退风险**
   - 位置：`src/cvchg.c:820, 831, 2413`、`src/rust/control.rs:1438-1445`
   - 表现：热调低 `SETPOINT` 或由 UFCS 切 PPS 时，内核因 `want > cur_vbat` 拒绝回降末档；`vote` 符号注册在模块限定失败后无保护回退全局 `"vote"`。
7. **1S / 2S 量纲与功率尺度在控制链仍有 5 处结构性失配**
   - 位置：`src/rust/control.rs:154-160, 287, 298, 466, 1815, 2937-2942, 3058`、`src/rust/webui.rs:249`
   - 表现：`control.rs:466` 用当前拍 `v_high_ok` 折算跨两拍的 `gauge.di_ma`；`TERM_CURR=1100` 对 1S/2S 物理功率差 2 倍；`Timer Reset` 硬编码 `>= 5800mA` 对 ≤65W 适配器失效；`set_initial_target` 写死 `vbat >= 4300`；`webui.rs:249` 调用 `cap_for_proto` 而非 `cap_for_proto_scaled` 且首页不区分电芯/总线电流口径。
8. **`clear_all_forces` + `apply_protocol_switches` 制造 `1 → 0 → 1` 协议禁用回调毛刺**
   - 位置：`src/rust/sys.rs:20-30, 928-959`、`src/rust/service.rs:294-298`、`src/rust/control.rs:1586, 1631-1636`
   - 表现：`VOT_NODES` 混含控制节点与 `*_DISABLE` 协议禁用节点，每次释放/重协商先全清再重写，在 `PROTO_LOST`/`BUS_DROP` 瞬间短暂开放被禁协议。
9. **状态机转换边角遗留：`PROTO_SWITCH`、`TIMER_RESET`、`CELL_SERIES` 热重载、`restart_service`**
   - 位置：`src/rust/control.rs:1186-1201, 1836-1968, 2694-2730`、`src/rust/webui.rs:828-865`
   - 表现：`CELL_SERIES` 修改不热重载；`PROTO_SWITCH` 直切时旧 `target_current` / PID 积分直接沿用；`TIMER_RESET` 后未清 `pid.integral` 且 `target_current` 保持脉冲前高值；插电期 `restart_service` 会重置 `*_boot` 导致 `PROTO_REPLUG_MASK` 丢失。
10. **`service.rs` 阻塞 `child.wait()` 等待 `cvchg wait` 不响应 `SIGTERM`**
    - 位置：`src/rust/service.rs:688-715`
    - 表现：收到 `SIGTERM` 仅置 `SVC_STOP=true`，但不会主动终止等待中的子进程 `cvchg wait`。

### P2（前后端一致性 / 局部性能 / 工程治理）

11. **WebUI 前后端口径漂移与硬编码残留**
    - 位置：`产物/cvchg/webroot/app.js:61, 91-141, 760, 935, 1090, 1158-1159`、`产物/cvchg/webroot/index.html:457`、`src/rust/webui.rs:967`
    - 表现：`LADDER_HOOK_ENABLE` / `FULL_HOOK_ENABLE` 默认值前后端三处打架；前端写死 `4490mV` / `50.0°C` / `51°C` 与 OP13 默认值；缺少 `CELL_SERIES` UI 入口；历史 CSV 无拓扑元信息，切拓扑后历史功率失真。
12. **后端局部性能与冗余逻辑**
    - 位置：`src/rust/webui.rs:707-711, 766-770, 1328-1350`、`src/rust/device.rs:91-92, 212`
    - 表现：`set_conf` / `reset_conf` 仍全量扫 `cvchg.log` 判高温而非读 `.state`；`csv_prune_empty` 未复用 `.csv_rows.cache`；`current_scale_num/den` 全员 `1/1` 但调用不统一；`lookup_profile` 前缀匹配无边界防护。
13. **构建门禁与文档版本分散**
    - 位置：`Cargo.toml`、`src/rust/sys.rs:16`、`产物/cvchg/module.prop`、`src/build.sh:353`、`.github/workflows/build.yml:61, 293`
    - 表现：版本三处手改；`build.sh` 旧单机 `.ko` 门禁写死 `0x600`；CI 对实验 KMI 失败静默放行无汇总告警；多处源码注释仍写 `OnePlus 13 (PJZ110)` 与已删除的 `cvchg.sh`。

---

## 4. 子域能力盘点与重构决策表

| 子域 | 现有实现模块 | 决策 | 核心变更边界 |
| :--- | :--- | :---: | :--- |
| **内核 4 钩子** | `src/cvchg.c` | **保留主干 + 精准补全** | 恪守 11 符号零新增；`ladder_vbat` 双向热调；`warm_stat` 追加导出 `u_tgt u_hi p_tgt p_hi`；清理死分支与 `orig_nh`；收紧 `vote` 回退日志。 |
| **设备探测与平台能力** | `src/rust/device.rs`, `src/rust/sys.rs` | **彻底重构** | 拆分 `PlatformCaps` + `DevicePolicy`；`service` 启动等待循环内按轮调用 `SysEnv::reprobe_candidates()`；取消 `"PJZ110"` 兜底与早启动时区锁死；精确化型号匹配。 |
| **配置与策略基线** | `src/rust/config.rs`, `产物/cvchg/customize.sh` | **彻底重构** | 单一真源：`Config::default_for(&DevicePolicy)` / `validate_for` / `sanitize_for`；统一模板生成；安装/升级配置安全护栏。 |
| **硬件执行层 (HAL)** | `src/rust/sys.rs` (votable/hook/shell_back) | **彻底重构** | 拆分 `CONTROL_VOT_NODES` 与 `PROTO_DISABLE_NODES`；根除 `1→0→1` 毛刺；缺失可选节点按 `PlatformCaps` 优雅跳过。 |
| **控制引擎** | `src/rust/control.rs`, `src/rust/power.rs` | **核心解耦** | 引入强类型量纲 `CellMa`/`BusMa`/`CellMv`/`Temp01C`；拆解为 `BatteryGuard`（协议无关护栏）+ `UfcsDriver`/`PpsDriver` + **多约束 Min-Vote 仲裁器**；接入 `*_CURR/status` 原厂安全 voter；引入恒压死区、软棘轮与双条件温和满充交还；所有门控/比例按 `DevicePolicy` 与 `cap` 相对化；补齐 `PROTO_SWITCH`/`TIMER_RESET`/`CELL_SERIES` 热重载。 |
| **守护生命周期与 WebUI 契约** | `src/rust/service.rs`, `src/rust/webui.rs`, `产物/cvchg/webroot/*` | **契约重构** | `service` 响应 `SIGTERM` 中断 `wait`；`webui status` 下发 `POLICY_*`/`CAPS_*`；前端去硬编码、补 1S 双口径标注与 `CELL_SERIES`；优化 `set_conf`/`csv_prune_empty`。 |

---

## 5. 目标架构详细设计规格

### 5.1 强类型物理量纲（编译期防 1S/2S 混用）

新增 `src/rust/units.rs`（零运行时开销 `#[repr(transparent)]` Newtype）：

```rust
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct CellMv(pub i64);      // 单芯电压 (mV)

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct CellMa(pub i64);      // 电芯侧电流 (mA, battery_log.ibat_ma 幅值)

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct BusMa(pub i64);       // 11V 总线电流 (mA, UFCS_CURR/PPS_CURR/CAP/CEILING)

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Temp01C(pub i64);     // 0.1°C (450 = 45.0°C)

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CellSeries { S1 = 1, S2 = 2 }

impl CellSeries {
    /// 将单拍电芯电流换算至 11V 总线电流口径（仅在单拍采样转换，不跨状态折算差分）
    pub fn cell_to_bus(self, cell: CellMa, high_v_cp: bool) -> BusMa {
        match (self, high_v_cp) {
            (CellSeries::S1, true) => BusMa(cell.0 / 2),
            _ => BusMa(cell.0),
        }
    }

    /// 计算整包功率 (mW)
    pub fn pack_mw(self, vbat: CellMv, cell: CellMa) -> i64 {
        (self as i64) * vbat.0 * cell.0 / 1000
    }
}
```

**关键修复**：`GaugeTracker` 同时记录 `last_ibus: BusMa`（在每拍采样时用当拍 `v_high_ok` 算出 `ibat_ibus`），并直接计算 `di_ibus: i64 = cur_ibus.0 - last_ibus.0`，彻底消除 `control.rs:466` 用当前拍 `v_high_ok` 去折算跨 5V/11V 切档 `di_ma` 的失真问题。

### 5.2 平台能力集 `PlatformCaps` 与设备策略 `DevicePolicy`

1. **`PlatformCaps`（运行时动态探测，单一能力真源）**：
   ```rust
   pub struct PlatformCaps {
       pub has_ufcs_curr: bool,
       pub has_pps_curr: bool,
       pub has_ufcs_disable: bool,
       pub has_vooc_disable: bool,
       pub has_pps_disable: bool,
       pub has_fv_max: bool,
       pub has_cool_down: bool,
       pub has_gauge_update: bool,
       pub has_chg_disable: bool,
       pub has_plc_force_buck: bool,
       pub has_shell_back_tz: bool,
   }
   ```
   - `is_supported()`: `(has_ufcs_curr || has_pps_curr) && has_fv_max && has_cool_down && has_chg_disable`。
     - **依据说明**：`CHG_DISABLE` 是 `FAILSAFE` 过压硬锁存的唯一手段，现行 `control.rs:check_nodes` 早已隐式强要求其存在；经 5 世代代表 `oplus_chg_v2.ko`（6.1/6.6/6.12/6.18 高通+天玑，核心 `oplus_chg_comm` 注册）核验 100% 存在，前置至 `PlatformCaps::is_supported()` 属合理 fail-closed。
   - `service.rs` 启动等待条件统一为“每轮先执行 `env.reprobe_candidates()`，再检查 `PlatformCaps::probe(&env).is_supported() && env.usb_online_file.is_file()`”（不再死等 `UFCS_CURR`）。
   - `control.rs` 不再对缺失的可选协议节点（如仅 PPS 机型缺 `UFCS_CURR` / `UFCS_DISABLE`）报错退出，而是只允许接管对应 `*_CURR` 存在的协议。
   - **缺失 `*_DISABLE` 节点时的降级契约**：当某协议缺失 `UFCS_DISABLE` / `PPS_DISABLE` / `VOOC_DISABLE` 时，语义收敛为**“仅可随系统启用，不可通过模块禁用”**——`sync_protocol_disables()` 跳过缺失节点且不报失败；`webui status` 下发 `CAPS_UFCS_DISABLE` / `CAPS_PPS_DISABLE` / `CAPS_VOOC_DISABLE` 供前端置灰对应禁用切换；`TIMER_RESET` 遇 `has_vooc_disable == false` 时跳过临时禁 VOOC 并记告警日志（不中止复位流程）。

2. **`DevicePolicy`（替代散落的 OP13 常量）**：
   - 解析顺序：`BUILTIN_PROFILES`（严格匹配或受控变体匹配，不做宽松无边界前缀匹配） → DT `oplus,batt_num` → `power_supply/battery/voltage_max_design` → 保守安全策略（**未知机型 `model = "UNKNOWN"` 不写脏缓存；未知 FV 保守取 `4450mV` 或取 `factory_fv_mv.clamp(4350, 4560)`，永不盲推 4560mV**）。
   - `DeviceProfile` 新增/明确字段：
     - `over_high_temp_01c: i64`（MT6993 5 款明确标注 `500`，其余 `510`；运行期若 `warm_stat` 已捕获则以内核实读 `over_high`/`target_temp` 为最高权威）；
     - `default_engage_max_temp_01c()`: `min(500, warm_target_temp)` → 在 `OVER_HIGH=500` 机型上自动为 **`495`（49.5°C）**，消除 49.5–50.0°C 冲突带；
     - `pps_no_ladder_clamp_mv`: 直接驱动 `validate_for` / `sanitize_for` / `compute_eff_thresholds_full` / WebUI 提示（彻底移除 `4490`/`4480` 硬编码）；
     - `ufcs_no_ladder_clamp_mv`: 新增（对应各机型三方 UFCS 原厂末档，默认取 `pps_no_ladder_clamp_mv` 或 DTBO 实测末档），统一驱动 `ladder_hook` 启用判断。
   - **清理冗余**：删除全员 `1/1` 的 `current_scale_num`/`current_scale_den`（已由 54 款实测证伪不需要），减少概念噪音。

### 5.3 配置系统单一真源 (`src/rust/config.rs`)

- `Config::default_for(policy: &DevicePolicy) -> Self`：
  - 所有电压默认与保护梯度均由 `policy` 派生（如 `PJD110` 自动得到 `4470/4460/4475/4480/4490`；`PLG110` 自动得到 `engage_max_temp=495, full_hook_max_temp=495`）；
  - `term_curr` 按拓扑区分默认值或明确按总线等价定义（详见 5.6 节）。
- `Config::validate_for(&self, policy: &DevicePolicy)` / `Config::sanitize_for(&mut self, policy: &DevicePolicy)`：
  - 取消 `ladder_hook_enable != 1 && pps_setpoint > 4490` 硬编码，明确区分**校验容差**与**安全清洗钳位**：
    - 59 款内置 Profile 的 `pps_no_ladder_clamp_mv` 均已距 DTBO 三方末档预留 `≥20mV` 裕量（如 OP13 末档 4500 → clamp 4480，OP12 末档 4470 → clamp 4450）；
    - `validate_for()` 校验上限为 `min(policy.pps_setpoint_mv, policy.pps_no_ladder_clamp_mv + 10)`（`+10mV` 仅为允许用户手工微调的**校验容差**，距原厂末档仍保有 `≥10mV` 裕量，并非安全边界）；
    - `sanitize_for()` 自动清洗与运行时无钩子强制钳位**严格回落至精确值 `policy.pps_no_ladder_clamp_mv`**，不加 `+10mV`。
  - 当读取存量/手改配置发现 `setpoint > policy.fv_default_mv + 20` 时（例如误迁入 OP13 配置到 4470mV 机型），日志明确打印 `CONF_ABOVE_DEVICE_FV` 警告；`customize.sh` 保留旧配置时调用 `cvchg check-conf`（新只读/校验子命令）输出安全提示，若 `init-conf` 失败则明确报错并写入最小保守配置，绝不静默保留 OP13 4560mV 默认模板。
- 单一配置模板渲染：统一 `render_default_conf_for_device()`，所有机型输出带完整分段注释与显式钩子开关的规范配置（不再分裂为 OP13 带注释版 vs 其他机型裸 KV 版）。

### 5.4 HAL 执行器节点分组（根除 Votable 回调毛刺）

在 `src/rust/sys.rs` 将原 `VOT_NODES` 拆为三组职责正交的集合：

| 分组 | 包含节点 | 清理时机 |
| :--- | :--- | :--- |
| `CONTROL_VOT_NODES` | `UFCS_CURR`, `PPS_CURR`, `COOL_DOWN`, `FV_MAX`, `GAUGE_UPDATE`, `CHG_DISABLE` | 常规释放（`PROTO_LOST`/`BUS_DROP`/`PLC_BYPASS`/`DONE_FULL`/启动前清理），支持 `keep_chg_disable` |
| `PROTO_DISABLE_NODES` | `UFCS_DISABLE`, `VOOC_DISABLE`, `PPS_DISABLE` | **仅在**高温交还原厂、`stop_and_clear`、`clear_forces`、`post-fs-data`、`uninstall` 时全清为 `0/0`；其余场景只做幂等 `sync_protocol_disables()` |
| `STOCK_HANDOVER_NODES` | `VOOC_CURR`, `WIRED_FCC`, `WIRED_ICL` | 仅防御性清零 |

收益：在 `PROTO_LOST`、`BUS_DROP`、`PLC_BYPASS`、启动前清理等高频场景中，`UFCS_DISABLE`/`VOOC_DISABLE`/`PPS_DISABLE` **不再经历 `1 → 0 → 1` 翻转**，彻底杜绝短暂放开被禁协议与内核回调风暴。

### 5.5 内核模块 `src/cvchg.c` 精准演进（恪守 11 符号零新增）

1. **`ladder_vbat` 双向热更新**：
   - 在 `puc_pre()` 中查 `puc_saved[]`：若当前末档地址 `a` 尚未保存，按原条件 `want > cur_vbat` 保存并抬升；若已保存记录 `entry`（持有原始 `orig`），只要 `want >= entry.orig && want <= 4600 && want != cur_vbat`，即可在持锁下更新 `*(u32*)a = want` 并更新 `entry.patched = want`。
   - 这样热调低 `SETPOINT` 或同会话由 UFCS 切 PPS 时，`ladder_vbat` 真正实时回降生效。
2. **`warm_stat` 向后兼容扩展**：
   - 现有 11 列保持原序不动：`u_ok u_cap u_act u_orig p_ok p_cap p_act p_orig calls patched skipped`；
   - 尾部追加 4 列：`u_tgt u_hi p_tgt p_hi`（未捕获时为 `0`），老脚本按前 11 列解析零破坏，新 Rust 主控与 WebUI 可精确读取实际目标温（`495` vs `500`）与原厂过温红线（`500`/`510`/`530`）。
3. **`warm_hook` 清理与一致性**：
   - 修正 `warm_handle()`：移除热路径与 `warm_apply_slot_locked()` 之间的死代码冲突（保留低开销 `READ_ONCE(def_addr) == s->target_temp` 快速判断或明确移除不可达分支）；
   - 删除未使用的 `warm_slot.orig_nh`；
   - `warm_hook_set()` 重应用日志改为打印各槽实际 `s->target_temp` 而非宏 `WARM_TARGET_TEMP`。
4. **`vote_kp` 安全收紧**：
   - 在 `cv_register_kprobe_mod()` 中对 `vote` 增加回退告警（`pr_warn` 明确标记回退无前缀符号），或仅当确认内核不支持 `mod:sym` 语法（如其他 `oplus_chg_v2:` 探针也全部回退）时才允许无前缀注册，避免在异常内核上挂到无关驱动的 `vote()`。

### 5.6 控制引擎解耦与跨机型策略重构

1. **模块拆分（对标原厂 `comm` + 协议分离 + Votable 仲裁）**：
   - `src/rust/units.rs`：强类型物理量纲（`CellMv`/`CellMa`/`BusMa`/`Temp01C`/`CellSeries`）；
   - `src/rust/control/mod.rs`：外层 `Controller` 编排与状态持久化；
   - `src/rust/control/arbiter.rs`：**用户态两阶段多约束 Min-Vote 仲裁器**（详见下方交互契约）；
   - `src/rust/control/thresholds.rs`：`EffThresholds`、钩子启用门控、唯一高温边界入口 `effective_temp_bounds()` 与原厂实时安全基线读取（`*_CURR/status` 安全 voter 解析、非 force 原厂 `FV_MAX` 参考）；
   - `src/rust/control/thermal.rs`：`ThermalState` 速度型 PI 温控；
   - `src/rust/control/pid.rs`：`GaugeTracker`（含单拍 `last_ibus: BusMa`）、`PidState`（含恒压稳态死区与软棘轮）、`compute_pps_envelope`（感知内核 `±40mV/500ms` 步进与 `now_curr == target_curr` 门控）。
2. **两阶段 Min-Vote 仲裁器交互契约（与步进 / 滞回正交解耦）**：
   - **Stage A（有状态候选目标生成器）**：独占维护 PID 积分、粗调/细调步进、`pps_hold` 保持窗与过压软棘轮封顶，按固定优先级产出本拍候选电流 `CandidateMa`：**`OverVoltCut` (`HARD_RED`/`EMERG`) > `PpsHold`（维持上次写入值不抖动）> `PidStep`（`±1%` 或粗调步进）**；
   - **Stage B（无状态上限投票仲裁器）**：仅在 `CandidateMa` 上施加硬/软上限 `min(CandidateMa, CapVote, ThermalVote, PpsEnvVote, KernelSafetyVote)`（当处于 `PpsHold` 时仅施加 `CapVote`/`ThermalVote`/`KernelSafetyVote` 而不被 `PpsEnv` 滞回带宽反向拉扯）；
   - **平票与可观测性**：平票按严格固定优先级归因 **`KernelSafety > Cap > Thermal > PpsEnv > OverVoltCut > Candidate`**，每次写入或胜出源变化时记录 `win_voter` 供日志与排障追踪；
   - **切正前差分回放门禁**：在 Phase 3 正式切正前，构建离线差分回放测试，将旧版 `control.rs` 决策流与新版两阶段仲裁器并行输入一加 13 实录曲线（100W UFCS / 55W PPS / 33W UFCS），断言正常路径目标电流 0 非预期偏差。
3. **修复 `ladder_hook` 启用门禁**：
   - 移除 `self.eff.setpoint >= 4500` 硬编码；
   - 改为 `need_ladder = self.eff.setpoint > no_ladder_clamp`（PPS 取 `dev.pps_no_ladder_clamp_mv`，UFCS 取 `dev.ufcs_no_ladder_clamp_mv`，默认 `min(4500, fv_default_mv)`）；
   - `compute_eff_thresholds_full` 与 `sync_kernel_hooks` 共享同一个 `ladder_available` 判断函数，杜绝逻辑分裂。
4. **全量统一高温边界入口（彻底消除 MT6993 冲突带）**：
   - 新增唯一计算入口 `effective_temp_bounds(cfg: &Config, policy: &DevicePolicy, warm_stat: Option<&WarmStat>) -> TempBounds { engage_max, engage_resume, full_hook_max }`：
     - 有效高温上限 = `min(cfg.engage_max_temp, warm_target_or_policy)`（若 `warm_stat` 已捕获则以内核实读 `target_temp` 为最高权威，否则取 `policy.default_engage_max_temp_01c()`，在 MT6993 上自动为 `495`）；
     - 有效 `full_hook_max = cfg.full_hook_max_temp.min(engage_max)`；
     - 有效恢复温度 = `cfg.engage_resume_temp.min(engage_max - 10)`，确保滞回窗口始终 `engage_resume < engage_max`。
   - **全量替换所有直接读点（禁止任何模块直读裸 `cfg.engage_max_temp`）**：
     - `control.rs`：`1388`、`1397`、`1398`、`2051`、`2059`、`2519`、`2568`、`2925`；
     - `service.rs`：`263`、`265`、`617`；
     - `webui.rs`：`152`、`155`、`158`、`163`。
5. **`KernelSafetyVote` 精确解析契约与灰度策略**：
   - **内核真实格式（实证自 `oplus_chg_v2.ko`）**：
     - 投票行：`"<VOTABLE>: <CLIENT>:\t\t\ten=<0|1> v=<int>"`（兼容旧测试桩 `en=1, v=9100` 带逗号格式）；
     - 汇总行：`"<VOTABLE>: effective=<CLIENT> type=<TYPE> v=<int>"`（跳过，不参与投票解析）。
   - **过滤与单位契约**：
     - 严格跳过 `DEBUG_FORCE_CLIENT`（我们自身强控票）及所有 `effective=` 行；
     - **明确剥离 `ADAPTER_IMAX_VOTER`**：保留在 `power.rs` 独立处理（维持 >100W 适配器忽略 9100mA 陈旧 DT 票的护栏，同时为 `read_adapter_imax()` 补齐 `en=1` 校验），严禁混入通用 `KernelSafetyVote`；
     - 白名单仅匹配原厂硬件/接口热安全票：`BTB_TEMP_OVER_VOTER`、`SUB_BTB`（前缀/包含）、`USBTEMP_VOTER`、`VERITY_VOTER`、`CABLE_MAX_VOTER`（刻意排除原厂温控/阶梯限流票 `COOL_DOWN`/`SKIN`/`STEP`/`STRATEGY`）；
     - 单位与边界语义：所有 `*_CURR/status` 的 `v` 单位均为 `mA`（11V IBUS 口径）；`en=0` 视为未投票（忽略）；`en=1 && v > 0` 参与最小上限聚合；`en=1 && v == 0` 视为原厂硬安全停充要求（触发立即限流至 0 / 交还原厂，绝不当作“无效值”忽略）；节点缺失或格式畸形时 fail-open（按无票处理并记一次告警日志，由内核 `*_DISABLE` / `CHG_DISABLE` 硬断兜底，避免解析异常误冻结正常快充）。
   - **灰度落地**：Phase 3 初期先以 **shadow 模式**上线（仅解析并打 `KERNEL_SAFETY_SHADOW` 日志，不接入仲裁器），经真机与多机型反馈确认零误报后再切换接入 Stage B 仲裁器。
6. **恒压尾段稳态死区、软棘轮与双条件温和满充交还**：
   - **恒压死区**：在 `[eff.setpoint - 5mV, eff.setpoint]` 且未触发降流时抑制无意义的 `+1%` 微抖升流，配合 UFCS 50mA 量化去重与 PPS `pps_hold` 稳态保持，减少稳态通信刷写；
   - **分级棘轮**：高 SOC/CV 尾段保持 `cv_only` 单向只降不升；低/中 SOC 触发 `EMERG` / `HARD_RED` 时设置临时升流软封顶，待电压安全回落且新鲜帧稳定后平缓解除（不永久锁死全程，也不 `curve exit` 踢回 5V）；
   - **双条件温和满充交还**：
     1. 主截止：`ui_soc >= cfg.term_soc` 且非放电态且电流达截止阈值（连续 `term_count` 拍）；
     2. 兜底防挂死收尾（借鉴原厂 `sw_full + iterm`）：`cv_only == true && ui_soc >= 98 && !discharging && vbat_mv >= eff.setpoint - 15 && ibat_ibus <= 350` 持续 30 秒以上时温和释放回原厂 Buck 完成最后 1–2% 涓流截止。
7. **控制门槛相对化（已拍板参数表）**：
   - 下列相对标尺替换原 OP13 100W/55W 绝对常数，已结合多功率样本（33W / 44W / 55W / 80W / 100W / 120W / 150W）与真我 GT7 Pro 120W 实机日志拍板定型：

   | 参数项 | 现行绝对常数 | 拍板相对表达式 | 状态 / 标定说明 |
   | :--- | :--- | :--- | :--- |
   | **Timer Reset 激活门槛** | `target >= 5800 && ceiling >= 5800 && peak >= target - 800` | 删除 `peak >= target - 800`；新增抗毛刺持续峰值 `sustained_ibus = prev_ibus.min(cur_ibus)` 更新 `adapter_peak_ibus`；准入 `tr_floor = (cap * 55 / 100).clamp(4500, 5800)`，要求 `target >= tr_floor && ceiling >= tr_floor && adapter_peak_ibus >= tr_floor` | **已拍板落地**（修复 GT7 Pro 120W `cap=10909 / peak≈9100` 永久死锁；自然覆盖 80W/100W/120W/150W，屏蔽 33W/44W 误触） |
   | **Timer Reset 跌落差值** | `target - ibat >= 1200`, `peak - ibat >= 1000` | `adapter_peak_ibus - ibat_ibus >= (adapter_peak_ibus * 12 / 100).clamp(900, 1200)` 且 `target - ibat_ibus >= 1000` 且 `ibat_ibus >= 2000` 连续 3 拍 | **已拍板落地** |
   | **温控反饱和门限** | `ibat_ibus < ith_cur - 600` | `ibat_ibus < ith_cur - (cap * 12 / 100).clamp(300, 600)` | **已拍板落地**（100W/55W 维持 600mA；3A PPS / 33W 缩至 360mA） |
   | **PPS 高压初值门限** | `vbat_mv >= 4300` | `vbat_mv >= eff.setpoint - 250` | **已拍板落地**（OP13 `4550-250=4300` 零偏差；OP12 `4460-250=4210`） |
   | **`v_high_ok` 边界一致性** | `v_high_ok` 用 `>`，`set_initial_target` 用 `>=` | 统一收口调用 `v_high_ok()`（`>`） | **已拍板落地** |
   | **满充截止电流 `TERM_CURR`** | 电芯侧 `ibat_ma <= 1100` | **方案 A**：统一 11V 总线等效电流 `ibat_ibus <= cfg.term_curr` | **已拍板落地**（1S/2S 同 ~10W / ~0.28–0.37C 优雅交还原厂 5V Buck 收尾，避免 1S CP 欠流退出） |

8. **状态机转换完整清理**：
   - `PROTO_SWITCH`（8 ↔ 15 直切）：清旧 `*_CURR`，重置协议态（`pid.integral = 0`、`pid.last_error = 0`、`pid.seen_warn_vbat = false`、`pid.ir_drop_hold = false`、`gauge.slow_mode = false`、清除旧协议软封顶），按新协议重新执行 `set_initial_target`；
   - `TIMER_RESET` 完成时：除已有的 `gauge.resync_baseline` 与 `pid.reset_after_timer_reset` 外，同步清 `pid.integral = 0`、按脉冲恢复后的实测 `ibat_ibus` 重新约束 `target_current`（防止重协商首拍瞬间冲回脉冲前高流）；脉冲断充前先关 `pdo_hook` 并在重连后由 `sync_kernel_hooks` 自动重开；
   - `reload_conf_if_changed()`：检测到 `cfg.cell_series` 变更时刷新 `self.dev = resolve_device(&self.env, self.cfg.cell_series)` 并重算 `eff`。

### 5.7 生命周期、早启动与 WebUI 契约重构

1. **早启动重探测与信号处理 (`src/rust/service.rs`, `src/rust/sys.rs`)**：
   - 新增 `SysEnv::reprobe_candidates(&mut self)`：仅对**未被环境变量显式覆盖**的候选路径字段（`batt_dir`、`adp_file`、`cpa_file`、`mmi_file`、`head_file`、`content_file`、`usb_online_file`、`plc_file`、`dt_root`）重新扫描候选列表，彻底解决“驱动晚于进程启动导致候选路径被锁死在 `candidates[0]`”的鸡生蛋问题：

   ```text
   main() -> SysEnv::from_env() (记录哪些路径来自显式环境变量)
     │
     ▼
   run_service(mut env):
     ├─ 1. 抢占 ServiceLock，写最小化启动日志（此时不调 resolve_device、不锁死时区）
     ├─ 2. 等待 sys.boot_completed == 1（支持 SVC_STOP 中断）
     ├─ 3. 驱动就绪循环（uptime < 60s 最多 25s，否则 10s）：
     │       每轮 env.reprobe_candidates()
     │       判定 PlatformCaps::probe(&env).is_supported() && env.usb_online_file.is_file()
     ├─ 4. 驱动稳定后再：
     │       - 刷新时区（若早启动曾读到 0 且无 TZ / /etc/localtime 则重查 date +%z）
     │       - resolve_device(&env, 0)（getprop 失败返回 "UNKNOWN"，绝不写脏缓存）
     │       - 平台门禁 check_platform_support(&caps) -> 不支持则干净退出
     │       - 缺 cvchg.conf 时按 DevicePolicy 生成初始配置；多 KMI 路由 insmod cvchg.ko
     └─ 5. 主循环：cvchg wait（try_wait 200ms 步进响应 SIGTERM）-> cvchg run
   ```

   - `get_device_model()` 失败返回 `"UNKNOWN"` 且**绝不写入 `.device_model` 缓存**；
   - `local_tz_offset_secs()` 在首次读到 `0` 且无 `TZ`/`/etc/localtime` 时不永久锁死，允许在 `boot_completed` 后或低频（如每 10 分钟）复查 `date +%z`；
   - `service.rs` 启动 `cvchg wait` 后保存 `child`，改为轮询 `try_wait`（如 200ms 步进检查 `SVC_STOP`），收到 `SIGTERM` 时立即向 `wait` 子进程发 `SIGTERM` 并回收，消除关机/停服僵持。
2. **WebUI 后端契约扩展与性能优化 (`src/rust/webui.rs`)**：
   - `cmd_status` 新增下发策略与能力元数据，使前端零硬编码：
     - `POLICY_FV_DEFAULT`、`POLICY_PPS_CLAMP_MV`、`POLICY_WARM_TARGET`、`POLICY_OVER_HIGH`、`POLICY_TERM_CURR_SCOPE`；
     - `CAPS_UFCS`、`CAPS_PPS`、`CAPS_UFCS_DISABLE`、`CAPS_VOOC_DISABLE`、`CAPS_PPS_DISABLE`、`CAPS_SHELL_INJECT`、`CAPS_PLC_BUCK`；
     - 统一改调 `cap_for_proto`（统一口径，去掉冗余 scale 分叉）；
   - `cmd_set_conf` / `cmd_reset_conf` 优先读轻量级 `.state` 文件判高温（与 `cmd_status` 一致），不再每次扫 512KB `cvchg.log`；
   - `cmd_csv_prune_empty` 复用 `.csv_rows.cache`（避免重复 `gzip -dc`）；
   - CSV 首行元数据（`init` 行 `note` 列）记录 `start series=1S|2S`，`cmd_csv_read` 优先使用文件自身记录的拓扑计算历史功率与 Wh，兼容老 CSV 回退当前设备拓扑。
3. **前端契约对齐 (`产物/cvchg/webroot/app.js`, `index.html`)**：
   - 统一 `SWITCH_FIELDS` 与 `renderStatus` 默认值（`FULL_HOOK_ENABLE=1`, `LADDER_HOOK_ENABLE=1` 与后端一致）；
   - 弹窗校验错误与文案动态引用 `POLICY_PPS_CLAMP_MV` / `POLICY_WARM_TARGET` / `POLICY_OVER_HIGH`；
   - 首页当 `CELL_SERIES === "1"` 时明确区分“电芯电流 (1S)”与“11V 总线目标/上限”，避免用户误解 2 倍差值；
   - 参数调优页增加 `CELL_SERIES`（自动 / 1S / 2S）选择项，并在高压解锁区顶部显示当前机型的标定 `POLICY_FV_DEFAULT` 基线。

---

## 6. 分阶段实施路线与双轨验收矩阵

### 6.1 渐进实施里程碑

| 阶段 | 核心交付物 | 约束与门槛 |
| :--- | :--- | :--- |
| **Phase 1a：纯结构地基（零行为差）** | `units.rs` 强类型量纲、`PlatformCaps`（含缺失 `*_DISABLE` 降级定义）、`DevicePolicy`、`SysEnv::reprobe_candidates()` 与启动重探测时序、一加 13 配置/状态快照回归测试 | 对一加 13（`PJZ110`）所有配置默认值、校验结果、状态输出实现**快照级零差异**；`cargo test` + `clippy -D warnings` 100% 通过 |
| **Phase 1b：多机型配置单一真源与安全护栏** | `Config::default_for/validate_for/sanitize_for` 全面接入（纠偏非 OP13 与未知机型 4560mV/`PJZ110` 兜底）、统一配置模板、`customize.sh` 护栏 + `check-conf`、7 类虚拟设备仿真测试 | 7 类虚拟设备全绿；OP13 黄金基线保持零回归，非 OP13 机型全部受各自 FV 与 `pps_no_ladder_clamp_mv` 精确约束 |
| **Phase 2：执行层与内核演进** | 拆分 `CONTROL_VOT_NODES` / `PROTO_DISABLE_NODES` 消毛刺；`cvchg.c` 双向 `ladder_vbat` + `warm_stat` 15 列扩展 + 死代码清理；`service.rs` 可中断 `wait` | `cvchg.ko` 保持 11 符号零新增；`this_module` 与 CRC 门禁全过；54 款固件离线 4 钩子脚本 100% PASS |
| **Phase 3：控制引擎解耦与策略相对化** | 拆解 `control/` 子模块 + 两阶段 Min-Vote 仲裁器 + `KernelSafetyVote`（先 shadow 日志灰度）；全量替换 `effective_temp_bounds()` 读点消除 MT6993 冲突带；移除 `>=4500` 硬门槛；恒压死区 + 分级软棘轮 + 双条件温和满充交还；多功率回放标定相对门槛表；补齐 `PROTO_SWITCH` / `TIMER_RESET` / `CELL_SERIES` 热重载 | **切正前必过差分回放门禁**：旧决策 vs 新两阶段仲裁器在一加 13 100W/55W/33W 实录曲线上正常段零非预期偏差；`KernelSafetyVote` shadow 模式无误报后再切正 |
| **Phase 4：WebUI 契约与工程收尾** | 后端输出 `POLICY_*` / `CAPS_*`；`.state` 与 CSV 缓存优化；CSV 写入 `series=`；前端去硬编码、1S 双口径标注与 `CELL_SERIES` 选项；统一版本号来源与 CI 实验 KMI 报告 | `node -c`、`mksh -n`、全量单测、一加 13 三充实机回归验证 |

### 6.2 必须固化的 7 类虚拟设备仿真测试矩阵

1. **一加 13 (`PJZ110`)**：2S / 4560mV / 高通 / 5A PPS / 100W & 150W UFCS / `OVER_HIGH=510`（作为黄金回归基线）。
2. **一加 12 / Find X7 (`PJD110` / `PHZ110`)**：2S / 4470mV / 3A PPS / `pps_clamp=4450`（验证低 FV 下 `ladder_hook` 正常启用、无钩子强钳 4450、3A 温控反饱和）。
3. **OPPO Find X8s (`PKT110`)**：1S / 4540mV / 天玑 MT6991 / 无 `pdo_hook`（验证 1S 2:1 CP 电流折算、5V↔11V 切档 `di_ibus` 不失真、WebUI 口径）。
4. **OPPO Find X9 Pro (`PLG110`)**：1S / 4550mV / 天玑 MT6993 / `OVER_HIGH=500`（验证内核 `warm_target=495` 联动用户态 49.5°C 交还，零冲突带）。
5. **一加 Ace 6 至尊版 (`PMB110`)**：2S / 4560mV / 天玑 MT6993 / `OVER_HIGH=500` / `pps_clamp=4550`（验证高末档关闭 `ladder_hook` 不被 4490 误拦）。
6. **异构裁剪欧加机型（模拟 `PJX110` / 缺可选节点）**：仅 `UFCS_CURR` 无 `PPS_CURR`、无 `shell_back`、无 `PLC_FORCE_BUCK`（验证不崩退循环、按 `PlatformCaps` 优雅降级）。
7. **无 `.ko` 纯用户态降级未知机型**：未知型号、DT `oplus,batt_num=1`、`factory_fv_mv=4480`、无匹配 KMI `.ko`（验证不缓存 `"PJZ110"`、不越过 4480mV、自动降压至 `4460mV`）。

### 6.3 发布前验收红线

- **离线内核轨**：针对 54 款实测固件（32 高通 + 22 天玑）复跑 kprobe 指纹扫描脚本，确保 0 回退；校验 `build.sh` 与 5 世代 KMI 11 符号 CRC 零新增。
- **用户态自动轨**：`./src/build.sh --rust`（全量 `cargo test --locked` + `cargo clippy --all-targets -- -D warnings` + 静态 AArch64 ELF 无 `PT_INTERP`）与 `./src/build.sh --pack-only` 全门禁绿灯。
- **实机验证轨**：在一加 13 开发机实测 100W 原厂 UFCS、55W 三方 PPS、33W 三方 UFCS 完整爬坡与恒压段，确认爬坡时间、稳态电压、温控波动与协议切换零退化。
