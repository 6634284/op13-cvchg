# 恒压充电控制模块 `cvchg`（KernelSU / Magisk）

- **当前版本**：`v2.4.1`（`versionCode=151`）
- **适用环境**：欧加系（一加 / OPPO / 真我）搭载 `oplus_chg_v2` + `/proc/oplus-votable` 的高通与联发科（天玑 9300–9600）设备（ColorOS / OxygenOS / realme UI，KernelSU & Magisk），以一加 13（`PJZ110`）为参考基线，内置 59 款 DTBO 标定 Profile（覆盖高通与天玑全系硬件机型）与 5 世代 GKI KMI 内核模块自动路由。
- **工作原理**：零依赖 Rust 静态统一主控（`bin/cvchg`）+ 轻量运行期可逆内核模块（`bin/ko/<kmi>.ko`），不刷分区、不改 `dtbo`、不修改原厂驱动镜像。

---

## 核心行为

1. **协议分工与功率封顶**
   - **UFCS（`charge_type=15`）**：默认目标 `SETPOINT=4560 mV`、`FV_TARGET=4560 mV`；接入高压门限 `6500 mV`（与 `BUS_DROP < 6000 mV` 保持 500 mV 滞回）。电流上限由 `min(adapter_power, cpa_power)`、11V 单调查表、`ADAPTER_IMAX_VOTER` 与 `UFCS_CAP_MAX`（按机型 DTBO 自动标定，兼容旧键 `CAP_MAX`）共同收敛，严格尊重原厂 OCP（`IBUS_OVER_VOTER` / `IBAT_OVER_VOTER`）。
   - **PPS（`charge_type=8`）**：按当前机型 `DevicePolicy` 自动标定目标与无阶梯安全钳位（以一加 13 基线为例：`PPS_SETPOINT=4550 mV`、无阶梯钳位 `4480 mV`、独立上限 `PPS_CAP_MAX=5000 mA`，不受低 UFCS 机型 `UFCS_CAP_MAX` 拖累）。默认开启 `LADDER_HOOK_ENABLE=1` 后由 `cvchg.ko` 将末档 `target_vbat` 双向热同步至 `eff_setpoint + LADDER_MV_MARGIN`（默认 `+15 mV`，上限 `FAILSAFE-5`）；若手动关闭 `LADDER_HOOK_ENABLE=0`，`PPS_SETPOINT` 须不高于当前机型 `POLICY_PPS_VALIDATE_MAX_MV`。
   - **SVOOC（`charge_type=14`，默认纳入统一加速体系）**：随 `VOOC_ENABLE=1` 默认开启（可通过 `cvchg.conf` 设 `SVOOC_CV_ENABLE=0` 手动旁路回退），独立封顶 `SVOOC_CAP_MAX`（100 mA 步进）：
     - **AP VOOCPHY 机型（47 款，含天玑与高通 AP 电荷泵机型）**：由 `cvchg.ko` 提供 100 mA 细步进恒压去阶梯（`svooc_ibus_ma`）、高电量首帧解锁（`svooc_init_cap_ma`）、满充判定拦截（`svooc_full_hook`）、按设备 Profile 抬升 VOOC/VPHY WARM（`svooc_warm_hook`）及副电荷泵故障限流（`cp_fault`）。
     - **高通 ADSP 机型（如一加 13 / 12 / 15 / Find X7 Ultra / GT5 Pro / GT7 Pro）**：硬件由 ADSP 管理电芯阶梯，模块自动切换至 AP 侧温控协同（`VOOC_CURR` 闭环温控 + `T_FG` 只读防断 + Profile WARM 温区 + 门控壳温协同），完整保留原厂电压曲线与过流保护（`SVOOC_CURR_OCP_VOTER`）。
   - **PD（`6`）/ DCP（`4`）/ 未知功率**：主控直接旁路交还原厂，且绝不将快充钩子或壳温注入泄漏到普通 5V / 18W PD / 满充 100% 涓流态。
   - **系统旁路充电（ColorOS PLC）自动让渡与可选强制 Buck 0W**：主控实时监测 `/sys/class/oplus_chg/common/plc`（缺节点时回退检查 `WIRED_CHARGING_DISABLE` 的 `PLC_VOTER`）；一旦检测到系统/游戏助手开启旁路供电（`status=3 enable` 或 `4 wait`），立即释放全部强控 votable（避免 `force_active=1` 覆盖内核 `PLC_VOTER`）、关闭全部内核钩子并还原壳温注入，完整交还原厂；内置 180s Watchdog（`status=5 timeout -> 3`）续期防抖，关闭旁路后连续确证退出即平滑恢复接管。针对第三方 UFCS/PPS 在 ≤95% 电量下被原厂拉入 CP 策略（`1000–1500 mA`）继续慢充的问题，提供可选开关 `BYPASS_FORCE_BUCK`（默认关闭，跨 C15–C17 同步 `/proc/oplus-votable/PLC_FORCE_BUCK`），开启后仅在系统旁路模式下强制切 5V Buck 实现 0W 真断充（不影响正常快充，旁路输入上限约 10W）。
   - **三协议开关（`UFCS_ENABLE` / `VOOC_ENABLE` / `PPS_ENABLE`）**：对应控制 `{UFCS,VOOC,PPS}_DISABLE` 节点，切换后需**物理重新拔插充电器**生效；三者禁止同时关闭（前后端均拦截，运行期兜底恢复 `PPS_ENABLE=1`）。

2. **闭环预测温控、门控壳温注入、只读 `T_FG` 与按设备策略高温退回**
   - **临界阻尼速度型 PI 温控（外环）**：以 30s 滑动窗口计算温升速率（预测展示仅正向外推），采用匹配 $I^2 R$ 的电流缩放速度型 PI 律 + 稳态死区（`[target-0.4°C, target+0.1°C]` 锁流）+ 极缓升流（`<= 22 mA/s`）+ **Anti-Windup**，允许小幅超调后平滑回落并稳在 `THERMAL_TARGET`。
   - **温度门控 `shell_back` 壳温注入（默认开启）**：仅向 `shell_back` 热区写 `emul_temp`（范围 `35.0–45.0°C`，默认 `36.0°C`，满足内核 `|shell_back - batt_temp| <= 14.9°C` 校验），并采用滞回温度门控——**UFCS/PPS 在电池 ≥37.0°C 自动介入（≤35.0°C 释放），SVOOC 在 ≥33.0°C 自动介入（≤31.5°C 释放）**；低温、非快充、拔线、高温退回、旁路、FAILSAFE 或满充时保持原厂真实壳温（写 `0` 瞬时还原）。
   - **全协议保护板电量计 `T_FG` 只读防断**：`cvchg.ko` 只读采集保护板 NTC/电量计芯片温度（绝不篡改原厂 80.0°C `TFG_VOTER` 硬断红线），在 72.0–77.5°C 提前平滑降流，覆盖 UFCS / PPS / SVOOC（含 AP 与 ADSP）。
   - **按设备 Profile 高温退回（`>= ENGAGE_MAX_TEMP`）**：通用机型默认收口至 `49.5°C`，realme GT7 Pro（`RMX5010`）默认收口至 `54.0°C`；达到即清空全部强控节点、关闭内核钩子、还原壳温注入并写入 `logs/.ht_hold` 完整交还原厂，降温至对应 `ENGAGE_RESUME_TEMP` 自动恢复。

3. **过压红线、CP 压差保护、`TIMER_RESET`、`BUS_DROP` 与满充复充**
   - **11V 电荷泵 VBUS 余量保护与硬断收敛**：在 11V 轨（`< 10.2V`）主动保持 `CP_HEADROOM` 压差余量（`9780 / 9850 mV`，避免高阻/老化电芯触发 SC8547 等电荷泵 10.0V OVP 反复断路），并辅以 11V 开路尖峰跌落检测（`HwTripDetector`）即时 85% 降流收敛。
   - **过压锁存与高电量静置恢复**：`FAILSAFE=4575 mV` 累计 `FAILSAFE_HOLD_TICKS=3` 拍（极端过压 `>= min(FAILSAFE+25, 4610) mV` 瞬锁）锁存 `CHG_DISABLE=1`；除低温压降 `< FAILSAFE_RECOVER_MV` 或拔线外，支持静置无流 `calm_ocv`（`<= warn_zone - 60 mV` 满 5s 降额复充）及高电量 30s 静置交还原厂兜底，杜绝高 SOC 死锁；单次会话连续 2 次触发自动进入原厂熔断交还。
   - **`CV_ONLY`、高 SOC 粗调超前限幅、`TIMER_RESET`（20s 稳态峰值 + 相对门槛）与 `BUS_DROP`**：高 SOC 粗调受实时实测电流超前余量约束防冲顶；`TIMER_RESET` 按协议分流（UFCS 走 `mmi_chg` 脉冲并隔离 `VOOC_DISABLE`；AP-SVOOC 走 `VOOC_DISABLE=1->0` 软退栈重握手并双禁 `UFCS_DISABLE`+`PPS_DISABLE`，含 40s/60s 恢复校验与失败熔断交还，禁止 PPS），并增强瞬时 `wired_online=0` 抗抖。

4. **内核辅助 `cvchg.ko`（`ko_abi=7`）**
   - **`vote` kprobe（`full_hook` + SVOOC 满充票协同）**：严格按 `votable->name` 白名单过滤，`full_hook=1` 仅拦截 `PPS_DISABLE` / `PPS_NOT_ALLOW` / `UFCS_DISABLE` / `UFCS_NOT_ALLOW` 下的 `CHG_FULL_VOTER`（`en=0`）、`CHG_FULL_COOL_VOTER` 与 `CHG_FULL_WARM_VOTER`（`en=0, val=0`）；`svooc_full_hook=1` 独立扩展至 `VOOC_DISABLE` / `VOOC_NOT_ALLOW`，防止提前满充锁死退回 5V。
   - **`puc_strategy_get_data` kprobe（`ladder_hook`）**：通过 `puc2_strategy_register` 自动锚点定位函数与结构偏移，先校验整表再双向热同步改写末档 `target_vbat`，关钩子或卸载时恢复原值；校验或表满 fail-closed 停写（状态见 `puc_stat`）。
   - **WARM 温区改写（`warm_hook` / `svooc_warm_hook`，按设备 Profile）**：跨 C14–C17 自动扫描 UFCS/PPS（`monitor_work` / `normal_range` / `init+reset` + `gauge_update_work` / `pps_charge_allow_check`）与 SVOOC（VOOC/VPHY 双层）滞回指纹，四重连续字段值域校验后抬升 WARM 门槛；通用机型默认 `49.5°C`，realme GT7 Pro（`RMX5010`）使用 `54.0°C`（GT7 Pro WARM 目标为 `54.0°C`，不再按原厂 `50.0°C` 门槛截断；仍受设备策略与内核指纹校验约束），消除 `44.5°C` `SWITCH_TEMP_RANGE` 与 `43.0°C` `BATT_TEMP_VOTER` 锁 5V；关闭/高温/拔线/卸载原子恢复 `44.0°C`。
   - **UFCS PDO 就绪位自愈（`pdo_hook`）**：跨 C15–C17 零硬编码扫描 `oplus_chg_adsp_ufcs_pdo_set`，在 UFCS 接管期拦截 `ufcs_power_ready` 超时竞态死锁并自动复位就绪位，同时用户态对 `UFCS_CURR` 实施 50 mA 量化去重，根治温控微步刷写导致 `ibat` 冻结撞高压掉 5V。
   - **SVOOC AP 去阶梯与高电量首帧解锁（`svooc_ibus_ma` / `svooc_init_cap_ma` / `svooc_full_hook`）**：仅作用于 AP VOOCPHY 机型（ADSP 机型 `ap_seen=0` 零侵入），提供 100 mA 细步进直控（含 PCC 旁路与副 CP 3A 故障限流）、首帧 `ASK_CURRENT_LEVEL` 握手解锁与确定性协议回落、以及 `0x5a -> 0x58` 满充退出拦截（状态见 18 列 `svooc_stat`）。
   - **保护板电量计温度只读探针（`tfg_stat`）**：只读挂载 `oplus_mms_gauge_real_temp`，输出 `ok temp01 seq` 供用户态在 `72.0–77.5°C` 提前平滑降流，绝不干扰原厂 `80.0°C` `TFG_VOTER`。
   - **统一生命周期**：`full_hook` / `ladder_hook` / `pdo_hook` / `svooc_full_hook` 仅在对应协议接管期开启，`warm_hook` / `svooc_warm_hook` 在插电在线、低于设备 Profile 温区、非 `FAILSAFE`、非满充时按协议开启（含 ≥41°C 热插预挂）；待机、拔线、高温、旁路、停服务、卸载一律清 `0`。

---

## 模块文件结构

```text
cvchg/
├── module.prop         # 模块元信息（v2.4.1 / versionCode=151）
├── META-INF/           # Magisk / Kitsune Mask 标准安装引导（update-binary / updater-script）
├── customize.sh        # 安装权限设置；覆盖升级保留配置与日志（自动迁移 CAP_MAX -> UFCS_CAP_MAX），全新安装按设备 Profile 自动标定 cvchg.conf
├── service.sh          # 薄包装 -> exec bin/cvchg service（开机自启守护、多 KMI 路由、ABI 热替换、cgroup 逃逸）
├── post-fs-data.sh     # 薄包装 -> exec bin/cvchg post-fs-data（启动早期清理残留实例、强控节点与锁）
├── uninstall.sh        # 薄包装 -> exec bin/cvchg uninstall（停服、清钩子、还原壳温、rmmod、释放节点）
├── cvchg.conf          # 主配置文件（48 项，含独立 UFCS/PPS/SVOOC 封顶与可选 CELL_SERIES）
├── README.md           # 本文档
├── bin/
│   ├── cvchg           # 纯静态 AArch64 Rust 统一二进制（内置 service/run/wait/recon/init-conf/webui）
│   ├── ko/<kmi>.ko     # 多世代 GKI KMI 内核辅助模块（6.1/6.6/6.12-5/6.12-6/6.18 自动路由）
│   └── webui.sh        # 命令行兼容薄包装 -> exec bin/cvchg webui
└── webroot/            # COUI 液态玻璃风格 WebUI（index.html / style.css / app.js）
```

---

## 配置说明（`cvchg.conf`，共 48 项）

通过 WebUI 保存采用**增量写入**（只写入实际变更的键），一般 1–2 秒内由运行中的 `cvchg run` 热重载生效；三协议开关需物理重新拔插生效。

> 1S / 2S 串联电池说明：以下所有电压均为**单芯 mV**，整包功率 = `CELL_SERIES × 单芯电压 × 电池电流`（默认 `CELL_SERIES=0` 按内置 Profile 与设备树 `oplus,batt_num` 自动识别）；温度单位统一为 `0.1°C`（WebUI 界面按 `°C` 显示与输入）。下表默认值为一加 13（`PJZ110`）参考基线，其它机型首次安装自动按各自安全压限标定。

| 分组 | 键名 | 默认值 | 校验范围与约束 |
|---|---|---:|---|
| 协议开关 | `UFCS_ENABLE` | `1` | `0` / `1`（与下两项不可同时为 `0`，拔插生效） |
| 协议开关 | `VOOC_ENABLE` | `1` | `0` / `1`（`1` 时默认启用 SVOOC 加速；`0` 禁用 SVOOC） |
| 协议开关 | `PPS_ENABLE` | `1` | `0` / `1`（三协议不可全关） |
| 协议开关 | `SVOOC_CV_ENABLE` | `1` | `0` / `1`（默认 `1` 随 `VOOC_ENABLE` 统一启用；仅作配置文件旁路回退口） |
| 闭环温控 | `THERMAL_TARGET` | `450` | `300..设备策略上限`（`0.1°C`；GT7 Pro 上限 `540`） |
| 闭环温控 | `DERATE_FLOOR_MA` | `910` | `300..2000`（mA，温控最低电流天花板） |
| 壳温注入 | `SHELL_TEMP_INJECT` | `1` | `0` / `1`（默认开启，覆盖 GT7 Pro；按温度门控：UFCS/PPS ≥37°C、SVOOC ≥33°C 自动写入，低温保持原厂） |
| 壳温注入 | `SHELL_TEMP_INJECT_VAL` | `360` | `350..450`（`0.1°C`，默认 `36.0°C`；满足内核 `\|壳温-电芯温\| <= 14.9°C` 校验） |
| 旁路增强 | `BYPASS_FORCE_BUCK` | `0` | `0` / `1`（默认关闭；1=同步 `PLC_FORCE_BUCK` 强制旁路走 5V Buck 0W 真断充，不改正常快充） |
| 高温交还 | `ENGAGE_MAX_TEMP` | 按 Profile | `350..设备策略上限`（`0.1°C`；GT7 Pro 上限 `540`，达到即交还原厂） |
| 高温交还 | `ENGAGE_RESUME_TEMP` | 按 Profile | `300..< ENGAGE_MAX_TEMP`（滞回恢复门限；GT7 Pro 默认 `520`） |
| 电流上限 | `UFCS_CAP_MAX` | `9100` | `500..13700`（mA，仅控制 UFCS；按机型 DTBO 标定，向后兼容旧键 `CAP_MAX`） |
| 电流上限 | `PPS_CAP_MAX` | `5000` | `500..6000`（mA，独立控制 PPS 电流上限，与机型表解耦） |
| 电流上限 | `SVOOC_CAP_MAX` | `9100` | `500..12700`（mA，独立控制 SVOOC 11V 总线电流上限，100mA 步进） |
| 起始爬升 | `RAMP_COARSE_MA` | `500` | `0..2000`（mA/拍，`0` 表示关闭粗调爬升） |
| 起始爬升 | `RAMP_COARSE_BELOW_PCT` | `100` | `0..100`（`%`，低于 cap 此比例且端压低于预警区走粗调爬升） |
| 恒压目标 | `SETPOINT` | `4560` | `4300..4585`（mV，UFCS 目标单芯电压） |
| 恒压目标 | `PPS_SETPOINT` | `4550` | `4200..4590`（mV；`LADDER_HOOK_ENABLE=0` 时必须 `<= 4490`） |
| 恒压目标 | `FV_TARGET` | `4560` | `4000..4600`（mV，必须 `>= SETPOINT`） |
| 电压区间 | `WARN_ZONE` | `4500` | `4200..< STOP_ZONE`（mV） |
| 电压区间 | `STOP_ZONE` | `4530` | `4201..< SETPOINT`（mV） |
| 电压区间 | `VOLT_MAX` | `4565` | `SETPOINT..4600`（mV，超过触发 `EMERG` 降流） |
| 过压红线 | `HARD_RED` | `4570` | `> SETPOINT` 且 `<= 4595`（mV） |
| 过压红线 | `FAILSAFE` | `4575` | `> HARD_RED` 且 `<= 4600`（mV，触发锁存） |
| 过压红线 | `FAILSAFE_HOLD_TICKS` | `3` | `1..10`（连续达标拍数） |
| 过压红线 | `FAILSAFE_RECOVER_MV` | `4200` | `3800..<= WARN_ZONE`（mV，低于此值解锁） |
| CV_ONLY | `SOC_CV_ONLY` | `85` | `0..100`（`%`） |
| CV_ONLY | `VBAT_CV_ONLY` | `4560` | `4000..4600`（mV） |
| 内核钩子 | `FULL_HOOK_ENABLE` | `1` | `0` / `1`（接管期启用 UFCS/PPS/SVOOC(AP) 满充票拦截） |
| 内核钩子 | `FULL_HOOK_MAX_TEMP` | 按 Profile | `300..设备策略上限`（`0.1°C`，钩子温度安全阀） |
| 内核钩子 | `LADDER_HOOK_ENABLE` | `1` | `0` / `1`（接管期改写阶梯末档电压） |
| 内核钩子 | `LADDER_MV_MARGIN` | `15` | `0..40`（mV，末档 = `min(eff_setpoint + margin, FAILSAFE-5)`，钳在 `4400..4590`） |
| Timer Reset | `TIMER_RESET_ENABLE` | `1` | `0` / `1`（UFCS 走 `mmi_chg`；AP-SVOOC 走 `VOOC_DISABLE`；禁止 PPS） |
| Timer Reset | `TIMER_RESET_INTERVAL` | `180` | `30..3600`（秒） |
| Timer Reset | `TIMER_RESET_SOC` | `80` | `1..100`（`%`，低于此电量才触发） |
| Timer Reset | `TIMER_RESET_MAX` | `8` | `0..20`（单次会话最大次数） |
| Timer Reset | `TIMER_RESET_PULSE_MS` | `2000` | `1000..5000`（毫秒） |
| Timer Reset | `TIMER_RESET_VBAT_MARGIN` | `25` | `0..200`（mV，端压须 `<= eff_setpoint - margin`） |
| 重接管 | `MAX_REENGAGE` | `3` | `0..10`（`0` 表示首次 `BUS_DROP` 即熔断，不阻断首次接管） |
| PID 参数 | `KP` / `KI` / `KD` | `2` / `1` / `6` | 各 `0..100` |
| 满充终止 | `TERM_CURR` | `1100` | `100..3000`（11V 总线口径 mA；1S 约等效 2× 电芯电流） |
| 满充终止 | `TERM_SOC` | `100` | `90..100`（`%`；拔线前跌至 `< TERM_SOC - 5` 自动复充） |
| 满充终止 | `TERM_COUNT` | `3` | `1..10`（连续达标拍数） |
| 底层参数 | `GAUGE_RATE` | `1000` | `100..1000`（ms，电量计更新周期投票） |
| 底层参数 | `VOTABLE_DIV` | `1` | `1..10`（电流投票除数） |
| 设备拓扑 | `CELL_SERIES` | `0` | `0`（自动识别）/ `1`（1S）/ `2`（2S） |

---

## 安装、日志与 WebUI 操作

1. **安装 / 覆盖升级**：在 KernelSU 或 Magisk 管理器中刷入 `cvchg-universal-v2.4.1.zip`（或本地包 `cvchg-v2.4.1.zip`）并重启。覆盖升级自动保留已有 `cvchg.conf` 与 `logs/`（并自动迁移旧键 `CAP_MAX -> UFCS_CAP_MAX`）；全新安装自动执行 `bin/cvchg init-conf` 按当前机型写入安全标定配置。新机型可在 Root 终端（`#`）直接执行 `/data/adb/modules/cvchg/bin/cvchg recon`（不加双引号）一键采集脱敏侦察信息。
2. **日志与历史记录**：
   - 运行日志：`/data/adb/modules/cvchg/logs/cvchg.log`（超过 512KB 自动轮转，固定保留 3 份：`cvchg.log`、`.1`、`.2`）。
   - 会话记录：`logs/cvchg-run-<epoch>.csv`（历史会话自动压缩为 `.csv.gz` 并**永久保留**，不会自动删除；可在 WebUI 总览卡片、会话列表或详情弹窗中手动删除，正在写入的当前会话受保护禁止误删）。
3. **WebUI 安全约束**：
   - 充电接管运行期间，诊断/操作区的「仅清强控节点/MMI」按钮会自动灰置并拦截，避免与运行中的控制器打架；如需立即恢复原厂，请点击「停用并释放节点」。
   - 卸载模块时 `uninstall.sh` 会自动停止全部后台进程、清零内核钩子、`rmmod cvchg` 并释放全部投票节点。

---

## 近期版本演进

- **`v2.4.1`（`versionCode=151`）**：① **修复 AP-SVOOC `TIMER_RESET` 锁死 5V 回归**：将 `TIMER_RESET` 按协议解耦（UFCS 保持 `mmi_chg` 脉冲，AP-SVOOC 改走 4 阶段 `VOOC_DISABLE=1->0` 软退栈重握手，严禁对 PPS 触发）；SVOOC 复位期双禁 `UFCS_DISABLE` + `PPS_DISABLE` 防多协议头 CPA 抢跑，闭环等待 `charge_type != 14 && vbus < 6V`（覆盖 3.0s 延迟 `check_charger_out_work`）并校验 `ap_seen` 增量防尾帧误判，失败立即退回原厂并会话熔断，成功经 40s 恢复 / 60s 稳态校验区分热衰减与定时限流；同步修复全协议 `renego=0` 宽限期满仍停 5V 的死锁，并在主循环每拍自动重试瞬态恢复失败的禁用节点；② **修复 PPS 55W 高电量掉 5V 死锁与 1S/2S 预刹车换算**：`compute_pps_envelope()` 停升区预刹车按 `CellSeries`（1S 2:1 CP / 2S 1:1）精确折算；新增 `PpsVbusFloorGuard`（`PPS_FLOOR_RELIEF`），识别 `CV_ONLY` 下内核 `vbus_min = 2 * vbat` 触底拒降 40 mV 引发的 `request vbus too low` 5 次退充死锁，单次受限对齐至内核 `±200 mA` 死区内；③ **WebUI 与 Magisk 刷入修复**：补齐 `META-INF/com/google/android/{update-binary,updater-script}` 与打包门禁，修复 Magisk / Kitsune Mask 刷入报 `! Unzip error` 的问题；补齐 `SVOOC_TR_VERIFY` / `SVOOC_TR_LATCH` / `TR_GRACE_EXIT` / `PPS_FLOOR_RELIEF` 日志过滤与曲线事件标签，并标注断充脉冲仅 UFCS 生效。
- **`v2.4.0`（`versionCode=150`）**：① **SVOOC 充电加速全面融入默认体系**：无需额外 WebUI 开关，随 `VOOC_ENABLE=1` 默认生效——47 款 AP VOOCPHY 机型支持 100 mA 去阶梯恒压、高电量首帧解锁（`svooc_init_cap_ma`）、满充判定拦截、VOOC/VPHY 双层 `49.5°C` WARM 抬升与副 CP 故障限流；高通 ADSP 机型自动进入 `VOOC_CURR` 闭环温控 + `49.5°C` WARM + 壳温协同（锁定原厂最高档位并保留电芯阶梯）；② **全协议安全护栏升级**：新增 102/102 跨代验证的保护板电量计 `T_FG` 只读防断（72.0–77.5°C 平滑降流，保留 80.0°C 原厂红线，覆盖 UFCS/PPS/SVOOC）、11V 电荷泵 VBUS 余量保护（`9780/9850 mV`）与开路尖峰跌落收敛、高 SOC 粗调超前限幅、`calm_ocv` 与高电量 30s 静置交还原厂恢复、OEM OCP 选票（`IBUS_OVER_VOTER`/`IBAT_OVER_VOTER`/`SVOOC_CURR_OCP_VOTER`）尊重、以及 `ko_abi=7` 软重启自动热替换与 C16.0.10.600 5-load 指令扫描修复；③ **配置与 WebUI 整合**：`CAP_MAX` 更名为 `UFCS_CAP_MAX`（零破坏自动迁移旧配置），`PPS_CAP_MAX`（放开至 `500..6000 mA`）与 `SVOOC_CAP_MAX` 三协议彻底解耦；壳温注入升级为默认开启 + 滞回温度门控（UFCS/PPS ≥37°C / SVOOC ≥33°C），WebUI 实时准确展示门控状态；诊断页进程与内核钩子卡片全面按功能聚合展示。
- **`v2.3.0`（`versionCode=130`）**：完成多机型四阶段架构重构——引入强类型物理量纲（`CellMv`/`CellMa`/`BusMa`/`Temp01C`）、`PlatformCaps` + `DevicePolicy` 配置单一真源、`ChargePhase` ADT 纯函数控制引擎、两级 Min-Vote 仲裁器（将原厂硬件安全选票由影子观测转正为 Stage B 实控约束）与 59 款 DTBO `UFCS` 封顶标定；内置零依赖纯 Rust `.zip` 脱敏诊断包导出、COUI 液态玻璃统一视觉、以及 2RC 电热闭环物理仿真与实机 CSV 反事实回放测试套件。
- **`v2.2.0`（`versionCode=120`）**：① 完成 22 款欧加真联发科天玑 9300–9600 机型（52 组 `boot.img` + `dtbo.img` + `vendor_dlkm.img` 跨 ColorOS 14–17 / Linux 6.1–6.18）全量离线 DTBO 标定与 `oplus_chg_v2.ko` 验核：实证 52/52 均直接复用现有 5 世代云端 GKI `.ko`（`this_module` 与 11/11 符号 CRC 100% 逐比特一致），新增/转正全部 22 款天玑精标 Profile（含 `PHZ110` Find X7 2S `4470 mV` 护栏、`PLC110` Ace 5 至尊版 2S `3000 mA` PPS、`PMB110` Ace 6 至尊版 2S 120W、`RMX6688` GT7 转正、`PMX110` Find X10 Pro Max `6.18` 等，总计 59 款 Profile）；② 修复天玑 9500 家族（Find X9 / X9 Pro / X9s Pro / Ace 6 至尊版）原厂 `OVER_HIGH = 500`（50.0°C）触发 `warm_hook` 强校验 `v_hi <= 500` 拒写的运行期 Bug（自适应限幅写 `495 = 49.5°C`，严格保留原厂 `50.0°C` 过温保护，510/530 机型仍维持 `500` 零变更）；③ `WARM_SCAN_MAX_INSNS` 提至 `6144` 并补齐 `init_normal_high_temp_range + reset_temp_range` 第三级回退，达成 **99/99 组高通+天玑固件三钩子（高通四钩子）100% 命中**。
- **`v2.1.1`（`versionCode=111`）**：① 修复 ColorOS `17.0.2.30x` 新版 `oplus_chg_v2.ko` 将温区状态机重构至 `oplus_{ufcs,pps}_set_current_temp_normal_range` 并在 `nh-4` 插入 `-EINVAL (-22)` 可选子温区导致一加 13T 等 `.300`/`.301` 机型 `warm_hook` 探针未注册的问题（15/15 `.30x` + 32/32 旧版全部 4/4 命中）；② 修复 `6.18-android17-5-4k.ko`（`PYB110`）因 GitHub 镜像停更在 `6.18.0-rc6` 导致 `this_module=0x540` 与实机 `0x680` 不符被拒载的问题（改用 Google 官方精确提交 `5489049a8442` 并锁死 `0x680 / init@0x178 / exit@0x600` 门禁）；③ CI Runner 固定为 `ubuntu-24.04` 消除微软源 403 偶发抖动。
- **`v2.1.0`（`versionCode=110`）**：① 全面迈向欧加系多机型通用架构：新增 `device.rs`（38 款 DTBO 实测标定 Profile 覆盖 Linux 6.1–6.18、设备树 `oplus,batt_num` 1S/2S 自动识别、原厂 FV 安全护栏、纯 Rust ELF64 `cvchg recon` 与安装期 `init-conf` 自动标定）；② `cvchg.c` 跨代加固达成 32/32 款 6.1/6.6/6.12/6.18 机型四钩子 100% 离线指令指纹命中（`warm_hook` 兼容 6.1 Clang 17 穿插 `adrp`，`pdo_hook` 兼容 6.12/6.18 `cmp #1 + b.eq` 与 `tbnz #0`）；③ `service.rs` 新增多 KMI 路由（`bin/ko/<kmi>.ko` + 跨大版本防呆）与 Android 17 WebUI 重启服务 cgroup 逃逸（划掉管理器不再 `SIGKILL`）；④ 上线 GitHub Actions 5 世代 KMI 云端自动编译合包流水线。
- **`v2.0.0`（`versionCode=100`）**：零依赖纯 `std` Rust 单二进制重构（`bin/cvchg` 替代旧 Shell + `charger_wait.c` 架构，旧源码归档至 `src/legacy-shell/`），WebUI 落地 `ksu.spawn` 真异步、0ms 乐观开关、无坍缩原地刷新与同帧主题瞬切，`webui status` 延迟压降至 ~10–19 ms、常驻双进程 RSS 仅 ~1.6 MB。
- **`v1.24.5`（`versionCode=90`）**：① 修复 `clear_all_forces()` 与 `set_disable_node()` 盲写 `0 > force_active` 触发内核 `votable_force_active_write` 40+ 次冗余回调风暴的缺陷（改为先读后写脏检查幂等，干净节点零写入、零回调）；② `cvchg.sh` 启动期预检 `plc_bypass_active`，插电时已开启旁路直接进入 `plc_hold=1` 不再闪烁 `WARM_HOOK`/`SHELL_INJECT`；③ 新增可选配置 `BYPASS_FORCE_BUCK`（默认 `0`）及 WebUI「系统旁路供电增强」开关卡片，跨 C15–C17 提前同步 `/proc/oplus-votable/PLC_FORCE_BUCK`（仅在系统旁路入口 `oplus_plc_protocol_enable` 读取、不影响正常快充），解决第三方 UFCS/PPS 在 ≤95% 电量下被原厂拉入 CP 策略继续慢充不归零的问题。
- **`v1.24.4`（`versionCode=89`）**：修复 UFCS / PPS 接管期强锁 `UFCS_CURR` / `PPS_CURR`（`force_active=1`）覆盖内核 `PLC_VOTER` 导致 ColorOS 系统自带/游戏助手旁路充电失效的问题——① `lib/common.sh` 新增零 fork `/sys/class/oplus_chg/common/plc` 读取与 `WIRED_CHARGING_DISABLE/PLC_VOTER` 回退检测，并优化 `mmi_restore()` 仅在非 `1` 时写入以减少冗余内核 `MmiChgInfo` 上报；② `cvchg.sh` 在 `FAILSAFE` / 高温保护之后、钩子同步与 `ENGAGE` / `TIMER_RESET` / `BUS_DROP` 之前新增 `plc_hold` 旁路让渡状态机（检测到 `status=3/4` 立即释放全部强控节点/钩子/壳温注入交还原厂，兼容 180s Watchdog `status=5 -> 3` 续期防抖，退出旁路后平滑恢复接管）；③ WebUI（`webui.sh` / `app.js`）补齐 `bypass` 状态徽标、钩子让渡提示与横幅通知。
- **`v1.24.3`（`versionCode=88`）**：新增跨 C15–C17 零硬编码 `pdo_hook`（UFCS ADSP `ufcs_power_ready` 超时竞态自愈）与用户态 50 mA 量化去重；修复多 `service.sh` 并发实例互相清票导致掉 5V；新增可选 `shell_back` 壳温注入开关与 WebUI 控制卡片。
- **`v1.24.2`（`versionCode=87`）**：基于 `oplus_chg_v2.ko` 反汇编与控制闭环独立审计完成 5 项深层加固——① 修复 5s 慢刷模式及正常 1s 刷新下 `KD` 负导数按短 `dt_ms` 放大 5 倍压死 `coarse_step=150` 以及 `gauge_stale` 与内核 `±200 mA` 调压死区互锁的缺陷（按真实 `gauge_dt_ms` 计算斜率、死区内放行受包络约束的小步细调、慢刷低压包络收紧至 `+300 mA` 并前置停升区预刹车优先级）；② 修复三方 PPS `FAILSAFE` 首拍直降 `910 mA` 触发内核 `now_curr != target_curr` 门控阻塞 `-100 mV` 快降长达 3.5s 的问题（改为首拍/新鲜帧相对实测电流逐级降 `600 mA`，1s 内追平解锁快降且避免高 SOC 砸死 910mA）；③ 极端过压零延迟瞬锁阈值收紧至 `min(FAILSAFE+25, 4610)`（默认 `4600 mV`，对齐一加 13 原厂 `sw/hw_vbat=4600/4610`）；④ 阶梯末档 `LADDER_MV` 增加 `<= FAILSAFE-5` 钳位（默认 UFCS 回归 `4570 mV` 对齐原厂零冗余改写、PPS 维持 `4565 mV`）；⑤ 电量计新鲜度追踪移除 `g_vbus_mv` 判据免疫 VBUS ADC 独立抖动，并封堵 `FAILSAFE` 锁存期 `PROTO_LOST` 误清 `CHG_DISABLE` 的边缘漏洞。
- **`v1.24.1`（`versionCode=86`）**：根治三方 PPS（如倍思 100W 小冰充、酷态科 10u 等）高 SOC / 低温下误触发 `FAILSAFE` 过压锁存问题——新增电量计新鲜度与刷新周期追踪（冻读期禁粗调、5s 退化自动边沿重触发 `GAUGE_UPDATE` 并在无法提速时切入保守钳流模式）；针对内核三方 PPS `±40 mV` 步进与 `±200 mA` 死区加入跟流包络上限、高 SOC 温和起步及停升区快冲预刹车，`EMERG`/`HARD_RED` 先锚定 `min(target, ibat)` 再降流；修复 `FAILSAFE` 0.2s 读同帧旧值 3 次瞬间误锁存 Bug（改为有效新采样 + 时间窗计数，首拍直降跨过 `-100 mV` 快降阈值，极端过压 `>= FAILSAFE+45 mV` 仍瞬锁）及 `FAILSAFE recover` 5V 期盲拉状态漏洞；三方 PPS 默认 `PPS_SETPOINT` 调至 `4550 mV`、`LADDER_MV_MARGIN` 调至 `15 mV` 并前移 PPS 减速区（`-55 / -20 mV`）。
- **`v1.24.0`（`versionCode=85`）**：`cvchg.ko` 新增跨 C15–C17 运行期 WARM 温区改写 `warm_hook`（UFCS/PPS 固定 `44.0 → 50.0°C`，四重指纹校验、保留 `51°C+` 原厂过温强杀、关钩子/卸载原子恢复），根治 44.5°C `SWITCH_TEMP_RANGE` 与 43°C `BATT_TEMP_VOTER` 锁死 5V；温控外环升级为临界阻尼速度型 PI + 非对称死区 + 电流缩放 + Anti-Windup，允许小幅超调后平滑稳在目标温；`TIMER_RESET` 升级为按需适配器降档检测 + 温控/电流收益准入；移除 `watchdog.sh` 实现未充电 100% 零轮询；WebUI 补齐 `warm_hook` 状态与 `LADDER_MV_MARGIN` 调参、修复 360dp 顶栏折行与 SOH/容量截断并清理冗余状态字段。
- **`v1.23.0-auditfix`（`versionCode=84`）**：全仓审计与双轮复核修复——重构 45s 滑动窗预测温控（根治 26 秒砍半过冲）；`TIMER_RESET` 撤票 + 临时禁 VOOC + 遇 SVOOC 立即退出消除 22 秒挂票；拆除 `RE-ENGAGE` 温控清零炸弹与熔断恢复死代码；`done_full` 改为相对滞回 `TERM_SOC - 5` 自动复充；移除死键 `FULL_HOOK_MV`；`cvchg.ko` 改用零外部符号 `local_irq_save` + acquire/release 自旋锁、消除 TOCTOU、`vote_pre` 加白名单并统一清 `en=0`、宏隔离 `ufcs_probe`；内核钩子统一收口至 `cvchg.sh` 接管期并热同步；`service.sh`/`watchdog.sh` 加锁防竞态、秒起且支持 `cvchg.log` 512KB 3 份轮转；WebUI 支持增量保存、运行期禁清节点、永久保留 CSV + 行数缓存 + 手动删除，修复 Votable 节点卡片排版溢出。
- **`v1.22.1–v1.22.6`**：修复 `mksh` 32 位算术下 `now_ms()` 溢出，改用 `/proc/uptime` 差值时间门；加入 `BUS_DROP` 防抖与 `DROP_RESET/DECAY` 雏形；源码与产物目录彻底分离。
- **`v1.9.0–v1.15.x`**：移除三点折线与 `TEMP_PRESET`/`UFCS_CAP_100W`，转向闭环温控与 `CAP_MAX` 统一封顶；清理前端残留。
- **`v1.5.0–v1.6.3`**：引入 `cvchg.ko` 的 `vote` 与 `puc_strategy_get_data` 双 kprobe 及 `puc2_strategy_register` 跨版本锚点自定位；引入 `RAMP_COARSE_MA` 起始粗调爬升；移除无效的 APDO 自适应学习。
