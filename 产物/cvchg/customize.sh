#!/system/bin/sh
SKIPUNZIP=0
_ver=$(awk -F= '$1=="version"{print $2; exit}' "$MODPATH/module.prop" 2>/dev/null | tr -d '\r ')
[ -n "$_ver" ] || _ver="cvchg"
_model=$(getprop ro.product.model 2>/dev/null | tr -d '\r')
_krel=$(cat /proc/sys/kernel/osrelease 2>/dev/null | tr -d '\r')
ui_print "- 恒压充电模块 ${_ver} Rust 统一多机型版"
[ -n "$_model" ] && ui_print "- 当前设备: ${_model} | 内核: ${_krel:-unknown}"
ui_print "- 支持 UFCS、SVOOC、PPS 自适应功率恒压充电加速，闭环温控，旁路让渡，多 KMI 内核钩子与曲线记录"

set_perm_recursive "$MODPATH/bin" 0 0 0755 0755

# 非欧加 oplus_chg_v2 平台刷入期硬拦截（避免误刷至华为/小米/vivo 等不兼容机型）
if [ -x "$MODPATH/bin/cvchg" ]; then
    if ! _plat_msg=$(MODDIR="$MODPATH" "$MODPATH/bin/cvchg" check-platform 2>&1); then
        ui_print "! 错误: 当前设备不支持恒压充电模块 (cvchg)"
        ui_print "! 原因: ${_plat_msg:-未检测到 oplus_chg_v2 充电投票框架}"
        ui_print "! 说明: 仅支持搭载 oplus_chg_v2 驱动的 OPPO / 一加 / 真我 (realme) 机型"
        abort "! 已中止安装：不兼容的充电平台"
    fi
    [ -n "$_plat_msg" ] && ui_print "- 平台校验通过: ${_plat_msg}"
elif [ ! -d /proc/oplus-votable ]; then
    ui_print "! 错误: 未检测到 /proc/oplus-votable，仅支持 OPPO / 一加 / 真我 (oplus_chg_v2) 机型"
    abort "! 已中止安装：不兼容的充电平台"
fi

_kept_conf=0
_modpath_norm=${MODPATH%/}
if [ -n "$_modpath_norm" ] && [ "$_modpath_norm" != "/data/adb/modules/cvchg" ]; then
    if [ -f /data/adb/modules/cvchg/cvchg.conf ]; then
        ui_print "- 保留已有配置: cvchg.conf"
        cp -af /data/adb/modules/cvchg/cvchg.conf "$MODPATH/cvchg.conf"
        _kept_conf=1
    fi
    if [ -d /data/adb/modules/cvchg/logs ]; then
        ui_print "- 保留历史日志与充电记录: logs/"
        mkdir -p "$MODPATH/logs"
        cp -af /data/adb/modules/cvchg/logs/. "$MODPATH/logs/" 2>/dev/null
        # 清理瞬态锁、缓存与运行期状态文件（含 insmod 崩溃守卫，升级后允许重新尝试加载新 ko）
        rm -rf "$MODPATH/logs/.cvchg.lock" \
               "$MODPATH/logs/.service.lock" \
               "$MODPATH/logs/.conf.lock" \
               "$MODPATH/logs"/.*.lock.stale.* 2>/dev/null
        rm -f "$MODPATH/logs/.ht_hold" \
              "$MODPATH/logs/.thermal" \
              "$MODPATH/logs/.state" \
              "$MODPATH/logs/.shell_inject" \
              "$MODPATH/logs/.wait.pid" \
              "$MODPATH/logs/.shell_back_tz" \
              "$MODPATH/logs/.device_model" \
              "$MODPATH/logs/.soc_vendor" \
              "$MODPATH/logs/.batt_num" \
              "$MODPATH/logs/.voocphy_support" \
              "$MODPATH/logs/.ko_insmod_pending" \
              "$MODPATH/logs"/.*.tmp.* 2>/dev/null
    fi
fi

[ -f "$MODPATH/bin/cvchg.ko" ] && set_perm "$MODPATH/bin/cvchg.ko" 0 0 0644
if [ -d "$MODPATH/bin/ko" ]; then
    set_perm_recursive "$MODPATH/bin/ko" 0 0 0755 0644
fi
if [ "$_kept_conf" = "1" ]; then
    if grep -qE '^[[:space:]]*CAP_MAX=' "$MODPATH/cvchg.conf" && ! grep -qE '^[[:space:]]*UFCS_CAP_MAX=' "$MODPATH/cvchg.conf"; then
        sed -i 's/^\([[:space:]]*\)CAP_MAX=/\1UFCS_CAP_MAX=/' "$MODPATH/cvchg.conf" 2>/dev/null && \
            ui_print "- 已自动迁移配置键: CAP_MAX -> UFCS_CAP_MAX"
    fi
    if grep -qE '^[[:space:]]*SVOOC_CV_ENABLE=0([[:space:]#]|$)' "$MODPATH/cvchg.conf"; then
        ui_print "! 提示: 保留配置包含 SVOOC_CV_ENABLE=0（已旁路 SVOOC 加速）；正式版默认启用 SVOOC 加速，如需恢复默认请删除该行或在 WebUI 重置配置"
    fi
fi
if [ "$_kept_conf" = "1" ] && [ -x "$MODPATH/bin/cvchg" ]; then
    if _chk_out=$(MODDIR="$MODPATH" "$MODPATH/bin/cvchg" check-conf 2>&1); then
        [ -n "$_chk_out" ] && ui_print "- 配置安全校验通过: ${_chk_out}"
    else
        ui_print "! 警告: 保留的旧配置与当前机型安全策略存在偏差，请安装后在 WebUI 中核对或重置默认配置:"
        printf '%s\n' "$_chk_out" | while IFS= read -r _line; do
            [ -n "$_line" ] && ui_print "  ! ${_line}"
        done
    fi
elif [ "$_kept_conf" = "0" ]; then
    _init_ok=0
    if [ -x "$MODPATH/bin/cvchg" ]; then
        if _init_msg=$(MODDIR="$MODPATH" "$MODPATH/bin/cvchg" init-conf 2>&1); then
            _init_ok=1
            [ -n "$_init_msg" ] && ui_print "- 已按机型自动标定默认配置: ${_init_msg}"
        else
            ui_print "! 错误: cvchg init-conf 自动标定失败: ${_init_msg:-unknown}"
        fi
    else
        ui_print "! 错误: 未找到可执行文件 $MODPATH/bin/cvchg，无法自动标定机型配置"
    fi
    if [ "$_init_ok" != "1" ]; then
        ui_print "! 已回退写入保守安全配置 (4450mV / 49.5°C / 3A PPS)，请开机后在 WebUI 中重新生成配置"
        cat > "$MODPATH/cvchg.conf" <<'EOF'
# cvchg 保守安全兜底配置（安装期 init-conf 失败回退；请开机后在 WebUI 重置配置以按机型标定）
THERMAL_TARGET=450
ENGAGE_MAX_TEMP=495
ENGAGE_RESUME_TEMP=475
SHELL_TEMP_INJECT=1
UFCS_ENABLE=1
VOOC_ENABLE=1
PPS_ENABLE=1
PPS_CAP_MAX=3000
SOC_CV_ONLY=85
VBAT_CV_ONLY=4450
SETPOINT=4450
PPS_SETPOINT=4430
VOLT_MAX=4455
WARN_ZONE=4390
STOP_ZONE=4420
HARD_RED=4460
FAILSAFE=4465
FAILSAFE_HOLD_TICKS=3
FAILSAFE_RECOVER_MV=4200
FV_TARGET=4450
FULL_HOOK_ENABLE=1
FULL_HOOK_MAX_TEMP=495
LADDER_HOOK_ENABLE=1
CELL_SERIES=0
EOF
    fi
fi
[ -d "$MODPATH/webroot" ] && set_perm_recursive "$MODPATH/webroot" 0 0 0755 0644
set_perm "$MODPATH/service.sh" 0 0 0755
set_perm "$MODPATH/post-fs-data.sh" 0 0 0755
[ -f "$MODPATH/uninstall.sh" ] && set_perm "$MODPATH/uninstall.sh" 0 0 0755
[ -f "$MODPATH/cvchg.conf" ] && set_perm "$MODPATH/cvchg.conf" 0 0 0644
