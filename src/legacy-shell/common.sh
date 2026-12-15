#!/system/bin/sh
# 恒压充电模块公共库 (mksh / POSIX sh, 兼容 Android /system/bin/sh)
# 用法: caller 先设置 MODDIR，再执行 `. "$MODDIR/lib/common.sh"`

: "${MODDIR:=/data/adb/modules/cvchg}"
: "${VOT:=/proc/oplus-votable}"
: "${BATTDIR:=/sys/devices/virtual/oplus_chg/battery}"
: "${ADP:=/sys/devices/virtual/oplus_chg/common/adapter_power}"
: "${CPA:=/sys/class/oplus_chg/common/cpa_power}"
: "${MMI:=$BATTDIR/mmi_charging_enable}"
: "${HEADFILE:=$BATTDIR/battery_log_head}"
: "${CONTENTFILE:=$BATTDIR/battery_log_content}"
: "${CVCHG_PARAM_DIR:=/sys/module/cvchg/parameters}"
: "${UFCS_CAP_MAX:=13700}"
: "${USB_ONLINE_FILE:=/sys/class/power_supply/usb/online}"
: "${PLC_FILE:=/sys/class/oplus_chg/common/plc}"
_aimax=0
_plc_status=""
# Active module control votables (9 nodes; VOOC_DISABLE is controlled via VOOC_ENABLE while SVOOC runtime stays stock)
: "${VOT_NODES:=UFCS_CURR PPS_CURR COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE}"
# Legacy/stock SVOOC & wired votables: NEVER controlled or activated by this module;
# cleared defensively in clear_all_forces() only so handover/upgrade never leaves stock throttled.
: "${STOCK_HANDOVER_NODES:=VOOC_CURR WIRED_FCC WIRED_ICL}"
: "${HT_HOLD_FILE:=$MODDIR/logs/.ht_hold}"
: "${DRY_RUN:=0}"

log_ts() {
    date '+%F %T'
}

# Unsigned integer check (<=9 digits to prevent 32-bit mksh signed comparison overflow)
is_num() {
    case "$1" in
        ''|*[!0-9]*) return 1 ;;
        *) [ "${#1}" -le 9 ] ;;
    esac
}

# Signed integer check (optional leading '-', <=9 digits)
is_int() {
    local _v=$1
    case "$_v" in
        -*) _v=${_v#-} ;;
    esac
    is_num "$_v"
}

# Re-entrant per-process mutex based on atomic mkdir ($MODDIR/logs/.conf.lock) + stale PID reclaim.
# Serializes conf_update_keys, conf_write_default, clear_all_forces, and sync_protocol_disables across cvchg.sh & webui.sh.
_CONF_LOCK_DEPTH=0

conf_lock_acquire() {
    local lockd="${CONF_LOCK_DIR:-$MODDIR/logs/.conf.lock}"
    local parent=${lockd%/*} i=0 lp=""
    if [ "${_CONF_LOCK_DEPTH:-0}" -gt 0 ]; then
        _CONF_LOCK_DEPTH=$((_CONF_LOCK_DEPTH + 1))
        return 0
    fi
    [ -n "$parent" ] && [ "$parent" != "$lockd" ] && mkdir -p "$parent" 2>/dev/null
    while [ "$i" -lt 40 ]; do
        if mkdir "$lockd" 2>/dev/null; then
            printf '%s\n' "$$" > "$lockd/pid" 2>/dev/null
            _CONF_LOCK_DEPTH=1
            return 0
        fi
        if [ "$i" -ge 3 ]; then
            lp=""
            [ -r "$lockd/pid" ] && read -r lp < "$lockd/pid" 2>/dev/null
            trim_str "$lp"; lp=$_ts
            if [ -n "$lp" ]; then
                if ! is_num "$lp" || ! kill -0 "$lp" 2>/dev/null; then
                    if mv "$lockd" "$lockd.stale.$$" 2>/dev/null; then
                        rm -rf "$lockd.stale.$$" 2>/dev/null
                        continue
                    fi
                fi
            elif [ "$i" -ge 15 ]; then
                if mv "$lockd" "$lockd.stale.$$" 2>/dev/null; then
                    rm -rf "$lockd.stale.$$" 2>/dev/null
                    continue
                fi
            fi
        fi
        i=$((i + 1))
        sleep 0.1 2>/dev/null || sleep 1
    done
    return 1
}

conf_lock_release() {
    local lockd="${CONF_LOCK_DIR:-$MODDIR/logs/.conf.lock}" lp=""
    if [ "${_CONF_LOCK_DEPTH:-0}" -le 0 ]; then
        _CONF_LOCK_DEPTH=0
        return 0
    fi
    _CONF_LOCK_DEPTH=$((_CONF_LOCK_DEPTH - 1))
    [ "$_CONF_LOCK_DEPTH" -gt 0 ] && return 0
    [ -r "$lockd/pid" ] && read -r lp < "$lockd/pid" 2>/dev/null
    trim_str "$lp"; lp=$_ts
    if [ "$lp" = "$$" ]; then
        rm -rf "$lockd" 2>/dev/null
    fi
    return 0
}

# Unconditional lock release for signal/EXIT traps (resets re-entry depth to 0;
# removes lock directory ONLY when $lockd/pid matches $$).
conf_lock_force_release() {
    local lockd="${CONF_LOCK_DIR:-$MODDIR/logs/.conf.lock}" lp=""
    _CONF_LOCK_DEPTH=0
    [ -r "$lockd/pid" ] && read -r lp < "$lockd/pid" 2>/dev/null
    trim_str "$lp"; lp=$_ts
    if [ "$lp" = "$$" ]; then
        rm -rf "$lockd" 2>/dev/null
    fi
    return 0
}

# Zero-fork whitespace trim into global $_ts
trim_str() {
    _ts=$1
    _ts=${_ts#"${_ts%%[![:space:]]*}"}
    _ts=${_ts%"${_ts##*[![:space:]]}"}
}

# Zero-fork file read into global $_rv
read_val() {
    _rv=""
    [ -r "$1" ] && read -r _rv < "$1" 2>/dev/null
    trim_str "$_rv"
    _rv=$_ts
}

read_num_val() {
    read_val "$1"
    is_num "$_rv" || _rv=0
}

# Zero-fork read of ColorOS bypass charging (PLC) sysfs node ("status=<N>") into global $_plc_status.
# Kernel enum: 0=not_support 1=not_allow 2=disable 3=enable 4=wait 5=timeout 6=unknown
read_plc_status() {
    local _raw=""
    _plc_status=""
    [ -r "$PLC_FILE" ] || return 1
    read -r _raw < "$PLC_FILE" 2>/dev/null || return 1
    trim_str "$_raw"; _raw=$_ts
    case "$_raw" in
        status=*) _raw=${_raw#status=} ;;
    esac
    is_num "$_raw" || return 1
    _plc_status=$_raw
    return 0
}

# Returns 0 when system bypass charging (PLC) is enabled or transitioning (status 3/4).
# Fallback: if PLC_FILE is absent, inspect active PLC_VOTER on WIRED_CHARGING_DISABLE.
plc_bypass_active() {
    if read_plc_status; then
        [ "$_plc_status" = "3" ] || [ "$_plc_status" = "4" ]
        return $?
    fi
    if [ -r "$VOT/WIRED_CHARGING_DISABLE/status" ]; then
        local _l
        while IFS= read -r _l; do
            case "$_l" in
                *PLC_VOTER*en=1*) _plc_status="voter"; return 0 ;;
            esac
        done < "$VOT/WIRED_CHARGING_DISABLE/status"
    fi
    return 1
}

cvchg_loaded() {
    grep -q '^cvchg ' /proc/modules 2>/dev/null
}

cvchg_armed() {
    # LCF kretprobe 已于 v1.7.0 移除；现在"armed"= 模块已加载且钩子参数可写
    cvchg_loaded || return 1
    [ -w "$CVCHG_PARAM_DIR/full_hook" ] || [ -w "$CVCHG_PARAM_DIR/ladder_hook" ] || [ -w "$CVCHG_PARAM_DIR/warm_hook" ] || [ -w "$CVCHG_PARAM_DIR/pdo_hook" ]
}

cv_set() {
    local p="$CVCHG_PARAM_DIR/$1" want="$2" got="" _raw=""
    [ "$DRY_RUN" = "1" ] && return 0
    [ -w "$p" ] || return 1
    echo "$want" > "$p" 2>/dev/null || return 1
    if { read -r _raw < "$p"; } 2>/dev/null; then
        trim_str "$_raw"; got=$_ts
        case "$got" in
            Y|y) got=1 ;;
            N|n) got=0 ;;
        esac
        [ "$got" = "$want" ] || return 1
    fi
    return 0
}

# Unconditionally disable kernel full_hook, ladder_hook, warm_hook & pdo_hook when parameter nodes exist.
clear_kernel_hooks() {
    local p
    [ "$DRY_RUN" = "1" ] && return 0
    for p in "$CVCHG_PARAM_DIR/full_hook" "$CVCHG_PARAM_DIR/ladder_hook" "$CVCHG_PARAM_DIR/warm_hook" "$CVCHG_PARAM_DIR/pdo_hook"; do
        [ -e "$p" ] && echo 0 > "$p" 2>/dev/null || true
    done
    return 0
}

# ---- shell_back 壳温注入（仅写 shell_back 热区 emul_temp，绝不触碰 batt-therm/sys-therm/horae）----
: "${SHELL_INJECT_FILE:=$MODDIR/logs/.shell_inject}"
_SHELL_BACK_TZ=""

find_shell_back_tz() {
    local tz t
    if [ -n "$_SHELL_BACK_TZ" ] && [ -e "$_SHELL_BACK_TZ/emul_temp" ]; then
        return 0
    fi
    _SHELL_BACK_TZ=""
    for tz in /sys/class/thermal/thermal_zone*; do
        [ -d "$tz" ] || continue
        read_val "$tz/type"
        if [ "$_rv" = "shell_back" ] && [ -e "$tz/emul_temp" ]; then
            _SHELL_BACK_TZ=$tz
            return 0
        fi
    done
    return 1
}

# 注入壳温：$1 为 0.1°C 整数（范围 350..450，对应 35.0..45.0°C，写 emul_temp 单位为 m°C）
shell_temp_inject_set() {
    local val01=$1 mc got=""
    [ "$DRY_RUN" = "1" ] && return 0
    is_num "$val01" && [ "$val01" -ge 350 ] && [ "$val01" -le 450 ] || return 1
    find_shell_back_tz || return 1
    mc=$((val01 * 100))
    printf '%s\n' "$mc" > "$_SHELL_BACK_TZ/emul_temp" 2>/dev/null || return 1
    read_val "$_SHELL_BACK_TZ/temp"; got=$_rv
    [ "$got" = "$mc" ] || return 1
    mkdir -p "${SHELL_INJECT_FILE%/*}" 2>/dev/null || true
    printf '%s\n' "$val01" > "$SHELL_INJECT_FILE" 2>/dev/null || true
    return 0
}

# 撤销壳温注入：写 0 立即恢复 shell_back 真实温度（无需重启 horae）
shell_temp_inject_clear() {
    [ "$DRY_RUN" = "1" ] && return 0
    if find_shell_back_tz; then
        printf '0\n' > "$_SHELL_BACK_TZ/emul_temp" 2>/dev/null || true
    fi
    rm -f "$SHELL_INJECT_FILE" "$MODDIR/logs/.shell_inject" 2>/dev/null || true
    return 0
}

shell_temp_inject_active() {
    local mval="" got=""
    [ -f "$SHELL_INJECT_FILE" ] || return 1
    read_val "$SHELL_INJECT_FILE"; mval=$_rv
    is_num "$mval" || return 1
    if find_shell_back_tz; then
        read_val "$_SHELL_BACK_TZ/temp"; got=$_rv
        [ "$got" = "$((mval * 100))" ] && return 0
    fi
    return 1
}

vset() {
    [ "$DRY_RUN" = "1" ] && return 0
    [ -e "$1" ] || return 1
    chmod 0644 "$1" 2>/dev/null
    echo "$2" > "$1" 2>/dev/null || { chmod 0444 "$1" 2>/dev/null; return 1; }
    chmod 0444 "$1" 2>/dev/null
    read_val "$1"
    [ "$_rv" = "$2" ] || return 1
    return 0
}

set_disable_node() {
    local n=$1 v=$2 expect_act=0 cur_act="" cur_val="" rc=0
    [ "$DRY_RUN" = "1" ] && return 0
    [ -e "$VOT/$n/force_val" ] && [ -e "$VOT/$n/force_active" ] || return 1
    [ "$v" = "1" ] && expect_act=1
    conf_lock_acquire || return 1
    read_val "$VOT/$n/force_active"; cur_act=$_rv
    read_val "$VOT/$n/force_val"; cur_val=$_rv
    if [ "$cur_act" = "$expect_act" ] && [ "$cur_val" = "$v" ]; then
        conf_lock_release
        return 0
    fi
    chmod 0644 "$VOT/$n/force_active" "$VOT/$n/force_val" 2>/dev/null
    if [ "$expect_act" = "1" ]; then
        [ "$cur_act" != "0" ] && echo 0 > "$VOT/$n/force_active" 2>/dev/null
        echo "$v" > "$VOT/$n/force_val" 2>/dev/null
        echo 1 > "$VOT/$n/force_active" 2>/dev/null
    else
        echo 0 > "$VOT/$n/force_active" 2>/dev/null
        echo "$v" > "$VOT/$n/force_val" 2>/dev/null
    fi
    chmod 0444 "$VOT/$n/force_active" "$VOT/$n/force_val" 2>/dev/null
    read_val "$VOT/$n/force_val"
    [ "$_rv" = "$v" ] || rc=1
    read_val "$VOT/$n/force_active"
    [ "$_rv" = "$expect_act" ] || rc=1
    conf_lock_release
    return $rc
}

# Sync optional ColorOS PLC force-buck votable (PLC_FORCE_BUCK, cross C15-C17).
# Only affects system bypass charging (read solely in oplus_plc_protocol_enable); never alters normal charging.
sync_plc_force_buck() {
    local en=${1:-0}
    [ "$DRY_RUN" = "1" ] && return 0
    [ -e "$VOT/PLC_FORCE_BUCK/force_active" ] && [ -e "$VOT/PLC_FORCE_BUCK/force_val" ] || return 0
    if [ "$en" = "1" ]; then
        set_disable_node PLC_FORCE_BUCK 1
    else
        set_disable_node PLC_FORCE_BUCK 0
    fi
}

plc_force_buck_clear() {
    sync_plc_force_buck 0
}

plc_force_buck_active() {
    local fa="" fv=""
    [ -r "$VOT/PLC_FORCE_BUCK/force_active" ] && [ -r "$VOT/PLC_FORCE_BUCK/force_val" ] || return 1
    read_val "$VOT/PLC_FORCE_BUCK/force_active"; fa=$_rv
    read_val "$VOT/PLC_FORCE_BUCK/force_val"; fv=$_rv
    [ "$fa" = "1" ] && [ "$fv" = "1" ]
}

mmi_restore() {
    [ "$DRY_RUN" = "1" ] && return 0
    [ -e "$MMI" ] || return 1
    read_val "$MMI"
    if [ "$_rv" = "1" ]; then
        chmod 0644 "$MMI" 2>/dev/null
        return 0
    fi
    vset "$MMI" 1
    local rc=$?
    chmod 0644 "$MMI" 2>/dev/null
    return $rc
}

# Clear active module votables AND defensively clear legacy/stock handover votables
# so neither in-place upgrades nor external overrides leave stock charging blocked.
# Optional $1="keep_chg_disable": skip clearing CHG_DISABLE (preserve FAILSAFE latch).
clear_all_forces() {
    local mode=${1:-} v _locked=0 _fa="" _fv=""
    [ "$DRY_RUN" = "1" ] && return 0
    conf_lock_acquire && _locked=1
    for v in $VOT_NODES $STOCK_HANDOVER_NODES; do
        [ "$mode" = "keep_chg_disable" ] && [ "$v" = "CHG_DISABLE" ] && continue
        if [ -e "$VOT/$v/force_val" ] || [ -e "$VOT/$v/force_active" ]; then
            read_val "$VOT/$v/force_active"; _fa=$_rv
            read_val "$VOT/$v/force_val"; _fv=$_rv
            if [ "$_fa" = "0" ] && [ "$_fv" = "0" ]; then
                continue
            fi
            chmod 0644 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
            [ "$_fa" != "0" ] && echo 0 > "$VOT/$v/force_active" 2>/dev/null
            [ "$_fv" != "0" ] && echo 0 > "$VOT/$v/force_val" 2>/dev/null
            chmod 0444 "$VOT/$v/force_active" "$VOT/$v/force_val" 2>/dev/null
        fi
    done
    [ "$_locked" = "1" ] && conf_lock_release
    mmi_restore || true
}

# Usage: sync_protocol_disables <ufcs_enable> [vooc_enable] [pps_enable]
# Controls UFCS_DISABLE, VOOC_DISABLE, PPS_DISABLE (0 -> disable=1, else disable=0).
# Serialized with conf_lock_acquire to prevent concurrent chmod 0644/0444 races.
sync_protocol_disables() {
    local ufcs_en=${1:-1} vooc_en=${2:-1} pps_en=${3:-1} pair node val rc=0
    [ "$DRY_RUN" = "1" ] && return 0
    conf_lock_acquire || return 1
    for pair in "UFCS_DISABLE:$ufcs_en" "VOOC_DISABLE:$vooc_en" "PPS_DISABLE:$pps_en"; do
        node=${pair%%:*}
        val=${pair#*:}
        if [ "$val" = "0" ]; then
            set_disable_node "$node" 1 || rc=1
        else
            set_disable_node "$node" 0 || rc=1
        fi
    done
    conf_lock_release
    return $rc
}

# Fail-closed guard: only prevents disabling all 3 fast-charge protocols simultaneously.
# Forces PPS_ENABLE=1 and returns 1 when all three are 0; returns 0 otherwise.
enforce_protocol_safety() {
    if [ "$UFCS_ENABLE" = "0" ] && [ "$VOOC_ENABLE" = "0" ] && [ "$PPS_ENABLE" = "0" ]; then
        PPS_ENABLE=1
        return 1
    fi
    return 0
}

# Usage: proto_max_cap <chgtype> [cap_max] [pps_cap_max] -> sets $_proto_max_cap
proto_max_cap() {
    local chgtype=$1 cap_max=${2:-$CAP_MAX} pps_cap_max=${3:-$PPS_CAP_MAX}
    is_num "$cap_max" || cap_max=13700
    is_num "$pps_cap_max" || pps_cap_max=5000
    _proto_max_cap=$cap_max
    case "$chgtype" in
        8)
            [ "$pps_cap_max" -lt "$_proto_max_cap" ] && _proto_max_cap=$pps_cap_max
            ;;
        15)
            [ "$_proto_max_cap" -gt "$UFCS_CAP_MAX" ] && _proto_max_cap=$UFCS_CAP_MAX
            ;;
    esac
}

# Usage: cap_for_proto <chgtype> <adp_mw> <cpa_mw> [cap_max] [pps_cap_max]
# Sets $_proto_max_cap, $_proto_pow, $_proto_cap; returns 0 if power>0 & cap>0 else 1.
# Guardrail: for UFCS(15), dynamically clamps by ADAPTER_IMAX_VOTER (<=100W: any positive vote;
# >100W: votes >9100 mA to avoid stale 100W DT caps) and hard-caps at UFCS_CAP_MAX (13700 mA).
cap_for_proto() {
    local chgtype=$1 a=$2 c=$3 cap_max=${4:-$CAP_MAX} pps_cap_max=${5:-$PPS_CAP_MAX} p cap
    proto_max_cap "$chgtype" "$cap_max" "$pps_cap_max"
    _proto_pow=0
    _proto_cap=0
    is_num "$a" && is_num "$c" || return 1
    [ "$a" -gt 0 ] && [ "$c" -gt 0 ] || return 1
    p=$a
    [ "$c" -lt "$p" ] && p=$c
    cap_from_power "$p"
    cap=$_cap
    [ "$cap" -gt "$_proto_max_cap" ] && cap=$_proto_max_cap
    # UFCS：以适配器自报能力为上限（ADAPTER_IMAX_VOTER 由内核按充电头 PDO 投票）；
    # 请求超过它会让 UFCS 栈直接掉协议，最后再压一道 13700 mA 硬上限。
    if [ "$chgtype" = "15" ]; then
        read_adapter_imax
        if [ "$p" -le 100000 ]; then
            # <=100W 头：以适配器自报值为界（避免超请求掉协议）
            [ "$_aimax" -gt 0 ] && [ "$cap" -gt "$_aimax" ] && cap=$_aimax
        else
            # >100W 头：只有自报值确实 >9100 才采信，避免 DT 残留的 9100 把 150W 头钉死
            [ "$_aimax" -gt 9100 ] && [ "$cap" -gt "$_aimax" ] && cap=$_aimax
        fi
        [ "$cap" -gt 13700 ] && cap=13700
    fi
    _proto_pow=$p
    _proto_cap=$cap
    [ "$cap" -gt 0 ]
}

# 读 UFCS 适配器自报电流上限（ADAPTER_IMAX_VOTER 当前值）；零 fork，逐行读
read_adapter_imax() {
    local l
    _aimax=0
    [ -r /proc/oplus-votable/UFCS_CURR/status ] || return 0
    while IFS= read -r l; do
        case "$l" in
            *ADAPTER_IMAX_VOTER*) _aimax=${l##*v=}; break ;;
        esac
    done < /proc/oplus-votable/UFCS_CURR/status
    is_num "$_aimax" || _aimax=0
    return 0
}

# Power (mW) -> strictly monotonic 11V-bus current cap (mA) into global $_cap
cap_from_power() {
    local mw=$1 w
    is_num "$mw" || { _cap=0; return 0; }
    [ "$mw" -gt 0 ] || { _cap=0; return 0; }
    w=$(( (mw + 500) / 1000 ))
    case "$w" in
        18) _cap=1636 ;;
        20) _cap=1818 ;;
        25) _cap=2272 ;;
        30) _cap=2727 ;;
        33) _cap=3000 ;;
        40) _cap=3636 ;;
        44) _cap=4000 ;;
        45) _cap=4090 ;;
        50) _cap=4545 ;;
        55) _cap=5000 ;;
        65) _cap=5909 ;;
        67) _cap=6090 ;;
        75) _cap=6818 ;;
        80) _cap=7300 ;;
        88) _cap=8000 ;;
        100) _cap=9100 ;;
        120) _cap=10909 ;;
        150) _cap=13636 ;;
        *) _cap=$(( mw / 11 )) ;;
    esac
}

# Parse battery_log_head + battery_log_content into global $_blog (18 pipe-separated fields)
read_battery_log() {
    _blog=""
    [ -f "$HEADFILE" ] && [ -f "$CONTENTFILE" ] || return 1
    _blog=$(awk -F, '
        function col(name,   idx, v) {
            idx = h[name]
            if (idx > 0 && idx <= NF) {
                v = $idx
                gsub(/\r|[[:space:]]/, "", v)
                return v
            }
            return ""
        }
        NR == FNR {
            for (i = 1; i <= NF; i++) {
                k = $i
                gsub(/\r|[[:space:]]/, "", k)
                if (k != "") h[k] = i
            }
            next
        }
        NF > 0 {
            printf "%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s|%s\n",
                col("vbat_mv"), col("ibat_ma"), col("ui_soc"), col("batt_soc"),
                col("batt_temp"), col("shell_temp"), col("wired_online"), col("charge_type"),
                col("wired_vbus_mv"), col("wired_ibus_ma"), col("fv_mv"), col("fcc_ma"),
                col("wired_icl_ma"), col("mmi_chg"), col("batt_rm"), col("batt_fcc"),
                col("batt_soh"), col("adapter_id")
            exit
        }
    ' "$HEADFILE" "$CONTENTFILE" 2>/dev/null)
    [ -n "$_blog" ] || return 1
    return 0
}

# Zero-fork extraction of batt_temp (5th field of read_battery_log) into global $_batt_temp.
read_batt_temp() {
    local _f1 _f2 _f3 _f4 _rest
    _batt_temp=""
    read_battery_log || return 1
    IFS='|' read -r _f1 _f2 _f3 _f4 _batt_temp _rest <<EOF
$_blog
EOF
    is_int "$_batt_temp" || { _batt_temp=""; return 1; }
    return 0
}

ht_hold_set() {
    local d=${HT_HOLD_FILE%/*}
    [ -n "$d" ] && [ "$d" != "$HT_HOLD_FILE" ] && mkdir -p "$d" 2>/dev/null
    : > "$HT_HOLD_FILE" 2>/dev/null
}

ht_hold_clear() {
    rm -f "$HT_HOLD_FILE" 2>/dev/null
}

ht_hold_exists() {
    [ -f "$HT_HOLD_FILE" ]
}

# Read-only hysteresis check: ht_hold_is_active [temp_01] [max_temp] [resume_temp]
# Returns 0 when high-temp hold is active, 1 otherwise.
ht_hold_is_active() {
    local t=$1 max_t=${2:-${ENGAGE_MAX_TEMP:-500}} res_t=${3:-${ENGAGE_RESUME_TEMP:-480}}
    is_num "$max_t" || max_t=500
    is_num "$res_t" || res_t=480
    if [ -z "$t" ]; then
        if read_batt_temp; then
            t=$_batt_temp
        else
            t=""
        fi
    fi
    if is_int "$t"; then
        [ "$t" -ge "$max_t" ] && return 0
        ht_hold_exists && [ "$t" -gt "$res_t" ] && return 0
        return 1
    fi
    ht_hold_exists && return 0
    return 1
}

conf_set_defaults() {
    THERMAL_TARGET=450
    DERATE_FLOOR_MA=910
    SHELL_TEMP_INJECT=0
    SHELL_TEMP_INJECT_VAL=360
    BYPASS_FORCE_BUCK=0
    ENGAGE_MAX_TEMP=500
    ENGAGE_RESUME_TEMP=480
    UFCS_ENABLE=1
    VOOC_ENABLE=1
    PPS_ENABLE=1
    CAP_MAX=13700
    PPS_CAP_MAX=5000
    SOC_CV_ONLY=85
    VBAT_CV_ONLY=4560
    SETPOINT=4560
    PPS_SETPOINT=4550
    VOLT_MAX=4565
    WARN_ZONE=4500
    STOP_ZONE=4530
    HARD_RED=4570
    FAILSAFE=4575
    FULL_HOOK_ENABLE=0
    FULL_HOOK_MAX_TEMP=500
    LADDER_HOOK_ENABLE=1
    LADDER_MV_MARGIN=15
    FAILSAFE_HOLD_TICKS=3
    FAILSAFE_RECOVER_MV=4200
    FV_TARGET=4560
    TIMER_RESET_ENABLE=1
    TIMER_RESET_INTERVAL=180
    TIMER_RESET_SOC=80
    TIMER_RESET_MAX=8
    TIMER_RESET_PULSE_MS=2000
    TIMER_RESET_VBAT_MARGIN=50
    MAX_REENGAGE=3
    KP=2
    KI=1
    KD=6
    TERM_CURR=1100
    RAMP_COARSE_MA=500
    RAMP_COARSE_BELOW_PCT=85
    TERM_SOC=100
    TERM_COUNT=3
    GAUGE_RATE=1000
    VOTABLE_DIV=${DEFAULT_VOTABLE_DIV:-1}
}

# Assign one of the 42 supported cvchg.conf keys after type validation.
# On error sets _conf_err_code & _conf_err_detail.
conf_set_var() {
    local k=$1 v=$2
    _conf_err_code=""
    _conf_err_detail=""
    case "$k" in
        UFCS_ENABLE|VOOC_ENABLE|PPS_ENABLE|TIMER_RESET_ENABLE|FULL_HOOK_ENABLE|LADDER_HOOK_ENABLE|SHELL_TEMP_INJECT|BYPASS_FORCE_BUCK)
            case "$v" in
                0) eval "$k=0"; return 0 ;;
                1) eval "$k=1"; return 0 ;;
                *) _conf_err_code=invalid_value; _conf_err_detail=$k; return 1 ;;
            esac
            ;;
        THERMAL_TARGET|DERATE_FLOOR_MA|SHELL_TEMP_INJECT_VAL|ENGAGE_MAX_TEMP|ENGAGE_RESUME_TEMP|CAP_MAX|PPS_CAP_MAX|SOC_CV_ONLY|VBAT_CV_ONLY|SETPOINT|PPS_SETPOINT|VOLT_MAX|WARN_ZONE|STOP_ZONE|HARD_RED|FAILSAFE|FAILSAFE_HOLD_TICKS|FAILSAFE_RECOVER_MV|FV_TARGET|FULL_HOOK_MAX_TEMP|LADDER_MV_MARGIN|TIMER_RESET_INTERVAL|TIMER_RESET_SOC|TIMER_RESET_MAX|TIMER_RESET_PULSE_MS|TIMER_RESET_VBAT_MARGIN|MAX_REENGAGE|KP|KI|KD|TERM_CURR|TERM_SOC|RAMP_COARSE_MA|RAMP_COARSE_BELOW_PCT|TERM_COUNT|GAUGE_RATE|VOTABLE_DIV)
            is_num "$v" || { _conf_err_code=invalid_value; _conf_err_detail=$k; return 1; }
            eval "$k=$v"
            return 0
            ;;
        *)
            _conf_err_code=unknown_key
            _conf_err_detail=$k
            return 1
            ;;
    esac
}

conf_parse_file() {
    local f=$1 k v
    conf_set_defaults
    if [ -n "$f" ] && [ -f "$f" ]; then
        while IFS='=' read -r k v || [ -n "$k" ]; do
            k=${k%%#*}
            trim_str "$k"; k=$_ts
            [ -n "$k" ] || continue
            v=${v%%#*}
            trim_str "$v"; v=$_ts
            conf_set_var "$k" "$v" || true
        done < "$f"
    fi

    [ "$THERMAL_TARGET" -lt 300 ] || [ "$THERMAL_TARGET" -gt 500 ] && THERMAL_TARGET=450
    if [ "$DERATE_FLOOR_MA" -lt 300 ] || [ "$DERATE_FLOOR_MA" -gt 2000 ]; then DERATE_FLOOR_MA=910; fi
    case "$SHELL_TEMP_INJECT" in 0|1) ;; *) SHELL_TEMP_INJECT=0 ;; esac
    if [ "$SHELL_TEMP_INJECT_VAL" -lt 350 ] || [ "$SHELL_TEMP_INJECT_VAL" -gt 450 ]; then SHELL_TEMP_INJECT_VAL=360; fi
    case "$BYPASS_FORCE_BUCK" in 0|1) ;; *) BYPASS_FORCE_BUCK=0 ;; esac

    [ "$ENGAGE_MAX_TEMP" -gt 500 ] && ENGAGE_MAX_TEMP=500
    [ "$ENGAGE_MAX_TEMP" -lt 350 ] && ENGAGE_MAX_TEMP=500
    if [ "$ENGAGE_RESUME_TEMP" -lt 300 ] || [ "$ENGAGE_RESUME_TEMP" -ge "$ENGAGE_MAX_TEMP" ]; then
        ENGAGE_RESUME_TEMP=$((ENGAGE_MAX_TEMP - 20))
    fi

    if [ "$CAP_MAX" -lt 500 ] || [ "$CAP_MAX" -gt 13700 ]; then CAP_MAX=13700; fi
    if [ "$PPS_CAP_MAX" -lt 500 ] || [ "$PPS_CAP_MAX" -gt 5000 ]; then PPS_CAP_MAX=5000; fi
    if [ "$SOC_CV_ONLY" -gt 100 ]; then SOC_CV_ONLY=85; fi
    if [ "$VBAT_CV_ONLY" -lt 4000 ] || [ "$VBAT_CV_ONLY" -gt 4600 ]; then VBAT_CV_ONLY=4560; fi

    if [ "$SETPOINT" -lt 4300 ] || [ "$SETPOINT" -gt 4585 ]; then SETPOINT=4560; fi
    if [ "$PPS_SETPOINT" -lt 4200 ] || [ "$PPS_SETPOINT" -gt 4590 ]; then PPS_SETPOINT=4550; fi
    if [ "$VOLT_MAX" -lt "$SETPOINT" ] || [ "$VOLT_MAX" -gt 4600 ]; then
        VOLT_MAX=$((SETPOINT + 5))
        [ "$VOLT_MAX" -gt 4600 ] && VOLT_MAX=4600
    fi
    if [ "$STOP_ZONE" -lt 4201 ] || [ "$STOP_ZONE" -ge "$SETPOINT" ]; then STOP_ZONE=$((SETPOINT - 30)); fi
    if [ "$WARN_ZONE" -lt 4200 ] || [ "$WARN_ZONE" -ge "$STOP_ZONE" ]; then
        WARN_ZONE=$((STOP_ZONE - 30))
        [ "$WARN_ZONE" -lt 4200 ] && WARN_ZONE=4200
    fi
    if [ "$FAILSAFE_RECOVER_MV" -lt 3800 ] || [ "$FAILSAFE_RECOVER_MV" -gt "$WARN_ZONE" ]; then FAILSAFE_RECOVER_MV=4200; fi
    if [ "$HARD_RED" -le "$SETPOINT" ] || [ "$HARD_RED" -gt 4595 ]; then HARD_RED=$((SETPOINT + 10)); fi
    if [ "$FAILSAFE" -le "$HARD_RED" ] || [ "$FAILSAFE" -gt 4600 ]; then FAILSAFE=$((HARD_RED + 5)); fi
    if [ "$FAILSAFE_HOLD_TICKS" -lt 1 ] || [ "$FAILSAFE_HOLD_TICKS" -gt 10 ]; then FAILSAFE_HOLD_TICKS=3; fi
    if [ "$FV_TARGET" -lt 4000 ] || [ "$FV_TARGET" -gt 4600 ]; then FV_TARGET=$SETPOINT; fi
    if [ "$LADDER_MV_MARGIN" -lt 0 ] || [ "$LADDER_MV_MARGIN" -gt 40 ]; then LADDER_MV_MARGIN=15; fi
    if [ "$FULL_HOOK_MAX_TEMP" -lt 300 ] || [ "$FULL_HOOK_MAX_TEMP" -gt 500 ]; then FULL_HOOK_MAX_TEMP=500; fi
    if [ "$RAMP_COARSE_MA" -lt 0 ] || [ "$RAMP_COARSE_MA" -gt 2000 ]; then RAMP_COARSE_MA=500; fi
    if [ "$RAMP_COARSE_BELOW_PCT" -lt 0 ] || [ "$RAMP_COARSE_BELOW_PCT" -gt 100 ]; then RAMP_COARSE_BELOW_PCT=85; fi

    # 跨键兜底规则（兼容手改 conf；WebUI 写入侧由 conf_validate_vars 显式报错拦截）
    #  a) FV_MAX(框架满充点) 必须 >= 模块恒压目标，否则框架会在 SETPOINT 之下提前判满
    if [ "$FV_TARGET" -lt "$SETPOINT" ]; then FV_TARGET=$SETPOINT; fi
    #  b) 阶梯钩子关闭时三方 PPS 的 DT 末档(4500)仍在：目标压回 4480，避免撞 4500 掉压
    if [ "$LADDER_HOOK_ENABLE" != "1" ] && [ "$PPS_SETPOINT" -gt 4490 ]; then PPS_SETPOINT=4480; fi

    if [ "$TIMER_RESET_INTERVAL" -lt 30 ] || [ "$TIMER_RESET_INTERVAL" -gt 3600 ]; then TIMER_RESET_INTERVAL=180; fi
    if [ "$TIMER_RESET_SOC" -lt 1 ] || [ "$TIMER_RESET_SOC" -gt 100 ]; then TIMER_RESET_SOC=80; fi
    if [ "$TIMER_RESET_MAX" -lt 0 ] || [ "$TIMER_RESET_MAX" -gt 20 ]; then TIMER_RESET_MAX=8; fi
    if [ "$TIMER_RESET_PULSE_MS" -lt 1000 ] || [ "$TIMER_RESET_PULSE_MS" -gt 5000 ]; then TIMER_RESET_PULSE_MS=2000; fi
    if [ "$TIMER_RESET_VBAT_MARGIN" -lt 0 ] || [ "$TIMER_RESET_VBAT_MARGIN" -gt 200 ]; then TIMER_RESET_VBAT_MARGIN=50; fi
    if [ "$MAX_REENGAGE" -gt 10 ]; then MAX_REENGAGE=3; fi

    if [ "$KP" -gt 100 ]; then KP=2; fi
    if [ "$KI" -gt 100 ]; then KI=1; fi
    if [ "$KD" -gt 100 ]; then KD=6; fi
    if [ "$TERM_CURR" -lt 100 ] || [ "$TERM_CURR" -gt 3000 ]; then TERM_CURR=1100; fi
    if [ "$TERM_SOC" -lt 90 ] || [ "$TERM_SOC" -gt 100 ]; then TERM_SOC=100; fi
    if [ "$TERM_COUNT" -lt 1 ] || [ "$TERM_COUNT" -gt 10 ]; then TERM_COUNT=3; fi
    if [ "$GAUGE_RATE" -lt 100 ] || [ "$GAUGE_RATE" -gt 1000 ]; then GAUGE_RATE=1000; fi
    if [ "$VOTABLE_DIV" -lt 1 ] || [ "$VOTABLE_DIV" -gt 10 ]; then VOTABLE_DIV=${DEFAULT_VOTABLE_DIV:-1}; fi
    return 0
}

# Strictly validate loaded 42 config variables without mutating them.
# Returns 0 on success; on failure returns 1 and sets $_conf_err_code / $_conf_err_detail.
conf_validate_vars() {
    _conf_err_code=""
    _conf_err_detail=""
    case "$UFCS_ENABLE" in
        0|1) ;;
        *) _conf_err_code=invalid_value; _conf_err_detail=UFCS_ENABLE; return 1 ;;
    esac
    case "$VOOC_ENABLE" in
        0|1) ;;
        *) _conf_err_code=invalid_value; _conf_err_detail=VOOC_ENABLE; return 1 ;;
    esac
    case "$PPS_ENABLE" in
        0|1) ;;
        *) _conf_err_code=invalid_value; _conf_err_detail=PPS_ENABLE; return 1 ;;
    esac
    if [ "$UFCS_ENABLE" = "0" ] && [ "$VOOC_ENABLE" = "0" ] && [ "$PPS_ENABLE" = "0" ]; then
        _conf_err_code=all_protocols_disabled
        _conf_err_detail="UFCS_ENABLE,VOOC_ENABLE,PPS_ENABLE"
        return 1
    fi
    case "$TIMER_RESET_ENABLE" in
        0|1) ;;
        *) _conf_err_code=invalid_value; _conf_err_detail=TIMER_RESET_ENABLE; return 1 ;;
    esac
    case "$FULL_HOOK_ENABLE" in
        0|1) ;;
        *) _conf_err_code=invalid_value; _conf_err_detail=FULL_HOOK_ENABLE; return 1 ;;
    esac
    case "$LADDER_HOOK_ENABLE" in
        0|1) ;;
        *) _conf_err_code=invalid_value; _conf_err_detail=LADDER_HOOK_ENABLE; return 1 ;;
    esac
    case "$SHELL_TEMP_INJECT" in
        0|1) ;;
        *) _conf_err_code=invalid_value; _conf_err_detail=SHELL_TEMP_INJECT; return 1 ;;
    esac
    case "$BYPASS_FORCE_BUCK" in
        0|1) ;;
        *) _conf_err_code=invalid_value; _conf_err_detail=BYPASS_FORCE_BUCK; return 1 ;;
    esac

    if ! is_num "$THERMAL_TARGET" || [ "$THERMAL_TARGET" -lt 300 ] || [ "$THERMAL_TARGET" -gt 500 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=THERMAL_TARGET; return 1
    fi
    if ! is_num "$DERATE_FLOOR_MA" || [ "$DERATE_FLOOR_MA" -lt 300 ] || [ "$DERATE_FLOOR_MA" -gt 2000 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=DERATE_FLOOR_MA; return 1
    fi
    if ! is_num "$SHELL_TEMP_INJECT_VAL" || [ "$SHELL_TEMP_INJECT_VAL" -lt 350 ] || [ "$SHELL_TEMP_INJECT_VAL" -gt 450 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=SHELL_TEMP_INJECT_VAL; return 1
    fi
    if ! is_num "$ENGAGE_MAX_TEMP" || ! is_num "$ENGAGE_RESUME_TEMP" || \
       [ "$ENGAGE_MAX_TEMP" -lt 350 ] || [ "$ENGAGE_MAX_TEMP" -gt 500 ] || \
       [ "$ENGAGE_RESUME_TEMP" -lt 300 ] || [ "$ENGAGE_RESUME_TEMP" -ge "$ENGAGE_MAX_TEMP" ]; then
        _conf_err_code=invalid_temp_bounds; _conf_err_detail=ENGAGE_TEMP; return 1
    fi
    if ! is_num "$FULL_HOOK_MAX_TEMP" || [ "$FULL_HOOK_MAX_TEMP" -lt 300 ] || [ "$FULL_HOOK_MAX_TEMP" -gt 500 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=FULL_HOOK_MAX_TEMP; return 1
    fi

    if ! is_num "$CAP_MAX" || [ "$CAP_MAX" -lt 500 ] || [ "$CAP_MAX" -gt 13700 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=CAP_MAX; return 1
    fi
    if ! is_num "$PPS_CAP_MAX" || [ "$PPS_CAP_MAX" -lt 500 ] || [ "$PPS_CAP_MAX" -gt 5000 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=PPS_CAP_MAX; return 1
    fi
    if ! is_num "$SOC_CV_ONLY" || ! is_num "$VBAT_CV_ONLY" || \
       [ "$SOC_CV_ONLY" -gt 100 ] || [ "$VBAT_CV_ONLY" -lt 4000 ] || [ "$VBAT_CV_ONLY" -gt 4600 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=CV_ONLY; return 1
    fi
    if ! is_num "$SETPOINT" || [ "$SETPOINT" -lt 4300 ] || [ "$SETPOINT" -gt 4585 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=SETPOINT; return 1
    fi
    if ! is_num "$PPS_SETPOINT" || [ "$PPS_SETPOINT" -lt 4200 ] || [ "$PPS_SETPOINT" -gt 4590 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=PPS_SETPOINT; return 1
    fi
    if [ "$LADDER_HOOK_ENABLE" != "1" ] && [ "$PPS_SETPOINT" -gt 4490 ]; then
        _conf_err_code=pps_sp_needs_ladder; _conf_err_detail=PPS_SETPOINT; return 1
    fi
    if ! is_num "$VOLT_MAX" || [ "$VOLT_MAX" -lt "$SETPOINT" ] || [ "$VOLT_MAX" -gt 4600 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=VOLT_MAX; return 1
    fi
    if ! is_num "$STOP_ZONE" || [ "$STOP_ZONE" -lt 4201 ] || [ "$STOP_ZONE" -ge "$SETPOINT" ]; then
        _conf_err_code=invalid_value; _conf_err_detail=STOP_ZONE; return 1
    fi
    if ! is_num "$WARN_ZONE" || [ "$WARN_ZONE" -lt 4200 ] || [ "$WARN_ZONE" -ge "$STOP_ZONE" ]; then
        _conf_err_code=invalid_value; _conf_err_detail=WARN_ZONE; return 1
    fi
    if ! is_num "$HARD_RED" || [ "$HARD_RED" -le "$SETPOINT" ] || [ "$HARD_RED" -gt 4595 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=HARD_RED; return 1
    fi
    if ! is_num "$FAILSAFE" || [ "$FAILSAFE" -le "$HARD_RED" ] || [ "$FAILSAFE" -gt 4600 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=FAILSAFE; return 1
    fi
    if ! is_num "$FAILSAFE_HOLD_TICKS" || [ "$FAILSAFE_HOLD_TICKS" -lt 1 ] || [ "$FAILSAFE_HOLD_TICKS" -gt 10 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=FAILSAFE_HOLD_TICKS; return 1
    fi
    if ! is_num "$FAILSAFE_RECOVER_MV" || [ "$FAILSAFE_RECOVER_MV" -lt 3800 ] || [ "$FAILSAFE_RECOVER_MV" -gt "$WARN_ZONE" ]; then
        _conf_err_code=invalid_value; _conf_err_detail=FAILSAFE_RECOVER_MV; return 1
    fi
    if ! is_num "$LADDER_MV_MARGIN" || [ "$LADDER_MV_MARGIN" -lt 0 ] || [ "$LADDER_MV_MARGIN" -gt 40 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=LADDER_MV_MARGIN; return 1
    fi
    if ! is_num "$FV_TARGET" || [ "$FV_TARGET" -lt 4000 ] || [ "$FV_TARGET" -gt 4600 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=FV_TARGET; return 1
    fi
    if [ "$FV_TARGET" -lt "$SETPOINT" ]; then
        _conf_err_code=fv_lt_setpoint; _conf_err_detail=FV_TARGET; return 1
    fi
    if ! is_num "$TIMER_RESET_INTERVAL" || ! is_num "$TIMER_RESET_SOC" || ! is_num "$TIMER_RESET_MAX" || \
       ! is_num "$TIMER_RESET_PULSE_MS" || ! is_num "$TIMER_RESET_VBAT_MARGIN" || \
       [ "$TIMER_RESET_INTERVAL" -lt 30 ] || [ "$TIMER_RESET_INTERVAL" -gt 3600 ] || \
       [ "$TIMER_RESET_SOC" -lt 1 ] || [ "$TIMER_RESET_SOC" -gt 100 ] || \
       [ "$TIMER_RESET_MAX" -lt 0 ] || [ "$TIMER_RESET_MAX" -gt 20 ] || \
       [ "$TIMER_RESET_PULSE_MS" -lt 1000 ] || [ "$TIMER_RESET_PULSE_MS" -gt 5000 ] || \
       [ "$TIMER_RESET_VBAT_MARGIN" -lt 0 ] || [ "$TIMER_RESET_VBAT_MARGIN" -gt 200 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=TIMER_RESET; return 1
    fi
    if ! is_num "$MAX_REENGAGE" || [ "$MAX_REENGAGE" -gt 10 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=MAX_REENGAGE; return 1
    fi
    if ! is_num "$KP" || ! is_num "$KI" || ! is_num "$KD" || \
       [ "$KP" -gt 100 ] || [ "$KI" -gt 100 ] || [ "$KD" -gt 100 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=PID; return 1
    fi
    if ! is_num "$TERM_CURR" || ! is_num "$TERM_SOC" || ! is_num "$TERM_COUNT" || \
       [ "$TERM_CURR" -lt 100 ] || [ "$TERM_CURR" -gt 3000 ] || \
       [ "$TERM_SOC" -lt 90 ] || [ "$TERM_SOC" -gt 100 ] || \
       [ "$TERM_COUNT" -lt 1 ] || [ "$TERM_COUNT" -gt 10 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=TERM; return 1
    fi
    if ! is_num "$RAMP_COARSE_MA" || [ "$RAMP_COARSE_MA" -lt 0 ] || [ "$RAMP_COARSE_MA" -gt 2000 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=RAMP_COARSE_MA; return 1
    fi
    if ! is_num "$RAMP_COARSE_BELOW_PCT" || [ "$RAMP_COARSE_BELOW_PCT" -lt 0 ] || [ "$RAMP_COARSE_BELOW_PCT" -gt 100 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=RAMP_COARSE_BELOW_PCT; return 1
    fi
    if ! is_num "$GAUGE_RATE" || ! is_num "$VOTABLE_DIV" || \
       [ "$GAUGE_RATE" -lt 100 ] || [ "$GAUGE_RATE" -gt 1000 ] || \
       [ "$VOTABLE_DIV" -lt 1 ] || [ "$VOTABLE_DIV" -gt 10 ]; then
        _conf_err_code=invalid_value; _conf_err_detail=LOWLEVEL; return 1
    fi
    return 0
}

# Atomic in-place updater for cvchg.conf: preserves comments, blank lines,
# formatting, unknown keys, and untouched keys. Serialized via conf_lock_acquire.
# Args: "KEY=VAL" sets active line; "!KEY=VAL" comments out line as "# KEY=VAL".
conf_update_keys() {
    [ $# -gt 0 ] || return 0
    local dst=${CONF:-$MODDIR/cvchg.conf} src tmp arg payload="" rc=0
    conf_lock_acquire || return 1
    src=$dst
    tmp="$dst.tmp.$$"
    [ -f "$src" ] || src="/dev/null"
    for arg in "$@"; do
        case "$arg" in
            !*) payload="${payload}${arg}
" ;;
            *)  payload="${payload}+${arg}
" ;;
        esac
    done
    if ! _CONF_PATCH="$payload" awk '
function ltrim(s) {
    sub(/^[[:space:]]+/, "", s)
    return s
}
function trim(s) {
    gsub(/^[[:space:]]+|[[:space:]]+$/, "", s)
    return s
}
BEGIN {
    n_upd = 0
    n_raw = split(ENVIRON["_CONF_PATCH"], raw_args, "\n")
    for (a = 1; a <= n_raw; a++) {
        arg = raw_args[a]
        if (arg == "") continue
        if (substr(arg, 1, 1) == "!") {
            spec = substr(arg, 2)
            eq = index(spec, "=")
            if (eq > 0) {
                k = substr(spec, 1, eq - 1)
                cmt[k] = substr(spec, eq + 1)
                delete upd[k]
            }
        } else if (substr(arg, 1, 1) == "+") {
            spec = substr(arg, 2)
            eq = index(spec, "=")
            if (eq > 0) {
                k = substr(spec, 1, eq - 1)
                if (!(k in upd)) {
                    order[++n_upd] = k
                }
                upd[k] = substr(spec, eq + 1)
                delete cmt[k]
            }
        }
    }
    n_lines = 0
}
{
    raw = $0
    sub(/\r$/, "", raw)
    n_lines++
    lines[n_lines] = raw
    s = ltrim(raw)
    if (substr(s, 1, 1) == "#") {
        rest = ltrim(substr(s, 2))
        eq = index(rest, "=")
        if (eq > 0) {
            k = trim(substr(rest, 1, eq - 1))
            if (k ~ /^[A-Z][A-Z0-9_]*$/) {
                line_key[n_lines] = k
                line_act[n_lines] = 0
                if (!(k in cmt_idx)) cmt_idx[k] = n_lines
            }
        }
    } else {
        eq = index(s, "=")
        if (eq > 0) {
            k = trim(substr(s, 1, eq - 1))
            if (k ~ /^[A-Z][A-Z0-9_]*$/) {
                line_key[n_lines] = k
                line_act[n_lines] = 1
                act_idx[k] = n_lines
            }
        }
    }
}
END {
    for (k in upd) {
        if (k in act_idx) target[k] = act_idx[k]
        else if (k in cmt_idx) target[k] = cmt_idx[k]
    }
    for (k in cmt) {
        if (k in act_idx) target[k] = act_idx[k]
        else if (k in cmt_idx) target[k] = cmt_idx[k]
    }
    for (i = 1; i <= n_lines; i++) {
        k = (i in line_key) ? line_key[i] : ""
        if (k != "" && (k in upd)) {
            if (i == target[k]) {
                print k "=" upd[k]
                emitted[k] = 1
            } else if (line_act[i]) {
                print "# " lines[i]
            } else {
                print lines[i]
            }
        } else if (k != "" && (k in cmt)) {
            if (i == target[k] || line_act[i]) {
                print "# " k "=" cmt[k]
            } else {
                print lines[i]
            }
        } else {
            print lines[i]
        }
    }
    for (j = 1; j <= n_upd; j++) {
        k = order[j]
        if ((k in upd) && !(k in emitted)) {
            print k "=" upd[k]
        }
    }
}
' "$src" > "$tmp" || [ ! -s "$tmp" ]; then
        rm -f "$tmp"
        rc=1
    else
        chmod 0644 "$tmp" 2>/dev/null
        if ! mv -f "$tmp" "$dst"; then
            rm -f "$tmp"
            rc=1
        fi
    fi
    conf_lock_release
    return $rc
}

# Write the canonical 42-key default cvchg.conf atomically to [file].
conf_write_default() {
    local dst=${1:-${CONF:-$MODDIR/cvchg.conf}} tmp rc=0
    conf_lock_acquire || return 1
    tmp="$dst.tmp.$$"
    if ! cat <<'EOF' > "$tmp"; then
# cvchg 配置（service.sh 会将其作为 CONF 传给 cvchg.sh）
# 说明：仅接管 UFCS(15) 与 PPS(8) 恒压/闭环温控调流；SVOOC(14) 激活时旁路交还原厂控制。
# 修改后通常 1~2s 热重载生效（通过 WebUI 保存自动同步）；
# 协议开关（UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE）切换后需物理重新拔插充电器生效，三者不可全关。

THERMAL_TARGET=450
UFCS_ENABLE=1
VOOC_ENABLE=1
PPS_ENABLE=1
SOC_CV_ONLY=85
VBAT_CV_ONLY=4560
FAILSAFE_HOLD_TICKS=3

# ---- 智能温控（闭环）：将充电中的电池温度稳定在 THERMAL_TARGET ----
# 按滑动窗口归一化温升速率计算预测温度，温和提前收放电流上限（不交出控制权）。
# THERMAL_TARGET=450   # 目标温度（0.1°C；450=45.0°C；范围 300..500）
# DERATE_FLOOR_MA=910  # 温控允许的最低电流上限（mA；范围 300..2000）

# ---- 壳温注入（可选，默认关闭；仅写 shell_back/emul_temp，高温/拔线/退出自动写 0 还原）----
# 规避高目标温下壳温高出电芯 1~2°C 撞破 50°C WARM 门槛掉 5V；下限 350 满足内核 |壳温-电芯温|<=14.9°C 校验。
# SHELL_TEMP_INJECT=0
# SHELL_TEMP_INJECT_VAL=360  # 注入壳温（0.1°C；360=36.0°C；范围 350..450）

# ---- 系统旁路供电增强（可选，默认关闭；仅影响 ColorOS 旁路充电，不影响正常快充）----
# 1=向 PLC_FORCE_BUCK 投票强制旁路走 5V Buck 0W 真断充（避免三方 UFCS/PPS 在 <=95% 电量走 CP 策略继续慢充）；
# 代价：旁路期间输入功率上限约 5V/2A(10W)，高负载游戏可能小幅掉电。
# BYPASS_FORCE_BUCK=0

# ---- 50°C 高温退回原厂（滞回窗口；单位 0.1°C）----
# ENGAGE_MAX_TEMP=500
# ENGAGE_RESUME_TEMP=480

# ---- 协议电流上限 & 重接管（CAP_MAX 全局 500..13700；PPS<=PPS_CAP_MAX）----
# UFCS 依 ADAPTER_IMAX_VOTER 与实测功率动态封顶（100W 头约 9100 mA，150W 头可达 13636 mA）。
# CAP_MAX=13700
# PPS_CAP_MAX=5000
# MAX_REENGAGE=3

# ---- 恒压目标与过压保护（单芯 mV；2S 电池整包功率 = 2 * 单芯）----
# SETPOINT=4560
# PPS_SETPOINT=4550      # 三方 PPS 目标（开启 LADDER_HOOK_ENABLE=1 时可达 4560，默认 4550 留足过压裕量；关闭时须 <=4490）
# VOLT_MAX=4565
# WARN_ZONE=4500
# STOP_ZONE=4530
# HARD_RED=4570
# FAILSAFE=4575
# FAILSAFE_RECOVER_MV=4200
# FV_TARGET=4560         # FV_MAX 写入值（必须 >= SETPOINT）

# ---- 内核钩子（需 cvchg.ko；仅 ENGAGE 接管期、非高温、非 failsafe 时置 1，其余态一律清 0）----
# FULL_HOOK_ENABLE=0     # 1=接管期拦截内核 CHG_FULL_VOTER/CHG_FULL_COOL_VOTER 满充票
# FULL_HOOK_MAX_TEMP=500 # 钩子温度安全阀（0.1°C；>=此值立即关钩子，范围 300..500）
# LADDER_HOOK_ENABLE=1   # 1=接管期改写三方 PPS/UFCS 阶梯曲线末档 target_vbat
# LADDER_MV_MARGIN=15    # 阶梯末档 = min(eff_setpoint + margin, FAILSAFE-5)（PPS 默认 4565mV / UFCS 4570mV，钳在 4400..4590）

# ---- Timer Reset 防 270min 超时断充（仅 UFCS 有效，禁止对 PPS 触发）----
# 触发前先撤 UFCS_CURR 并临时置 VOOC_DISABLE=1（结束后恢复），防双协议头切 SVOOC。
# TIMER_RESET_ENABLE=1
# TIMER_RESET_INTERVAL=180
# TIMER_RESET_SOC=80
# TIMER_RESET_MAX=8
# TIMER_RESET_PULSE_MS=2000
# TIMER_RESET_VBAT_MARGIN=50

# ---- 起始粗调爬升 ----
# 目标电流低于 cap 的 RAMP_COARSE_BELOW_PCT% 且端压低于恒压目标 120mV 以上时，每拍步进 RAMP_COARSE_MA mA。
# RAMP_COARSE_MA=500
# RAMP_COARSE_BELOW_PCT=85

# ---- 进阶控制参数（PID / 满充终止 / 底层频率）----
# KP=2
# KI=1
# KD=6
# TERM_CURR=1100
# TERM_SOC=100
# TERM_COUNT=3
# GAUGE_RATE=1000
# VOTABLE_DIV=1
EOF
        rm -f "$tmp"
        rc=1
    else
        chmod 0644 "$tmp" 2>/dev/null
        if ! mv -f "$tmp" "$dst"; then
            rm -f "$tmp"
            rc=1
        fi
    fi
    conf_lock_release
    return $rc
}

# Usage: find_module_pids [moddir] -> sets SVC_PID ZW_PID CW_PID (0 if absent)
find_module_pids() {
    local md=${1:-$MODDIR} pvals
    SVC_PID=0; ZW_PID=0; CW_PID=0
    pvals=$( { ps -A -o pid,cmdline 2>/dev/null || ps -A -o pid,args 2>/dev/null; } | awk -v md="$md" '
        BEGIN { s=0; z=0; c=0 }
        index($0, md "/service.sh")                              && s==0 { s=$1 }
        index($0, md "/bin/cvchg.sh")                            && z==0 { z=$1 }
        (index($0, md "/bin/charger_wait") || $2 == "charger_wait") && c==0 { c=$1 }
        END { printf "%s|%s|%s\n", s, z, c }
    ')
    IFS='|' read -r SVC_PID ZW_PID CW_PID <<EOF
$pvals
EOF
    is_num "$SVC_PID" || SVC_PID=0
    is_num "$ZW_PID" || ZW_PID=0
    is_num "$CW_PID" || CW_PID=0
}

# Usage: kill_module_procs <all|children> [moddir]
# Signals matching module processes (TERM -> wait up to 3s -> KILL), excluding $$.
kill_module_procs() {
    local scope=${1:-all} md=${2:-$MODDIR} pids sig i=0
    for sig in TERM KILL; do
        pids=$( { ps -A -o pid,cmdline 2>/dev/null || ps -A -o pid,args 2>/dev/null; } | awk -v md="$md" -v sc="$scope" -v self="$$" '
            $1 == self { next }
            index($0, md "/bin/cvchg.sh") || index($0, md "/bin/charger_wait") || $2 == "charger_wait" { print $1; next }
            sc == "all" && index($0, md "/service.sh") { print $1 }
        ')
        [ -n "$pids" ] || return 0
        kill -"$sig" $pids 2>/dev/null
        [ "$sig" = "KILL" ] && break
        i=0
        while [ "$i" -lt 15 ]; do
            find_module_pids "$md"
            if [ "$scope" = "children" ]; then
                [ "$ZW_PID" = "0" ] && [ "$CW_PID" = "0" ] && return 0
            else
                [ "$SVC_PID" = "0" ] && [ "$ZW_PID" = "0" ] && [ "$CW_PID" = "0" ] && return 0
            fi
            i=$((i + 1))
            sleep 0.2 2>/dev/null || sleep 1
        done
    done
}
