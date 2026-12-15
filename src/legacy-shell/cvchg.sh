#!/system/bin/sh
# =============================================================================
# cvchg.sh v1.24.5 — 一加13 PJZ110 非 SVOOC 多协议用户态恒压控制器
#   - 接管协议：UFCS(15) / PPS(8) 恒压控流 + 滑动窗口闭环温控；SVOOC(14) 旁路交还原厂。
#   - 系统旁路让渡：检测到 ColorOS 旁路充电（/sys/class/oplus_chg/common/plc status=3/4）时，
#     立即释放全部强控节点/钩子/壳温注入交还原厂，避免 force_active 覆盖 PLC_VOTER；退出旁路后防抖恢复。
#   - 控制节点：UFCS_CURR / PPS_CURR（外加 COOL_DOWN/FV_MAX/GAUGE_UPDATE/UFCS_DISABLE/VOOC_DISABLE/PPS_DISABLE/CHG_DISABLE）
#   - 清理节点：9 个模块活动节点 (VOT_NODES) + 3 个原厂交接防御清理节点 (STOCK_HANDOVER_NODES)
#   - 协议开关：UFCS_ENABLE / VOOC_ENABLE / PPS_ENABLE（默认 1，不可全关；变更需拔插生效）。
#   - 功率自适应：按 min(adapter_power, cpa_power) 与 UFCS ADAPTER_IMAX_VOTER 计算上限，
#     受全局 CAP_MAX(默认 13700, 500..13700) 与 PPS_CAP_MAX(默认 5000) 约束。
#   - 2S 电池阈值均为单芯值（整包功率 = 2 * 单芯）：UFCS 目标 SETPOINT(4560mV)，
#     PPS 目标 PPS_SETPOINT(4550mV；关闭阶梯钩子时压回 <=4490mV)，FAILSAFE=4575mV。
#   - 温控模型：外环滑动窗口预测温度控制电流上限（默认目标 THERMAL_TARGET=450=45.0℃）；
#     >=ENGAGE_MAX_TEMP(500=50.0℃) 释放全部节点并置 $HT_HOLD_FILE 交还原厂，降至 <=48.0℃ 恢复。
#   - 内核钩子：仅 ENGAGE 接管期、非高温、非 failsafe 且协议 8/15 时按配置置 1，其余态一律清 0。
# =============================================================================
DRY_RUN=$DRY_RUN
[ -n "$DRY_RUN" ] || DRY_RUN=0
VOTABLE_DIV=$VOTABLE_DIV
[ -n "$VOTABLE_DIV" ] || VOTABLE_DIV=1
DEFAULT_VOTABLE_DIV=$VOTABLE_DIV
if [ -z "$MODDIR" ] || [ ! -f "$MODDIR/lib/common.sh" ]; then
    case "$0" in
        */*) _zdir=${0%/*} ;;
        *)   _zdir=. ;;
    esac
    _zdir=$(cd "$_zdir" 2>/dev/null && pwd)
    if [ -f "$_zdir/../lib/common.sh" ]; then
        MODDIR=$(cd "$_zdir/.." 2>/dev/null && pwd)
    elif [ -f "$_zdir/../产物/cvchg/lib/common.sh" ]; then
        MODDIR=$(cd "$_zdir/../产物/cvchg" 2>/dev/null && pwd)
    elif [ -f /data/adb/modules/cvchg/lib/common.sh ]; then
        MODDIR=/data/adb/modules/cvchg
    fi
fi
if [ -n "$MODDIR" ] && [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
else
    echo "FATAL: missing lib/common.sh (MODDIR=$MODDIR)" >&2
    exit 1
fi
if [ -z "$CONF" ]; then
    if [ -n "$MODDIR" ] && [ -f "$MODDIR/cvchg.conf" ]; then
        CONF="$MODDIR/cvchg.conf"
    else
        CONF=/data/local/tmp/cvchg.conf
    fi
fi
LOG_DIR=$LOG_DIR
[ -n "$LOG_DIR" ] || LOG_DIR=/data/local/tmp
mkdir -p "$LOG_DIR" "$MODDIR/logs" 2>/dev/null
LOGCSV=$LOG_DIR/cvchg-run-$(date +%s).csv
INTEGRAL_CLAMP=200
# 粗调段参数 RAMP_COARSE_MA / RAMP_COARSE_BELOW_PCT 由 cvchg.conf 提供（见 common.sh）
MAX_STEP_EMERG_PCT=8

# ---- 运行期状态变量（全部显式初始化）----
pid_integral=0
pid_last_error=0
pid_last_ms=0
target_current=0
last_written_ma=-1
freeze_raise=0
engaged=0
active_proto=0
term_hits=0
dropped_to_5v=0
thermal_init=0
ith_cur=0
_th_ceil=0
_th_pred=0
_th_hist=""
_th_hist_last_ms=0
thermal_last_ms=0
thermal_drop_ms=0
ceiling=0
proto_lost_hits=0
warn_tick=0
saw_high_v=0
done_full=0
fetch_fail=0
drop_count=0
drop_limit_logged=0
last_drop_ms=0
drop_soc_ref=0
drop_temp_ref=0
drop_lo_since_ms=0
_gate_log_ms=0
last_timer_reset_ms=0
timer_reset_count=0
adapter_peak_ibat=0
throttle_hits=0
renegotiate_until_ms=0
vooc_temp_disabled=0
cap_current=0
cap_valid=0
cap_logged=0
cv_only=0
cv_unlock_hits=0
failsafe_hits=0
failsafe_latched=0
failsafe_since_ms=0
failsafe_last_hit_ms=0
preserve_chg_disable=0
zero_ibat_hits=0
write_fail=0
gauge_last_vbat=0
gauge_last_ibat=-1
gauge_change_ms=0
gauge_dv_mv=0
gauge_dt_ms=1000
gauge_fresh=0
gauge_seen_fresh=0
gauge_stale=0
gauge_slow_mode=0
gauge_rearm_ms=0
gauge_engage_ms=0
last_chgtype=0
ufcs_last=""
vooc_last=""
pps_last=""
bypass_buck_last=""
fv_last=""
gauge_last=""
ladder_mv_last=""
proto_safety_logged=0
high_temp_hold=0
high_temp_logged=0
plc_hold=0
plc_clear_hits=0
plc_timeout_hits=0
full_hook_on=0
ladder_hook_on=0
warm_hook_on=0
pdo_hook_on=0
shell_inject_on=0
shell_inject_val_last=""
ladder_dead=0
ladder_fail_logged=0
ladder_health_ms=0
force_check_ms=0
LADDER_MV=4570
eff_setpoint=4560
eff_warn=4500
eff_stop=4530
eff_volt_max=4565
eff_hard_red=4570
eff_vbat_cv_only=4560
g_vbat_mv=0
g_ibat_ma=0
g_discharging=0
g_soc=0
g_temp=0
g_online=0
g_chgtype=0
g_vbus_mv=0
g_adapter_power=0
g_cpa_power=0
_pid_adjust=0
_pid_write=0
error=0
_last_thermal_line=""
_last_state_line=""

# 零 fork 读取开机毫秒数（/proc/uptime）。
# 本机 mksh $(( )) 为 32 位有符号整数：开机超 24.85 天后数值会自然回绕为负，
# 因此所有时间判断一律使用差值 (t2 - t1)，严禁与 0 做绝对大小比较（0 仅作“未设置”哨兵）。
now_ms() {
    local _u _idle up frac _ms
    if read -r _u _idle < /proc/uptime 2>/dev/null; then
        up=${_u%%.*}
        case "$_u" in
            *.*) frac=${_u#*.} ;;
            *)   frac=000 ;;
        esac
        frac=${frac%%[!0-9]*}
        case "${#frac}" in
            0) frac=000 ;;
            1) frac="${frac}00" ;;
            2) frac="${frac}0" ;;
            3) ;;
            *) frac=$(printf '%.3s' "$frac") ;;
        esac
        # 去前导零，避免八进制解析（兼容 POSIX sh 与 mksh）
        frac=${frac#0}
        frac=${frac#0}
        [ -n "$frac" ] || frac=0
        _ms=$(( up * 1000 + frac ))
    else
        # Fallback：仅在 /proc/uptime 不可读时触发；直接做 up * 1000（32 位 mksh 下按 2^32 自然模回绕，
        # 64 位 sh 下单调递增），保证 (t2 - t1) 差值跨边界无跳变
        up=$(date +%s 2>/dev/null)
        case "$up" in
            ''|*[!0-9]*) _ms=0 ;;
            *) _ms=$(( up * 1000 )) ;;
        esac
    fi
    # 绝不返回 0，确保 0 可安全作为“窗口关闭/未设置”哨兵
    [ "$_ms" -eq 0 ] && _ms=1
    printf '%s\n' "$_ms"
}
is_ms_val() {
    local _v=$1
    case "$_v" in
        -*) _v=${_v#-} ;;
    esac
    case "$_v" in
        ''|*[!0-9]*) return 1 ;;
        *) [ "${#_v}" -le 15 ] ;;
    esac
}
log() { echo "[$(date +%H:%M:%S)] $*"; }

# ---- 单实例锁：原子 mkdir + 写 pid 后回读校验 ----
# 要点：① 抢锁失败时不得直接 rm 掉对方的锁（对方可能刚 mkdir 还没写 pid）
#       ② 抢到后必须回读确认 pid == $$，否则说明被另一个实例覆盖，主动退出
#       ③ 锁的释放统一由 cleanup() 负责（trap 只注册一次）
LOCKD="$MODDIR/logs/.cvchg.lock"
if ! mkdir "$LOCKD" 2>/dev/null; then
    _lp=""
    for _li in 1 2 3 4; do
        _lp=$(cat "$LOCKD/pid" 2>/dev/null)
        [ -n "$_lp" ] && break
        sleep 0.3
    done
    if [ -n "$_lp" ] && kill -0 "$_lp" 2>/dev/null; then
        if tr '\0' ' ' < "/proc/$_lp/cmdline" 2>/dev/null | grep -q 'cvchg'; then
            log "ALREADY_RUNNING pid=$_lp, exit"
            exit 42
        fi
        log "STALE_LOCK pid=$_lp alive but not cvchg (pid reused) -> reclaim"
    elif [ -n "$_lp" ]; then
        log "STALE_LOCK pid=$_lp dead -> reclaim"
    fi
    # 原子重夺：使用 $$ 避免多实例同时搬走陈旧锁时碰撞同一目录名
    if mv "$LOCKD" "$LOCKD.stale.$$" 2>/dev/null; then
        rm -rf "$LOCKD.stale.$$" 2>/dev/null
    fi
    mkdir "$LOCKD" 2>/dev/null || { log "LOCK_FAIL, exit"; exit 42; }
fi
printf "%s\n" "$$" > "$LOCKD/pid" 2>/dev/null
sleep 0.3
if [ "$(cat "$LOCKD/pid" 2>/dev/null)" != "$$" ]; then
    log "LOCK_LOST to pid=$(cat "$LOCKD/pid" 2>/dev/null), exit"
    exit 42
fi
csv() { echo "$*" >> "$LOGCSV"; }

# 关段自动压缩：把已关闭的历史会话压成 .gz；绝不压当前正在写的文件
if command -v gzip >/dev/null 2>&1; then
    for _old in "$LOG_DIR"/cvchg-run-*.csv; do
        [ -f "$_old" ] || continue
        [ "$_old" = "$LOGCSV" ] && continue
        gzip -9 "$_old" 2>/dev/null || true
    done
fi

write_thermal_file() {
    local line tmp="$MODDIR/logs/.thermal.tmp.$$"
    line="$g_temp ${_th_pred:-$g_temp} ${ith_cur:-0} ${_th_ceil:-0}"
    [ "$line" = "$_last_thermal_line" ] && [ -f "$MODDIR/logs/.thermal" ] && return 0
    printf '%s\n' "$line" > "$tmp" 2>/dev/null \
        && mv -f "$tmp" "$MODDIR/logs/.thermal" 2>/dev/null \
        && _last_thermal_line=$line \
        || rm -f "$tmp" 2>/dev/null
}

write_state_file() {
    local phase="idle" tmp="$MODDIR/logs/.state.tmp.$$" ceil_v pred_v csv_base="" sig
    if [ "$failsafe_latched" = "1" ]; then
        phase="failsafe"
    elif [ "$high_temp_hold" = "1" ]; then
        phase="high_temp"
    elif [ "$plc_hold" = "1" ]; then
        phase="bypass"
    elif [ "$done_full" = "1" ]; then
        phase="done_full"
    elif [ "$engaged" = "1" ]; then
        if [ "$cv_only" = "1" ]; then
            phase="cv_only"
        else
            phase="engaged"
        fi
    elif [ "$drop_count" -gt 0 ] && [ "$drop_count" -ge "$MAX_REENGAGE" ]; then
        phase="drop_latched"
    else
        phase="idle"
    fi
    if [ "$engaged" = "1" ]; then
        ceil_v=${ceiling:-${_th_ceil:-0}}
        pred_v=${_th_pred:-${g_temp:-0}}
    else
        ceil_v=0
        pred_v=0
    fi
    if [ -n "$LOGCSV" ] && [ -f "$LOGCSV" ]; then
        csv_base=${LOGCSV##*/}
    fi
    sig="$phase|${engaged:-0}|${cv_only:-0}|${target_current:-0}|$ceil_v|$pred_v|${timer_reset_count:-0}|${drop_count:-0}|$csv_base"
    [ "$sig" = "$_last_state_line" ] && [ -f "$MODDIR/logs/.state" ] && return 0
    printf 'PHASE=%s\nENGAGED=%s\nCV_ONLY=%s\nTARGET_MA=%s\nCEILING_MA=%s\nTHERMAL_PRED=%s\nTIMER_COUNT=%s\nDROP_COUNT=%s\nCSV_FILE=%s\n' \
        "$phase" "${engaged:-0}" "${cv_only:-0}" "${target_current:-0}" "$ceil_v" "$pred_v" "${timer_reset_count:-0}" "${drop_count:-0}" "${csv_base:-}" \
        > "$tmp" 2>/dev/null \
        && mv -f "$tmp" "$MODDIR/logs/.state" 2>/dev/null \
        && _last_state_line=$sig \
        || rm -f "$tmp" 2>/dev/null
}

fetch() {
    local _b_bsoc _b_stemp _ibat_raw _b_ibus _b_fv _b_fcc _b_icl _b_mmi _b_rm _b_fcc2 _b_soh _b_aid
    read_battery_log || return 1
    IFS='|' read -r g_vbat_mv _ibat_raw g_soc _b_bsoc g_temp _b_stemp g_online g_chgtype g_vbus_mv _b_ibus _b_fv _b_fcc _b_icl _b_mmi _b_rm _b_fcc2 _b_soh _b_aid <<EOF
$_blog
EOF
    read_num_val "$ADP"; g_adapter_power=$_rv
    read_num_val "$CPA"; g_cpa_power=$_rv
    is_num "$g_vbat_mv" || return 1
    is_int "$_ibat_raw" || return 1
    is_num "$g_soc" || return 1
    is_int "$g_temp" || return 1
    is_num "$g_online" || return 1
    is_num "$g_chgtype" || return 1
    is_num "$g_vbus_mv" || return 1
    # OPLUS battery_log 极性：ibat_ma < 0 表示充电，> 0 表示净放电（>50mA 判定为边充边放净放电）
    if [ "$_ibat_raw" -lt 0 ]; then
        g_ibat_ma=$(( 0 - _ibat_raw ))
        g_discharging=0
    elif [ "$_ibat_raw" -gt 50 ]; then
        g_ibat_ma=0
        g_discharging=1
    else
        g_ibat_ma=0
        g_discharging=0
    fi
    [ "$g_vbat_mv" -gt 0 ] || return 1
    [ "$g_temp" -ge -200 ] && [ "$g_temp" -le 800 ] || return 1
    [ "$g_soc" -ge 0 ] && [ "$g_soc" -le 100 ] || return 1
    [ "$g_online" -eq 0 ] || [ "$g_online" -eq 1 ] || return 1
    return 0
}
check_nodes() {
    local v miss=0
    for v in $VOT_NODES; do
        [ -e "$VOT/$v/force_active" ] || { log "NODE_MISSING $v/force_active"; miss=1; }
        [ -e "$VOT/$v/force_val" ] || { log "NODE_MISSING $v/force_val"; miss=1; }
    done
    return $miss
}
update_cap() {
    if ! cap_for_proto "$g_chgtype" "$g_adapter_power" "$g_cpa_power" "$CAP_MAX" "$PPS_CAP_MAX"; then
        cap_current=0
        cap_valid=0
        return 1
    fi
    cap_current=$_proto_cap
    if [ "$cap_current" -ne "${cap_logged:-0}" ]; then
        log "CAP proto=$g_chgtype power=$_proto_pow mW -> $cap_current mA (cap_max=$CAP_MAX pps_cap=$PPS_CAP_MAX)"
        cap_logged=$cap_current
    fi
    cap_valid=1
    return 0
}
# 钩子健康检查：puc_stat="calls patched kprobe_ok poisoned"（零 fork 读取）
# kprobe_ok=0 或 poisoned=1 时显式关钩子并置 ladder_dead=1，避免每拍重复重开。
ladder_health() {
    local _calls _patched _kp _poison _rest _ps
    [ -r "$CVCHG_PARAM_DIR/puc_stat" ] || return 0
    read -r _calls _patched _kp _poison _rest < "$CVCHG_PARAM_DIR/puc_stat" 2>/dev/null || return 0
    _ps="$_calls $_patched $_kp $_poison"
    if [ "$_kp" = "1" ] && [ "$_poison" = "0" ]; then
        ladder_dead=0
        return 0
    fi
    [ "$ladder_hook_on" = "1" ] || return 0
    if [ "$_kp" = "0" ]; then
        log "LADDER_HOOK_DEAD kprobe_ok=0 puc_stat=[$_ps] -> off（锚点解析/注册失败，见 dmesg cvchg）"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,LADDER_NOHOOK"
        cv_set ladder_hook 0 || true
        ladder_hook_on=0
        ladder_dead=1
        return 0
    fi
    if [ "$_poison" = "1" ]; then
        log "LADDER_HOOK_DEAD poisoned=1 puc_stat=[$_ps] -> off; 需 echo 1 > /sys/module/cvchg/parameters/ladder_reset 后拔插"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,LADDER_DEAD"
        cv_set ladder_hook 0 || true
        ladder_hook_on=0
        ladder_dead=1
    fi
}
# 统一收口内核钩子（full_hook / ladder_hook / ladder_vbat / warm_hook / pdo_hook）与热重载同步：
# - full_hook / ladder_hook：仅 ENGAGE 接管期、非高温、非 failsafe、协议 8/15 且 < FULL_HOOK_MAX_TEMP 时置 1；
# - pdo_hook：仅 ENGAGE 接管期、非高温、非 failsafe、UFCS(15) 且 < FULL_HOOK_MAX_TEMP 时置 1（ADSP ufcs_power_ready 超时自愈）；
# - warm_hook：插电在线、非高温(<ENGAGE_MAX_TEMP 且 <FULL_HOOK_MAX_TEMP)、非 failsafe、非满充且非 SVOOC(14) 时置 1
#   （覆盖 5V 冷插电与重协商窗，避免尚未 ENGAGE 就被 43.0℃ BATT_TEMP_VOTER 锁死在 5V）；
# 其余任意状态均无条件核对内核参数文件并写 0（原子恢复原厂值）。
sync_kernel_hooks() {
    local allow=0 warm_allow=0 cur_fh="" cur_lh="" cur_wh="" cur_ph=""
    if [ "$engaged" = "1" ] && [ "$high_temp_hold" = "0" ] && [ "$plc_hold" = "0" ] && [ "$failsafe_latched" = "0" ] \
       && [ "$g_temp" -lt "$FULL_HOOK_MAX_TEMP" ] \
       && { [ "$g_chgtype" = "8" ] || [ "$g_chgtype" = "15" ]; }; then
        allow=1
    fi
    if [ "$g_online" = "1" ] && [ "$high_temp_hold" = "0" ] && [ "$plc_hold" = "0" ] && [ "$failsafe_latched" = "0" ] \
       && [ "$done_full" = "0" ] && [ "$g_chgtype" != "14" ] \
       && [ "$g_temp" -lt "$ENGAGE_MAX_TEMP" ] && [ "$g_temp" -lt "$FULL_HOOK_MAX_TEMP" ]; then
        warm_allow=1
    fi

    # ---- full_hook（bool 参数内核回读为 Y/N，统一归一化为 1/0）----
    if [ -e "$CVCHG_PARAM_DIR/full_hook" ]; then
        read_val "$CVCHG_PARAM_DIR/full_hook"; cur_fh=$_rv
        case "$cur_fh" in Y|y|1) cur_fh=1 ;; *) cur_fh=0 ;; esac
        if [ "$allow" = "1" ] && [ "$FULL_HOOK_ENABLE" = "1" ]; then
            if [ "$full_hook_on" != "1" ] || [ "$cur_fh" != "1" ]; then
                if cv_set full_hook 1; then
                    full_hook_on=1
                    log "FULL_HOOK on type=$g_chgtype max_temp=$FULL_HOOK_MAX_TEMP (kernel full-vote suppressed)"
                fi
            fi
        else
            if [ "$full_hook_on" = "1" ] || [ "$cur_fh" != "0" ]; then
                cv_set full_hook 0 || true
                full_hook_on=0
                log "FULL_HOOK off engaged=$engaged temp=$g_temp type=$g_chgtype fs=$failsafe_latched cfg=$FULL_HOOK_ENABLE"
            fi
        fi
    else
        full_hook_on=0
    fi

    # ---- ladder_hook & ladder_vbat ----
    if [ -e "$CVCHG_PARAM_DIR/ladder_hook" ]; then
        read_val "$CVCHG_PARAM_DIR/ladder_hook"; cur_lh=$_rv
        case "$cur_lh" in Y|y|1) cur_lh=1 ;; *) cur_lh=0 ;; esac
        if [ "$allow" = "1" ] && [ "$LADDER_HOOK_ENABLE" = "1" ] && [ "$eff_setpoint" -ge 4500 ] && [ "$ladder_dead" = "0" ]; then
            if [ "$LADDER_MV" != "$ladder_mv_last" ]; then
                if cv_set ladder_vbat "$LADDER_MV"; then
                    ladder_mv_last=$LADDER_MV
                    [ "$ladder_hook_on" = "1" ] && log "LADDER_MV=$LADDER_MV hot-applied"
                fi
            fi
            if [ "$ladder_hook_on" != "1" ] || [ "$cur_lh" != "1" ]; then
                if cv_set ladder_vbat "$LADDER_MV" && cv_set ladder_hook 1; then
                    ladder_mv_last=$LADDER_MV
                    ladder_hook_on=1
                    ladder_fail_logged=0
                    log "LADDER_HOOK on type=$g_chgtype last_level=$LADDER_MV setpoint=$eff_setpoint"
                    ladder_health
                elif [ "$ladder_fail_logged" = "0" ]; then
                    ladder_fail_logged=1
                    log "LADDER_HOOK on FAILED type=$g_chgtype（ko 缺 ladder_vbat/ladder_hook 参数或写入失败）"
                fi
            fi
        else
            if [ "$ladder_hook_on" = "1" ] || [ "$cur_lh" != "0" ]; then
                cv_set ladder_hook 0 || true
                ladder_hook_on=0
                log "LADDER_HOOK off engaged=$engaged temp=$g_temp type=$g_chgtype fs=$failsafe_latched cfg=$LADDER_HOOK_ENABLE sp=$eff_setpoint dead=$ladder_dead"
            fi
        fi
    else
        ladder_hook_on=0
    fi

    # ---- warm_hook（运行期改写 UFCS/PPS WARM 门槛 44.0->50.0℃，关时原子恢复 44.0℃）----
    if [ -e "$CVCHG_PARAM_DIR/warm_hook" ]; then
        read_val "$CVCHG_PARAM_DIR/warm_hook"; cur_wh=$_rv
        case "$cur_wh" in Y|y|1) cur_wh=1 ;; *) cur_wh=0 ;; esac
        if [ "$warm_allow" = "1" ]; then
            if [ "$warm_hook_on" != "1" ] || [ "$cur_wh" != "1" ]; then
                if cv_set warm_hook 1; then
                    warm_hook_on=1
                    log "WARM_HOOK on type=$g_chgtype temp=$g_temp (UFCS/PPS WARM 44.0->50.0C)"
                fi
            fi
        else
            if [ "$warm_hook_on" = "1" ] || [ "$cur_wh" != "0" ]; then
                cv_set warm_hook 0 || true
                warm_hook_on=0
                log "WARM_HOOK off online=$g_online temp=$g_temp type=$g_chgtype fs=$failsafe_latched full=$done_full"
            fi
        fi
    else
        warm_hook_on=0
    fi

    # ---- pdo_hook（UFCS ADSP ufcs_power_ready 超时死锁自愈，仅 UFCS 接管期开启）----
    if [ -e "$CVCHG_PARAM_DIR/pdo_hook" ]; then
        read_val "$CVCHG_PARAM_DIR/pdo_hook"; cur_ph=$_rv
        case "$cur_ph" in Y|y|1) cur_ph=1 ;; *) cur_ph=0 ;; esac
        if [ "$allow" = "1" ] && [ "$g_chgtype" = "15" ]; then
            if [ "$pdo_hook_on" != "1" ] || [ "$cur_ph" != "1" ]; then
                if cv_set pdo_hook 1; then
                    pdo_hook_on=1
                    log "PDO_HOOK on type=$g_chgtype (ADSP ufcs_power_ready timeout auto-recovery)"
                fi
            fi
        else
            if [ "$pdo_hook_on" = "1" ] || [ "$cur_ph" != "0" ]; then
                cv_set pdo_hook 0 || true
                pdo_hook_on=0
                log "PDO_HOOK off engaged=$engaged temp=$g_temp type=$g_chgtype fs=$failsafe_latched"
            fi
        fi
    else
        pdo_hook_on=0
    fi

    # ---- shell_back 壳温注入（仅插电控充、非高温、非 failsafe、非满充、非 SVOOC 且开关启用时生效）----
    if [ "$warm_allow" = "1" ] && [ "$SHELL_TEMP_INJECT" = "1" ]; then
        if [ "$shell_inject_on" != "1" ] || [ "$SHELL_TEMP_INJECT_VAL" != "$shell_inject_val_last" ] || ! shell_temp_inject_active; then
            if shell_temp_inject_set "$SHELL_TEMP_INJECT_VAL"; then
                shell_inject_on=1
                shell_inject_val_last=$SHELL_TEMP_INJECT_VAL
                log "SHELL_INJECT on val=$SHELL_TEMP_INJECT_VAL tz=${_SHELL_BACK_TZ:-NA} (shell_back emul_temp)"
            fi
        fi
    else
        if [ "$shell_inject_on" = "1" ] || [ -f "$SHELL_INJECT_FILE" ]; then
            shell_temp_inject_clear
            shell_inject_on=0
            shell_inject_val_last=""
            log "SHELL_INJECT off cfg=$SHELL_TEMP_INJECT online=$g_online temp=$g_temp type=$g_chgtype fs=$failsafe_latched full=$done_full"
        fi
    fi
}
# 计算本拍生效的单芯电压阈值（纯计算，无持久化）
compute_eff_thresholds() {
    if [ "$g_chgtype" = "8" ]; then
        eff_setpoint=$PPS_SETPOINT
        [ "$eff_setpoint" -gt "$SETPOINT" ] && eff_setpoint=$SETPOINT
        # 三方 PPS 靠 ±40mV 步进慢速调流，减速区相对 UFCS 适当提前（-55 / -20 mV）
        eff_warn=$((eff_setpoint - 55))
        [ "$eff_warn" -gt "$WARN_ZONE" ] && eff_warn=$WARN_ZONE
        [ "$eff_warn" -lt 4200 ] && eff_warn=4200
        eff_stop=$((eff_setpoint - 20))
        [ "$eff_stop" -gt "$STOP_ZONE" ] && eff_stop=$STOP_ZONE
        [ "$eff_stop" -le "$eff_warn" ] && eff_stop=$((eff_warn + 1))
        eff_volt_max=$((eff_setpoint + 5))
        [ "$eff_volt_max" -gt "$VOLT_MAX" ] && eff_volt_max=$VOLT_MAX
        eff_hard_red=$((eff_setpoint + 10))
        [ "$eff_hard_red" -gt "$HARD_RED" ] && eff_hard_red=$HARD_RED
        eff_vbat_cv_only=$VBAT_CV_ONLY
        [ "$eff_vbat_cv_only" -gt "$eff_setpoint" ] && eff_vbat_cv_only=$eff_setpoint
    else
        eff_setpoint=$SETPOINT
        eff_warn=$WARN_ZONE
        eff_stop=$STOP_ZONE
        eff_volt_max=$VOLT_MAX
        eff_hard_red=$HARD_RED
        eff_vbat_cv_only=$VBAT_CV_ONLY
    fi
    # 阶梯末档目标：eff_setpoint + margin，钳在 4400..min(4590, FAILSAFE-5)
    # 保证留出距 FAILSAFE 的 5mV 缓冲且不冗余改写原厂 UFCS 4570mV 末档（默认 PPS=4565 / UFCS=4570）
    LADDER_MV=$((eff_setpoint + LADDER_MV_MARGIN))
    if [ "$LADDER_MV" -gt $((FAILSAFE - 5)) ]; then
        if [ $((FAILSAFE - 5)) -ge "$eff_setpoint" ]; then
            LADDER_MV=$((FAILSAFE - 5))
        else
            LADDER_MV=$eff_setpoint
        fi
    fi
    [ "$LADDER_MV" -gt 4590 ] && LADDER_MV=4590
    [ "$LADDER_MV" -lt 4400 ] && LADDER_MV=4400
}
# 追踪电量计读数新鲜度与真实刷新周期（仅以电量计本源 vbat/ibat 判定，免疫 VBUS ADC 独立抖动）
update_gauge_freshness() {
    local now_t=$1 dt age
    if [ "$gauge_change_ms" -eq 0 ]; then
        gauge_last_vbat=$g_vbat_mv
        gauge_last_ibat=$g_ibat_ma
        gauge_change_ms=$now_t
        gauge_dv_mv=0
        gauge_dt_ms=1000
        gauge_fresh=0
        gauge_seen_fresh=0
        gauge_stale=0
        gauge_slow_mode=0
        return 0
    fi
    if [ "$g_vbat_mv" != "$gauge_last_vbat" ] || [ "$g_ibat_ma" != "$gauge_last_ibat" ]; then
        dt=$(( now_t - gauge_change_ms ))
        [ "$dt" -lt 100 ] && dt=100
        [ "$dt" -gt 60000 ] && dt=60000
        gauge_dv_mv=$(( g_vbat_mv - gauge_last_vbat ))
        gauge_dt_ms=$dt
        gauge_last_vbat=$g_vbat_mv
        gauge_last_ibat=$g_ibat_ma
        gauge_change_ms=$now_t
        gauge_fresh=1
        gauge_seen_fresh=1
        gauge_stale=0
        # 仅依据“真实刷新间隔”判定慢刷退化（避免稳态读数不变被误判为 5s 慢刷）
        if [ "$gauge_engage_ms" -eq 0 ] || [ $(( now_t - gauge_engage_ms )) -ge 6000 ]; then
            if [ "$dt" -ge 3500 ]; then
                gauge_slow_mode=1
            elif [ "$dt" -le 2200 ]; then
                gauge_slow_mode=0
            fi
        fi
    else
        gauge_fresh=0
        age=$(( now_t - gauge_change_ms ))
        if [ "$age" -ge 2500 ]; then
            gauge_stale=1
        else
            gauge_stale=0
        fi
    fi
    # 接管期内确证刷新周期退化到 >=3.5s（如内核恢复默认 5000ms），每 15s 做一次边沿重触发
    if [ "$engaged" = "1" ] && [ "$failsafe_latched" = "0" ] && [ "$g_online" = "1" ] \
       && { [ "$g_chgtype" = "8" ] || [ "$g_chgtype" = "15" ]; } \
       && [ "$gauge_slow_mode" = "1" ]; then
        if [ "$gauge_engage_ms" -eq 0 ] || [ $(( now_t - gauge_engage_ms )) -ge 6000 ]; then
            if [ "$gauge_rearm_ms" -eq 0 ] || [ $(( now_t - gauge_rearm_ms )) -ge 15000 ]; then
                vset $VOT/GAUGE_UPDATE/force_active 0 || true
                vset $VOT/GAUGE_UPDATE/force_val "$GAUGE_RATE" || write_fail=1
                vset $VOT/GAUGE_UPDATE/force_active 1 || write_fail=1
                gauge_rearm_ms=$now_t
                log "GAUGE_REARM age=$(( now_t - gauge_change_ms ))ms dt=${gauge_dt_ms}ms slow=$gauge_slow_mode -> GAUGE_UPDATE=$GAUGE_RATE"
            fi
        fi
    fi
}
apply_protocol_switches() {
    sync_protocol_disables "$UFCS_ENABLE" "$VOOC_ENABLE" "$PPS_ENABLE"
    sync_plc_force_buck "$BYPASS_FORCE_BUCK" || true
}
restore_vooc_temp_disable() {
    if [ "$vooc_temp_disabled" = "1" ]; then
        vooc_temp_disabled=0
        if [ "$high_temp_hold" = "0" ]; then
            apply_protocol_switches || true
        else
            set_disable_node VOOC_DISABLE 0 || true
        fi
    fi
}
apply_forces() {
    vset $VOT/COOL_DOWN/force_val 0 || write_fail=1
    vset $VOT/COOL_DOWN/force_active 1 || write_fail=1
    vset $VOT/FV_MAX/force_val "$FV_TARGET" || write_fail=1
    vset $VOT/FV_MAX/force_active 1 || write_fail=1
    vset $VOT/GAUGE_UPDATE/force_val "$GAUGE_RATE" || write_fail=1
    vset $VOT/GAUGE_UPDATE/force_active 1 || write_fail=1
    apply_protocol_switches || true
}
# 释放所有强控节点与内核钩子。
# 参数 $1="keep_thermal"（仅 BUS_DROP 暂退使用）：保留温控积分 ith_cur 与 dropped_to_5v=1；
# 参数 $1="keep_chg_disable"（仅 FAILSAFE 锁存且 USB 在线异常退出使用）：保留 CHG_DISABLE=1 供 service.sh 兜底；
# 其余释放（拔线/高温/切协议/满充/错误/启动）清零 thermal_init=0 与 dropped_to_5v=0。
release_all() {
    local mode=${1:-full}
    clear_kernel_hooks
    shell_temp_inject_clear
    full_hook_on=0
    ladder_hook_on=0
    warm_hook_on=0
    pdo_hook_on=0
    shell_inject_on=0
    shell_inject_val_last=""
    force_check_ms=0
    ladder_mv_last=""
    ladder_fail_logged=0

    log "RELEASE_ALL forces (mode=$mode)"
    if [ "$mode" = "keep_chg_disable" ]; then
        clear_all_forces keep_chg_disable
    else
        clear_all_forces
    fi
    rm -f "$MODDIR/logs/.thermal" "$MODDIR/logs/.thermal.tmp.$$" 2>/dev/null
    _last_thermal_line=""

    engaged=0
    cv_only=0
    cv_unlock_hits=0
    term_hits=0
    drop_lo_since_ms=0
    freeze_raise=0
    pid_integral=0
    pid_last_error=0
    failsafe_hits=0
    failsafe_since_ms=0
    failsafe_last_hit_ms=0
    [ "$mode" = "keep_chg_disable" ] || failsafe_latched=0
    zero_ibat_hits=0
    write_fail=0
    gauge_last_vbat=0
    gauge_last_ibat=-1
    gauge_change_ms=0
    gauge_dv_mv=0
    gauge_dt_ms=1000
    gauge_fresh=0
    gauge_seen_fresh=0
    gauge_stale=0
    gauge_slow_mode=0
    gauge_rearm_ms=0
    gauge_engage_ms=0
    last_chgtype=0
    active_proto=0
    drop_limit_logged=0
    saw_high_v=0
    adapter_peak_ibat=0
    throttle_hits=0
    renegotiate_until_ms=0
    last_written_ma=-1
    _th_hist=""
    _th_hist_last_ms=0
    _th_pred=0
    if [ "$mode" = "keep_thermal" ]; then
        dropped_to_5v=1
    else
        thermal_init=0
        dropped_to_5v=0
        target_current=0
        thermal_drop_ms=0
        ceiling=0
        _th_ceil=0
    fi
}
release_and_sync_proto() {
    release_all "$1"
    [ "$high_temp_hold" = "0" ] && apply_protocol_switches || true
}
write_current() {
    local val_ma=$1 force_wr=${2:-} val ok=1 _fa=""
    [ "$val_ma" -lt 0 ] && val_ma=0
    if [ "$cap_current" -gt 0 ] && [ "$val_ma" -gt "$cap_current" ]; then
        val_ma=$cap_current
    fi
    # UFCS 硬件/ADSP 按 50mA 档位步进：向下对齐到 50mA 整数倍并去重，
    # 消除速度型 PI 每秒 ±1~4mA 同档冗余写对 ADSP ufcs_power_ready 竞态的反复轰炸。
    if [ "$g_chgtype" = "15" ] && [ "$val_ma" -gt 0 ]; then
        local _min_u=300
        [ "$cv_only" = "0" ] && _min_u=500
        [ "$cap_current" -gt 0 ] && [ "$_min_u" -gt "$cap_current" ] && _min_u=$cap_current
        val_ma=$(( (val_ma / 50) * 50 ))
        [ "$val_ma" -lt "$_min_u" ] && val_ma=$_min_u
        if [ "$force_wr" != "force" ] && [ "$val_ma" = "$last_written_ma" ]; then
            if [ "$DRY_RUN" = "1" ]; then
                return 0
            fi
            read_val "$VOT/UFCS_CURR/force_active"; _fa=$_rv
            if [ "$_fa" = "1" ]; then
                return 0
            fi
        fi
    fi
    val=$(( val_ma / VOTABLE_DIV ))
    case "$g_chgtype" in
        8)
            vset $VOT/PPS_CURR/force_val "$val" || ok=0
            vset $VOT/PPS_CURR/force_active 1 || ok=0
            ;;
        15)
            vset $VOT/UFCS_CURR/force_val "$val" || ok=0
            vset $VOT/UFCS_CURR/force_active 1 || ok=0
            ;;
        *)
            log "WRITE unsupported chgtype=$g_chgtype"
            return 1
            ;;
    esac
    if [ "$ok" != "1" ]; then
        log "WRITE_FAIL chgtype=$g_chgtype val=$val"
        write_fail=1
        return 1
    fi
    last_written_ma=$val_ma
    return 0
}
# 接管期自检关键 votable 强控状态（防外部/异常进程清零后缓存 last_written_ma 失控）
rearm_active_forces() {
    local now_t=$1 cnode="" fa_c="" fa_cd="" fa_fv=""
    [ "$DRY_RUN" = "1" ] && return 0
    [ "$engaged" = "1" ] && [ "$failsafe_latched" = "0" ] && [ "$high_temp_hold" = "0" ] || return 0
    if [ "$force_check_ms" -ne 0 ] && [ $(( now_t - force_check_ms )) -lt 5000 ]; then
        return 0
    fi
    force_check_ms=$now_t
    case "$g_chgtype" in
        8)  cnode="PPS_CURR" ;;
        15) cnode="UFCS_CURR" ;;
        *)  return 0 ;;
    esac
    read_val "$VOT/$cnode/force_active"; fa_c=$_rv
    read_val "$VOT/COOL_DOWN/force_active"; fa_cd=$_rv
    read_val "$VOT/FV_MAX/force_active"; fa_fv=$_rv
    if [ "$fa_c" != "1" ] || [ "$fa_cd" != "1" ] || [ "$fa_fv" != "1" ]; then
        log "FORCE_REARM $cnode=${fa_c:-?} COOL_DOWN=${fa_cd:-?} FV_MAX=${fa_fv:-?} -> re-apply target=$target_current"
        apply_forces
        last_written_ma=-1
        write_current "$target_current" force || true
    fi
}
# PPS 的 vbus 跟随 2×vbat（低 SOC 约 7–8V）；UFCS 低 SOC 约 7.3–7.7V、中高段 ~9–11V。
high_v_mv() {
    case "$g_chgtype" in
        8) echo 5500 ;;
        15) echo 6500 ;;
        *) echo 5000 ;;
    esac
}
v_high_ok() {
    [ "$g_vbus_mv" -gt "$(high_v_mv)" ]
}
set_cv_only() {
    if [ "$cv_only" = "1" ]; then
        # 回滞解锁：高电流时端压被 IR 抬高可能过早锁 CV，降流后且 SOC 低于阈值且端压明显回落才解锁
        if [ "$g_soc" -lt "$SOC_CV_ONLY" ] && [ "$g_vbat_mv" -lt $((eff_setpoint - 30)) ]; then
            cv_unlock_hits=$((cv_unlock_hits + 1))
            if [ "$cv_unlock_hits" -ge 10 ]; then
                cv_only=0; cv_unlock_hits=0
                log "CV_UNLATCH soc=$g_soc < $SOC_CV_ONLY vbat=$g_vbat_mv < $((eff_setpoint - 30)) -> resume raise"
            fi
        else
            cv_unlock_hits=0
        fi
        return 0
    fi
    if [ "$g_soc" -ge "$SOC_CV_ONLY" ] || [ "$g_vbat_mv" -ge "$eff_vbat_cv_only" ]; then
        cv_only=1
        if [ "$engaged" = "1" ]; then
            if [ "$g_discharging" = "0" ] && [ "$g_ibat_ma" -gt 0 ] && [ "$target_current" -gt "$g_ibat_ma" ]; then
                target_current=$g_ibat_ma
            fi
            if [ "$target_current" -gt "$cap_current" ]; then
                target_current=$cap_current
            fi
            if [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ]; then
                target_current=300
            fi
            write_current "$target_current" || true
            log "CV_ONLY soc=$g_soc vbat=$g_vbat_mv target=$target_current (no raise)"
        else
            log "CV_ONLY soc=$g_soc vbat=$g_vbat_mv (no raise; initial target follows)"
        fi
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,CV_ONLY"
    fi
}
# ============================================================================
# 智能温控闭环（外环）：临界阻尼速度型 PI（Velocity-PI）+ 非对称宽死区 + Anti-Windup
#   输入 $1=batt_temp(0.1C) $2=cap_current $3=floor $4=target(0.1C) [$5=now_ms]
#   输出 $_th_ceil（交给电压环当做电流上限）、$_th_pred（正向外推预测温度，供展示）
# 物理依据：电池热平衡 dI/dt = -(Kp*dT/dt + Ki*(T - T*))*scale(I)
#   1) 仅在逼近目标温才缓降，允许短暂小幅超调(+0.4~0.7℃)后靠斜率阻尼自然回落稳在目标；
#   2) 降温斜率(dT/dt<0)用于“刹住继续降流”，绝不往负方向外推成猛升流油门；
#   3) 稳态死区 [target-0.4℃, target+0.1℃] 锁定电流，升流上限极保守(<=22mA/s)匹配 I²R；
#   4) Anti-Windup：5V/重协商/CV_ONLY/实测电流未跟上天花板时冻结正向升流，杜绝积分风偏。
# ============================================================================
thermal_reset_window() {
    local t=$1 now_t=${2:-$(now_ms)}
    is_int "$t" || return 0
    thermal_last_ms=$now_t
    _th_hist="${now_t}:${t}"
    _th_hist_last_ms=$now_t
    _th_pred=$t
}
thermal_step() {
    local t=$1 cap=$2 floor=$3 target=$4 now_t=${5:-$(now_ms)}
    local dt_ms=0 denom=20000 slope60=0 pred_add=0 pred
    local err=0 eff_err=0 slope_term=0 scale10=10 raw_rate=0 rate_ma_s=0 delta=0
    local new_hist="" entry ts_e t_e ref_ts="" ref_t="" span_ms=0
    local up_max_s=22 dn_max_s=120

    is_int "$t" || { _th_ceil=$cap; return 0; }
    is_num "$cap" || cap=0
    [ "$cap" -le 0 ] && { _th_ceil=0; _th_pred=$t; write_thermal_file; return 0; }
    is_num "$floor" || floor=910
    is_num "$target" || target=450
    if [ "$cap" -lt "$floor" ]; then
        _th_ceil=$cap
        _th_pred=$t
        write_thermal_file
        return 0
    fi

    if [ "$thermal_init" != "1" ]; then
        ith_cur=$cap
        thermal_reset_window "$t" "$now_t"
        thermal_init=1
    elif [ -z "$_th_hist" ]; then
        # BUS_DROP 重接管保留 ith_cur，仅重置滑动窗口基准
        thermal_reset_window "$t" "$now_t"
    fi

    # 30s 滑动窗口采样（每 5s 记一个点，相位滞后更短且抗 0.1℃ 量化噪声）
    if [ $(( now_t - _th_hist_last_ms )) -ge 5000 ]; then
        _th_hist="${_th_hist:+$_th_hist }${now_t}:${t}"
        _th_hist_last_ms=$now_t
    fi
    for entry in $_th_hist; do
        ts_e=${entry%%:*}
        t_e=${entry#*:}
        if [ $(( now_t - ts_e )) -le 30000 ]; then
            new_hist="${new_hist:+$new_hist }${entry}"
            if [ -z "$ref_ts" ]; then
                ref_ts=$ts_e
                ref_t=$t_e
            fi
        fi
    done
    if [ -z "$new_hist" ]; then
        new_hist="${now_t}:${t}"
        ref_ts=$now_t
        ref_t=$t
    fi
    _th_hist=$new_hist

    # 温升速率 slope60（单位 0.1℃/分钟）；15~20s 预热期用 denom=20000 阻尼
    span_ms=$(( now_t - ref_ts ))
    if [ "$span_ms" -ge 15000 ]; then
        denom=$span_ms
        [ "$denom" -lt 20000 ] && denom=20000
        slope60=$(( (t - ref_t) * 60000 / denom ))
    else
        slope60=0
    fi
    [ "$slope60" -gt 40 ] && slope60=40
    [ "$slope60" -lt -30 ] && slope60=-30

    # 预测温度仅做单向正向外推 [0, +0.8℃]（绝不向负方向外推）
    pred_add=$(( slope60 * 25 / 60 ))
    [ "$pred_add" -lt 0 ] && pred_add=0
    [ "$pred_add" -gt 8 ] && pred_add=8
    pred=$(( t + pred_add ))
    _th_pred=$pred

    dt_ms=$(( now_t - thermal_last_ms ))
    thermal_last_ms=$now_t
    if [ "$dt_ms" -gt 0 ]; then
        [ "$dt_ms" -gt 5000 ] && dt_ms=5000
        err=$(( t - target ))
        if [ "$err" -ge -8 ] || [ "$ith_cur" -lt "$cap" ]; then
            # 非对称死区 [-4, +1]（即 target-0.4℃ ~ target+0.1℃ 稳态零误差）
            if [ "$err" -ge 2 ]; then
                eff_err=$(( err - 1 ))
            elif [ "$err" -le -5 ]; then
                eff_err=$(( err + 4 ))
            else
                eff_err=0
            fi

            # 斜率阻尼项：升温靠近目标时预减速，降温超调段强阻尼刹住继续砍流
            if [ "$slope60" -gt 0 ]; then
                if [ "$err" -lt -6 ]; then
                    slope_term=0
                elif [ "$err" -lt -2 ]; then
                    slope_term=$(( 5 * slope60 / 2 ))
                else
                    slope_term=$(( 5 * slope60 ))
                fi
            else
                slope_term=$(( 10 * slope60 ))
            fi

            # 柔和电流缩放 [0.5x .. 1.8x]，贴合焦耳热 P ∝ I²R
            scale10=$(( ith_cur * 10 / 5000 ))
            [ "$scale10" -lt 5 ] && scale10=5
            [ "$scale10" -gt 18 ] && scale10=18

            raw_rate=$(( (0 - (slope_term + 2 * eff_err)) * scale10 / 10 ))

            # 严苛升流门控 + Anti-Windup（抗积分饱和）
            if [ "$raw_rate" -gt 0 ]; then
                if [ "$err" -gt -3 ] || [ "$span_ms" -lt 15000 ] || [ "$slope60" -gt 0 ] \
                   || [ "$cv_only" = "1" ] || [ "$g_discharging" = "1" ] \
                   || ! v_high_ok || [ "$g_ibat_ma" -lt $(( ith_cur - 600 )) ]; then
                    raw_rate=0
                fi
            fi

            # 重度超温兜底：超目标 >=1.5℃ 且仍未开始降温时强制保底降流
            if [ "$err" -ge 15 ] && [ "$slope60" -ge 0 ] && [ "$raw_rate" -gt -80 ]; then
                raw_rate=-80
            fi

            rate_ma_s=$raw_rate
            [ "$rate_ma_s" -gt "$up_max_s" ] && rate_ma_s=$up_max_s
            [ "$rate_ma_s" -lt $(( 0 - dn_max_s )) ] && rate_ma_s=$(( 0 - dn_max_s ))
        else
            rate_ma_s=0
        fi

        delta=$(( rate_ma_s * dt_ms / 1000 ))
        if [ "$delta" -lt 0 ]; then
            thermal_drop_ms=$now_t
        fi
        ith_cur=$(( ith_cur + delta ))
    fi

    [ "$ith_cur" -gt "$cap" ] && ith_cur=$cap
    [ "$ith_cur" -lt "$floor" ] && ith_cur=$floor
    _th_ceil=$ith_cur
    write_thermal_file
}

set_initial_target() {
    local ceiling_init hi_v _pps_init
    thermal_step "$g_temp" "$cap_current" "$DERATE_FLOOR_MA" "$THERMAL_TARGET" "$now"
    ceiling_init=$_th_ceil
    ceiling=$ceiling_init
    hi_v=$(high_v_mv)
    # 高压已建立且处于净充电时直接跟随当前实测电流；低 VBUS 握手期避免用低电流误初始化
    if [ "$g_vbus_mv" -ge "$hi_v" ] && [ "$g_discharging" = "0" ] && [ "$g_ibat_ma" -gt 0 ]; then
        target_current=$g_ibat_ma
    else
        target_current=0
    fi
    if [ "$cv_only" = "0" ]; then
        if [ "$g_chgtype" = "8" ]; then
            # 三方 PPS 慢速升压：高 SOC / 高初始端压按实测电流温和起步，杜绝首拍虚高
            if [ "$g_vbat_mv" -ge 4300 ] || [ "$g_soc" -ge 75 ]; then
                _pps_init=$(( g_ibat_ma + 500 ))
                [ "$_pps_init" -lt 1200 ] && _pps_init=1200
                [ "$_pps_init" -gt 2000 ] && _pps_init=2000
                [ "$target_current" -lt "$_pps_init" ] && target_current=$_pps_init
            else
                [ "$target_current" -lt 1500 ] && target_current=1500
            fi
        else
            [ "$target_current" -lt 2000 ] && target_current=2000
        fi
    else
        [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ] && target_current=300
    fi
    [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
    [ "$target_current" -gt "$ceiling_init" ] && target_current=$ceiling_init
    [ "$target_current" -lt 0 ] && target_current=0
}
# Shared PID step: pid_step <dt_ms> [pps_env_ma] -> updates target_current, sets _pid_adjust & _pid_write
pid_step() {
    local dt_ms=$1 pps_env=${2:-0} deriv deriv_dt p adjust next_curr int_step coarse_step coarse_ok pps_db=0
    _pid_adjust=0
    _pid_write=0
    [ "$dt_ms" -le 0 ] && dt_ms=1
    # 三方 PPS 处于内核 ±200mA 调压死区（target < ibat+220）且尚未到停升区时，读数静默属静态平衡而非冻读，
    # 放行受包络约束的小步细调破开死区，消除「内核等升 target ↔ 控制器等读数变化」的互锁。
    if [ "$g_chgtype" = "8" ] && [ "$g_discharging" = "0" ] && [ "$gauge_seen_fresh" = "1" ] \
       && [ "$g_vbat_mv" -lt "$eff_stop" ] && [ "$target_current" -lt $(( g_ibat_ma + 220 )) ] \
       && { [ "$gauge_slow_mode" = "0" ] || [ "$g_vbat_mv" -lt "$eff_warn" ]; }; then
        pps_db=1
    fi
    if [ "$error" -gt 0 ] && [ "$freeze_raise" = "0" ] && { [ "$gauge_stale" = "0" ] || [ "$pps_db" = "1" ]; }; then
        pid_integral=$(( pid_integral + error * dt_ms / 1000 ))
    elif [ "$error" -lt 0 ]; then
        # 超出恒压点：先快速泄放正向积分，再按负误差回退，恢复 CV 死区主动减流能力
        [ "$pid_integral" -gt 0 ] && pid_integral=$(( pid_integral / 4 ))
        int_step=$(( error * dt_ms / 1000 ))
        [ "$int_step" -eq 0 ] && int_step=-1
        pid_integral=$(( pid_integral + int_step ))
    elif [ "$error" -eq 0 ]; then
        # 位于恒压点：积分温和回零
        [ "$pid_integral" -gt 0 ] && pid_integral=$(( pid_integral * 3 / 4 ))
        [ "$pid_integral" -lt 0 ] && pid_integral=$(( pid_integral * 3 / 4 ))
    fi
    [ "$pid_integral" -gt "$INTEGRAL_CLAMP" ] && pid_integral=$INTEGRAL_CLAMP
    [ "$pid_integral" -lt $(( 0 - INTEGRAL_CLAMP )) ] && pid_integral=$(( 0 - INTEGRAL_CLAMP ))

    # 新鲜采样到达时按真实采样间隔 gauge_dt_ms 计算斜率，避免 5s 慢刷/0.2s 高频拍下将 Δvbat 人为放大数倍压死升流
    deriv_dt=$dt_ms
    if [ "$gauge_fresh" = "1" ] && [ "$gauge_dt_ms" -gt "$deriv_dt" ]; then
        deriv_dt=$gauge_dt_ms
        [ "$deriv_dt" -gt 10000 ] && deriv_dt=10000
    fi
    deriv=$(( (error - pid_last_error) * 10000 / deriv_dt ))
    pid_last_error=$error
    p=$(( KP * error + KI * pid_integral + KD * deriv ))
    adjust=0
    [ "$p" -gt 0 ] && adjust=1
    [ "$p" -lt 0 ] && adjust=-1
    [ "$g_vbat_mv" -gt "$eff_setpoint" ] && [ "$adjust" -gt 0 ] && adjust=0
    if [ "$g_vbat_mv" -lt "$eff_setpoint" ] && [ "$adjust" -lt 0 ]; then
        # 仅在进入停升区且本拍新鲜采样快冲将越过恒压点时，放行负向预刹车
        if [ "$g_vbat_mv" -lt "$eff_stop" ] || [ "$gauge_fresh" != "1" ] \
           || [ "$gauge_dv_mv" -lt 8 ] || [ $(( g_vbat_mv + gauge_dv_mv )) -lt "$eff_setpoint" ]; then
            adjust=0
        fi
    fi
    if [ "$adjust" -gt 0 ]; then
        [ "$g_vbat_mv" -ge "$eff_stop" ] && adjust=0
        if [ "$g_vbat_mv" -ge "$eff_warn" ] && [ "$freeze_raise" = "0" ]; then
            warn_tick=$(( (warn_tick + 1) % 2 ))
            [ "$warn_tick" = "1" ] && adjust=0
        fi
        [ "$gauge_stale" = "1" ] && [ "$pps_db" != "1" ] && adjust=0
        [ "$freeze_raise" = "1" ] && adjust=0
        [ "$cv_only" = "1" ] && adjust=0
    fi
    _pid_adjust=$adjust
    if [ "$cv_only" = "1" ] && [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ] && [ "$adjust" = "0" ]; then
        target_current=300
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        [ "$pps_env" -gt 0 ] && [ "$target_current" -gt "$pps_env" ] && target_current=$pps_env
        [ "$target_current" != "$last_written_ma" ] && _pid_write=1
        return 0
    elif [ "$adjust" != "0" ]; then
        coarse_ok=0
        coarse_step=${RAMP_COARSE_MA:-0}
        if [ "$adjust" -gt 0 ] && [ "$coarse_step" -gt 0 ] && [ "$gauge_seen_fresh" = "1" ] && [ "$gauge_stale" = "0" ] && [ "$cap_current" -gt 0 ] \
           && [ "$target_current" -lt $(( cap_current * ${RAMP_COARSE_BELOW_PCT:-85} / 100 )) ]; then
            if [ "$g_chgtype" = "8" ]; then
                # 三方 PPS：受跟流包络保护，慢刷模式限单次新鲜采样 <=150mA，正常 1s 刷新下低 SOC <=300mA / 高 SOC <=200mA
                if [ "$gauge_slow_mode" = "1" ]; then
                    if [ "$gauge_fresh" = "1" ] && [ "$g_vbat_mv" -lt "$eff_warn" ]; then
                        [ "$coarse_step" -gt 150 ] && coarse_step=150
                        coarse_ok=1
                    fi
                elif [ "$g_vbat_mv" -lt $(( eff_setpoint - 220 )) ] && [ "$g_soc" -lt 75 ]; then
                    [ "$coarse_step" -gt 300 ] && coarse_step=300
                    coarse_ok=1
                elif [ "$g_vbat_mv" -lt "$eff_warn" ]; then
                    [ "$coarse_step" -gt 200 ] && coarse_step=200
                    coarse_ok=1
                fi
            elif [ "$g_vbat_mv" -lt $(( eff_setpoint - 120 )) ]; then
                coarse_ok=1
            fi
        fi
        if [ "$coarse_ok" = "1" ]; then
            next_curr=$(( target_current + coarse_step ))
        else
            next_curr=$(( target_current * (100 + adjust) / 100 ))
        fi
        [ "$adjust" -gt 0 ] && [ "$next_curr" -le "$target_current" ] && next_curr=$((target_current + 1))
        [ "$adjust" -lt 0 ] && [ "$next_curr" -ge "$target_current" ] && [ "$target_current" -gt 0 ] && next_curr=$((target_current - 1))
        target_current=$next_curr
        if [ "$cv_only" = "0" ] && [ "$target_current" -lt 500 ]; then
            target_current=500
        elif [ "$cv_only" = "1" ] && [ "$target_current" -lt 300 ] && [ "$g_vbat_mv" -lt "$eff_setpoint" ]; then
            target_current=300
        fi
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        [ "$pps_env" -gt 0 ] && [ "$target_current" -gt "$pps_env" ] && target_current=$pps_env
        [ "$target_current" -lt 0 ] && target_current=0
        # 仅当钳位后目标相对上次实际写入值变化时刷写 sysfs，消除稳态无效刷写
        [ "$target_current" != "$last_written_ma" ] && _pid_write=1
    elif [ "$pps_env" -gt 0 ] && [ "$target_current" -gt "$pps_env" ]; then
        # PPS 跟踪包络主动回收虚高目标电流（切入内核 ±200mA 保持/降压带）
        target_current=$pps_env
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        [ "$target_current" -lt 0 ] && target_current=0
        [ "$target_current" != "$last_written_ma" ] && _pid_write=1
    elif [ "$last_written_ma" -lt 0 ]; then
        # 若此前（如 TIMER_RESET 撤票后）尚未重新下发电流票，即使 adjust=0 也需恢复写入
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        [ "$pps_env" -gt 0 ] && [ "$target_current" -gt "$pps_env" ] && target_current=$pps_env
        [ "$target_current" -lt 0 ] && target_current=0
        _pid_write=1
    fi
}
timer_reset() {
    local tr_reason=${1:-throttle} pulse_ms pulse_s pulse_frac pulse_arg poll=0 renego_ok=0 now_end
    log "TIMER_RESET #$((timer_reset_count+1)) start reason=$tr_reason type=$g_chgtype soc=$g_soc temp=$g_temp vbat=$g_vbat_mv ibat=$g_ibat_ma peak=$adapter_peak_ibat tgt=$target_current vbus=$g_vbus_mv"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,TIMER_START"

    # ① 触发前先撤 UFCS_CURR，避免带压重协商
    vset $VOT/UFCS_CURR/force_active 0 || true
    vset $VOT/UFCS_CURR/force_val 0 || true
    last_written_ma=-1

    # ② 若 VOOC_ENABLE=1，复位期间临时写 VOOC_DISABLE=1 防止双协议头被 CPA 仲裁成 SVOOC(14)
    # 提前置位 vooc_temp_disabled=1，确保即使部分写失败也能被恢复路径还原
    if [ "$VOOC_ENABLE" = "1" ]; then
        vooc_temp_disabled=1
        if set_disable_node VOOC_DISABLE 1; then
            log "TIMER_RESET temp VOOC_DISABLE=1 (guard against SVOOC takeover)"
        else
            log "TIMER_RESET temp VOOC_DISABLE=1 partial/failed (will restore on exit)"
        fi
    fi

    if ! vset "$MMI" 0; then
        log "TIMER_RESET write0 failed"
        last_timer_reset_ms=$(now_ms)
        mmi_restore || true
        restore_vooc_temp_disable
        thermal_reset_window "$g_temp" "$last_timer_reset_ms"
        return 1
    fi
    pulse_ms=$TIMER_RESET_PULSE_MS
    is_num "$pulse_ms" && [ "$pulse_ms" -ge 1000 ] || pulse_ms=2000
    pulse_s=$((pulse_ms / 1000))
    pulse_frac=$((pulse_ms % 1000))
    if [ "$pulse_frac" -lt 10 ]; then
        pulse_frac="00$pulse_frac"
    elif [ "$pulse_frac" -lt 100 ]; then
        pulse_frac="0$pulse_frac"
    fi
    pulse_arg="${pulse_s}.${pulse_frac}"
    if [ "$DRY_RUN" != "1" ]; then
        sleep "$pulse_arg" 2>/dev/null || sleep "$pulse_s"
    fi
    if ! mmi_restore; then
        log "TIMER_RESET write1 failed -> retry"
        if ! mmi_restore; then
            log "TIMER_RESET write1 retry failed -> write_fail"
            restore_vooc_temp_disable
            write_fail=1
            return 1
        fi
    fi
    timer_reset_count=$((timer_reset_count + 1))
    last_timer_reset_ms=$(now_ms)
    saw_high_v=0
    renegotiate_until_ms=$((last_timer_reset_ms + 15000))
    [ "$renegotiate_until_ms" -eq 0 ] && renegotiate_until_ms=1
    if [ "$DRY_RUN" != "1" ]; then
        while [ "$poll" -lt 12 ]; do
            sleep 1
            poll=$((poll + 1))
            if fetch; then
                if [ "$g_online" = "0" ]; then
                    renegotiate_until_ms=0
                    break
                fi
                case "$g_chgtype" in
                    14)
                        # 若仍被仲裁成 SVOOC(14)，立即中止轮询并清零重协商窗，让主循环当拍释放
                        renegotiate_until_ms=0
                        break
                        ;;
                    8|15)
                        if v_high_ok; then
                            renego_ok=1
                            saw_high_v=1
                            renegotiate_until_ms=0
                            break
                        fi
                        ;;
                esac
            fi
        done
    else
        renego_ok=1
        renegotiate_until_ms=0
    fi
    # 恢复原协议开关（含 VOOC_DISABLE）
    restore_vooc_temp_disable

    now_end=$(now_ms)
    if [ "$renego_ok" = "0" ] && [ "$g_online" = "1" ] && [ "$g_chgtype" != "14" ]; then
        renegotiate_until_ms=$(( now_end + 8000 ))
        [ "$renegotiate_until_ms" -eq 0 ] && renegotiate_until_ms=1
    else
        renegotiate_until_ms=0
    fi
    last_timer_reset_ms=$now_end
    adapter_peak_ibat=0
    throttle_hits=0
    # 重置温控滑动窗口基准，避免断充冷却负温差干扰温控
    thermal_reset_window "$g_temp" "$now_end"
    local _ramp_tag=""
    if [ "$renego_ok" = "1" ] && [ "$g_vbus_mv" -lt 8000 ]; then
        _ramp_tag=" (ramping)"
    fi
    log "TIMER_RESET done pulse=${pulse_arg}s poll=${poll}s renego=$renego_ok count=$timer_reset_count vbus=$g_vbus_mv ibat=$g_ibat_ma type=$g_chgtype$_ramp_tag"
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,TIMER_DONE"
    return 0
}
cleanup_done=0
cleanup() {
    clear_kernel_hooks
    shell_temp_inject_clear
    full_hook_on=0
    ladder_hook_on=0
    warm_hook_on=0
    pdo_hook_on=0
    shell_inject_on=0
    shell_inject_val_last=""
    [ "$cleanup_done" = "1" ] && return 0
    cleanup_done=1
    log "CLEANUP"
    restore_vooc_temp_disable
    if [ "$preserve_chg_disable" = "1" ]; then
        release_all keep_chg_disable
    else
        release_all
    fi
    rm -f "$MODDIR/logs/.thermal" "$MODDIR/logs/.thermal.tmp.$$" \
          "$MODDIR/logs/.state" "$MODDIR/logs/.state.tmp.$$" 2>/dev/null
    _last_thermal_line=""
    _last_state_line=""
    conf_lock_force_release
    rm -rf "$LOCKD" 2>/dev/null
}
trap 'cleanup; exit 0' INT TERM HUP
trap cleanup EXIT
check_protocol_safety() {
    if ! enforce_protocol_safety; then
        if [ "$proto_safety_logged" = "0" ]; then
            log "ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1"
            proto_safety_logged=1
        fi
    else
        proto_safety_logged=0
    fi
}
load_conf() {
    conf_parse_file "$CONF"
    check_protocol_safety
}
load_conf
ufcs_last=$UFCS_ENABLE
vooc_last=$VOOC_ENABLE
pps_last=$PPS_ENABLE
bypass_buck_last=$BYPASS_FORCE_BUCK
fv_last=$FV_TARGET
gauge_last=$GAUGE_RATE
if ! check_nodes; then
    log "NODE_CHECK failed -> exit"
    exit 1
fi
log "cvchg v1.24.5 start DRY_RUN=$DRY_RUN thermal_tgt=$THERMAL_TARGET floor=$DERATE_FLOOR_MA setpoint=$SETPOINT pps_sp=$PPS_SETPOINT fv=$FV_TARGET red=$HARD_RED failsafe=$FAILSAFE hold=$FAILSAFE_HOLD_TICKS max_temp=$ENGAGE_MAX_TEMP resume_temp=$ENGAGE_RESUME_TEMP cv_soc=$SOC_CV_ONLY cv_vbat=$VBAT_CV_ONLY ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE bypass_buck=$BYPASS_FORCE_BUCK ladder=$LADDER_HOOK_ENABLE/+${LADDER_MV_MARGIN}mv full_hook=$FULL_HOOK_ENABLE cap_max=$CAP_MAX pps_cap=$PPS_CAP_MAX div=$VOTABLE_DIV"
echo "epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note" > "$LOGCSV"
csv "$(date +%s.%N),init,,,,,,,,start"
_init_temp=""
if read_batt_temp; then
    _init_temp=$_batt_temp
    ht_hold_is_active "$_init_temp" "$ENGAGE_MAX_TEMP" "$ENGAGE_RESUME_TEMP"
    _ht_active=$?
else
    ht_hold_is_active
    _ht_active=$?
fi
log "STARTUP_CLEANUP stale forces"
if [ "$_ht_active" = "0" ]; then
    high_temp_hold=1
    high_temp_logged=1
    if is_int "$_init_temp" && [ "$_init_temp" -ge "$ENGAGE_MAX_TEMP" ]; then
        ht_hold_set
    fi
    release_all
    plc_force_buck_clear || true
    log "STARTUP_HIGH_TEMP_HOLD temp=${_init_temp:-NA} max=$ENGAGE_MAX_TEMP resume=$ENGAGE_RESUME_TEMP -> stock (protocol switches deferred)"
elif ht_hold_exists; then
    ht_hold_clear
    release_and_sync_proto
    log "HIGH_TEMP_RESUME_STARTUP temp=${_init_temp:-NA} <= $ENGAGE_RESUME_TEMP ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE"
else
    release_and_sync_proto
    log "PROTO_SWITCHES ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE bypass_buck=$BYPASS_FORCE_BUCK (replug required after proto change)"
fi
if [ "$high_temp_hold" = "0" ] && plc_bypass_active; then
    plc_hold=1
    plc_clear_hits=0
    plc_timeout_hits=0
    log "STARTUP_PLC_BYPASS_HOLD status=${_plc_status:-NA} -> defer engage to stock"
fi
# now_ms 差值单调性自检（兼容开机 >24.85 天 32 位回绕，绝不做绝对值 >0 判断）
_now1=$(now_ms)
sleep 0.05 2>/dev/null || sleep 1
_now2=$(now_ms)
_nowd=$(( _now2 - _now1 ))
if ! is_ms_val "$_now1" || ! is_ms_val "$_now2" || [ "$_nowd" -lt 0 ] || [ "$_nowd" -gt 10000 ]; then
    log "NOW_MS_SANITY_FAIL t1=$_now1 t2=$_now2 dt=$_nowd -> 时间基准异常"
else
    log "NOW_MS ok now=$_now2 dt=${_nowd}ms (开机毫秒)"
fi
ladder_health_ms=$_now2
last_drop_ms=$_now2
write_state_file

while true; do
    _tick=$(( ${_tick:-0} + 1 ))
    _tlog=0; { [ "$_tick" -le 5 ] || [ $(( _tick % 10 )) -eq 0 ]; } && _tlog=1
    [ "$_tlog" = "1" ] && { read_val "$USB_ONLINE_FILE"; log "TICK $_tick phase=loop_enter online=${_rv:-NA}"; }
    load_conf
    [ "$_tlog" = "1" ] && log "TICK $_tick phase=conf_loaded engaged=${engaged:-0} target=${target_current:-0}"
    if [ "$UFCS_ENABLE" != "$ufcs_last" ] || [ "$VOOC_ENABLE" != "$vooc_last" ] || [ "$PPS_ENABLE" != "$pps_last" ]; then
        ufcs_last=$UFCS_ENABLE
        vooc_last=$VOOC_ENABLE
        pps_last=$PPS_ENABLE
        if [ "$high_temp_hold" = "0" ]; then
            apply_protocol_switches || true
            log "PROTO_SWITCHES changed ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE -> replug required"
        else
            log "PROTO_SWITCHES changed ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE during high_temp_hold (deferred)"
        fi
    fi
    if [ "$BYPASS_FORCE_BUCK" != "$bypass_buck_last" ]; then
        bypass_buck_last=$BYPASS_FORCE_BUCK
        if [ "$high_temp_hold" = "0" ]; then
            sync_plc_force_buck "$BYPASS_FORCE_BUCK" || true
            log "BYPASS_FORCE_BUCK=$BYPASS_FORCE_BUCK hot-applied"
        else
            log "BYPASS_FORCE_BUCK=$BYPASS_FORCE_BUCK changed during high_temp_hold (deferred)"
        fi
    fi
    if [ "$FV_TARGET" != "$fv_last" ]; then
        fv_last=$FV_TARGET
        if [ "$engaged" = "1" ]; then
            vset $VOT/FV_MAX/force_val "$FV_TARGET" || write_fail=1
            vset $VOT/FV_MAX/force_active 1 || write_fail=1
            log "FV_TARGET=$FV_TARGET hot-applied"
        fi
    fi
    if [ "$GAUGE_RATE" != "$gauge_last" ]; then
        gauge_last=$GAUGE_RATE
        if [ "$engaged" = "1" ]; then
            vset $VOT/GAUGE_UPDATE/force_val "$GAUGE_RATE" || write_fail=1
            vset $VOT/GAUGE_UPDATE/force_active 1 || write_fail=1
            log "GAUGE_RATE=$GAUGE_RATE hot-applied"
        fi
    fi
    if ! fetch; then
        fetch_fail=$((fetch_fail + 1))
        log "FETCH_FAIL x$fetch_fail"
        if [ "$fetch_fail" -ge 3 ]; then
            read_val "$USB_ONLINE_FILE"; _usb_on=$_rv
            if [ "$failsafe_latched" = "1" ] && [ "$_usb_on" = "1" ]; then
                log "FETCH_FAIL x3 (failsafe_latched=1 online=1) -> release keep_chg_disable & exit"
                preserve_chg_disable=1
                release_all keep_chg_disable
            else
                log "FETCH_FAIL x3 -> release all & exit"
                release_all
            fi
            exit 1
        fi
        write_state_file
        sleep 2
        continue
    fi
    fetch_fail=0
    [ "$_tlog" = "1" ] && log "TICK $_tick phase=fetched type=${g_chgtype:-?} temp=${g_temp:-?} soc=${g_soc:-?} ibat=${g_ibat_ma:-?} vbat=${g_vbat_mv:-?}"
    update_cap
    compute_eff_thresholds
    [ "$_tlog" = "1" ] && log "TICK $_tick phase=computed target=${target_current:-?} ceiling=${ceiling:-?} engaged=${engaged:-0}"
    if [ "$write_fail" = "1" ]; then
        read_val "$USB_ONLINE_FILE"; _usb_on=$_rv
        if [ "$failsafe_latched" = "1" ] && [ "$_usb_on" = "1" ]; then
            log "WRITE_FAIL (failsafe_latched=1 online=1) -> release keep_chg_disable & exit"
            preserve_chg_disable=1
            release_all keep_chg_disable
        else
            log "WRITE_FAIL -> release/exit"
            release_all
        fi
        exit 1
    fi
    now=$(now_ms)
    update_gauge_freshness "$now"
    # 无条件 60s 心跳 + 钩子健康检查（基于差值，兼容 >24.85 天溢出）
    if [ $(( now - ladder_health_ms )) -ge 60000 ]; then
        ladder_health_ms=$now
        read_val "$CVCHG_PARAM_DIR/puc_stat"; _ps=$_rv
        read_val "$CVCHG_PARAM_DIR/warm_stat"; _ws=$_rv
        read_val "$CVCHG_PARAM_DIR/pdo_stat"; _pds=$_rv
        log "HEALTH tick hook_on=$ladder_hook_on full_on=$full_hook_on warm_on=$warm_hook_on pdo_on=$pdo_hook_on sh_inj=$shell_inject_on plc=$plc_hold type=$g_chgtype temp=$g_temp soc=$g_soc puc_stat=[$_ps] warm_stat=[$_ws] pdo_stat=[$_pds]"
        ladder_health
    fi
    if [ "$g_online" != "1" ]; then
        # 区分“真拔线”与“协议掉线”：以 VBUS 是否存在（usb/online）为准
        read_val "$USB_ONLINE_FILE"; _usb_on=$_rv
        if [ "$_usb_on" = "0" ] || [ -z "$_usb_on" ]; then
            if [ "$engaged" = "1" ]; then
                release_all
            fi
            log "unplugged (usb_online=${_usb_on:-NA}), exit"
            exit 0
        fi
        if [ "$failsafe_latched" = "1" ]; then
            # 过压锁存期间适配器短暂重枚举导致 g_online=0（USB 仍在线）：保持 CHG_DISABLE=1，绝不误解锁存
            sync_kernel_hooks
            vset $VOT/CHG_DISABLE/force_val 1 || write_fail=1
            vset $VOT/CHG_DISABLE/force_active 1 || write_fail=1
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,FAILSAFE_HOLD"
            write_state_file
            sleep 1
            continue
        fi
        if plc_bypass_active; then
            plc_clear_hits=0
            plc_timeout_hits=0
            if [ "$plc_hold" = "0" ] || [ "$engaged" = "1" ]; then
                log "PLC_BYPASS_HOLD status=${_plc_status:-NA} online=0 type=$g_chgtype -> release to stock"
                csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PLC_BYPASS"
                release_and_sync_proto
                plc_hold=1
            else
                sync_kernel_hooks
            fi
            write_state_file
            sleep 2
            continue
        fi
        if [ "$engaged" = "1" ]; then
            release_all
            proto_lost_hits=$((proto_lost_hits + 1))
            log "PROTO_LOST type=$g_chgtype vbat=$g_vbat_mv ibat=$g_ibat_ma usb_online=1 hits=$proto_lost_hits -> wait re-negotiate (not exit)"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PROTO_LOST"
        else
            sync_kernel_hooks
        fi
        write_state_file
        sleep 2
        continue
    fi

    # ---- 安全最高优先级（绝不被重协商窗跳过）：FAILSAFE 锁存 / 实时过压 / 高温退回 ----
    if [ "$failsafe_latched" = "1" ]; then
        sync_kernel_hooks
        if [ "$g_vbat_mv" -lt "$FAILSAFE_RECOVER_MV" ]; then
            if vset $VOT/CHG_DISABLE/force_active 0 && vset $VOT/CHG_DISABLE/force_val 0; then
                log "FAILSAFE recover vbat=$g_vbat_mv -> release & re-engage after high-V"
                csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,FAILSAFE_RECOVER"
                failsafe_latched=0
                failsafe_hits=0
                failsafe_since_ms=0
                failsafe_last_hit_ms=0
                release_and_sync_proto
                pid_last_ms=$(now_ms)
                write_state_file
                sleep 2
                continue
            else
                log "FAILSAFE recover write failed -> write_fail"
                write_fail=1
                continue
            fi
        else
            vset $VOT/CHG_DISABLE/force_val 1 || write_fail=1
            vset $VOT/CHG_DISABLE/force_active 1 || write_fail=1
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,FAILSAFE_HOLD"
            write_state_file
            sleep 1
            continue
        fi
    fi
    # 实时电芯安全红线 FAILSAFE(4575mV)：即使处于重协商窗也立即响应
    # PPS 内核仅在 now_curr==target_curr 时才执行 -100mV VBUS 快降（每 500ms 步进 <=500mA），
    # 故 PPS 按首拍/新鲜帧相对实测电流逐级降 600mA（1s 内追平并解锁快降），UFCS 直降 DERATE_FLOOR_MA；
    # 计数要求跨有效新采样（或超时保底）而非 0.2s 盲读同帧 3 次；极端过压(>=min(FAILSAFE+25, 4610))零延迟瞬锁。
    if [ "$engaged" = "1" ] && [ "$g_vbat_mv" -ge "$FAILSAFE" ]; then
        if [ "$g_chgtype" = "8" ]; then
            if [ "$failsafe_hits" -eq 0 ] || [ "$gauge_fresh" = "1" ]; then
                if [ "$g_discharging" = "0" ] && [ "$g_ibat_ma" -gt 0 ]; then
                    _fs_tgt=$(( g_ibat_ma - 600 ))
                else
                    _fs_tgt=$DERATE_FLOOR_MA
                fi
                [ "$_fs_tgt" -lt 300 ] && _fs_tgt=300
                [ "$target_current" -gt "$_fs_tgt" ] && target_current=$_fs_tgt
            fi
        else
            _fs_tgt=$DERATE_FLOOR_MA
            if [ "$g_discharging" = "0" ] && [ "$g_ibat_ma" -gt 600 ]; then
                _fs_drop=$(( g_ibat_ma - 600 ))
                [ "$_fs_drop" -lt "$_fs_tgt" ] && _fs_tgt=$_fs_drop
            fi
            [ "$_fs_tgt" -lt 300 ] && _fs_tgt=300
            [ "$target_current" -gt "$_fs_tgt" ] && target_current=$_fs_tgt
        fi
        [ "$cap_current" -gt 0 ] && [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        if [ "$g_chgtype" = "8" ] || [ "$g_chgtype" = "15" ]; then
            write_current "$target_current" || true
        fi
        pid_integral=0
        freeze_raise=1
        cv_only=1

        _fs_instant=$(( FAILSAFE + 25 ))
        [ "$_fs_instant" -gt 4610 ] && _fs_instant=4610
        _fs_counted=0
        if [ "$g_vbat_mv" -ge "$_fs_instant" ]; then
            failsafe_hits=$FAILSAFE_HOLD_TICKS
            [ "$failsafe_since_ms" -eq 0 ] && failsafe_since_ms=$now
            failsafe_last_hit_ms=$now
            _fs_counted=1
        elif [ "$failsafe_hits" -eq 0 ]; then
            failsafe_hits=1
            failsafe_since_ms=$now
            failsafe_last_hit_ms=$now
            _fs_counted=1
        else
            _fs_step_ms=$(( now - failsafe_last_hit_ms ))
            _fs_elapsed_ms=$(( now - failsafe_since_ms ))
            _fs_min_step=$GAUGE_RATE
            [ "$_fs_min_step" -lt 800 ] && _fs_min_step=800
            if { [ "$gauge_fresh" = "1" ] && [ "$_fs_step_ms" -ge 500 ]; } \
               || { [ "$_fs_step_ms" -ge "$_fs_min_step" ] && [ "$_fs_elapsed_ms" -ge 1500 ]; }; then
                failsafe_hits=$((failsafe_hits + 1))
                failsafe_last_hit_ms=$now
                _fs_counted=1
            fi
        fi

        if [ "$_fs_counted" = "1" ]; then
            log "FAILSAFE vbat=$g_vbat_mv hits=$failsafe_hits/$FAILSAFE_HOLD_TICKS fresh=$gauge_fresh target=$target_current"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,FAILSAFE"
        fi
        if [ "$failsafe_hits" -ge "$FAILSAFE_HOLD_TICKS" ] && [ "$failsafe_latched" = "0" ]; then
            failsafe_latched=1
            sync_kernel_hooks
            vset $VOT/CHG_DISABLE/force_val 1 || write_fail=1
            vset $VOT/CHG_DISABLE/force_active 1 || write_fail=1
            log "FAILSAFE latch $failsafe_hits >= $FAILSAFE_HOLD_TICKS -> CHG_DISABLE (no release)"
        fi
        write_state_file
        sleep 0.5
        continue
    else
        failsafe_hits=0
        failsafe_since_ms=0
        failsafe_last_hit_ms=0
    fi
    if [ "$g_temp" -ge "$ENGAGE_MAX_TEMP" ]; then
        if [ "$engaged" = "1" ]; then
            log "HIGH_TEMP_RELEASE temp=$g_temp >= $ENGAGE_MAX_TEMP (proto=$active_proto) -> stock"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HIGH_TEMP_RELEASE"
            high_temp_logged=0
        fi
        if [ "$high_temp_logged" = "0" ]; then
            [ "$engaged" = "1" ] || {
                log "HIGH_TEMP_HOLD temp=$g_temp >= $ENGAGE_MAX_TEMP -> wait <= $ENGAGE_RESUME_TEMP"
                csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HIGH_TEMP_HOLD"
            }
            release_all
            plc_force_buck_clear || true
            ht_hold_set
            high_temp_logged=1
        elif ! ht_hold_exists; then
            log "HIGH_TEMP_HOLD temp=$g_temp >= $ENGAGE_MAX_TEMP -> wait <= $ENGAGE_RESUME_TEMP (re-hold)"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HIGH_TEMP_HOLD"
            release_all
            plc_force_buck_clear || true
            ht_hold_set
        else
            clear_kernel_hooks
            shell_temp_inject_clear
            full_hook_on=0
            ladder_hook_on=0
            warm_hook_on=0
            pdo_hook_on=0
            shell_inject_on=0
            shell_inject_val_last=""
        fi
        high_temp_hold=1
        write_state_file
        sleep 5
        continue
    elif [ "$high_temp_hold" = "1" ]; then
        if [ "$g_temp" -le "$ENGAGE_RESUME_TEMP" ]; then
            ht_hold_clear
            high_temp_hold=0
            high_temp_logged=0
            check_protocol_safety
            apply_protocol_switches || true
            log "HIGH_TEMP_RESUME temp=$g_temp <= $ENGAGE_RESUME_TEMP ufcs=$UFCS_ENABLE vooc=$VOOC_ENABLE pps=$PPS_ENABLE"
        else
            if [ "$engaged" = "1" ]; then
                release_all
            else
                clear_kernel_hooks
                shell_temp_inject_clear
                full_hook_on=0
                ladder_hook_on=0
                warm_hook_on=0
                pdo_hook_on=0
                shell_inject_on=0
                shell_inject_val_last=""
            fi
            write_state_file
            sleep 5
            continue
        fi
    fi

    # ---- 系统旁路充电（ColorOS PLC）让渡：优先交还原厂，避免 force_active 覆盖 PLC_VOTER ----
    # 优先级位于 FAILSAFE / 高温保护之后、sync_kernel_hooks / ENGAGE / TIMER_RESET / BUS_DROP 之前：
    #   - status=3(enable) / 4(wait)：立即释放全部强控节点、钩子与壳温注入；
    #   - status=5(timeout)：ColorOS BypassChargeController 每 180s 触发超时后立即续期回 3，
    #     若已在 plc_hold 中，容忍最多 3 拍（~6s）等待续期，避免 180s 节点瞬时抢占；
    #   - 退出旁路（status=0/1/2 等）：连续 2 拍（~4s）确证已退出后才解除让渡恢复接管。
    if plc_bypass_active; then
        plc_clear_hits=0
        plc_timeout_hits=0
        if [ "$plc_hold" = "0" ] || [ "$engaged" = "1" ]; then
            log "PLC_BYPASS_HOLD status=${_plc_status:-NA} type=$g_chgtype soc=$g_soc temp=$g_temp vbat=$g_vbat_mv -> release to stock"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PLC_BYPASS"
            release_and_sync_proto
            plc_hold=1
        else
            sync_kernel_hooks
        fi
        write_state_file
        sleep 2
        continue
    elif [ "$plc_hold" = "1" ]; then
        if [ "${_plc_status:-}" = "5" ]; then
            plc_clear_hits=0
            plc_timeout_hits=$((plc_timeout_hits + 1))
            if [ "$plc_timeout_hits" -lt 4 ]; then
                sync_kernel_hooks
                write_state_file
                sleep 2
                continue
            fi
            plc_hold=0
            plc_timeout_hits=0
            log "PLC_BYPASS_RESUME status=5(timeout_expired) -> re-allow engage"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PLC_RESUME"
        else
            plc_timeout_hits=0
            plc_clear_hits=$((plc_clear_hits + 1))
            if [ "$plc_clear_hits" -lt 2 ]; then
                sync_kernel_hooks
                write_state_file
                sleep 2
                continue
            fi
            plc_hold=0
            plc_clear_hits=0
            log "PLC_BYPASS_RESUME status=${_plc_status:-NA} -> re-allow engage"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,PLC_RESUME"
        fi
    fi

    # 统一收口内核钩子（安全阀 + 配置热重载同步）
    sync_kernel_hooks

    # 充满终止态：SOC 掉回 < TERM_SOC - 5（相对滞回，默认 <95）时自动解除，重新允许接管
    if [ "$done_full" = "1" ]; then
        _res_soc=$(( TERM_SOC - 5 ))
        if [ "$g_soc" -lt "$_res_soc" ]; then
            done_full=0
            term_hits=0
            log "DONE_FULL_RESUME soc=$g_soc < $_res_soc (TERM_SOC=$TERM_SOC) -> re-allow engage"
        else
            write_state_file
            sleep 5
            continue
        fi
    fi

    # 重协商窗口门控（位于所有安全检查之后；遇 SVOOC=14 立刻清零放行释放）
    if [ "$engaged" = "1" ] && [ "$renegotiate_until_ms" -ne 0 ]; then
        if [ $(( renegotiate_until_ms - now )) -le 0 ]; then
            renegotiate_until_ms=0
        elif [ "$g_chgtype" = "14" ]; then
            renegotiate_until_ms=0
        else
            case "$g_chgtype" in
                8|15)
                    if [ "$cap_valid" != "1" ]; then
                        write_state_file
                        sleep 1
                        continue
                    fi
                    ;;
                *)
                    write_state_file
                    sleep 1
                    continue
                    ;;
            esac
        fi
    fi

    if [ "$last_chgtype" = "0" ]; then
        last_chgtype=$g_chgtype
    elif [ "$g_chgtype" != "$last_chgtype" ]; then
        case "$last_chgtype" in
            8)
                vset $VOT/PPS_CURR/force_active 0 || write_fail=1
                vset $VOT/PPS_CURR/force_val 0 || write_fail=1
                ;;
            15)
                vset $VOT/UFCS_CURR/force_active 0 || write_fail=1
                vset $VOT/UFCS_CURR/force_val 0 || write_fail=1
                ;;
        esac
        log "PROTO_SWITCH $last_chgtype -> $g_chgtype; old CURR cleared"
        last_chgtype=$g_chgtype
        drop_lo_since_ms=0
        last_written_ma=-1
        if [ "$engaged" = "1" ]; then
            active_proto=$g_chgtype
            case "$g_chgtype" in
                8|15)
                    if [ "$cap_valid" = "1" ]; then
                        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
                        write_current "$target_current" || continue
                    fi
                    ;;
            esac
        fi
    fi

    # ---- drop_count 恢复（位于协议门控与 engaged=0 判定之前，确保熔断或 5V 驻留期均可恢复！）----
    # 降温 >=3.0℃（相对 drop_temp_ref）或 SOC 前进 >=10 点 -> 清零；连续 5 分钟无新 drop -> 递减
    if [ "$drop_count" -gt 0 ]; then
        if [ $(( drop_temp_ref - g_temp )) -ge 30 ] || [ $(( g_soc - drop_soc_ref )) -ge 10 ]; then
            log "DROP_RESET drop_count=$drop_count -> 0 (temp=$g_temp ref_t=$drop_temp_ref soc=$g_soc ref_soc=$drop_soc_ref)"
            drop_count=0
            drop_limit_logged=0
            drop_soc_ref=$g_soc
            drop_temp_ref=$g_temp
            last_drop_ms=$now
        elif [ $(( now - last_drop_ms )) -ge 300000 ]; then
            drop_count=$(( drop_count - 1 ))
            drop_limit_logged=0
            last_drop_ms=$now
            log "DROP_DECAY drop_count=$drop_count (no drop for 5min)"
        fi
    else
        drop_soc_ref=$g_soc
        drop_temp_ref=$g_temp
    fi

    case "$g_chgtype" in
        8|15) : ;;
        *)
            if [ "$engaged" = "1" ]; then
                log "unsupported protocol type=$g_chgtype -> release"
                release_and_sync_proto
            fi
            write_state_file
            sleep 5
            continue
            ;;
    esac
    if [ "$cap_valid" != "1" ]; then
        if [ "$engaged" = "1" ]; then
            log "cap invalid -> release"
            release_and_sync_proto
        fi
        write_state_file
        sleep 1
        continue
    fi

    if [ "$engaged" = "0" ]; then
        if ! v_high_ok; then
            write_state_file
            sleep 2
            continue
        fi
        if [ "$drop_count" -gt 0 ] && [ "$drop_count" -ge "$MAX_REENGAGE" ]; then
            if [ "$drop_limit_logged" = "0" ]; then
                log "drop limit reached $drop_count >= $MAX_REENGAGE, no engage"
                drop_limit_logged=1
            fi
            write_state_file
            sleep 5
            continue
        fi
        apply_forces
        [ "$write_fail" = "1" ] && continue
        set_cv_only
        set_initial_target
        pid_integral=0
        pid_last_error=0
        pid_last_ms=$(now_ms)
        last_written_ma=-1
        write_current "$target_current" || continue
        engaged=1
        active_proto=$g_chgtype
        term_hits=0
        saw_high_v=0
        freeze_raise=0
        failsafe_hits=0
        failsafe_since_ms=0
        failsafe_last_hit_ms=0
        drop_lo_since_ms=0
        ladder_dead=0
        adapter_peak_ibat=0
        throttle_hits=0
        last_timer_reset_ms=$pid_last_ms
        gauge_engage_ms=$pid_last_ms
        gauge_rearm_ms=0
        gauge_fresh=0
        gauge_seen_fresh=0
        gauge_stale=0
        gauge_slow_mode=0
        if [ "$dropped_to_5v" = "1" ]; then
            dropped_to_5v=0
            # 重接管保留温控积分 ith_cur，仅将滑动窗口基准重置为当前温度（无 t_prev=0 炸弹）
            thermal_reset_window "$g_temp" "$pid_last_ms"
            log "RE-ENGAGE drop=$drop_count max=$MAX_REENGAGE type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv ith=$ith_cur target=$target_current"
            csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,REENGAGE"
        else
            log "ENGAGE type=$g_chgtype soc=$g_soc vbat=$g_vbat_mv ibat=$g_ibat_ma cap=$cap_current sp=$eff_setpoint cv=$cv_only target=$target_current"
        fi
        sync_kernel_hooks
    fi

    set_cv_only
    rearm_active_forces "$now"
    if [ "$cv_only" = "1" ] && [ "$g_ibat_ma" -le 10 ]; then
        zero_ibat_hits=$((zero_ibat_hits + 1))
        if [ "$zero_ibat_hits" -ge 10 ]; then
            log "CV_ZERO ibat=$g_ibat_ma vbat=$g_vbat_mv target=$target_current"
            zero_ibat_hits=0
        fi
    else
        zero_ibat_hits=0
    fi

    # 记录本轮 UFCS 高压净充电流峰值，供按需适配器降档检测
    if [ "$engaged" = "1" ] && [ "$g_chgtype" = "15" ] && [ "$g_discharging" = "0" ] && v_high_ok; then
        [ "$g_ibat_ma" -gt "$adapter_peak_ibat" ] && adapter_peak_ibat=$g_ibat_ma
    fi

    # Timer Reset（按需适配器降档检测 + 温控/电流收益准入 + 180min 原厂超时兜底）：
    #   仅 UFCS、非 CV、温度 < ENGAGE_MAX_TEMP-20(48.0℃)、温控近期未降流(30s)、
    #   目标电流与温控天花板均 >=5800mA、端压留足余量、SOC<上限、达到最小冷却间隔；
    #   且确证适配器发生真实降档（target-ibat>=1200mA 且曾达峰且较峰跌>=1000mA）连续 3 拍才触发。
    now=$(now_ms)
    if [ "$TIMER_RESET_ENABLE" = "1" ] && [ "$engaged" = "1" ] && [ "$g_online" = "1" ] \
       && [ "$done_full" = "0" ] && [ "$cv_only" = "0" ] && [ "$failsafe_latched" = "0" ] \
       && [ "$g_discharging" = "0" ] && [ "$g_chgtype" = "15" ] && v_high_ok \
       && [ "$g_vbat_mv" -lt $((eff_setpoint - TIMER_RESET_VBAT_MARGIN)) ] \
       && [ "$g_soc" -lt "$TIMER_RESET_SOC" ] && [ "$timer_reset_count" -lt "$TIMER_RESET_MAX" ] \
       && [ "$g_temp" -lt $((ENGAGE_MAX_TEMP - 20)) ] \
       && { [ "$thermal_drop_ms" -eq 0 ] || [ $(( now - thermal_drop_ms )) -ge 30000 ]; }; then
        _tr_elapsed=$(( now - last_timer_reset_ms ))
        _tr_min_ms=$(( TIMER_RESET_INTERVAL * 850 ))
        [ "$_tr_min_ms" -lt 30000 ] && _tr_min_ms=30000
        if [ "$_tr_elapsed" -ge 10800000 ]; then
            # 180 分钟兜底：防原厂 270 分钟 UFCS 超时断充
            timer_reset "timeout180m"
            pid_last_ms=$(now_ms)
            write_state_file
            continue
        elif [ "$_tr_elapsed" -ge "$_tr_min_ms" ] \
             && [ "$target_current" -ge 5800 ] && [ "$ceiling" -ge 5800 ] \
             && [ "$g_ibat_ma" -ge 2000 ] \
             && [ $(( target_current - g_ibat_ma )) -ge 1200 ] \
             && [ "$adapter_peak_ibat" -ge $(( target_current - 800 )) ] \
             && [ $(( adapter_peak_ibat - g_ibat_ma )) -ge 1000 ]; then
            throttle_hits=$((throttle_hits + 1))
            if [ "$throttle_hits" -ge 3 ]; then
                timer_reset "adapter_throttle"
                pid_last_ms=$(now_ms)
                write_state_file
                continue
            fi
        else
            throttle_hits=0
        fi
    else
        throttle_hits=0
    fi

    v_high_ok && saw_high_v=1

    now=$(now_ms)
    thermal_step "$g_temp" "$cap_current" "$DERATE_FLOOR_MA" "$THERMAL_TARGET" "$now"
    ceiling=$_th_ceil

    # HARD_RED 硬红线降流（先锚定 min(target, ibat) 防虚高无效，再定点降 8%；PPS 至少压破 -200mA 死区）
    if [ "$g_vbat_mv" -ge "$eff_hard_red" ]; then
        _red_base=$target_current
        if [ "$g_discharging" = "0" ] && [ "$g_ibat_ma" -gt 0 ] && [ "$_red_base" -gt "$g_ibat_ma" ]; then
            _red_base=$g_ibat_ma
        fi
        next_curr=$(( _red_base * (100 - MAX_STEP_EMERG_PCT) / 100 ))
        if [ "$g_chgtype" = "8" ] && [ "$g_discharging" = "0" ] && [ "$g_ibat_ma" -gt 550 ]; then
            _pps_red=$(( g_ibat_ma - 250 ))
            [ "$_pps_red" -lt "$next_curr" ] && next_curr=$_pps_red
        elif [ "$g_chgtype" = "15" ] && [ "$last_written_ma" -ge 350 ]; then
            _ufcs_red=$(( last_written_ma - 50 ))
            [ "$next_curr" -gt "$_ufcs_red" ] && next_curr=$_ufcs_red
        fi
        [ "$next_curr" -ge "$target_current" ] && [ "$target_current" -gt 0 ] && next_curr=$((target_current - 1))
        target_current=$next_curr
        [ "$target_current" -gt "$ceiling" ] && target_current=$ceiling
        [ "$target_current" -gt "$cap_current" ] && target_current=$cap_current
        [ "$target_current" -lt 300 ] && target_current=300
        write_current "$target_current" || continue
        pid_integral=0
        freeze_raise=1
        log "HARD_RED vbat=$g_vbat_mv red=$eff_hard_red ibat=$g_ibat_ma -> target=$target_current (raise frozen)"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,HARD_RED"
        write_state_file
        sleep 0.5
        continue
    fi
    if [ "$freeze_raise" = "1" ] && [ "$g_vbat_mv" -lt "$eff_warn" ]; then
        freeze_raise=0
        log "unfreeze raise, vbat=$g_vbat_mv"
    fi

    # BUS_DROP 时间制防抖（连续低 VBUS >= 3500ms 才判掉 5V；非 CV <=1200mA 或 CV <=2000mA 尾段豁免，高流 CV 仍检测）
    drop_now=0
    if [ "$renegotiate_until_ms" -eq 0 ] || [ $(( renegotiate_until_ms - now )) -le 0 ]; then
        renegotiate_until_ms=0
        _drop_lo=0
        if { [ "$cv_only" = "0" ] && [ "$target_current" -gt 1200 ]; } \
           || { [ "$cv_only" = "1" ] && [ "$target_current" -gt 2000 ]; }; then
            if [ "$g_chgtype" = "8" ]; then
                [ "$g_vbus_mv" -lt 5500 ] && _drop_lo=1
            else
                [ "$g_vbus_mv" -lt 6000 ] && [ "$saw_high_v" = "1" ] && _drop_lo=1
            fi
        fi
        if [ "$_drop_lo" = "1" ]; then
            if [ "$drop_lo_since_ms" -eq 0 ]; then
                drop_lo_since_ms=$now
            elif [ $(( now - drop_lo_since_ms )) -ge 3500 ]; then
                drop_now=1
            fi
        else
            drop_lo_since_ms=0
        fi
    else
        drop_lo_since_ms=0
        if [ "$_gate_log_ms" -eq 0 ] || [ $(( now - _gate_log_ms )) -ge 60000 ]; then
            _gate_log_ms=$now
            log "DROP_GATE closed now=$now until=$renegotiate_until_ms vbus=$g_vbus_mv"
        fi
    fi
    if [ "$drop_now" = "1" ] && [ "$dropped_to_5v" = "0" ]; then
        drop_lo_since_ms=0
        drop_count=$((drop_count + 1))
        last_drop_ms=$now
        drop_soc_ref=$g_soc
        drop_temp_ref=$g_temp
        log "BUS_DROP high->5V at type=$g_chgtype soc=$g_soc temp=$g_temp vbus=$g_vbus_mv count=$drop_count -> RELEASE_ALL(keep_thermal)"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,BUS_DROP"
        release_and_sync_proto keep_thermal
        write_state_file
        sleep 2
        continue
    fi

    if [ "$g_soc" -ge "$TERM_SOC" ] && [ "$g_discharging" = "0" ] && [ "$g_ibat_ma" -le "$TERM_CURR" ]; then
        term_hits=$((term_hits + 1))
        if [ "$term_hits" -ge "$TERM_COUNT" ]; then
            log "TERMINATE soc=$g_soc ibat=$g_ibat_ma -> release all"
            done_full=1
            release_and_sync_proto
            write_state_file
            continue
        fi
    else
        term_hits=0
    fi

    if [ "$target_current" -gt "$ceiling" ]; then
        target_current=$ceiling
        write_current "$target_current" || continue
        log "THERMAL t=$g_temp pred=$_th_pred tgt=$THERMAL_TARGET ith=$ith_cur ceiling=$ceiling target=$target_current"
    fi

    now=$(now_ms)
    dt_ms=$(( now - pid_last_ms ))
    [ "$dt_ms" -le 0 ] && dt_ms=1
    pid_last_ms=$now
    error=$(( eff_setpoint - g_vbat_mv ))
    if [ "$g_vbat_mv" -gt "$eff_volt_max" ]; then
        exceed=$(( g_vbat_mv - eff_volt_max ))
        step_pct=$(( 1 + exceed / 3 ))
        [ "$step_pct" -lt 1 ] && step_pct=1
        [ "$step_pct" -gt 8 ] && step_pct=8
        _em_base=$target_current
        if [ "$g_discharging" = "0" ] && [ "$g_ibat_ma" -gt 0 ] && [ "$_em_base" -gt "$g_ibat_ma" ]; then
            _em_base=$g_ibat_ma
        fi
        next_curr=$(( _em_base * (100 - step_pct) / 100 ))
        if [ "$g_chgtype" = "8" ] && [ "$g_discharging" = "0" ] && [ "$g_ibat_ma" -gt 550 ] && [ "$exceed" -ge 3 ]; then
            _pps_em=$(( g_ibat_ma - 250 ))
            [ "$_pps_em" -lt "$next_curr" ] && next_curr=$_pps_em
        elif [ "$g_chgtype" = "15" ] && [ "$last_written_ma" -ge 350 ]; then
            _ufcs_em=$(( last_written_ma - 50 ))
            [ "$next_curr" -gt "$_ufcs_em" ] && next_curr=$_ufcs_em
        fi
        [ "$next_curr" -ge "$target_current" ] && [ "$target_current" -gt 0 ] && next_curr=$((target_current - 1))
        target_current=$next_curr
        [ "$target_current" -lt 300 ] && target_current=300
        pid_integral=0
        freeze_raise=1
        write_current "$target_current" || continue
        log "EMERG vbat=$g_vbat_mv vmax=$eff_volt_max exceed=$exceed mV step=$step_pct percent -> $target_current"
        csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,EMERG"
        write_state_file
        sleep 0.5
        continue
    fi
    # 三方 PPS 跟踪包络与 5s 慢刷保守模式（匹配内核 ±200mA 调压死区，杜绝目标虚高与盲冲过压）
    _pps_env=0
    if [ "$g_chgtype" = "8" ] && [ "$g_discharging" = "0" ] && v_high_ok; then
        if [ "$g_vbat_mv" -ge "$eff_stop" ] && [ "$g_ibat_ma" -ge 300 ] \
           && [ "$gauge_fresh" = "1" ] && [ "$gauge_dv_mv" -ge 10 ] \
           && [ $(( g_vbat_mv + gauge_dv_mv )) -ge "$eff_setpoint" ]; then
            # 停升区快冲预刹车（含 5s 慢刷）：主动跨过内核 +200mA 阈值触发 -40mV 降压
            _pps_env=$(( g_ibat_ma - 250 ))
            [ "$_pps_env" -lt 500 ] && _pps_env=500
        elif [ "$gauge_slow_mode" = "1" ] && [ "$g_vbat_mv" -ge "$eff_warn" ]; then
            # 5s 慢刷预警/停升区保守钳流（不修改 cv_only，避免与 CV_UNLATCH 反复拉锯）
            if [ "$g_ibat_ma" -ge 300 ]; then
                _pps_env=$(( g_ibat_ma + 100 ))
            fi
        elif [ "$g_vbat_mv" -ge "$eff_stop" ]; then
            if [ "$g_ibat_ma" -ge 300 ]; then
                # 停升区保持：+100mA 落在内核 ±200mA 死区内，既阻断升压又防稳态抖动逐拍下拽
                _pps_env=$(( g_ibat_ma + 100 ))
                [ "$_pps_env" -lt 500 ] && _pps_env=500
            fi
        elif [ "$g_vbat_mv" -ge "$eff_warn" ]; then
            if [ "$g_ibat_ma" -ge 300 ]; then
                _pps_env=$(( g_ibat_ma + 250 ))
            fi
        else
            if [ "$gauge_slow_mode" = "1" ]; then
                _pps_env=$(( g_ibat_ma + 300 ))
            else
                _pps_env=$(( g_ibat_ma + 500 ))
            fi
            if [ "$g_vbat_mv" -ge 4300 ] || [ "$g_soc" -ge 75 ]; then
                [ "$_pps_env" -lt 1200 ] && _pps_env=1200
            else
                [ "$_pps_env" -lt 1500 ] && _pps_env=1500
            fi
        fi
    fi
    pid_step "$dt_ms" "$_pps_env"
    if [ "$_pid_write" = "1" ]; then
        write_current "$target_current" || continue
    fi
    write_state_file
    csv "$(date +%s.%N),$g_soc,$g_vbat_mv,$g_ibat_ma,$g_temp,$g_vbus_mv,$g_chgtype,$target_current,adj=$_pid_adjust err=$error int=$pid_integral"
    if [ "$g_vbat_mv" -ge "$eff_stop" ]; then
        sleep 0.2
    elif [ "$g_vbat_mv" -ge "$eff_warn" ]; then
        sleep 0.5
    else
        sleep 1
    fi
done
