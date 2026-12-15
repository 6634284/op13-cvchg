#!/system/bin/sh
# 恒压充电模块 WebUI backend CLI (POSIX/mksh/ash)
# Outputs ASCII KEY=VALUE lines for KernelSU WebUI (window.ksu.spawn / exec).

case "$0" in
    */*) _wdir=${0%/*} ;;
    *)   _wdir=. ;;
esac
MODDIR=$(cd "$_wdir/.." 2>/dev/null && pwd)
if [ -z "$MODDIR" ] || [ ! -f "$MODDIR/module.prop" ]; then
    [ -f /data/adb/modules/cvchg/module.prop ] && MODDIR=/data/adb/modules/cvchg
fi
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/cvchg

CONF="$MODDIR/cvchg.conf"
LOGDIR="$MODDIR/logs"
LOGFILE="$LOGDIR/cvchg.log"
PROP="$MODDIR/module.prop"
STATEFILE="$LOGDIR/.state"
THERMALFILE="$LOGDIR/.thermal"
CSV_CACHE="$LOGDIR/.csv_rows.cache"

if [ ! -f "$MODDIR/lib/common.sh" ]; then
    printf 'RESULT=err\nCODE=missing_common_sh\nERR=missing_common_sh\nDETAIL=%s\n' "$MODDIR/lib/common.sh"
    exit 1
fi
. "$MODDIR/lib/common.sh"

_webui_lock_held=0
_webui_lock_dir="$LOGDIR/.conf.lock"

webui_lock_acquire() {
    if type conf_lock_acquire >/dev/null 2>&1; then
        conf_lock_acquire || return 1
        _webui_lock_held=1
        return 0
    fi
    mkdir -p "$LOGDIR" 2>/dev/null || true
    local i=0 pid=""
    while [ "$i" -lt 40 ]; do
        if mkdir "$_webui_lock_dir" 2>/dev/null; then
            echo "$$" > "$_webui_lock_dir/pid" 2>/dev/null || true
            _webui_lock_held=2
            return 0
        fi
        if [ -r "$_webui_lock_dir/pid" ]; then
            read -r pid < "$_webui_lock_dir/pid" 2>/dev/null || pid=""
            if is_num "$pid" && ! kill -0 "$pid" 2>/dev/null; then
                rm -rf "$_webui_lock_dir" 2>/dev/null || true
                continue
            fi
        fi
        sleep 0.1 2>/dev/null || sleep 1
        i=$((i + 1))
    done
    return 1
}

webui_lock_release() {
    if [ "$_webui_lock_held" = "1" ]; then
        conf_lock_release 2>/dev/null || true
    elif [ "$_webui_lock_held" = "2" ]; then
        rm -rf "$_webui_lock_dir" 2>/dev/null || true
    fi
    _webui_lock_held=0
}

webui_lock_trap() {
    if type conf_lock_force_release >/dev/null 2>&1; then
        conf_lock_force_release 2>/dev/null || true
    elif [ "$_webui_lock_held" = "1" ]; then
        while [ "${_CONF_LOCK_DEPTH:-0}" -gt 0 ]; do
            conf_lock_release 2>/dev/null || break
        done
    fi
    if [ "$_webui_lock_held" = "2" ]; then
        rm -rf "$_webui_lock_dir" 2>/dev/null || true
    fi
    _webui_lock_held=0
}

trap 'webui_lock_trap' EXIT
trap 'webui_lock_trap; exit 130' INT
trap 'webui_lock_trap; exit 143' TERM
trap 'webui_lock_trap; exit 129' HUP

do_clear_kernel_hooks() {
    if type clear_kernel_hooks >/dev/null 2>&1; then
        clear_kernel_hooks
    else
        [ -w "$CVCHG_PARAM_DIR/full_hook" ] && echo 0 > "$CVCHG_PARAM_DIR/full_hook" 2>/dev/null || true
        [ -w "$CVCHG_PARAM_DIR/ladder_hook" ] && echo 0 > "$CVCHG_PARAM_DIR/ladder_hook" 2>/dev/null || true
        [ -w "$CVCHG_PARAM_DIR/warm_hook" ] && echo 0 > "$CVCHG_PARAM_DIR/warm_hook" 2>/dev/null || true
        [ -w "$CVCHG_PARAM_DIR/pdo_hook" ] && echo 0 > "$CVCHG_PARAM_DIR/pdo_hook" 2>/dev/null || true
    fi
    if type shell_temp_inject_clear >/dev/null 2>&1; then
        shell_temp_inject_clear
    fi
    return 0
}

# 严格文件名校验：仅允许 cvchg-run-<数字>.csv 或 cvchg-run-<数字>.csv.gz
validate_csv_name() {
    local bn=$1 stem
    case "$bn" in
        cvchg-run-*.csv)    stem=${bn#cvchg-run-}; stem=${stem%.csv} ;;
        cvchg-run-*.csv.gz) stem=${bn#cvchg-run-}; stem=${stem%.csv.gz} ;;
        *) return 1 ;;
    esac
    case "$stem" in
        ''|*[!0-9]*) return 1 ;;
    esac
    [ "${#stem}" -le 20 ] || return 1
    return 0
}

# 安全 glob 遍历 CSV 历史文件（按 mtime 倒序；$1=0 表示全部输出，>0 限条数；$2=plain 仅匹配未压缩 .csv）
list_csv_files() {
    local limit=${1:-0} mode=${2:-all} f found=0
    set --
    if [ "$mode" = "plain" ]; then
        for f in "$LOGDIR"/cvchg-run-*.csv; do
            [ -f "$f" ] || continue
            validate_csv_name "${f##*/}" || continue
            set -- "$@" "$f"
            found=1
        done
    else
        for f in "$LOGDIR"/cvchg-run-*.csv "$LOGDIR"/cvchg-run-*.csv.gz; do
            [ -f "$f" ] || continue
            validate_csv_name "${f##*/}" || continue
            set -- "$@" "$f"
            found=1
        done
    fi
    [ "$found" = "1" ] || return 0
    if is_num "$limit" && [ "$limit" -gt 0 ]; then
        ls -1t -- "$@" 2>/dev/null | head -n "$limit"
    else
        ls -1t -- "$@" 2>/dev/null
    fi
}

# 在独立函数内关闭通配符解析 puc_stat，避免污染外层 $@
parse_puc_stat() {
    local _old_f=0
    case $- in *f*) _old_f=1 ;; esac
    set -f
    set -- $1
    [ "$_old_f" = "0" ] && set +f
    is_num "$2" && puc_patched=$2
    is_num "$7" && puc_skipped=$7
    return 0
}

read_log_phase_flags() {
    term_active=0
    ht_active=0
    [ -f "$LOGFILE" ] || return 0
    local flags
    flags=$(awk '
        /start cvchg|cvchg [^ ]* start|STARTUP_CLEANUP|STOP_AND_CLEAR/ { t=0; ht=0 }
        /HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|HIGH_TEMP_BOOT_HOLD/ { ht=1 }
        /HIGH_TEMP_RESUME|ENGAGE / { ht=0 }
        /DONE_FULL_RESUME/ { t=0 }
        /TERMINATE / { t=1 }
        END { printf "%d|%d\n", t+0, ht+0 }
    ' "$LOGFILE" 2>/dev/null)
    IFS='|' read -r term_active ht_active <<EOF
$flags
EOF
    is_num "$term_active" || term_active=0
    is_num "$ht_active" || ht_active=0
    return 0
}

ht_hold_status() {
    local t=$1 max_t=${ENGAGE_MAX_TEMP:-500} res_t=${ENGAGE_RESUME_TEMP:-480}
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
        [ "$t" -le "$res_t" ] && return 1
        if ht_hold_is_active "$t" "$max_t" "$res_t"; then
            return 0
        fi
        [ "$ZW_PID" != "0" ] && [ "$ht_active" = "1" ] && return 0
        return 1
    fi
    if ht_hold_is_active; then
        return 0
    fi
    [ "$ZW_PID" != "0" ] && [ "$ht_active" = "1" ] && return 0
    return 1
}

cmd_status() {
    local mod_ver="" mod_dis=0 k v sk sv
    local SVC_PID=0 ZW_PID=0 CW_PID=0
    local hook_ld=0 puc_stat="" full_stat="" warm_stat="" hook_full=0 hook_ladder=0 hook_warm=0 puc_patched=0 puc_skipped=0
    local vbat_mv=0 ibat_ma=0 ui_soc=0 batt_soc=0 batt_temp=0 shell_temp=0 blog_ok=0
    local online=0 chgtype=0 vbus_mv=0 _ibus=0 _fv=0 _fcc=0 _icl=0 _mmi=1 batt_rm=0 batt_fcc=0 batt_soh=0 _aid=""
    local adp_pw=0 cpa_pw=0 dyn_cap=0 dyn_ceil="" pack_mw=0 ibat_abs=0
    local th_t="" th_pred="" th_ith="" _th_rest=""
    local st_loaded=0 st_phase="" st_engaged=0 st_cv_only=0 st_target_ma="" st_ceiling_ma="" st_thermal_pred="" st_timer_count="" st_drop_count=0
    local ufcs_dis_act=0 ufcs_dis_val=0 vooc_dis_act=0 vooc_dis_val=0 pps_dis_act=0 pps_dis_val=0
    local latest_csv="" csv_info="" last_target=0 last_note="" timer_count=0 ctl_phase="idle" term_active=0 ht_active=0 ht_hold=0 plc_active=0 plc_status=""

    if [ -f "$PROP" ]; then
        while IFS='=' read -r k v || [ -n "$k" ]; do
            case "$k" in
                version) mod_ver=$v ;;
            esac
        done < "$PROP"
    fi
    [ -f "$MODDIR/disable" ] && mod_dis=1

    find_module_pids "$MODDIR"

    cvchg_loaded && hook_ld=1
    read_val "$CVCHG_PARAM_DIR/full_hook"; hook_full=${_rv:-N}
    case "$hook_full" in Y|y|1) hook_full=1 ;; *) hook_full=0 ;; esac
    read_val "$CVCHG_PARAM_DIR/ladder_hook"; hook_ladder=${_rv:-N}
    case "$hook_ladder" in Y|y|1) hook_ladder=1 ;; *) hook_ladder=0 ;; esac
    read_val "$CVCHG_PARAM_DIR/warm_hook"; hook_warm=${_rv:-N}
    case "$hook_warm" in Y|y|1) hook_warm=1 ;; *) hook_warm=0 ;; esac
    read_val "$CVCHG_PARAM_DIR/puc_stat"; puc_stat=$_rv
    read_val "$CVCHG_PARAM_DIR/full_stat"; full_stat=$_rv
    read_val "$CVCHG_PARAM_DIR/warm_stat"; warm_stat=$_rv
    if [ -n "$puc_stat" ]; then
        parse_puc_stat "$puc_stat"
    fi

    if read_battery_log; then
        blog_ok=1
        IFS='|' read -r vbat_mv ibat_ma ui_soc batt_soc batt_temp shell_temp online chgtype vbus_mv _ibus _fv _fcc _icl _mmi batt_rm batt_fcc batt_soh _aid <<EOF
$_blog
EOF
    fi

    read_num_val "$ADP"; adp_pw=$_rv
    read_num_val "$CPA"; cpa_pw=$_rv

    conf_parse_file "$CONF"

    cap_for_proto "$chgtype" "$adp_pw" "$cpa_pw" "$CAP_MAX" "$PPS_CAP_MAX" || true
    dyn_cap=${_proto_cap:-0}

    # 仅在 cvchg.sh 运行中读取运行时状态文件（logs/.state 与 logs/.thermal），避免展示陈旧数据与全量扫描日志/CSV
    if [ "$ZW_PID" != "0" ]; then
        if [ -r "$STATEFILE" ]; then
            st_loaded=1
            while IFS='=' read -r sk sv || [ -n "$sk" ]; do
                case "$sk" in
                    PHASE)        st_phase=$sv ;;
                    ENGAGED)      st_engaged=$sv ;;
                    CV_ONLY)      st_cv_only=$sv ;;
                    TARGET_MA)    st_target_ma=$sv ;;
                    CEILING_MA)   st_ceiling_ma=$sv ;;
                    THERMAL_PRED) st_thermal_pred=$sv ;;
                    TIMER_COUNT)  st_timer_count=$sv ;;
                    DROP_COUNT)   st_drop_count=$sv ;;
                esac
            done < "$STATEFILE"
        fi
        # logs/.thermal 格式为 4 列：temp pred ith ceiling（第 4 列为温控电流上限 ceiling）
        if [ -r "$THERMALFILE" ]; then
            read -r th_t th_pred th_ith dyn_ceil _th_rest < "$THERMALFILE" 2>/dev/null || true
            is_num "$dyn_ceil" || dyn_ceil=""
            is_int "$th_pred" || th_pred=""
        fi
        if [ "$st_loaded" = "1" ]; then
            [ -z "$dyn_ceil" ] && is_num "$st_ceiling_ma" && [ "$st_ceiling_ma" -gt 0 ] && dyn_ceil=$st_ceiling_ma
            [ -z "$th_pred" ] && is_int "$st_thermal_pred" && { [ "$st_engaged" = "1" ] || [ "$st_thermal_pred" -ne 0 ]; } && th_pred=$st_thermal_pred
            is_num "$st_target_ma" && last_target=$st_target_ma
            is_num "$st_timer_count" && timer_count=$st_timer_count
            [ "$st_phase" = "high_temp" ] && ht_active=1
            [ "$st_phase" = "done_full" ] && term_active=1
        fi
    fi

    ibat_abs=${ibat_ma#-}
    is_num "$ibat_abs" || ibat_abs=0
    is_num "$vbat_mv" || vbat_mv=0
    if [ "${#vbat_mv}" -le 6 ] && [ "${#ibat_abs}" -le 6 ]; then
        pack_mw=$(( 2 * vbat_mv * ibat_abs / 1000 ))
    else
        pack_mw=0
    fi

    read_val "$VOT/UFCS_DISABLE/force_active"; ufcs_dis_act=${_rv:-0}
    read_val "$VOT/UFCS_DISABLE/force_val"; ufcs_dis_val=${_rv:-0}
    read_val "$VOT/VOOC_DISABLE/force_active"; vooc_dis_act=${_rv:-0}
    read_val "$VOT/VOOC_DISABLE/force_val"; vooc_dis_val=${_rv:-0}
    read_val "$VOT/PPS_DISABLE/force_active"; pps_dis_act=${_rv:-0}
    read_val "$VOT/PPS_DISABLE/force_val"; pps_dis_val=${_rv:-0}

    # 仅在 cvchg.sh 运行中且尚未写出 .state 时，回退扫描最新 CSV 与日志
    if [ "$ZW_PID" != "0" ] && [ "$st_loaded" = "0" ]; then
        latest_csv=$(list_csv_files 1 plain)
        if [ -n "$latest_csv" ] && [ -f "$latest_csv" ]; then
            csv_info=$(awk -F, '
                BEGIN { t="0"; n=""; c=0 }
                { sub(/\r$/, "") }
                NR>1 { t=$8; n=$9; if ($9=="TIMER_DONE") c++ }
                END { printf "%s|%s|%d\n", t, n, c }
            ' "$latest_csv" 2>/dev/null)
            IFS='|' read -r last_target last_note timer_count <<EOF
$csv_info
EOF
        fi
        read_log_phase_flags
    fi

    ht_hold=0
    if [ "$blog_ok" = "1" ] && is_int "$batt_temp"; then
        ht_hold_status "$batt_temp" && ht_hold=1
    else
        ht_hold_status && ht_hold=1
    fi

    plc_active=0
    plc_status=""
    if plc_bypass_active; then
        plc_active=1
    fi
    plc_status=${_plc_status:-}

    if [ "$SVC_PID" = "0" ] && [ "$ZW_PID" = "0" ]; then
        ctl_phase="stopped"
    elif [ "$CW_PID" != "0" ] && [ "$ZW_PID" = "0" ]; then
        ctl_phase="waiting_plug"
    elif [ "$ZW_PID" != "0" ]; then
        if [ "$st_loaded" = "1" ]; then
            case "$st_phase" in
                failsafe)     ctl_phase="failsafe" ;;
                high_temp)    ctl_phase="high_temp" ;;
                bypass)       ctl_phase="bypass" ;;
                done_full)    ctl_phase="terminated" ;;
                drop_latched) ctl_phase="drop_latched" ;;
                cv_only)      ctl_phase="cv_only" ;;
                engaged)
                    if [ "$st_cv_only" = "1" ]; then
                        ctl_phase="cv_only"
                    else
                        ctl_phase="engaged"
                    fi
                    ;;
                hard_red|emerg|bus_drop|terminated|unsupported|no_cap)
                    ctl_phase=$st_phase ;;
                *)
                    if [ "$ht_hold" = "1" ]; then
                        ctl_phase="high_temp"
                    elif [ "$plc_active" = "1" ]; then
                        ctl_phase="bypass"
                    else
                        case "$chgtype" in
                            8|15)
                                if [ "$dyn_cap" -gt 0 ]; then
                                    ctl_phase="idle"
                                else
                                    ctl_phase="no_cap"
                                fi
                                ;;
                            *) ctl_phase="unsupported" ;;
                        esac
                    fi
                    ;;
            esac
        else
            case "$last_note" in
                FAILSAFE_HOLD*|FAILSAFE*) ctl_phase="failsafe" ;;
                *)
                    if [ "$ht_active" = "1" ] || [ "$ht_hold" = "1" ]; then
                        ctl_phase="high_temp"
                    elif [ "$plc_active" = "1" ]; then
                        ctl_phase="bypass"
                    else
                        case "$last_note" in
                            HARD_RED*) ctl_phase="hard_red" ;;
                            EMERG*)    ctl_phase="emerg" ;;
                            CV_ONLY*)  ctl_phase="cv_only" ;;
                            BUS_DROP*) ctl_phase="bus_drop" ;;
                            *)
                                case "$chgtype" in
                                    8|15)
                                        if [ "$dyn_cap" -gt 0 ]; then
                                            ctl_phase="engaged"
                                        else
                                            ctl_phase="no_cap"
                                        fi
                                        ;;
                                    *) ctl_phase="unsupported" ;;
                                esac
                                ;;
                        esac
                    fi
                    ;;
            esac
            [ "$term_active" = "1" ] && ctl_phase="terminated"
        fi
    else
        ctl_phase="boot_delay"
    fi

    echo 'RESULT=ok'
    echo "MOD_VERSION=${mod_ver:-unknown}"
    echo "MOD_DISABLED=$mod_dis"
    echo "SVC_PID=$SVC_PID"
    echo "ZW_PID=$ZW_PID"
    echo "CW_PID=$CW_PID"
    echo "CTL_PHASE=$ctl_phase"
    echo "HT_HOLD=$ht_hold"
    echo "PLC_BYPASS=$plc_active"
    echo "PLC_STATUS=${plc_status:-}"
    echo "HOOK_LOADED=$hook_ld"
    echo "FULL_HOOK=$hook_full"
    echo "LADDER_HOOK=$hook_ladder"
    echo "WARM_HOOK=$hook_warm"
    echo "PUC_STAT=${puc_stat:-}"
    echo "FULL_STAT=${full_stat:-}"
    echo "WARM_STAT=${warm_stat:-}"
    echo "PUC_PATCHED=$puc_patched"
    echo "PUC_SKIPPED=$puc_skipped"
    echo "VBAT_MV=$vbat_mv"
    echo "IBAT_MA=$ibat_ma"
    echo "PACK_MW=$pack_mw"
    echo "UI_SOC=$ui_soc"
    echo "BATT_SOC=$batt_soc"
    echo "BATT_TEMP=$batt_temp"
    echo "SHELL_TEMP=$shell_temp"
    echo "WIRED_ONLINE=$online"
    echo "CHARGE_TYPE=$chgtype"
    echo "VBUS_MV=$vbus_mv"
    echo "BATT_RM=$batt_rm"
    echo "BATT_FCC=$batt_fcc"
    echo "BATT_SOH=$batt_soh"
    echo "ADAPTER_POWER=$adp_pw"
    echo "DYN_CAP=$dyn_cap"
    echo "DYN_CEILING=$dyn_ceil"
    echo "THERMAL_PRED=${th_pred:-}"
    echo "UFCS_DIS_ACTIVE=$ufcs_dis_act"
    echo "UFCS_DIS_VAL=$ufcs_dis_val"
    echo "VOOC_DIS_ACTIVE=$vooc_dis_act"
    echo "VOOC_DIS_VAL=$vooc_dis_val"
    echo "PPS_DIS_ACTIVE=$pps_dis_act"
    echo "PPS_DIS_VAL=$pps_dis_val"
    local sh_inj_ok=0 sh_inj_act=0 plc_buck_ok=0 plc_buck_act=0
    if find_shell_back_tz && [ -w "$_SHELL_BACK_TZ/emul_temp" ]; then
        sh_inj_ok=1
    fi
    shell_temp_inject_active && sh_inj_act=1
    if [ -e "$VOT/PLC_FORCE_BUCK/force_active" ] && [ -e "$VOT/PLC_FORCE_BUCK/force_val" ]; then
        plc_buck_ok=1
    fi
    plc_force_buck_active && plc_buck_act=1

    echo "LAST_TARGET_MA=${last_target:-0}"
    echo "TIMER_COUNT=${timer_count:-0}"
    echo "DROP_COUNT=${st_drop_count:-0}"
    echo "SHELL_INJECT_NODE_OK=$sh_inj_ok"
    echo "SHELL_INJECT_ACTIVE=$sh_inj_act"
    echo "PLC_FORCE_BUCK_NODE_OK=$plc_buck_ok"
    echo "PLC_FORCE_BUCK_ACTIVE=$plc_buck_act"

    echo "CFG_THERMAL_TARGET=$THERMAL_TARGET"
    echo "CFG_DERATE_FLOOR_MA=$DERATE_FLOOR_MA"
    echo "CFG_SHELL_TEMP_INJECT=$SHELL_TEMP_INJECT"
    echo "CFG_SHELL_TEMP_INJECT_VAL=$SHELL_TEMP_INJECT_VAL"
    echo "CFG_BYPASS_FORCE_BUCK=$BYPASS_FORCE_BUCK"
    echo "CFG_ENGAGE_MAX_TEMP=$ENGAGE_MAX_TEMP"
    echo "CFG_ENGAGE_RESUME_TEMP=$ENGAGE_RESUME_TEMP"
    echo "CFG_UFCS_ENABLE=$UFCS_ENABLE"
    echo "CFG_VOOC_ENABLE=$VOOC_ENABLE"
    echo "CFG_PPS_ENABLE=$PPS_ENABLE"
    echo "CFG_FULL_HOOK_ENABLE=$FULL_HOOK_ENABLE"
    echo "CFG_LADDER_HOOK_ENABLE=$LADDER_HOOK_ENABLE"
    echo "CFG_CAP_MAX=$CAP_MAX"
    echo "CFG_PPS_CAP_MAX=$PPS_CAP_MAX"
    echo "CFG_SOC_CV_ONLY=$SOC_CV_ONLY"
    echo "CFG_VBAT_CV_ONLY=$VBAT_CV_ONLY"
    echo "CFG_SETPOINT=$SETPOINT"
    echo "CFG_PPS_SETPOINT=$PPS_SETPOINT"
    echo "CFG_VOLT_MAX=$VOLT_MAX"
    echo "CFG_WARN_ZONE=$WARN_ZONE"
    echo "CFG_STOP_ZONE=$STOP_ZONE"
    echo "CFG_HARD_RED=$HARD_RED"
    echo "CFG_FAILSAFE=$FAILSAFE"
    echo "CFG_FAILSAFE_HOLD_TICKS=$FAILSAFE_HOLD_TICKS"
    echo "CFG_FAILSAFE_RECOVER_MV=$FAILSAFE_RECOVER_MV"
    echo "CFG_FV_TARGET=$FV_TARGET"
    echo "CFG_TIMER_RESET_ENABLE=$TIMER_RESET_ENABLE"
    echo "CFG_TIMER_RESET_INTERVAL=$TIMER_RESET_INTERVAL"
    echo "CFG_TIMER_RESET_SOC=$TIMER_RESET_SOC"
    echo "CFG_TIMER_RESET_MAX=$TIMER_RESET_MAX"
    echo "CFG_TIMER_RESET_PULSE_MS=$TIMER_RESET_PULSE_MS"
    echo "CFG_TIMER_RESET_VBAT_MARGIN=$TIMER_RESET_VBAT_MARGIN"
    echo "CFG_MAX_REENGAGE=$MAX_REENGAGE"
    echo "CFG_KP=$KP"
    echo "CFG_KI=$KI"
    echo "CFG_KD=$KD"
    echo "CFG_TERM_CURR=$TERM_CURR"
    echo "CFG_TERM_SOC=$TERM_SOC"
    echo "CFG_TERM_COUNT=$TERM_COUNT"
    echo "CFG_FULL_HOOK_MAX_TEMP=$FULL_HOOK_MAX_TEMP"
    echo "CFG_LADDER_MV_MARGIN=$LADDER_MV_MARGIN"
    echo "CFG_RAMP_COARSE_MA=$RAMP_COARSE_MA"
    echo "CFG_RAMP_COARSE_BELOW_PCT=$RAMP_COARSE_BELOW_PCT"
    echo "CFG_GAUGE_RATE=$GAUGE_RATE"
    echo "CFG_VOTABLE_DIV=$VOTABLE_DIV"
    return 0
}

emit_nodes_body() {
    local v fa fv st_files=""
    read_val "$MMI"
    echo "MMI=${_rv:-NA}"
    for v in $VOT_NODES; do
        read_val "$VOT/$v/force_active"; fa=${_rv:-NA}
        read_val "$VOT/$v/force_val"; fv=${_rv:-NA}
        echo "FAV=$v|$fa|$fv"
        [ -f "$VOT/$v/status" ] && st_files="$st_files $VOT/$v/status"
    done
    if [ -n "$st_files" ]; then
        awk '
            /effective=/ {
                split($0, a, ":")
                name=a[1]
                sub(/.*effective=/, "", $0)
                printf "EFF=%s|%s\n", name, $0
            }
        ' $st_files 2>/dev/null
    fi
    return 0
}

cmd_nodes() {
    echo 'RESULT=ok'
    emit_nodes_body
    return 0
}

count_csv_rows() {
    local f=$1 lines=""
    case "$f" in
        *.gz) lines=$(gzip -dc "$f" 2>/dev/null | wc -l 2>/dev/null) ;;
        *)    lines=$(wc -l < "$f" 2>/dev/null) ;;
    esac
    trim_str "$lines"
    lines=${_ts%%[[:space:]]*}
    if is_num "$lines" && [ "$lines" -gt 0 ]; then
        _csv_rows=$((lines - 1))
    else
        _csv_rows=0
    fi
}

prune_csv_cache_entry() {
    local bn=$1 tmp="$LOGDIR/.csv_rows.cache.tmp.$$"
    [ -f "$CSV_CACHE" ] || return 0
    if awk -F'|' -v target="$bn" '$1 != target' "$CSV_CACHE" > "$tmp" 2>/dev/null; then
        if [ -s "$tmp" ]; then
            mv -f "$tmp" "$CSV_CACHE" 2>/dev/null || rm -f "$tmp" 2>/dev/null || true
        else
            rm -f "$tmp" "$CSV_CACHE" 2>/dev/null || true
        fi
    else
        rm -f "$tmp" 2>/dev/null || true
    fi
    return 0
}

emit_csv_list_body() {
    local f found=0
    local kind bn rows sz mt cache_dirty cache_buf tmp_cache nl
    set --
    for f in "$LOGDIR"/cvchg-run-*.csv "$LOGDIR"/cvchg-run-*.csv.gz; do
        [ -f "$f" ] || continue
        validate_csv_name "${f##*/}" || continue
        set -- "$@" "$f"
        found=1
    done
    if [ "$found" != "1" ]; then
        [ -f "$CSV_CACHE" ] && rm -f "$CSV_CACHE" 2>/dev/null || true
        return 0
    fi
    {
        if [ -r "$CSV_CACHE" ]; then
            printf '===CACHE===\n'
            cat "$CSV_CACHE" 2>/dev/null
        fi
        printf '===STAT===\n'
        stat -c '%n|%s|%Y' -- "$@" 2>/dev/null
        printf '===LIST===\n'
        ls -1t -- "$@" 2>/dev/null
    } | awk -F'|' '
        BEGIN { sec = 0; c_lines = 0; hit_gz = 0 }
        $0 == "===CACHE===" { sec = 1; next }
        $0 == "===STAT==="  { sec = 2; next }
        $0 == "===LIST==="  { sec = 3; next }
        sec == 1 {
            c_lines++
            if (NF >= 4 && $1 != "" && $4 ~ /^[0-9]+$/) {
                c_sz[$1] = $2; c_mt[$1] = $3; c_rows[$1] = $4
            }
            next
        }
        sec == 2 && NF >= 3 {
            bn = $1; sub(/^.*\//, "", bn)
            f_sz[bn] = $2; f_mt[bn] = $3
            next
        }
        sec == 3 && $0 != "" {
            bn = $0; sub(/^.*\//, "", bn)
            if (bn ~ /\.csv\.gz$/) {
                if ((bn in c_rows) && f_sz[bn] != "" && f_mt[bn] != "" && c_sz[bn] == f_sz[bn] && c_mt[bn] == f_mt[bn]) {
                    hit_gz++
                    printf "HIT|%s|%s|%s|%s\n", bn, c_rows[bn], f_sz[bn], f_mt[bn]
                } else {
                    printf "MISS|%s||%s|%s\n", bn, f_sz[bn], f_mt[bn]
                }
            } else {
                printf "MISS|%s||%s|%s\n", bn, f_sz[bn], f_mt[bn]
            }
        }
        END {
            if (c_lines != hit_gz) printf "STALE||||\n"
        }
    ' 2>/dev/null | {
        cache_dirty=0
        cache_buf=""
        tmp_cache=""
        nl='
'
        while IFS='|' read -r kind bn rows sz mt; do
            case "$kind" in
                HIT)
                    printf 'CSV=%s|%s\n' "$bn" "${rows:-0}"
                    case "$bn" in
                        *.gz)
                            if [ -n "$sz" ] && [ -n "$mt" ] && [ -n "$rows" ]; then
                                case "$sz$mt$rows" in
                                    *[!0-9]*) ;;
                                    *) cache_buf="${cache_buf}${bn}|${sz}|${mt}|${rows}${nl}" ;;
                                esac
                            fi
                            ;;
                    esac
                    ;;
                MISS)
                    count_csv_rows "$LOGDIR/$bn"
                    rows=$_csv_rows
                    printf 'CSV=%s|%s\n' "$bn" "$rows"
                    case "$bn" in
                        *.gz)
                            if [ -n "$sz" ] && [ -n "$mt" ]; then
                                case "$sz$mt" in
                                    *[!0-9]*) ;;
                                    *)
                                        cache_buf="${cache_buf}${bn}|${sz}|${mt}|${rows}${nl}"
                                        cache_dirty=1
                                        ;;
                                esac
                            fi
                            ;;
                    esac
                    ;;
                STALE)
                    cache_dirty=1
                    ;;
            esac
        done
        if [ "$cache_dirty" = "1" ]; then
            if [ -n "$cache_buf" ]; then
                tmp_cache="$LOGDIR/.csv_rows.cache.tmp.$$"
                if printf '%s' "$cache_buf" > "$tmp_cache" 2>/dev/null; then
                    mv -f "$tmp_cache" "$CSV_CACHE" 2>/dev/null || rm -f "$tmp_cache" 2>/dev/null || true
                else
                    rm -f "$tmp_cache" 2>/dev/null || true
                fi
            else
                rm -f "$CSV_CACHE" 2>/dev/null || true
            fi
        fi
    }
}

cmd_diag() {
    echo 'RESULT=ok'
    emit_nodes_body
    emit_csv_list_body
    echo '---BEGIN---'
    if [ -f "$LOGFILE" ]; then
        tail -n 120 "$LOGFILE" 2>/dev/null || true
    else
        echo "(暂无日志)"
    fi
    return 0
}

cmd_set_conf() {
    [ $# -gt 0 ] || { printf 'RESULT=err\nCODE=invalid_arg\nERR=invalid_arg\nDETAIL=empty_args\n'; return 1; }
    webui_lock_acquire || { printf 'RESULT=err\nCODE=lock_busy\nERR=lock_busy\n'; return 1; }

    conf_parse_file "$CONF"
    local old_ufcs=$UFCS_ENABLE old_vooc=$VOOC_ENABLE old_pps=$PPS_ENABLE old_bypass_buck=$BYPASS_FORCE_BUCK
    local replug=0 deferred_ht=0 term_active=0 ht_active=0 ht_hold=0
    local SVC_PID=0 ZW_PID=0 CW_PID=0
    local arg k v

    for arg in "$@"; do
        case "$arg" in
            *=*)
                k=${arg%%=*}
                v=${arg#*=}
                ;;
            *)
                webui_lock_release
                printf 'RESULT=err\nCODE=invalid_arg\nERR=invalid_arg\nDETAIL=%s\n' "$arg"
                return 1
                ;;
        esac
        if ! conf_set_var "$k" "$v"; then
            local ec=${_conf_err_code:-invalid_value} ed=${_conf_err_detail:-$k}
            webui_lock_release
            printf 'RESULT=err\nCODE=%s\nERR=%s\nDETAIL=%s\n' "$ec" "$ec" "$ed"
            return 1
        fi
    done

    if ! conf_validate_vars; then
        local ec=${_conf_err_code:-invalid_value} ed=${_conf_err_detail:-conf}
        webui_lock_release
        printf 'RESULT=err\nCODE=%s\nERR=%s\nDETAIL=%s\n' "$ec" "$ec" "$ed"
        return 1
    fi

    if ! conf_update_keys "$@"; then
        webui_lock_release
        printf 'RESULT=err\nCODE=write_failed\nERR=write_failed\n'
        return 1
    fi

    find_module_pids "$MODDIR"
    [ "$ZW_PID" != "0" ] && read_log_phase_flags
    ht_hold_status && ht_hold=1

    if [ "$UFCS_ENABLE" != "$old_ufcs" ] || [ "$VOOC_ENABLE" != "$old_vooc" ] || [ "$PPS_ENABLE" != "$old_pps" ]; then
        if [ "$ht_hold" = "1" ]; then
            deferred_ht=1
        elif [ "$ZW_PID" = "0" ]; then
            # 控制器未运行时直接同步协议节点；运行中交由 cvchg.sh 热重载同步以消除 chmod 竞态
            sync_protocol_disables "$UFCS_ENABLE" "$VOOC_ENABLE" "$PPS_ENABLE"
            deferred_ht=0
        else
            deferred_ht=0
        fi
        read_val /sys/class/power_supply/usb/online
        [ "$_rv" = "1" ] && replug=1
    fi

    if [ "$BYPASS_FORCE_BUCK" != "$old_bypass_buck" ]; then
        if [ "$ht_hold" = "1" ]; then
            deferred_ht=1
        elif [ "$ZW_PID" = "0" ]; then
            sync_plc_force_buck "$BYPASS_FORCE_BUCK" || true
        fi
    fi

    if [ "$SHELL_TEMP_INJECT" = "0" ] && [ "$ZW_PID" = "0" ]; then
        shell_temp_inject_clear
    fi

    webui_lock_release
    printf 'RESULT=ok\nCODE=ok\nREPLUG_REQUIRED=%s\nDEFERRED_HIGH_TEMP=%s\n' "$replug" "$deferred_ht"
    return 0
}

cmd_reset_conf() {
    webui_lock_acquire || { printf 'RESULT=err\nCODE=lock_busy\nERR=lock_busy\n'; return 1; }
    local old_ufcs=1 old_vooc=1 old_pps=1 replug=0 deferred_ht=0 term_active=0 ht_active=0
    local SVC_PID=0 ZW_PID=0 CW_PID=0
    if [ -f "$CONF" ]; then
        conf_parse_file "$CONF"
        old_ufcs=$UFCS_ENABLE
        old_vooc=$VOOC_ENABLE
        old_pps=$PPS_ENABLE
    fi
    if ! conf_write_default "$CONF"; then
        webui_lock_release
        printf 'RESULT=err\nCODE=write_failed\nERR=write_failed\n'
        return 1
    fi
    conf_parse_file "$CONF"
    find_module_pids "$MODDIR"
    [ "$ZW_PID" != "0" ] && read_log_phase_flags
    if ht_hold_status; then
        deferred_ht=1
    elif [ "$ZW_PID" = "0" ]; then
        sync_protocol_disables 1 1 1
        plc_force_buck_clear || true
        deferred_ht=0
    else
        deferred_ht=0
    fi
    # 未接管时同步清零内核钩子；运行中由 cvchg.sh 热重载同步
    [ "$ZW_PID" = "0" ] && do_clear_kernel_hooks
    if [ "$old_ufcs" != "1" ] || [ "$old_vooc" != "1" ] || [ "$old_pps" != "1" ]; then
        read_val /sys/class/power_supply/usb/online
        [ "$_rv" = "1" ] && replug=1
    fi

    webui_lock_release
    printf 'RESULT=ok\nCODE=ok\nREPLUG_REQUIRED=%s\nDEFERRED_HIGH_TEMP=%s\n' "$replug" "$deferred_ht"
    return 0
}

stop_services_only() {
    kill_module_procs all "$MODDIR"
    clear_all_forces
    plc_force_buck_clear || true
}

cmd_stop_and_clear() {
    stop_services_only
    do_clear_kernel_hooks
    ht_hold_clear
    rm -f "$THERMALFILE" "$STATEFILE" 2>/dev/null || true
    if [ -f "$LOGFILE" ]; then
        echo "[$(log_ts)] STOP_AND_CLEAR" >> "$LOGFILE" 2>/dev/null || true
    fi
    printf 'RESULT=ok\nCODE=ok\n'
    return 0
}

cmd_clear_forces() {
    local SVC_PID=0 ZW_PID=0 CW_PID=0
    find_module_pids "$MODDIR"
    if [ "$ZW_PID" != "0" ]; then
        printf 'RESULT=err\nCODE=controller_running\nERR=controller_running\n'
        return 1
    fi
    clear_all_forces
    plc_force_buck_clear || true
    printf 'RESULT=ok\nCODE=ok\n'
    return 0
}

cmd_restart_service() {
    stop_services_only
    do_clear_kernel_hooks
    rm -f "$THERMALFILE" "$STATEFILE" 2>/dev/null || true
    setsid sh "$MODDIR/service.sh" >/dev/null 2>&1 < /dev/null &
    sleep 1
    printf 'RESULT=ok\nCODE=ok\n'
    return 0
}

cmd_set_hook() {
    local param=$1 val=$2 node
    case "$param" in
        full|ladder|warm)
            case "$val" in 0|1) : ;; *) printf 'RESULT=err\nCODE=invalid_value\nERR=invalid_value\n'; return 1 ;; esac
            ;;
        reset)
            [ "$val" = "1" ] || { printf 'RESULT=err\nCODE=invalid_value\nERR=invalid_value\n'; return 1; }
            ;;
        *) printf 'RESULT=err\nCODE=invalid_arg\nERR=invalid_arg\n'; return 1 ;;
    esac
    if ! cvchg_loaded; then
        printf 'RESULT=err\nCODE=cvchg_not_loaded\nERR=cvchg_not_loaded\n'
        return 1
    fi
    if [ "$param" = "full" ] || [ "$param" = "ladder" ] || [ "$param" = "warm" ]; then
        # 钩子统一由 cvchg.sh 按生命周期自动启用：禁止外部直接写 1（允许写 0 紧急关闭）
        if [ "$val" = "1" ]; then
            printf 'RESULT=err\nCODE=use_set_conf\nERR=use_set_conf\n'
            return 1
        fi
    fi
    case "$param" in
        full)   node=full_hook ;;
        ladder) node=ladder_hook ;;
        warm)   node=warm_hook ;;
        reset)  node=ladder_reset ;;
    esac
    echo "$val" > "$CVCHG_PARAM_DIR/$node" 2>/dev/null || {
        printf 'RESULT=err\nCODE=write_failed\nERR=write_failed\n'
        return 1
    }
    printf 'RESULT=ok\nCODE=ok\n'
    return 0
}

cmd_logs() {
    local n=$1
    if ! is_num "$n" || [ "${#n}" -gt 5 ]; then
        n=120
    fi
    [ "$n" -gt 300 ] && n=300
    [ "$n" -lt 10 ] && n=10
    printf 'RESULT=ok\n'
    printf 'LOG_PATH=%s\n' "$LOGFILE"
    printf -- '---BEGIN---\n'
    if [ -f "$LOGFILE" ]; then
        tail -n "$n" "$LOGFILE" 2>/dev/null || true
    else
        echo "(暂无日志)"
    fi
    return 0
}

safe_csv_path() {
    local bn=$1
    validate_csv_name "$bn" || return 1
    [ -f "$LOGDIR/$bn" ] || return 1
    printf '%s/%s' "$LOGDIR" "$bn"
    return 0
}

# 透明读取明文或 gzip 压缩的历史会话
csv_stream() {
    case "$1" in
        *.gz) gzip -dc "$1" 2>/dev/null ;;
        *) cat "$1" 2>/dev/null ;;
    esac
}

cmd_csv_read() {
    local bn=$1 f
    validate_csv_name "$bn" || { printf 'RESULT=err\nCODE=invalid_filename\nERR=invalid_filename\n'; return 1; }
    f=$(safe_csv_path "$bn") || { printf 'RESULT=err\nCODE=not_found\nERR=not_found\n'; return 1; }
    printf 'RESULT=ok\n'
    printf 'FILE=%s\n' "$bn"
    csv_stream "$f" | awk -F, '
        BEGIN {
            n=0; maxp=0; minp=0; maxi=0; mini=0; maxt=0; mint=0;
            minv=0; maxv=0; maxvbus=0; tr=0; prot=0; proto="";
            cv_soc=-1; ah=0; wh=0;
            start_ts_s="0"; end_ts_s="0"; start_ts=0; end_ts=0;
            start_soc=0; end_soc=0; prev_ts=0; prev_i=0; prev_pw=0;
            idx_maxp=0; idx_minp=0; idx_maxi=0; idx_mini=0;
            idx_maxv=0; idx_minv=0; idx_maxt=0; idx_mint=0;
            n_evt=0; bad=0; prev_raw=0; started=0; prev_evt_note="";
        }
        { sub(/\r$/, "") }
        NR==1 { next }
        $1 == "init" || $2 == "init" || $1 == "" || $2 == "" { next }
        {
            # 读侧校验：列数 >=9、时间戳/电量/电压必须为数字、电压 >0、时间戳严格递增
            if (NF < 9 || $1 !~ /^[0-9]+(\.[0-9]+)?$/ || $2 !~ /^[0-9]+$/ || $3 !~ /^[0-9]+$/ || ($3 + 0) <= 0) { bad++; next }
            if (started && ($1 + 0) <= prev_raw) { bad++; next }
            prev_raw = $1 + 0; started = 1
            n++
            row[n]=$0
            ts_s=$1; gsub(/^[[:space:]]+|[[:space:]]+$/, "", ts_s)
            ts=$1+0; soc=$2+0; v=$3+0; i=$4+0; if (i<0) i=-i;
            tp=$5+0; vbus=$6+0;
            note=$9; gsub(/^[[:space:]]+|[[:space:]]+$/, "", note)
            pw=(2.0*v*i)/1000000.0
            if (n == 1) {
                start_ts_s=ts_s; start_ts=ts; start_soc=soc
                maxp=pw; minp=pw; idx_maxp=1; idx_minp=1
                maxi=i; mini=i; idx_maxi=1; idx_mini=1
                maxt=tp; mint=tp; idx_maxt=1; idx_mint=1
                minv=v; maxv=v; idx_minv=1; idx_maxv=1
                maxvbus=vbus
            } else {
                if (pw > maxp) { maxp=pw; idx_maxp=n }
                if (pw < minp) { minp=pw; idx_minp=n }
                if (i > maxi) { maxi=i; idx_maxi=n }
                if (i < mini) { mini=i; idx_mini=n }
                if (tp > maxt) { maxt=tp; idx_maxt=n }
                if (tp < mint) { mint=tp; idx_mint=n }
                if (v < minv) { minv=v; idx_minv=n }
                if (v > maxv) { maxv=v; idx_maxv=n }
                if (vbus > maxvbus) maxvbus=vbus
                if (prev_ts > 0 && ts > 0) {
                    dt = ts - prev_ts
                    if (dt > 0 && dt <= 60) {
                        ah += ((i + prev_i) * 0.5) * dt / 3600000.0
                        wh += ((pw + prev_pw) * 0.5) * dt / 3600.0
                    }
                }
            }
            end_ts_s=ts_s; end_ts=ts; end_soc=soc
            prev_ts=ts; prev_i=i; prev_pw=pw
            if (note != "" && note !~ /^adj=-?[0-9]+([[:space:]]+err=-?[0-9]+)?([[:space:]]+int=-?[0-9]+)?$/ && note !~ /^err=-?[0-9]+$/) {
                if (note != prev_evt_note) {
                    if (n_evt < 40) evt_idx[++n_evt] = n
                    prev_evt_note = note
                }
            } else {
                prev_evt_note = ""
            }
            if (note == "TIMER_DONE") tr++
            if (note == "FAILSAFE" || note == "HARD_RED" || note == "EMERG" || note == "HIGH_TEMP_RELEASE" || note == "BUS_DROP") prot++
            if (cv_soc < 0 && note == "CV_ONLY") cv_soc=int(soc + 0.5)
            if ($7 != "" && $7 != "0") proto=$7
        }
        END {
            dur = (n > 0 && end_ts > start_ts) ? int(end_ts - start_ts + 0.5) : 0
            dsoc = end_soc - start_soc
            fcc = (n >= 20 && dsoc >= 20 && ah > 0) ? sprintf("%.2f", ah * 100.0 / dsoc) : "NA"
            cv_s = (cv_soc >= 0) ? sprintf("%d", cv_soc) : "NA"
            printf "ROWS=%d\nSTART_TS=%s\nEND_TS=%s\nDURATION_S=%d\nSTART_SOC=%d\nEND_SOC=%d\n", n, start_ts_s, end_ts_s, dur, int(start_soc+0.5), int(end_soc+0.5)
            printf "PEAK_W=%.1f\nMIN_W=%.1f\nPEAK_MA=%d\nMIN_MA=%d\nPEAK_T=%.1f\nMIN_T=%.1f\n", maxp, minp, int(maxi+0.5), int(mini+0.5), maxt/10.0, mint/10.0
            printf "MIN_VBAT_MV=%d\nMAX_VBAT_MV=%d\nPEAK_VBUS_MV=%d\n", int(minv+0.5), int(maxv+0.5), int(maxvbus+0.5)
            printf "CHARGE_AH=%.3f\nCHARGE_WH=%.2f\nEST_FCC_AH=%s\nPROTECT_HITS=%d\nCV_ONLY_SOC=%s\n", ah, wh, fcc, prot, cv_s
            printf "TIMER_DONE=%d\nPROTO=%s\nBAD_ROWS=%d\n---BEGIN---\n", tr, proto, bad
            if (n == 0) exit
            if (n <= 160) {
                for (k=1; k<=n; k++) print row[k]
                exit
            }
            keep[1]=1; keep[n]=1
            if (idx_maxp > 0) keep[idx_maxp]=1
            if (idx_minp > 0) keep[idx_minp]=1
            if (idx_maxi > 0) keep[idx_maxi]=1
            if (idx_mini > 0) keep[idx_mini]=1
            if (idx_maxv > 0) keep[idx_maxv]=1
            if (idx_minv > 0) keep[idx_minv]=1
            if (idx_maxt > 0) keep[idx_maxt]=1
            if (idx_mint > 0) keep[idx_mint]=1
            for (e=1; e<=n_evt; e++) keep[evt_idx[e]]=1
            fk=0; for (k in keep) fk++
            need=160-fk
            if (need > 0) {
                for (m=0; m<need; m++) {
                    if (need == 1) idx=int((n+1)/2)
                    else idx=1 + int(m * (n - 1) / (need - 1) + 0.5)
                    if (idx < 1) idx=1
                    if (idx > n) idx=n
                    if (!(idx in keep)) {
                        keep[idx]=1
                    } else {
                        for (d=1; d<=n; d++) {
                            if (idx+d <= n && !((idx+d) in keep)) { keep[idx+d]=1; break }
                            if (idx-d >= 1 && !((idx-d) in keep)) { keep[idx-d]=1; break }
                        }
                    }
                }
            }
            for (k=1; k<=n; k++) {
                if (k in keep) print row[k]
            }
        }
    ' 2>/dev/null || true
    return 0
}

cmd_csv_delete() {
    local bn=$1 active_csv="" sk sv
    local SVC_PID=0 ZW_PID=0 CW_PID=0
    validate_csv_name "$bn" || { printf 'RESULT=err\nCODE=invalid_filename\nERR=invalid_filename\n'; return 1; }
    [ -f "$LOGDIR/$bn" ] || { printf 'RESULT=err\nCODE=not_found\nERR=not_found\n'; return 1; }

    find_module_pids "$MODDIR"
    if [ "$ZW_PID" != "0" ]; then
        if [ -r "$STATEFILE" ]; then
            while IFS='=' read -r sk sv || [ -n "$sk" ]; do
                if [ "$sk" = "CSV_FILE" ]; then
                    trim_str "$sv"
                    active_csv=${_ts##*/}
                    break
                fi
            done < "$STATEFILE"
        fi
        if [ -z "$active_csv" ] || ! validate_csv_name "$active_csv"; then
            active_csv=$(list_csv_files 1 plain)
            active_csv=${active_csv##*/}
        fi
        if [ -n "$active_csv" ] && [ "$bn" = "$active_csv" ]; then
            printf 'RESULT=err\nCODE=csv_in_use\nERR=csv_in_use\n'
            return 1
        fi
    fi

    rm -f -- "$LOGDIR/$bn" 2>/dev/null || { printf 'RESULT=err\nCODE=delete_failed\nERR=delete_failed\n'; return 1; }
    if [ -e "$LOGDIR/$bn" ]; then
        printf 'RESULT=err\nCODE=delete_failed\nERR=delete_failed\n'
        return 1
    fi
    case "$bn" in
        *.gz) prune_csv_cache_entry "$bn" ;;
    esac
    printf 'RESULT=ok\nCODE=ok\nFILE=%s\n' "$bn"
    return 0
}

cmd_export() {
    local kind=$1 arg=$2 src dstdir="/sdcard/Download/cvchg"
    mkdir -p "$dstdir" 2>/dev/null || { printf 'RESULT=err\nCODE=mkdir_failed\nERR=mkdir_failed\n'; return 1; }
    if [ "$kind" = "log" ]; then
        [ -f "$LOGFILE" ] || { printf 'RESULT=err\nCODE=not_found\nERR=not_found\n'; return 1; }
        local out="$dstdir/cvchg-$(date +%Y%m%d-%H%M%S).log"
        cp -f "$LOGFILE" "$out" 2>/dev/null || { printf 'RESULT=err\nCODE=copy_failed\nERR=copy_failed\n'; return 1; }
        printf 'RESULT=ok\nPATH=%s\n' "$out"
        return 0
    elif [ "$kind" = "csv" ]; then
        validate_csv_name "$arg" || { printf 'RESULT=err\nCODE=invalid_filename\nERR=invalid_filename\n'; return 1; }
        src=$(safe_csv_path "$arg") || { printf 'RESULT=err\nCODE=not_found\nERR=not_found\n'; return 1; }
        local out="$dstdir/$arg"
        cp -f "$src" "$out" 2>/dev/null || { printf 'RESULT=err\nCODE=copy_failed\nERR=copy_failed\n'; return 1; }
        printf 'RESULT=ok\nPATH=%s\n' "$out"
        return 0
    else
        printf 'RESULT=err\nCODE=invalid_arg\nERR=invalid_arg\n'
        return 1
    fi
}

sub=$1
[ $# -gt 0 ] && shift
case "$sub" in
    status)          cmd_status ;;
    nodes)           cmd_nodes ;;
    diag)            cmd_diag ;;
    set_conf)        cmd_set_conf "$@" ;;
    reset_conf)      cmd_reset_conf ;;
    stop_and_clear)  cmd_stop_and_clear ;;
    clear_forces)    cmd_clear_forces ;;
    restart_service) cmd_restart_service ;;
    set_hook)        cmd_set_hook "$1" "$2" ;;
    logs)            cmd_logs "$1" ;;
    csv_read)        cmd_csv_read "$1" ;;
    csv_delete)      cmd_csv_delete "$1" ;;
    export)          cmd_export "$1" "$2" ;;
    *)
        printf 'RESULT=err\nCODE=unknown_cmd\nERR=unknown_cmd\nDETAIL=%s\n' "$sub"
        exit 1
        ;;
esac
