#!/system/bin/sh
# 开机自启服务（UFCS/PPS 多协议恒压 + >=50°C 交还原厂 + 零轮询插电监听）
# 内核钩子统一收口：仅由 cvchg.sh 在 ENGAGE 接管期置 1，本服务绝不开启钩子，空闲/异常退出均置 0。
case "$0" in
    */*) _sdir=${0%/*} ;;
    *)   _sdir=. ;;
esac
MODDIR=$(cd "$_sdir" 2>/dev/null && pwd)
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/cvchg

. "$MODDIR/lib/common.sh"

LOGDIR=$MODDIR/logs
KEEP_LOG=2
mkdir -p "$LOGDIR" 2>/dev/null
LOG=$LOGDIR/cvchg.log
SVC_LOCKD=$LOGDIR/.service.lock

service_clear_hooks() {
    if command -v clear_kernel_hooks >/dev/null 2>&1; then
        clear_kernel_hooks
    else
        local p
        for p in "$CVCHG_PARAM_DIR/full_hook" "$CVCHG_PARAM_DIR/ladder_hook" "$CVCHG_PARAM_DIR/warm_hook" "$CVCHG_PARAM_DIR/pdo_hook"; do
            [ -w "$p" ] && echo 0 > "$p" 2>/dev/null
        done
    fi
    if command -v shell_temp_inject_clear >/dev/null 2>&1; then
        shell_temp_inject_clear
    fi
}

# 检查进程表中是否已有其它存活的本模块 service.sh（防止锁目录被外部清除后双开；沿 PPID 链排除自身派生子 shell）
service_other_instance_running() {
    local other=""
    other=$( { ps -A -o pid,ppid,cmdline 2>/dev/null || ps -A -o pid,ppid,args 2>/dev/null; } | awk -v md="$MODDIR" -v self="$$" '
        NR == 1 { next }
        { pp[$1]=$2; cmd[$1]=$0 }
        END {
            for (p in cmd) {
                if (p == self) continue
                if (!index(cmd[p], md "/service.sh")) continue
                cur = p; is_desc = 0; hop = 0
                while (cur != "" && cur != "0" && cur != "1" && hop < 16) {
                    if (cur == self) { is_desc = 1; break }
                    cur = pp[cur]
                    hop++
                }
                if (!is_desc) { print p; exit }
            }
        }
    ')
    is_num "$other" && [ "$other" -gt 1 ] && kill -0 "$other" 2>/dev/null
}

cvchg_is_running() {
    local cpid=""
    if command -v find_module_pids >/dev/null 2>&1; then
        find_module_pids "$MODDIR"
        if [ -n "$ZW_PID" ] && [ "$ZW_PID" != "0" ] && kill -0 "$ZW_PID" 2>/dev/null; then
            return 0
        fi
    fi
    read_val "$LOGDIR/.cvchg.lock/pid"
    cpid=$_rv
    if is_num "$cpid" && [ "$cpid" -gt 1 ] && kill -0 "$cpid" 2>/dev/null; then
        if [ -r "/proc/$cpid/cmdline" ]; then
            case "$(tr '\0' ' ' < "/proc/$cpid/cmdline" 2>/dev/null)" in
                *cvchg.sh*) return 0 ;;
            esac
        else
            return 0
        fi
    fi
    return 1
}

service_lock_acquire() {
    local opid="" try=0 w=0
    if service_other_instance_running; then
        return 1
    fi
    while [ $try -lt 3 ]; do
        if mkdir "$SVC_LOCKD" 2>/dev/null; then
            printf '%s\n' "$$" > "$SVC_LOCKD/pid" 2>/dev/null
            sleep 0.2 2>/dev/null || true
            read_val "$SVC_LOCKD/pid"
            if [ "$_rv" = "$$" ] && ! service_other_instance_running; then
                return 0
            fi
            [ "$_rv" = "$$" ] && rm -rf "$SVC_LOCKD" 2>/dev/null
            return 1
        fi
        opid=""
        w=0
        while [ $w -lt 4 ]; do
            read_val "$SVC_LOCKD/pid"
            opid=$_rv
            [ -n "$opid" ] && break
            sleep 0.2 2>/dev/null || sleep 1
            w=$((w + 1))
        done
        if is_num "$opid" && [ "${#opid}" -le 9 ] && [ "$opid" -gt 1 ] && kill -0 "$opid" 2>/dev/null; then
            if [ -r "/proc/$opid/cmdline" ]; then
                case "$(tr '\0' ' ' < "/proc/$opid/cmdline" 2>/dev/null)" in
                    *service.sh*) return 1 ;;
                esac
            else
                return 1
            fi
        fi
        mv "$SVC_LOCKD" "$SVC_LOCKD.stale.$$" 2>/dev/null && rm -rf "$SVC_LOCKD.stale.$$" 2>/dev/null
        try=$((try + 1))
    done
    return 1
}

service_lock_release() {
    local opid=""
    read_val "$SVC_LOCKD/pid"
    opid=$_rv
    [ "$opid" = "$$" ] && rm -rf "$SVC_LOCKD" 2>/dev/null
}

if ! service_lock_acquire; then
    echo "[$(log_ts)] service already running (lock held), exit" >> "$LOG"
    exit 0
fi

trap 'service_lock_release' EXIT
trap 'exit 143' TERM
trap 'exit 130' INT
trap 'exit 129' HUP

# 日志轮转：保留 3 份（cvchg.log + .1 + .2），清理历史遗留 .prev；CSV 不自动删除（由 WebUI 管理）
LOG_MAX_BYTES=524288
rotate_log() {
    local idx prev
    rm -f "$LOG.prev" 2>/dev/null
    if [ -f "$LOG" ]; then
        idx=$KEEP_LOG
        while [ $idx -ge 2 ]; do
            prev=$((idx - 1))
            [ -f "$LOG.$prev" ] && mv -f "$LOG.$prev" "$LOG.$idx"
            idx=$((idx - 1))
        done
        mv -f "$LOG" "$LOG.1"
    fi
}
rotate_log_if_large() {
    local sz=0
    [ -f "$LOG" ] || return 0
    sz=$(wc -c < "$LOG" 2>/dev/null)
    trim_str "$sz"; sz=$_ts
    if is_num "$sz" && [ "$sz" -ge "$LOG_MAX_BYTES" ]; then
        rotate_log
        echo "[$(log_ts)] log rotated (size=${sz}B >= ${LOG_MAX_BYTES}B, keep 3 copies)" >> "$LOG"
    fi
}
rotate_log

echo "[$(log_ts)] service start pid=$$ MODDIR=$MODDIR" >> "$LOG"

apply_protocol_modes() {
    conf_parse_file "$MODDIR/cvchg.conf"
    if ! enforce_protocol_safety; then
        echo "[$(log_ts)] ALL_PROTOCOLS_DISABLED fail-closed -> PPS_ENABLE=1" >> "$LOG"
    fi
    sync_protocol_disables "$UFCS_ENABLE" "$VOOC_ENABLE" "$PPS_ENABLE"
    sync_plc_force_buck "$BYPASS_FORCE_BUCK" || true
}

service_sync_lifecycle() {
    local force_clear=${1:-0} _bt=""
    conf_parse_file "$MODDIR/cvchg.conf"
    read_batt_temp && _bt=$_batt_temp
    if ht_hold_is_active "$_bt" "$ENGAGE_MAX_TEMP" "$ENGAGE_RESUME_TEMP"; then
        if is_int "$_bt" && [ "$_bt" -ge "$ENGAGE_MAX_TEMP" ]; then
            if ! ht_hold_exists; then
                echo "[$(log_ts)] HIGH_TEMP_HOLD_SERVICE temp=$_bt >= $ENGAGE_MAX_TEMP -> stock" >> "$LOG"
            fi
            ht_hold_set
        fi
        service_clear_hooks
        plc_force_buck_clear || true
        clear_all_forces
        return 1
    fi
    if ht_hold_exists; then
        ht_hold_clear
        echo "[$(log_ts)] HIGH_TEMP_RESUME_SERVICE temp=${_bt:-NA} <= $ENGAGE_RESUME_TEMP" >> "$LOG"
    fi
    [ "$force_clear" = "1" ] && clear_all_forces
    apply_protocol_modes
    return 0
}

is_failsafe_latched() {
    local fa="" fv=""
    read_val "$VOT/CHG_DISABLE/force_active"; fa=$_rv
    read_val "$VOT/CHG_DISABLE/force_val"; fv=$_rv
    [ "$fa" = "1" ] && [ "$fv" = "1" ]
}

service_clean_stale_cvchg_lock() {
    local cpid=""
    if command -v find_module_pids >/dev/null 2>&1; then
        find_module_pids "$MODDIR"
        if [ -n "$ZW_PID" ] && [ "$ZW_PID" != "0" ] && kill -0 "$ZW_PID" 2>/dev/null; then
            return 0
        fi
    fi
    read_val "$LOGDIR/.cvchg.lock/pid"
    cpid=$_rv
    if is_num "$cpid" && [ "$cpid" -gt 1 ] && kill -0 "$cpid" 2>/dev/null; then
        if [ -r "/proc/$cpid/cmdline" ]; then
            case "$(tr '\0' ' ' < "/proc/$cpid/cmdline" 2>/dev/null)" in
                *cvchg.sh*) return 0 ;;
            esac
        else
            return 0
        fi
    fi
    rm -rf "$LOGDIR/.cvchg.lock" 2>/dev/null
}

# 等待开机完成；仅开机早期（uptime < 60s）等待驱动稳定，手动重启秒起
i=0
while [ $i -lt 120 ]; do
    [ "$(getprop sys.boot_completed)" = "1" ] && break
    sleep 2
    i=$((i + 1))
done

_up=""
if [ -r /proc/uptime ]; then
    read -r _up _ < /proc/uptime 2>/dev/null
    _up=${_up%%.*}
fi
if is_num "$_up" && [ "${#_up}" -le 9 ] && [ "$_up" -lt 60 ]; then
    _w=0
    while [ $_w -lt 25 ]; do
        [ -d "$VOT/UFCS_CURR" ] && [ -r /sys/class/power_supply/usb/online ] && break
        sleep 1
        _w=$((_w + 1))
    done
    sleep 5
else
    _w=0
    while [ $_w -lt 10 ]; do
        [ -d "$VOT/UFCS_CURR" ] && break
        sleep 1
        _w=$((_w + 1))
    done
fi

if cvchg_loaded; then
    echo "[$(log_ts)] cvchg already loaded" >> "$LOG"
else
    insmod "$MODDIR/bin/cvchg.ko" >> "$LOG" 2>&1
    echo "[$(log_ts)] insmod cvchg rc=$?" >> "$LOG"
fi

# 启动阶段确保内核钩子归零（待 cvchg.sh 真正 ENGAGE 时再按配置开启）
service_clear_hooks

conf_parse_file "$MODDIR/cvchg.conf"
_boot_bt=""
read_batt_temp && _boot_bt=$_batt_temp
if ht_hold_is_active "$_boot_bt" "$ENGAGE_MAX_TEMP" "$ENGAGE_RESUME_TEMP"; then
    ht_hold_set
    plc_force_buck_clear || true
    clear_all_forces
    echo "[$(log_ts)] HIGH_TEMP_BOOT_HOLD temp=${_boot_bt:-NA} max=$ENGAGE_MAX_TEMP resume=$ENGAGE_RESUME_TEMP" >> "$LOG"
else
    ht_hold_clear
    if [ -r "$CVCHG_PARAM_DIR/puc_stat" ] && [ -w "$CVCHG_PARAM_DIR/full_hook" ] && [ -w "$CVCHG_PARAM_DIR/ladder_hook" ]; then
        read_val "$CVCHG_PARAM_DIR/puc_stat"; _ps=$_rv
        read_val "$CVCHG_PARAM_DIR/warm_stat"; _ws=$_rv
        read_val "$CVCHG_PARAM_DIR/pdo_stat"; _pds=$_rv
        echo "[$(log_ts)] hooks ready: puc_stat=$_ps warm_stat=${_ws:-NA} pdo_stat=${_pds:-NA}" >> "$LOG"
    else
        echo "[$(log_ts)] ERROR: cvchg 参数目录不可读写，钩子无法控制" >> "$LOG"
    fi
    if ! cvchg_is_running; then
        clear_all_forces
        apply_protocol_modes
        echo "[$(log_ts)] pre-wait protocol mode applied (UFCS_ENABLE=$UFCS_ENABLE VOOC_ENABLE=$VOOC_ENABLE PPS_ENABLE=$PPS_ENABLE BYPASS_FORCE_BUCK=$BYPASS_FORCE_BUCK)" >> "$LOG"
    fi
fi

export MODDIR
export LOG_DIR="$LOGDIR"
export CONF="$MODDIR/cvchg.conf"
while true; do
    if cvchg_is_running; then
        echo "[$(log_ts)] cvchg already running -> skip wait & pre-start clear" >> "$LOG"
        sleep 60
        continue
    fi
    service_sync_lifecycle 0 || true
    read_val /sys/class/power_supply/usb/online
    if [ "$_rv" = "1" ]; then
        # 已经插着电（比如重启服务时）：直接进入控制，不要再等插入边沿，
        # 否则必须拔插一次才会拉起控制器
        echo "[$(log_ts)] usb 已在线，跳过 charger_wait" >> "$LOG"
    elif [ -x "$MODDIR/bin/charger_wait" ]; then
        "$MODDIR/bin/charger_wait"
        rc=$?
        if [ $rc -ne 0 ]; then
            echo "[$(log_ts)] charger_wait rc=$rc, fallback 30s" >> "$LOG"
            sleep 30
            continue
        fi
    else
        echo "[$(log_ts)] 缺 charger_wait，回退 30s 轮询" >> "$LOG"
        while true; do
            read_val /sys/class/power_supply/usb/online
            [ "$_rv" = "1" ] && break
            sleep 30
        done
    fi
    sleep 3
    if cvchg_is_running; then
        echo "[$(log_ts)] cvchg already running -> skip pre-start clear & launch" >> "$LOG"
        sleep 60
        continue
    fi
    if service_sync_lifecycle 1; then
        echo "[$(log_ts)] pre-start clear forces + protocol mode (UFCS_ENABLE=$UFCS_ENABLE VOOC_ENABLE=$VOOC_ENABLE PPS_ENABLE=$PPS_ENABLE BYPASS_FORCE_BUCK=$BYPASS_FORCE_BUCK)" >> "$LOG"
    else
        echo "[$(log_ts)] pre-start high-temp hold -> keep stock (forces released)" >> "$LOG"
    fi
    echo "[$(log_ts)] charger online -> start cvchg" >> "$LOG"
    sh "$MODDIR/bin/cvchg.sh" >> "$LOG" 2>&1
    rc=$?
    if [ "$rc" -eq 42 ] || cvchg_is_running; then
        echo "[$(log_ts)] cvchg already running (rc=$rc) -> skip post-exit cleanup" >> "$LOG"
        sleep 60
        continue
    fi
    service_clear_hooks
    rm -f "$LOGDIR/.thermal"* "$LOGDIR/.state"* 2>/dev/null
    echo "[$(log_ts)] cvchg exited rc=$rc" >> "$LOG"

    # 若 cvchg.sh 在 FAILSAFE 锁存（CHG_DISABLE=1）且 USB 仍在线时异常退出，
    # 绝不误放 CHG_DISABLE，等待拔线或人工解除后再释放全部节点
    read_val /sys/class/power_supply/usb/online
    if [ "$_rv" = "1" ] && is_failsafe_latched; then
        service_clean_stale_cvchg_lock
        rm -f "$LOGDIR/.thermal"* "$LOGDIR/.state"* 2>/dev/null
        service_clear_hooks
        clear_all_forces keep_chg_disable
        echo "[$(log_ts)] FAILSAFE_LATCH_PRESERVED rc=$rc -> keep CHG_DISABLE=1 until unplug" >> "$LOG"
        while true; do
            read_val /sys/class/power_supply/usb/online
            [ "$_rv" != "1" ] && break
            is_failsafe_latched || break
            sleep 5
        done
        echo "[$(log_ts)] FAILSAFE_LATCH_ENDED -> release forces" >> "$LOG"
        service_sync_lifecycle 1 || true
        rotate_log_if_large
        continue
    fi

    service_sync_lifecycle 1 || true
    rotate_log_if_large
    read_val /sys/class/power_supply/usb/online
    [ "$_rv" = "1" ] && sleep 60
done
