#!/system/bin/sh
case "$0" in
    */*) _udir=${0%/*} ;;
    *)   _udir=. ;;
esac
MODDIR=$(cd "$_udir" 2>/dev/null && pwd)
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/cvchg

un_clear_hooks() {
    if command -v clear_kernel_hooks >/dev/null 2>&1; then
        clear_kernel_hooks
    else
        local p
        for p in /sys/module/cvchg/parameters/full_hook /sys/module/cvchg/parameters/ladder_hook /sys/module/cvchg/parameters/warm_hook /sys/module/cvchg/parameters/pdo_hook; do
            [ -w "$p" ] && echo 0 > "$p" 2>/dev/null
        done
    fi
    if command -v shell_temp_inject_clear >/dev/null 2>&1; then
        shell_temp_inject_clear
    else
        local tz t
        for tz in /sys/class/thermal/thermal_zone*; do
            [ -d "$tz" ] || continue
            t=$(cat "$tz/type" 2>/dev/null)
            [ "$t" = "shell_back" ] && [ -e "$tz/emul_temp" ] && printf '0\n' > "$tz/emul_temp" 2>/dev/null
        done
    fi
}

un_rmmod_cvchg() {
    grep -q '^cvchg ' /proc/modules 2>/dev/null || return 0
    if ! rmmod cvchg 2>/dev/null; then
        sleep 1
        if ! rmmod cvchg 2>/dev/null; then
            echo "cvchg uninstall: WARN rmmod cvchg failed (hooks already cleared to 0)" >&2
            return 1
        fi
    fi
    return 0
}

if [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
    kill_module_procs all "$MODDIR"
    un_clear_hooks
    un_rmmod_cvchg || true
    clear_all_forces
    command -v plc_force_buck_clear >/dev/null 2>&1 && plc_force_buck_clear
    ht_hold_clear
else
    pids=$( { ps -A -o pid,cmdline 2>/dev/null || ps -A -o pid,args 2>/dev/null; } | awk -v md="$MODDIR" '
        index($0, md "/service.sh") ||
        index($0, md "/bin/charger_wait") || $2 == "charger_wait" ||
        index($0, md "/bin/cvchg.sh") { print $1 }
    ')
    if [ -n "$pids" ]; then
        kill $pids 2>/dev/null
        sleep 1
        kill -9 $pids 2>/dev/null
    fi
    un_clear_hooks
    un_rmmod_cvchg || true
    VOT_NODES="UFCS_CURR PPS_CURR COOL_DOWN FV_MAX GAUGE_UPDATE UFCS_DISABLE VOOC_DISABLE PPS_DISABLE CHG_DISABLE"
    STOCK_HANDOVER_NODES="VOOC_CURR WIRED_FCC WIRED_ICL PLC_FORCE_BUCK"
    for v in $VOT_NODES $STOCK_HANDOVER_NODES; do
        if [ -e "/proc/oplus-votable/$v/force_val" ] || [ -e "/proc/oplus-votable/$v/force_active" ]; then
            chmod 0644 /proc/oplus-votable/$v/force_active /proc/oplus-votable/$v/force_val 2>/dev/null
            echo 0 > /proc/oplus-votable/$v/force_active 2>/dev/null
            echo 0 > /proc/oplus-votable/$v/force_val 2>/dev/null
            chmod 0444 /proc/oplus-votable/$v/force_active /proc/oplus-votable/$v/force_val 2>/dev/null
        fi
    done
    MMI=/sys/devices/virtual/oplus_chg/battery/mmi_charging_enable
    if [ -e "$MMI" ]; then
        chmod 0644 "$MMI" 2>/dev/null
        echo 1 > "$MMI" 2>/dev/null
    fi
    : "${HT_HOLD_FILE:=$MODDIR/logs/.ht_hold}"
    rm -f "$HT_HOLD_FILE" "$MODDIR/logs/.ht_hold" 2>/dev/null
fi

rm -rf "$MODDIR/logs/.cvchg.lock" \
       "$MODDIR/logs/.service.lock" \
       "$MODDIR/logs/.conf.lock" 2>/dev/null || true
rm -f "$MODDIR/logs/.thermal" \
      "$MODDIR/logs/.state" \
      "$MODDIR/logs/.shell_inject" \
      "$MODDIR/logs/.thermal.tmp."* \
      "$MODDIR/logs/.state.tmp."* 2>/dev/null || true
