#!/system/bin/sh
# Boot-early stale state cleanup:
# - Cold boot resets kernel votables automatically, while soft reboot or pre-service boot
#   may leave votable forces or stale disk lock/runtime state files behind.
# - Clears active + handover votables (if ready), restores mmi_charging_enable=1,
#   and removes stale disk lock/state files before service.sh starts.
case "$0" in
    */*) _pdir=${0%/*} ;;
    *)   _pdir=. ;;
esac
MODDIR=$(cd "$_pdir" 2>/dev/null && pwd)
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/cvchg

if [ -f "$MODDIR/lib/common.sh" ]; then
    . "$MODDIR/lib/common.sh"
    # 先清理软重启/异常重启残留的旧实例，避免下方清锁后与残留 service.sh 并发双开
    command -v kill_module_procs >/dev/null 2>&1 && kill_module_procs all "$MODDIR"
    clear_all_forces
    command -v plc_force_buck_clear >/dev/null 2>&1 && plc_force_buck_clear
    command -v clear_kernel_hooks >/dev/null 2>&1 && clear_kernel_hooks
    command -v shell_temp_inject_clear >/dev/null 2>&1 && shell_temp_inject_clear
    ht_hold_clear
else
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
    for p in /sys/module/cvchg/parameters/full_hook /sys/module/cvchg/parameters/ladder_hook /sys/module/cvchg/parameters/warm_hook /sys/module/cvchg/parameters/pdo_hook; do
        [ -e "$p" ] && echo 0 > "$p" 2>/dev/null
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
       "$MODDIR/logs/.conf.lock" \
       "$MODDIR/logs"/.*.lock.stale.* 2>/dev/null
rm -f "$MODDIR/logs/.thermal" \
      "$MODDIR/logs/.state" \
      "$MODDIR/logs/.shell_inject" \
      "$MODDIR/logs/.thermal.tmp."* \
      "$MODDIR/logs/.state.tmp."* 2>/dev/null
exit 0
