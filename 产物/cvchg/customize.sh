#!/system/bin/sh
SKIPUNZIP=0
_ver=$(awk -F= '$1=="version"{print $2; exit}' "$MODPATH/module.prop" 2>/dev/null | tr -d '\r ')
[ -n "$_ver" ] || _ver="cvchg"
_model=$(getprop ro.product.model 2>/dev/null | tr -d '\r')
_krel=$(cat /proc/sys/kernel/osrelease 2>/dev/null | tr -d '\r')
ui_print "- 恒压充电模块 ${_ver} Rust 统一多机型版"
[ -n "$_model" ] && ui_print "- 当前设备: ${_model} | 内核: ${_krel:-unknown}"
ui_print "- 支持 UFCS、PPS 自适应功率恒压充电加速，闭环温控，旁路让渡，多 KMI 内核钩子与曲线记录"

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
              "$MODPATH/logs/.ko_insmod_pending" \
              "$MODPATH/logs"/.*.tmp.* 2>/dev/null
    fi
fi

set_perm_recursive "$MODPATH/bin" 0 0 0755 0755
[ -f "$MODPATH/bin/cvchg.ko" ] && set_perm "$MODPATH/bin/cvchg.ko" 0 0 0644
if [ -d "$MODPATH/bin/ko" ]; then
    set_perm_recursive "$MODPATH/bin/ko" 0 0 0755 0644
fi
if [ "$_kept_conf" = "0" ] && [ -x "$MODPATH/bin/cvchg" ]; then
    _init_msg=$(MODDIR="$MODPATH" "$MODPATH/bin/cvchg" init-conf 2>/dev/null || true)
    [ -n "$_init_msg" ] && ui_print "- 已按机型自动标定默认配置: ${_init_msg}"
fi
[ -d "$MODPATH/webroot" ] && set_perm_recursive "$MODPATH/webroot" 0 0 0755 0644
set_perm "$MODPATH/service.sh" 0 0 0755
set_perm "$MODPATH/post-fs-data.sh" 0 0 0755
[ -f "$MODPATH/uninstall.sh" ] && set_perm "$MODPATH/uninstall.sh" 0 0 0755
[ -f "$MODPATH/cvchg.conf" ] && set_perm "$MODPATH/cvchg.conf" 0 0 0644
