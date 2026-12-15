#!/system/bin/sh
# Boot-early stale state cleanup -> Rust static binary `bin/cvchg post-fs-data`
case "$0" in
    */*) _pdir=${0%/*} ;;
    *)   _pdir=. ;;
esac
MODDIR=$(cd "$_pdir" 2>/dev/null && pwd)
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/cvchg
export MODDIR
[ -x "$MODDIR/bin/cvchg" ] && exec "$MODDIR/bin/cvchg" post-fs-data
exit 0
