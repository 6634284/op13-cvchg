#!/system/bin/sh
# Module uninstall cleanup -> Rust static binary `bin/cvchg uninstall`
case "$0" in
    */*) _udir=${0%/*} ;;
    *)   _udir=. ;;
esac
MODDIR=$(cd "$_udir" 2>/dev/null && pwd)
[ -n "$MODDIR" ] || MODDIR=/data/adb/modules/cvchg
export MODDIR
[ -x "$MODDIR/bin/cvchg" ] && exec "$MODDIR/bin/cvchg" uninstall
exit 0
