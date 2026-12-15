#!/usr/bin/env bash
# ============================================================================
# build.sh —— 编译 cvchg.ko 与 Rust 静态主控 bin/cvchg、校验门禁并可选打包模块 zip
#
#   用法：
#     ./src/build.sh                   # 编译 cvchg.ko 并同步到 产物/cvchg/bin/cvchg.ko (0644)
#     ./src/build.sh --rust            # 跑 cargo test/clippy + 交叉编译静态 bin/cvchg
#     ./src/build.sh --all             # 同时编译 cvchg.ko 与静态 Rust bin/cvchg
#     ./src/build.sh --pack            # 编译 cvchg.ko（并校验 bin/cvchg）后打包 zip
#     ./src/build.sh --all --pack      # 全量编译（Rust + ko）+ 全部门禁 + 打包 zip
#     ./src/build.sh --pack-only       # 仅校验产物门禁（bin/cvchg + cvchg.ko + 脚本/JS）后打包
#     ./src/build.sh mymod.c [--pack]  # 编译同目录其它内核模块 .c（输出 产物/<mod>.ko）
#
#   环境变量：
#     KT=/path/to/kernel_tree          # 编译 cvchg.ko 时必填（或通过 KB 指定上级内核树目录）
#     KB=/path/to/kernel_build_root    # 可选：未设 KT 时默认拼出 $KB/android_kernel_common_...
#     EXTRA_SYMVERS=./cvchg.symvers    # 默认自动匹配 <脚本目录>/<模块名>.symvers（若存在）
#     LLVM_BIN=/usr/lib/llvm-18/bin    # 可选覆盖 LLVM 工具链目录
#     PYTHON_ELF=python3               # 可选覆盖含 pyelftools 的 python3 路径
#     RUST_TARGET=aarch64-unknown-linux-musl
#     ZIP_NAME=cvchg-v2.0.0.zip        # 可选覆盖导出 zip 文件名
# ============================================================================
set -eo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$HERE/.." && pwd)"
# 允许通过未入库的 .local/build.env 提供本机内核树与 Python 路径
if [ -f "$REPO_ROOT/.local/build.env" ]; then
    # shellcheck disable=SC1091
    . "$REPO_ROOT/.local/build.env"
fi
: "${KB:=}"
if [ -z "${KT:-}" ] && [ -n "$KB" ]; then
    KT="$KB/android_kernel_common_oneplus_sm8750-oneplus-sm8750_b_16.0.0_oneplus_13"
fi
: "${KT:=}"
: "${OUT:=$REPO_ROOT/产物}"
: "${MODPKG:=$OUT/cvchg}"
: "${RUST_TARGET:=aarch64-unknown-linux-musl}"

if [ -z "${LLVM_BIN:-}" ]; then
    if [ -d /usr/lib/llvm-18/bin ]; then
        LLVM_BIN=/usr/lib/llvm-18/bin
    else
        LLVM_BIN=""
    fi
fi

: "${PYTHON_ELF:=python3}"

DO_BUILD_KO=1
DO_BUILD_RUST=0
DO_PACK=0
SRC_FILE=""
EXPLICIT_RUST_ONLY=0

for arg in "$@"; do
    case "$arg" in
        --pack) DO_PACK=1 ;;
        --pack-only) DO_BUILD_KO=0; DO_BUILD_RUST=0; DO_PACK=1 ;;
        --rust) DO_BUILD_RUST=1; EXPLICIT_RUST_ONLY=1 ;;
        --ko) DO_BUILD_KO=1; EXPLICIT_RUST_ONLY=0 ;;
        --all) DO_BUILD_KO=1; DO_BUILD_RUST=1; EXPLICIT_RUST_ONLY=0 ;;
        -h|--help)
            sed -n '2,22p' "$0"
            exit 0
            ;;
        *.c)
            SRC_FILE="$arg"
            EXPLICIT_RUST_ONLY=0
            ;;
        *)
            echo "未知参数: $arg" >&2
            exit 2
            ;;
    esac
done

if [ "$EXPLICIT_RUST_ONLY" = "1" ] && [ -z "$SRC_FILE" ]; then
    DO_BUILD_KO=0
fi

CARGO_BIN="${CARGO_HOME:-$HOME/.cargo}/bin"
if [ -n "$LLVM_BIN" ]; then
    export PATH="$CARGO_BIN:$LLVM_BIN:$PATH:/usr/sbin:/sbin"
else
    export PATH="$CARGO_BIN:$PATH:/usr/sbin:/sbin"
fi

if [ -n "$SRC_FILE" ]; then
    if [ -f "$SRC_FILE" ]; then
        SRC_PATH="$(cd "$(dirname "$SRC_FILE")" && pwd)/$(basename "$SRC_FILE")"
    elif [ -f "$HERE/$SRC_FILE" ]; then
        SRC_PATH="$HERE/$SRC_FILE"
    elif [ -f "$HERE/$(basename "$SRC_FILE")" ]; then
        SRC_PATH="$HERE/$(basename "$SRC_FILE")"
    else
        echo "找不到源码: $SRC_FILE（已查当前路径及 $HERE）" >&2
        exit 2
    fi
else
    SRC_PATH="$HERE/cvchg.c"
fi
SRC_BASE="$(basename "$SRC_PATH")"
MODNAME="$(basename "$SRC_PATH" .c)"
BUILD="$REPO_ROOT/build/_build_$MODNAME"

verify_ko_elf() {
    local ko_path="$1"
    [ -f "$ko_path" ] || { echo "错误: 找不到内核模块文件: $ko_path" >&2; exit 1; }
    command -v "$PYTHON_ELF" >/dev/null 2>&1 || [ -x "$PYTHON_ELF" ] || {
        echo "错误: 找不到 Python 解释器: $PYTHON_ELF（可通过 PYTHON_ELF 指定）" >&2
        exit 1
    }
    echo "-- 校验 ELF（__versions CRC 与 this_module 节大小）: $ko_path --"
    "$PYTHON_ELF" - "$ko_path" <<'PY'
import struct, sys
from elftools.elf.elffile import ELFFile

with open(sys.argv[1], 'rb') as f:
    ef = ELFFile(f)

    ver_sec = ef.get_section_by_name('__versions')
    if ver_sec is None:
        sys.stderr.write('错误: 缺少 __versions 节（MODVERSIONS 未生成）\n')
        sys.exit(1)
    d = ver_sec.data()
    if len(d) == 0 or len(d) % 64 != 0:
        sys.stderr.write('错误: __versions 节长度非法 (%d B，须为 >0 且 64 字节整数倍)\n' % len(d))
        sys.exit(1)
    zero_syms = []
    for i in range(len(d) // 64):
        crc = struct.unpack_from('<Q', d, i * 64)[0]
        name = d[i * 64 + 8:i * 64 + 64].split(b'\0')[0].decode('utf-8', errors='replace')
        print('   crc=%#010x  %s' % (crc, name))
        if crc == 0:
            zero_syms.append(name)
    if zero_syms:
        sys.stderr.write('错误: 存在 0 CRC 符号: %s\n' % ', '.join(zero_syms))
        sys.exit(1)

    tm_sec = ef.get_section_by_name('.gnu.linkonce.this_module')
    if tm_sec is None:
        sys.stderr.write('错误: 缺少 .gnu.linkonce.this_module 节\n')
        sys.exit(1)
    tm_size = tm_sec['sh_size']
    print('   this_module_size=%#x (%06x)' % (tm_size, tm_size))
    if tm_size != 0x600:
        sys.stderr.write('错误: this_module 大小为 %#x（基线 0x600），可能 insmod 失败\n' % tm_size)
        sys.exit(1)
PY
}

verify_rust_bin() {
    local bin_path="$1"
    [ -x "$bin_path" ] || { echo "错误: 找不到可执行 Rust 二进制: $bin_path" >&2; exit 1; }
    echo "-- 校验 Rust 静态二进制 (AArch64 / 无 PT_INTERP): $bin_path --"
    readelf -h "$bin_path" | grep -q 'Machine:.*AArch64' || {
        echo "错误: $bin_path 不是 AArch64 ELF 可执行文件" >&2
        exit 1
    }
    if readelf -l "$bin_path" | grep -q 'INTERP'; then
        echo "错误: $bin_path 包含 PT_INTERP（非纯静态链接）" >&2
        exit 1
    fi
    echo "   AArch64 static OK ($(stat -c%s "$bin_path") B)"
}

build_rust_bin() {
    command -v cargo >/dev/null 2>&1 || {
        echo "错误: 未找到 cargo，请先安装 Rust 工具链" >&2
        exit 1
    }
    echo "== 构建与测试 Rust 统一主控 (cvchg) =="
    cd "$REPO_ROOT"
    cargo test
    if cargo clippy --version >/dev/null 2>&1; then
        cargo clippy --all-targets -- -D warnings
    fi
    cargo build --release --target "$RUST_TARGET"
    local built="$REPO_ROOT/target/$RUST_TARGET/release/cvchg"
    verify_rust_bin "$built"
    mkdir -p "$MODPKG/bin"
    cp -f "$built" "$MODPKG/bin/cvchg"
    chmod 0755 "$MODPKG/bin/cvchg"
    echo "   产物   : $MODPKG/bin/cvchg ($(stat -c%s "$MODPKG/bin/cvchg") B)"
    md5sum "$MODPKG/bin/cvchg"
}

if [ "$DO_BUILD_RUST" = "1" ]; then
    build_rust_bin
fi

if [ "$DO_BUILD_KO" = "1" ]; then
    [ -n "$KT" ] || { echo "错误: 未指定内核树，请设置环境变量 KT（或 KB）" >&2; exit 2; }
    [ -d "$KT" ] || { echo "找不到内核树: $KT" >&2; exit 2; }
    [ -f "$SRC_PATH" ] || { echo "找不到源码: $SRC_PATH" >&2; exit 2; }
    [ -f "$KT/Module.symvers" ] || { echo "内核树缺 Module.symvers（手工 CRC 表）" >&2; exit 2; }
    [ -x "$KT/scripts/mod/modpost" ] || echo "警告: scripts/mod/modpost 未预编译"

    if [ -n "${EXTRA_SYMVERS:-}" ]; then
        if [ "${EXTRA_SYMVERS#/}" = "$EXTRA_SYMVERS" ]; then
            EXTRA_SYMVERS="$(cd "$(dirname "$EXTRA_SYMVERS")" && pwd)/$(basename "$EXTRA_SYMVERS")"
        fi
        [ -f "$EXTRA_SYMVERS" ] || { echo "找不到 EXTRA_SYMVERS: $EXTRA_SYMVERS" >&2; exit 2; }
    elif [ -f "$HERE/$MODNAME.symvers" ]; then
        EXTRA_SYMVERS="$HERE/$MODNAME.symvers"
    else
        EXTRA_SYMVERS=""
    fi

    rm -rf "$BUILD"
    mkdir -p "$BUILD" "$OUT"
    cp -f "$SRC_PATH" "$BUILD/$SRC_BASE"
    printf 'obj-m := %s.o\n' "$MODNAME" > "$BUILD/Makefile"

    echo "== 构建 $MODNAME =="
    echo "   内核树 : $KT"
    echo "   输出   : $OUT"
    echo "   源码   : $SRC_PATH -> $BUILD/$SRC_BASE  ($(stat -c%s "$BUILD/$SRC_BASE") B)"

    cd "$KT"
    if [ -n "$EXTRA_SYMVERS" ]; then
        echo "   额外CRC: $EXTRA_SYMVERS"
        make ARCH=arm64 LLVM=1 M="$BUILD" KBUILD_EXTRA_SYMBOLS="$EXTRA_SYMVERS" modules 2>&1
    else
        make ARCH=arm64 LLVM=1 M="$BUILD" modules 2>&1
    fi

    KO="$BUILD/$MODNAME.ko"
    [ -f "$KO" ] || { echo "编译未产出 .ko" >&2; exit 1; }

    echo ""
    echo "== 自检 =="
    echo "-- 未定义符号（必须全部在 Module.symvers / EXTRA_SYMVERS 里）--"
    llvm-nm -u "$KO" | sed 's/^/   /'

    verify_ko_elf "$KO"

    VM="$(modinfo "$KO" | awk '/^vermagic/{print $2}')"
    echo "   vermagic=$VM"

    llvm-strip --strip-debug "$KO"
    cp -f "$KO" "$OUT/$MODNAME.ko"
    chmod 0644 "$OUT/$MODNAME.ko"
    echo ""
    echo "== 产物 =="
    echo "   $OUT/$MODNAME.ko  ($(stat -c%s "$OUT/$MODNAME.ko") B)"
    md5sum "$OUT/$MODNAME.ko"

    if [ "$MODNAME" = "cvchg" ] && [ -d "$MODPKG/bin" ]; then
        cp -f "$OUT/$MODNAME.ko" "$MODPKG/bin/cvchg.ko"
        chmod 0644 "$MODPKG/bin/cvchg.ko"
        echo "   已同步 -> $MODPKG/bin/cvchg.ko (0644)"
        cmp -s "$OUT/$MODNAME.ko" "$MODPKG/bin/cvchg.ko" || { echo "同步校验失败" >&2; exit 1; }
    fi
fi

if [ "$DO_PACK" = "1" ]; then
    [ -d "$MODPKG" ] || { echo "找不到模块目录: $MODPKG" >&2; exit 2; }
    [ -x /usr/bin/zip ] || { echo "找不到 /usr/bin/zip" >&2; exit 2; }
    verify_rust_bin "$MODPKG/bin/cvchg"
    [ -f "$MODPKG/bin/cvchg.ko" ] || { echo "门禁缺失: 产物/cvchg/bin/cvchg.ko 不存在，拒绝打包" >&2; exit 1; }
    verify_ko_elf "$MODPKG/bin/cvchg.ko"
    if [ -f "$OUT/cvchg.ko" ]; then
        cmp -s "$OUT/cvchg.ko" "$MODPKG/bin/cvchg.ko" || { echo "错误: 产物/cvchg.ko 与 产物/cvchg/bin/cvchg.ko 不一致，拒绝打包" >&2; exit 1; }
    else
        echo "[WARN] 顶层副本缺失: $OUT/cvchg.ko 不存在，跳过与 $MODPKG/bin/cvchg.ko 的一致性比对" >&2
    fi

    if command -v mksh >/dev/null 2>&1; then
        SH_CHECK=mksh
    else
        SH_CHECK=sh
        echo "[WARN] 宿主机未安装 mksh，回退使用 sh -n 进行语法检查；请在实机 Android mksh (/system/bin/sh -n) 复核兼容性！" >&2
    fi
    for shf in \
        "$MODPKG/service.sh" \
        "$MODPKG/post-fs-data.sh" \
        "$MODPKG/uninstall.sh" \
        "$MODPKG/customize.sh" \
        "$MODPKG/bin/webui.sh"; do
        [ -f "$shf" ] || { echo "门禁缺失: $shf 不存在，拒绝打包" >&2; exit 1; }
        "$SH_CHECK" -n "$shf"
    done
    if [ -f "$MODPKG/webroot/app.js" ] && command -v node >/dev/null 2>&1; then
        node -c "$MODPKG/webroot/app.js"
    fi
    VER="$(awk -F= '$1=="version"{print $2; exit}' "$MODPKG/module.prop" 2>/dev/null | tr -d '\r[:space:]')"
    [ -n "$VER" ] || { echo "错误: 无法从 module.prop 解析 version" >&2; exit 1; }
    [ -n "${ZIP_NAME:-}" ] || ZIP_NAME="cvchg-${VER}.zip"
    echo ""
    echo "== 打包模块 $ZIP_NAME =="
    cd "$MODPKG"
    rm -f "$OUT/$ZIP_NAME"
    /usr/bin/zip -r "$OUT/$ZIP_NAME" . -x 'logs' 'logs/*' '*.bak' '*.swp' >/dev/null
    echo "   $OUT/$ZIP_NAME  ($(stat -c%s "$OUT/$ZIP_NAME") B)"
    md5sum "$OUT/$ZIP_NAME"
fi
