#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Generate Kbuild Module.symvers from Android GKI abi.stg (6.1 / 6.6 / 6.12 / 6.18).

Supports:
  - Direct path to abi.stg / abi_gki_aarch64.stg
  - Kernel source tree directory (auto-detects gki/aarch64/abi.stg or android/abi_gki_aarch64.stg)
  - Optional --override <symvers_file> (e.g. 11-symbol CRC list extracted by `cvchg recon`)

Usage:
  python3 tools/gen_symvers.py <kernel_tree_or_abi.stg> <out/Module.symvers> [--override <extra.symvers>]
"""

import argparse
import re
import sys
from pathlib import Path

REQUIRED_SYMS = (
    "module_layout",
    "_printk",
    "memset",
    "memcpy",
    "register_kprobe",
    "unregister_kprobe",
    "__stack_chk_fail",
    "alt_cb_patch_nops",
    "kstrtoint",
    "param_ops_bool",
    "param_ops_int",
)


def locate_stg(src: Path) -> Path:
    if src.is_file():
        return src
    if src.is_dir():
        for rel in ("gki/aarch64/abi.stg", "android/abi_gki_aarch64.stg"):
            cand = src / rel
            if cand.is_file():
                return cand
    raise FileNotFoundError(
        f"cannot locate GKI abi.stg under {src} (checked gki/aarch64/abi.stg & android/abi_gki_aarch64.stg)"
    )


def parse_abi_stg(stg_text: str) -> dict[str, int]:
    """Extract {symbol_name: crc} for all defined elf_symbol blocks in abi.stg."""
    by_name: dict[str, int] = {}
    in_sym = False
    name = None
    is_defined = False
    crc = None

    name_re = re.compile(r'^\s*name:\s*"([^"]+)"\s*$')
    crc_re = re.compile(r'^\s*crc:\s*(0x[0-9a-fA-F]+|\d+)\s*$')

    for line in stg_text.splitlines():
        s = line.strip()
        if s == "elf_symbol {":
            in_sym = True
            name = None
            is_defined = False
            crc = None
            continue
        if not in_sym:
            continue
        if s == "}":
            if is_defined and name is not None and crc is not None and crc != 0:
                by_name[name] = crc
            in_sym = False
            continue
        if s == "is_defined: true":
            is_defined = True
            continue
        if name is None:
            m = name_re.match(line)
            if m:
                name = m.group(1)
                continue
        m = crc_re.match(line)
        if m:
            crc = int(m.group(1), 0)

    return by_name


def parse_override_symvers(path: Path) -> dict[str, int]:
    overrides: dict[str, int] = {}
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) >= 2:
            crc = int(parts[0], 0)
            sym = parts[1].strip()
            if crc != 0 and sym:
                overrides[sym] = crc
    return overrides


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description="Generate Module.symvers from GKI abi.stg")
    ap.add_argument("source", help="Path to kernel tree directory or abi.stg file")
    ap.add_argument("output", help="Output Module.symvers path")
    ap.add_argument(
        "--override",
        default="",
        help="Optional symvers override file (e.g. 11 CRCs collected via `cvchg recon`)",
    )
    args = ap.parse_args(argv)

    stg_path = locate_stg(Path(args.source))
    by_name = parse_abi_stg(stg_path.read_text(encoding="utf-8"))
    if len(by_name) < 1000:
        sys.stderr.write(
            f"error: parsed too few symbols ({len(by_name)}) from {stg_path}\n"
        )
        return 1

    if args.override:
        ov_path = Path(args.override)
        ov = parse_override_symvers(ov_path)
        by_name.update(ov)
        print(f"applied {len(ov)} override symbols from {ov_path}")

    missing = [s for s in REQUIRED_SYMS if s not in by_name or by_name[s] == 0]
    if missing:
        sys.stderr.write(
            f"error: missing required GKI symbols in {stg_path}: {missing}\n"
        )
        return 1

    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        f"{crc:#010x}\t{name}\tvmlinux\tEXPORT_SYMBOL\t\n"
        for name, crc in sorted(by_name.items())
    ]
    out_path.write_text("".join(lines), encoding="utf-8", newline="\n")
    print(f"generated {out_path} ({len(by_name)} GKI symbols from {stg_path})")
    for s in REQUIRED_SYMS:
        print(f"  {by_name[s]:#010x}  {s}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
