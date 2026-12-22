#!/usr/bin/env python3
"""
ICM67 Offline MicroSD Card Builder (tools/build_sdcard.py)
Copyright (c) 2026 John Benjamin Sanderson / Sanderson Tech LLC.
Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE.md).

Prepares the clean FAT32 SD_CARD_READY directory layout for ICM67 v2.0 and
optionally imports user-owned assets from local licensed installations of:
  - Tech2Win (PCMCIA 32 MB card image -> /tech2/tech2.bin)
  - GlobalTIS / TIS2000 SPS cache (.gbf / manifest packages -> /FLASHER/)
  - Saab WIS / OpenWIS documentation tree (-> /WIS/)

Contains ZERO proprietary GM/Saab binaries and ZERO $27 cipher constants.
"""
import argparse
import gzip
import json
import os
import shutil
import sys
from pathlib import Path

REQUIRED_DIRS = [
    "saab_diag/modules",
    "LOGS",
    "TCM_TUNES/BACKUPS",
    "CIM_EEPROM",
    "FLASHER",
    "SECURITY/BACKUPS",
    "WIS",
    "tech2",
    "LED_ENABLE",
]

TECH2_32MB = 33_554_432


def ensure_layout(out_root: Path, repo_root: Path) -> int:
    for rel in REQUIRED_DIRS:
        (out_root / rel).mkdir(parents=True, exist_ok=True)

    # Copy clean open* GMLAN JSON diagnostic module schemas
    src_shards = repo_root / "saab_diag" / "modules"
    if not src_shards.is_dir():
        src_shards = repo_root / "sd_card_template" / "saab_diag" / "modules"

    copied = 0
    if src_shards.is_dir():
        dst_shards = out_root / "saab_diag" / "modules"
        for p in sorted(src_shards.glob("gmlan_*.json")):
            shutil.copy2(p, dst_shards / p.name)
            copied += 1

    # Copy optional user_config.json / vehicle_cfg.ini templates if absent
    tpl_root = repo_root / "sd_card_template"
    for cfg_name in ("user_config.json", "vehicle_cfg.ini"):
        src_cfg = tpl_root / cfg_name
        dst_cfg = out_root / cfg_name
        if src_cfg.is_file() and not dst_cfg.exists():
            shutil.copy2(src_cfg, dst_cfg)

    return copied


def import_tech2win(pcmcia_src: Path, out_root: Path) -> int:
    candidates = []
    if pcmcia_src.is_file():
        candidates.append(pcmcia_src)
    elif pcmcia_src.is_dir():
        for p in sorted(pcmcia_src.rglob("*.bin")):
            if p.stat().st_size == TECH2_32MB:
                candidates.append(p)

    if not candidates:
        print(f"[WARN] No 32 MB PCMCIA .bin found under: {pcmcia_src}")
        return 0

    chosen = candidates[0]
    dst = out_root / "tech2" / "tech2.bin"
    shutil.copy2(chosen, dst)
    print(f"[OK] Imported Tech2Win 32 MB PCMCIA image: {chosen.name} -> {dst}")
    return 1


def import_globaltis_sps(sps_dir: Path, out_root: Path) -> int:
    if not sps_dir.is_dir():
        print(f"[WARN] GlobalTIS SPS directory not found: {sps_dir}")
        return 0

    flasher_out = out_root / "FLASHER"
    imported = 0
    # 1. Import already-structured manifest.json SPS folders
    for mf in sorted(sps_dir.rglob("manifest.json")):
        pkg_dir = mf.parent
        dst_pkg = flasher_out / pkg_dir.name
        dst_pkg.mkdir(parents=True, exist_ok=True)
        for item in pkg_dir.iterdir():
            if item.is_file():
                shutil.copy2(item, dst_pkg / item.name)
        imported += 1

    # 2. Import standalone .gbf calibration files into /FLASHER/GBF_IMPORT/
    raw_gbfs = [p for p in sorted(sps_dir.rglob("*.gbf")) if not (p.parent / "manifest.json").exists()]
    if raw_gbfs:
        gbf_dir = flasher_out / "GBF_IMPORT"
        gbf_dir.mkdir(parents=True, exist_ok=True)
        for g in raw_gbfs:
            shutil.copy2(g, gbf_dir / g.name)
            imported += 1

    print(f"[OK] Imported {imported} SPS package/calibration item(s) into {flasher_out}")
    return imported


def import_wis(wis_dir: Path, out_root: Path, compress_html: bool = True) -> int:
    if not wis_dir.is_dir():
        print(f"[WARN] Saab WIS / OpenWIS directory not found: {wis_dir}")
        return 0

    wis_out = out_root / "WIS"
    count = 0
    for src in sorted(wis_dir.rglob("*")):
        if not src.is_file():
            continue
        rel = src.relative_to(wis_dir)
        suffix = src.suffix.lower()
        if suffix in (".html", ".htm", ".xml", ".svg") and compress_html:
            dst = wis_out / (str(rel) + ".gz")
            dst.parent.mkdir(parents=True, exist_ok=True)
            with open(src, "rb") as fin, gzip.open(dst, "wb", compresslevel=6) as fout:
                shutil.copyfileobj(fin, fout)
            count += 1
        elif suffix in (".png", ".jpg", ".jpeg", ".gif", ".json", ".idx", ".bin", ".dat", ".gz"):
            dst = wis_out / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            count += 1

    print(f"[OK] Imported {count} WIS workshop asset(s) into {wis_out}")
    return count


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Prepare an ICM67 FAT32 MicroSD card tree from local licensed Tech2Win/GlobalTIS/WIS installs."
    )
    parser.add_argument(
        "--out",
        default="SD_CARD_READY",
        help="Target directory or mounted FAT32 MicroSD path (default: ./SD_CARD_READY)",
    )
    parser.add_argument("--tech2win", help="Path to licensed Tech2Win pcmcia folder or 32 MB .bin image")
    parser.add_argument("--globaltis", help="Path to local GlobalTIS / SPS calibration directory")
    parser.add_argument("--wis", help="Path to local Saab WIS / OpenWIS asset directory")
    parser.add_argument("--no-compress-wis", action="store_true", help="Copy WIS HTML/SVG uncompressed")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    out_root = Path(args.out).resolve()
    out_root.mkdir(parents=True, exist_ok=True)

    shards = ensure_layout(out_root, repo_root)
    print(f"[OK] Created SD_CARD_READY structure at {out_root} ({shards} GMLAN JSON module schemas copied)")

    if args.tech2win:
        import_tech2win(Path(args.tech2win), out_root)
    if args.globaltis:
        import_globaltis_sps(Path(args.globaltis), out_root)
    if args.wis:
        import_wis(Path(args.wis), out_root, compress_html=not args.no_compress_wis)

    print("\nDone. Copy the contents of", out_root, "to the root of a FAT32-formatted MicroSD card.")
    print("Note: Place your locally generated /SECURITY/sec_vault.bin on the card for $27 SecurityAccess.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
