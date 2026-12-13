#!/usr/bin/env python3
"""Lay out a K10 release for the web flasher.

    tools/release_manifest.py --version 0.1.6 --fw build/K10/f4hwn.k10.bin \
        --apps build/Apps-K10 --out site

writes
    site/manifest.json
    site/v<version>/k10pro.v<version>.bin
    site/v<version>/apps/<Name>.app

The web flasher (https://f0c.github.io/uv-k10-pro-flasher/) reads manifest.json
from this repository's GitHub Pages (same host, so no CORS) and installs the
firmware through the bootloader and the apps through the overlay-app commands.
Paths in the manifest are relative to manifest.json.

Every app is built here with APP_TARGET=k10; "origin" tells the K10 ones
(written or changed for the UV-K10 Pro) from the ones whose source is upstream.
"""
import argparse, datetime, hashlib, json, os, shutil, struct, sys

# Apps written or changed for the UV-K10 Pro in this repository. All others are
# upstream sources (armel/uv-k1-k5v3-firmware-custom) built for the K10 here.
K10_APPS = {"APRSTX.app", "SWRadio.app", "APRSLog.app"}
# One English and one Chinese line per app; every released app needs one.
DESC_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "App", "apps", "descriptions.json")
# Ticked by default in the flasher.
RECOMMENDED = {"APRSTX.app", "SWRadio.app", "BroadcastFM.app", "APRSLog.app"}


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def app_header(data: bytes, path: str):
    if len(data) < 64 or data[:4] != b"FAP1":
        sys.exit(f"{path}: not a FAP1 app")
    code_size = struct.unpack_from("<I", data, 8)[0]
    asset_size = struct.unpack_from("<H", data, 60)[0]
    if 64 + code_size + asset_size != len(data):
        sys.exit(f"{path}: length does not match the header")
    cstr = lambda o: data[o:o + 16].split(b"\0", 1)[0].decode("ascii", "replace")
    return cstr(20), cstr(36)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--version", required=True, help="K10_BLE_VERSION, e.g. 0.1.6")
    ap.add_argument("--fw", required=True)
    ap.add_argument("--apps", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--repo", default="f0c/uv-k10-pro-firmware-custom")
    a = ap.parse_args()

    tag = "v" + a.version
    rel = os.path.join(a.out, tag)
    os.makedirs(os.path.join(rel, "apps"), exist_ok=True)

    fw = open(a.fw, "rb").read()
    fw_name = f"k10pro.{tag}.bin"
    open(os.path.join(rel, fw_name), "wb").write(fw)

    desc = json.load(open(DESC_FILE))
    apps = []
    for fn in sorted(os.listdir(a.apps), key=str.lower):
        if not fn.endswith(".app"):
            continue
        data = open(os.path.join(a.apps, fn), "rb").read()
        name, ver = app_header(data, fn)
        shutil.copyfile(os.path.join(a.apps, fn), os.path.join(rel, "apps", fn))
        if fn not in desc:
            sys.exit(f"{fn}: no description in App/apps/descriptions.json")
        apps.append({
            "file": f"{tag}/apps/{fn}", "name": name, "version": ver, "size": len(data),
            "sha256": sha256(data), "origin": "k10" if fn in K10_APPS else "upstream",
            "recommended": fn in RECOMMENDED, "desc": desc[fn],
        })
    missing = set(K10_APPS) - {os.path.basename(x["file"]) for x in apps}
    if missing:
        sys.exit(f"K10 apps missing from {a.apps}: {sorted(missing)}")

    manifest = {
        "schema": 1,
        "repo": a.repo,
        "tag": tag,
        "version": a.version,
        "date": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "firmware": {"file": f"{tag}/{fw_name}", "size": len(fw), "sha256": sha256(fw)},
        "apps": apps,
    }
    with open(os.path.join(a.out, "index.html"), "w") as f:
        f.write('<!DOCTYPE html><meta charset="utf-8"><title>UV-K10 Pro firmware</title>'
                '<meta http-equiv="refresh" content="0; url=https://f0c.github.io/uv-k10-pro-flasher/">'
                f'<p>K10 Pro BLE {tag}: <a href="https://f0c.github.io/uv-k10-pro-flasher/">web flasher</a>, '
                f'<a href="manifest.json">manifest.json</a></p>\n')
    with open(os.path.join(a.out, "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1, ensure_ascii=False)
        f.write("\n")
    print(f"{tag}: firmware {len(fw)} B, {len(apps)} apps "
          f"({sum(x['origin'] == 'k10' for x in apps)} K10) -> {a.out}")


if __name__ == "__main__":
    main()
