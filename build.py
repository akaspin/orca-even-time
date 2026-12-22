#!/usr/bin/env python3
"""Builds an OrcaSlicer 2.5+ plugin wheel: package `<pkg>` (__init__ = the entry .py with its
PEP 723 header) with the modules it needs in `<pkg>/core/`. Orca reads Name/Version/Summary/
Author/Import-Name/Requires-Dist from METADATA, extracts the wheel to
`<plugin dir>/__whl_extracted__/<package>/` once and imports it from there.

In a plugin repository (the package folder `<pkg>/` next to this file):

  python3 build.py [--out DIR] [--install]
    --out      where the wheel goes (default: dist/)
    --install  put it into OrcaSlicer's plugin folder and enable it (restart OrcaSlicer)
"""
import argparse, base64, hashlib, json, os, re, shutil, sys, zipfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def _orca_dir():
    if sys.platform == "darwin":
        return Path.home() / "Library/Application Support/OrcaSlicer"
    if os.name == "nt":
        return Path(os.environ.get("APPDATA", Path.home() / "AppData/Roaming")) / "OrcaSlicer"
    return Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "OrcaSlicer"


ORCA_PLUGINS = _orca_dir() / "orca_plugins"


def header(src):
    """PEP 723 block of the entry: [tool.orcaslicer.plugin] fields, requires-python, dependencies."""
    block = "\n".join(l[2:] if l.startswith("# ") else l[1:] for l in src.split("# ///", 2)[1].splitlines()
                      if l.startswith("#"))
    f = dict(re.findall(r'^(\w[\w-]*)\s*=\s*"([^"]*)"', block, re.M))
    m = re.search(r"dependencies\s*=\s*\[(.*?)\]", block, re.S)
    f["deps"] = re.findall(r'"([^"]+)"', m.group(1)) if m else []
    return f


def wheel(entry, pkg, modules, dst):
    src = Path(entry).read_text()
    h = header(src)
    ver = h["version"]
    files = {f"{pkg}/__init__.py": src.encode()}
    files.update({f"{pkg}/core/{Path(m).name}": (REPO / m).read_bytes() for m in modules})  # absolute m wins
    di = f"{pkg}-{ver}.dist-info"
    meta = ["Metadata-Version: 2.1", f"Name: {pkg}", f"Version: {ver}", f"Summary: {h['description']}",
            f"Author: {h['author']}", f"Import-Name: {pkg}", f"Requires-Python: {h['requires-python']}"]
    meta += [f"Requires-Dist: {d}" for d in h["deps"]]
    files[f"{di}/METADATA"] = ("\n".join(meta) + "\n").encode()
    files[f"{di}/WHEEL"] = b"Wheel-Version: 1.0\nGenerator: orca-plugin-build\nRoot-Is-Purelib: true\nTag: py3-none-any\n"
    files[f"{di}/top_level.txt"] = f"{pkg}\n".encode()
    rec = []
    for n, b in files.items():
        d = base64.urlsafe_b64encode(hashlib.sha256(b).digest()).rstrip(b"=").decode()
        rec.append(f"{n},sha256={d},{len(b)}")
    rec.append(f"{di}/RECORD,,")
    files[f"{di}/RECORD"] = ("\n".join(rec) + "\n").encode()
    dst = Path(dst)
    dst.mkdir(parents=True, exist_ok=True)
    p = dst / f"{pkg}-{ver}-py3-none-any.whl"
    with zipfile.ZipFile(p, "w", zipfile.ZIP_DEFLATED) as z:
        for n, b in files.items():
            z.writestr(n, b)
    return p


def install_name(pkg):
    # Orca keys a local plugin by its file stem and writes that key into every preset that picks the
    # plugin (`plugins = ["<key>;;<capability>"]`); with the version in the file name a new version
    # would turn every saved project into "Local plugins required by the current preset are missing"
    # and block its slice. Installed under one stable name instead.
    return f"{pkg}.whl"


def install(whl, pkg, root=ORCA_PLUGINS):
    """Put the wheel into Orca's plugin folder under the stable name, drop the stale extracted
    copy, keep .install_state.json (Orca must be restarted)."""
    t = Path(root) / pkg
    t.mkdir(parents=True, exist_ok=True)
    for f in t.iterdir():                     # old wheel, old .py, extracted copy; not the state file
        if f.name == ".install_state.json":
            continue
        shutil.rmtree(f) if f.is_dir() else f.unlink()
    shutil.copy2(whl, t / install_name(pkg))
    state = t / ".install_state.json"
    if not state.exists():                    # without it a new local plugin is discovered disabled
        state.write_text(json.dumps({
            "installed_from": "local", "installed_version": Path(whl).name.split("-")[1], "plugin_name": pkg,
            "enabled": True,
            "permissions": {"fs_read": [], "fs_readwrite": [], "network_http": [], "network_socket": [],
                            "process": [], "threading": False, "events": [], "full_access": False},
            "capabilities": []}, indent=2))
    return t / install_name(pkg)


def main():
    here = Path(__file__).resolve().parent
    pkgs = [d for d in here.iterdir() if (d / "__init__.py").is_file() and "# /// script" in (d / "__init__.py").read_text()]
    if len(pkgs) != 1:
        sys.exit(f"expected one plugin package next to {Path(__file__).name}, found {[d.name for d in pkgs]}")
    pkg = pkgs[0]
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=here / "dist")
    ap.add_argument("--install", action="store_true")
    a = ap.parse_args()
    w = wheel(pkg / "__init__.py", pkg.name, sorted((pkg / "core").glob("*.py")), a.out)
    print(f"built {w}")
    if a.install:
        print(f"installed {install(w, pkg.name)} (restart OrcaSlicer to load)")


if __name__ == "__main__":
    main()
