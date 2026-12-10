#!/usr/bin/env python3
"""AllQuad: build everything and keep every copy in sync, in one command.

    python tools/release.py                    all release boards (full sync, what to run normally)
    python tools/release.py -e esp32s3_n16r8   only these boards (the others keep their old files: warned)
    python tools/release.py --no-build         reuse the .pio/build outputs, only resync web + pages

Steps (stops at the first failure, so nothing half-updated is published):
  1. tools/embed_web.py        web page -> build/web/*.html, src/web/web_ui_data.h, web_ui_lite.h
  2. pio run -e <env>          firmware of every board
  3. firmware/                 copy of each image under its published name (tools/aqflash.py uses it)
  4. tools/make_pages.py       pages/: page + version.json + firmware/ + manifest.json (GitHub Pages)
  5. checks                    version.json build == page build, every published file fresh
  6. docs/PARAMS.md            when node and build/tests exist (host build)
Then: commit + push -> CI (.github/workflows/ci.yml, job "pages") rebuilds the page + firmware of every
board from the sources and publishes them on GitHub Pages; the installed app updates itself. The
pages/ folder here is the offline copy (pages.yml can still publish it by hand). Version: VERSION in src/app/app.h.
Guide: docs/BUILD.md
"""
import argparse
import hashlib
import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, "tools")
PY = sys.executable


def load_make_pages():
    spec = importlib.util.spec_from_file_location("make_pages", os.path.join(TOOLS, "make_pages.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def find_pio():
    for c in (shutil.which("pio"), shutil.which("platformio"),
              os.path.join(os.path.expanduser("~"), ".platformio", "penv", "Scripts", "pio.exe"),
              os.path.join(os.path.expanduser("~"), ".platformio", "penv", "bin", "pio")):
        if c and os.path.exists(c):
            return c
    return None


def check_esptool(pio, envs):
    """ESP32 boards: PlatformIO packs firmware.bin with esptool from its own Python (penv). If it is missing
    the build fails only at the very end (minutes later): check first and say how to install it."""
    if not any(e.startswith(("esp32", "bridge_")) for e in envs):
        return
    py = os.path.join(os.path.dirname(pio), "python.exe" if os.name == "nt" else "python")
    if not os.path.exists(py):
        return  # pio outside a penv: nothing to check here
    if subprocess.run([py, "-c", "import esptool"], capture_output=True).returncode != 0:
        cmd = ('& "%s" -m pip install esptool    (PowerShell; in cmd.exe without the leading &)' % py if os.name == "nt"
               else '"%s" -m pip install esptool' % py)
        sys.exit("FAILED: esptool missing in PlatformIO's Python (needed to pack the ESP32 firmware.bin).\n"
                 "Install it once, then run again:\n    " + cmd)


def step(n, text):
    print("\n=== %s. %s" % (n, text), flush=True)


def run(args, **kw):
    print("$ " + " ".join(args), flush=True)
    r = subprocess.run(args, cwd=ROOT, **kw)
    if r.returncode != 0:
        sys.exit("FAILED (%d): %s" % (r.returncode, " ".join(args)))
    return r


def image_path(env, kind):
    return os.path.join(ROOT, ".pio", "build", env, "firmware.factory.bin" if kind == "full" else "firmware.bin")


def main():
    mp = load_make_pages()
    release_envs = []
    for b in mp.BOARDS:
        if b[0] not in release_envs:
            release_envs.append(b[0])
    ap = argparse.ArgumentParser(description="build + sync web page, firmware/, pages/ (see docs/BUILD.md)")
    ap.add_argument("-e", "--env", action="append", help="board env to build (repeatable); default: all release boards")
    ap.add_argument("--no-build", action="store_true", help="do not run pio, use the existing .pio/build outputs")
    ap.add_argument("--no-docs", action="store_true", help="skip docs/PARAMS.md")
    a = ap.parse_args()
    envs = a.env or release_envs
    bad = [e for e in envs if e not in release_envs]
    if bad:
        sys.exit("not a release board: %s (release boards: %s)" % (", ".join(bad), ", ".join(release_envs)))

    version = mp.version()
    start = time.time() - 2
    print("AllQuad v%s: %s" % (version, ", ".join(envs)))

    step(1, "web page (tools/embed_web.py)")
    # the real minifier (terser + csso, package.json) makes the page ~25 % smaller after gzip, as CI builds
    # it; without it embed_web falls back to a line-based one (the ESP32 page would differ from CI's)
    warnings = []
    if not os.path.isdir(os.path.join(ROOT, "node_modules", "terser")):
        npm = shutil.which("npm")
        if npm:
            run([npm, "install", "--no-audit", "--no-fund"])
        else:
            warnings.append("node / npm not installed: the web page uses the fallback minifier (install Node.js, run again)")
    run([PY, os.path.join(TOOLS, "embed_web.py")])

    step(2, "firmware (PlatformIO)")
    if a.no_build:
        print("skipped (--no-build)")
    else:
        pio = find_pio()
        if not pio:
            sys.exit("PlatformIO (pio) not found: install it or run with --no-build")
        check_esptool(pio, envs)
        for e in envs:
            run([pio, "run", "-e", e])

    step(3, "firmware/ (copies under the published names)")
    fw = os.path.join(ROOT, "firmware")
    os.makedirs(fw, exist_ok=True)
    stale, missing = [], []
    for env, kind, name, *_ in mp.BOARDS:
        src = image_path(env, kind)
        if not os.path.exists(src):
            missing.append("%s (%s)" % (env, kind))
            continue
        if not a.no_build and os.path.getmtime(src) < start:
            stale.append("%s (%s, built %s)" % (env, kind, time.strftime("%Y-%m-%d %H:%M", time.localtime(os.path.getmtime(src)))))
        shutil.copyfile(src, os.path.join(fw, name))
        print("  %-38s %8d bytes" % (name, os.path.getsize(src)))

    step(4, "pages/ (tools/make_pages.py)")
    run([PY, os.path.join(TOOLS, "make_pages.py")])

    step(5, "checks")
    pages = os.path.join(ROOT, "pages")
    ver = json.load(open(os.path.join(pages, "version.json"), encoding="utf-8"))
    page = open(os.path.join(pages, "index.html"), encoding="utf-8").read()
    meta = re.search(r'<meta name="aq-build" content="([^"]+)">', page)
    src_page = open(os.path.join(ROOT, "build", "web", "AllQuad-Configurator.html"), encoding="utf-8").read()
    expect = hashlib.sha256(src_page.encode("utf-8")).hexdigest()[:12]
    ok = True
    if not meta or meta.group(1) != ver["build"] or ver["build"] != expect:
        print("  FAIL: build ids differ: version.json %s, page %s, build/web %s" % (ver["build"], meta and meta.group(1), expect))
        ok = False
    if ver["version"] != version:
        print("  FAIL: version.json says v%s, src/app/app.h says v%s" % (ver["version"], version))
        ok = False
    if ok:
        print("  version.json = page = build/web: v%s, build %s" % (version, ver["build"]))
    if missing:
        print("  not built (left out of pages/ and firmware/): " + ", ".join(missing))
    for w in warnings:
        print("  WARNING: " + w)
    if stale:
        print("  WARNING, old images published with v%s (not rebuilt this run): %s" % (version, ", ".join(stale)))
        print("           rebuild them: python tools/release.py   (no -e = every board)")

    step(6, "docs/PARAMS.md")
    tests = os.path.join(ROOT, "build", "tests" + (".exe" if os.name == "nt" else ""))
    if a.no_docs:
        print("skipped (--no-docs)")
    elif shutil.which("node") and os.path.exists(tests):
        run(["node", os.path.join(TOOLS, "gen_params_doc.js")])
    else:
        print("skipped: needs node + build/tests (tools/build_host.sh); run when parameters changed")

    print("\nDone: v%s, web build %s." % (version, ver["build"][:7]))
    print("Next: git add -A && git commit && git push   (CI tests, then publishes GitHub Pages; the installed app updates itself)")
    if not ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
