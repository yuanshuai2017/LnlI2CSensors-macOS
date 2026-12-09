#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Build LnlI2CSensors.kext against MacKernelSDK (plain IOKit kext, no Lilu)."""
import argparse, os, plistlib, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
VER = "0.1.0"
IDENT = "io.github.megabook.LnlI2CSensors"

def run(cmd):
    subprocess.run([str(x) for x in cmd], check=True, cwd=HERE)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sdk", type=Path,
                   default=Path(os.environ.get("MACKERNELSDK", str(HERE.parent / "MacKernelSDK"))))
    p.add_argument("--out", type=Path, default=HERE / "out")
    a = p.parse_args()
    sdk = a.sdk.resolve()
    out = a.out.resolve()
    if not (sdk / "Headers").is_dir() or not (sdk / "Library/x86_64/libkmod.a").is_file():
        sys.exit(f"MacKernelSDK not found at {sdk}")

    objdir = out / "obj"
    objdir.mkdir(parents=True, exist_ok=True)

    base = [
        "xcrun", "clang++", "-arch", "x86_64", "-std=c++17", "-O2", "-g",
        "-fapple-kext", "-fno-exceptions", "-fno-rtti",
        "-fno-stack-protector", "-fno-builtin", "-fno-asynchronous-unwind-tables",
        "-mno-red-zone", "-nostdinc", "-DKERNEL", "-DKERNEL_PRIVATE",
        "-D__APPLE__", "-D__MACH__", "-I" + str(sdk / "Headers"),
        "-mmacosx-version-min=10.6", "-DAPPLE_KEXT_ASSERTIONS=1",
        "-DDRIVER_PRIVATE", "-DAPPLE", "-DNeXT", "-fno-common",
        "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-deprecated-declarations",
        "-Wframe-larger-than=2048", "-fdebug-compilation-dir=.",
    ]
    cflags = ["xcrun", "clang", "-std=c11"] + [
        x for x in base[2:] if x not in ("-std=c++17", "-fapple-kext", "-fno-rtti", "-fno-exceptions")
    ]

    bundle = out / "LnlI2CSensors.kext/Contents"
    (bundle / "MacOS").mkdir(parents=True, exist_ok=True)

    info_c = objdir / "LnlI2CSensors_kmod_info.c"
    info_c.write_text(
        "#include <mach/kmod.h>\n"
        "extern kern_return_t _start(kmod_info_t *, void *);\n"
        "extern kern_return_t _stop(kmod_info_t *, void *);\n"
        "extern kern_return_t LnlI2CSensors_start(kmod_info_t *, void *);\n"
        "extern kern_return_t LnlI2CSensors_stop(kmod_info_t *, void *);\n"
        f'__attribute__((visibility("default"))) KMOD_EXPLICIT_DECL({IDENT}, "{VER}", _start, _stop)\n'
        "__private_extern__ kmod_start_func_t *_realmain = LnlI2CSensors_start;\n"
        "__private_extern__ kmod_stop_func_t *_antimain = LnlI2CSensors_stop;\n"
        "__private_extern__ int _kext_apple_cc = __APPLE_CC__;\n"
    )

    objs = [objdir / "LnlI2CSensors.o", objdir / "LnlI2CSensors_kmod_info.o"]
    run(base + ["-c", HERE / "LnlI2CSensors.cpp", "-o", objs[0]])
    run(cflags + ["-c", info_c, "-o", objs[1]])

    exe = bundle / "MacOS/LnlI2CSensors"
    run([
        "xcrun", "ld", "-arch", "x86_64", "-kext", "-undefined", "dynamic_lookup",
        "-no_fixup_chains", "-macos_version_min", "10.6", "-o", exe,
        *objs, sdk / "Library/x86_64/libkmod.a",
    ])
    run(["xcrun", "strip", "-S", exe])

    libs = {
        "as.vit9696.VirtualSMC": "1.0.0",
        "com.apple.kpi.bsd": "10.0.0",
        "com.apple.kpi.iokit": "10.0.0",
        "com.apple.kpi.libkern": "10.0.0",
        "com.apple.kpi.mach": "10.0.0",
        "com.apple.iokit.IOPCIFamily": "1.1",
        "com.apple.iokit.IOACPIFamily": "1.0.0d1",
    }
    info = dict(
        CFBundleDevelopmentRegion="en",
        CFBundleIdentifier=IDENT,
        CFBundleExecutable="LnlI2CSensors",
        CFBundleName="LnlI2CSensors",
        CFBundlePackageType="KEXT",
        CFBundleVersion=VER,
        CFBundleShortVersionString=VER,
        OSBundleCompatibleVersion="0.1.0",
        OSBundleLibraries=libs,
        IOKitPersonalities=dict(
            LnlI2CSensors=dict(
                CFBundleIdentifier=IDENT,
                IOClass="LnlI2CSensors",
                IOProviderClass="IOPCIDevice",
                IOPCIMatch="0xa87a8086",
                IOProbeScore=1000,
            )
        ),
    )
    (bundle / "Info.plist").write_bytes(plistlib.dumps(info))

    syms = subprocess.check_output(["xcrun", "nm", "-u", str(exe)], text=True)
    bad = [x for x in ("chkstk_darwin", "___memcpy_chk", "___snprintf_chk", "strnlen") if x in syms]
    if bad:
        sys.exit(f"Forbidden/non-KPI symbols imported: {bad}")
    print(f"Built {out / 'LnlI2CSensors.kext'}")

if __name__ == "__main__":
    main()
