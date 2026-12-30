"""Audit archives, not firmware or real-time performance. Uses GNU binutils."""
import argparse
from pathlib import Path
import re
import subprocess

LIBRARIES = ("math", "bus", "protocol", "music", "core", "control",
             "observer", "service", "ident", "port", "params")
REQUIRED = ("Tag_CPU_arch: v7E-M", "Tag_THUMB_ISA_use: Thumb-2",
            "Tag_FP_arch: VFPv4-D16", "Tag_ABI_VFP_args: VFP registers")
FORBIDDEN = re.compile(
    r"^(?:__atomic_.*|__sync_.*|pthread_.*|"
    r"_?(?:malloc|calloc|realloc|free|aligned_alloc|printf|fprintf|sprintf|"
    r"snprintf|vprintf|vfprintf|vsprintf|vsnprintf)(?:_r)?|"
    r"xTask.*|vTask.*|xSemaphore.*|vPort.*|pvPort.*)$"
)

def audit_attributes(output):
    members = [x for x in re.split(r"(?m)^File: ", output)[1:] if x.strip()]
    if not members:
        raise ValueError("no object members with ARM attributes")
    for member in members:
        # readelf prints leading spaces before attribute names.
        stripped = {line.strip() for line in member.splitlines()[1:]}
        missing = [tag for tag in REQUIRED if tag not in stripped]
        if missing:
            raise ValueError(f"{member.splitlines()[0]}: missing {missing}")
    return len(members)

def blocked_symbols(output):
    names = re.findall(r"(?m)^\s*U\s+(\S+)\s*$", output)
    return sorted({name for name in names if FORBIDDEN.fullmatch(name)})

def run(*args):
    return subprocess.check_output(args, text=True, stderr=subprocess.STDOUT)

def audit(build, prefix):
    archives = sorted(build.glob("libfoc_*.a"))
    expected = {"libfoc_" + name + ".a" for name in LIBRARIES}
    found = {path.name for path in archives}
    if expected - found:
        raise ValueError(f"missing archives: {sorted(expected - found)}")
    total = 0
    for archive in archives:
        count = audit_attributes(run(prefix + "readelf", "-A", str(archive)))
        count_ar = len(run(prefix + "ar", "t", str(archive)).splitlines())
        if count != count_ar:
            raise ValueError(f"{archive.name}: readelf reported {count}/{count_ar} members")
        blocked = blocked_symbols(run(prefix + "nm", "-u", str(archive)))
        if blocked:
            raise ValueError(f"{archive.name}: forbidden undefined symbols: {blocked}")
        total += count
        print(f"{archive.name}: {count} ARMv7E-M hard-float member(s); symbol gate PASS")
    print(f"PASS: {len(archives)} archives, {total} members; static evidence only")

if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("build", type=Path)
    p.add_argument("--prefix", default="arm-none-eabi-")
    args = p.parse_args()
    try:
        audit(args.build, args.prefix)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        p.exit(1, f"ARM gate failed: {exc}\n")
