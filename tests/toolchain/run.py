"""Builds the toolchain check with Zig and runs it. Usage: run.py ZIG OUT [--target TRIPLE] [--build-only]"""

import argparse
import pathlib
import subprocess

HERE = pathlib.Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("zig")
    parser.add_argument("out", type=pathlib.Path)
    parser.add_argument("--target")
    parser.add_argument("--build-only", action="store_true")
    args = parser.parse_args()

    out = args.out.resolve()
    (out / "sdcard").mkdir(parents=True, exist_ok=True)

    target = ["-target", args.target] if args.target else []
    common = [*target, "-funsigned-char", "-fno-sanitize=undefined", "-g", "-O1", "-Wall", "-Wextra"]

    def zig(*command):
        subprocess.run([args.zig, *map(str, command)], check=True)

    objects = []
    for name in ("default_autonomous.c", "default_opcontrol.c", "default_calls.c", "runtime.cpp", "user.cpp"):
        cpp = name.endswith(".cpp")
        objects.append(out / f"{name}.o")
        zig("c++" if cpp else "cc", *common, "-std=gnu++26" if cpp else "-std=gnu23", "-c", HERE / name, "-o",
            objects[-1])

    library = out / "libdefaults.a"
    library.unlink(missing_ok=True)
    zig("ar", "rcs", library, *objects[:3])

    program = out / "toolchain_check.exe"
    zig("c++", *target, *objects[3:], library, "-o", program)

    if not args.build_only:
        raise SystemExit(subprocess.run([program], cwd=out).returncode)


if __name__ == "__main__":
    main()
