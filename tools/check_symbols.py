"""Compares the functions declared by a project's PROS headers with the ones fire_sim defines.

Usage: check_symbols.py ZIG INCLUDE_DIR BUILD_DIR

BUILD_DIR is the .fire_sim/native folder of any built project. Clang lists the declarations, so the names are exactly
what a team's code will ask the linker for. LVGL is not part of the kernel headers and isn't checked.
"""

import json
import pathlib
import platform
import re
import shutil
import subprocess
import sys
import tempfile

SOURCE = '#include "api.h"\n#include "pros/apix.h"\n'
FUNCTIONS = {"FunctionDecl", "CXXMethodDecl", "CXXConstructorDecl", "CXXDestructorDecl"}


def declared(zig, include):
    command = [zig, "c++", "-std=gnu++26", "-I", str(include), "-x", "c++", "-", "-fsyntax-only", "-Xclang",
               "-ast-dump=json"]

    # Zig leaves an empty a.out in the current folder
    with tempfile.TemporaryDirectory() as folder:
        result = subprocess.run(command, input=SOURCE, capture_output=True, text=True, encoding="utf-8", cwd=folder)

    # Dumping the tree writes no object file, which Zig then reports as its own error. Only real ones count
    errors = [line for line in result.stderr.splitlines() if "error:" in line and "failed to rename" not in line]
    if errors or not result.stdout:
        raise SystemExit(result.stderr)

    names = {}
    current_file = ""

    def visit(node, inside_template):
        nonlocal current_file
        location = node.get("loc", {})
        for place in (location, location.get("expansionLoc", {}), location.get("spellingLoc", {})):
            current_file = place.get("file", current_file)

        kind = node.get("kind", "")
        children = node.get("inner", [])
        defined = any(child.get("kind") == "CompoundStmt" for child in children)
        skipped = any(node.get(key) for key in ("isImplicit", "pure", "explicitlyDeleted", "explicitlyDefaulted"))

        # Compared by folder name, because Windows mixes slash directions
        ours = pathlib.Path(include).resolve() in pathlib.Path(current_file).resolve().parents
        if kind in FUNCTIONS and ours and not inside_template and not defined and not skipped:
            names[node["mangledName"]] = node["name"]

        for child in children:
            visit(child, inside_template or "Template" in kind)

    visit(json.loads(result.stdout), False)

    return names


def missing(zig, names, objects):
    """Links a program that refers to every name, and returns the ones the linker can't find."""
    build = pathlib.Path(objects).resolve()
    files = sorted(path.as_posix() for path in (build / "runtime").rglob("*.o"))
    files.append((build / "libcallbacks.a").as_posix())

    with tempfile.TemporaryDirectory() as folder:
        source = pathlib.Path(folder) / "references.c"
        lines = [f'extern char f{i} __asm__("{name}");' for i, name in enumerate(names)]
        lines.append("const void *volatile references[] = {" + ", ".join(f"&f{i}" for i in range(len(names))) + "};")
        source.write_text("\n".join(lines) + "\n")

        response = pathlib.Path(folder) / "arguments"
        response.write_text("\n".join(f'"{file}"' for file in [source.as_posix(), *files]))
        output = pathlib.Path(folder) / "references.exe"
        libraries = ["-lshell32"] if platform.system() == "Windows" else []
        result = subprocess.run([zig, "c++", f"@{response}", "-o", str(output), *libraries], capture_output=True,
                                text=True)

    if result.returncode == 0:
        return []

    words = set(re.findall(r"[A-Za-z0-9_$.]+", result.stderr))
    found = [name for name in names if name in words or name.removeprefix("_") in words]
    if not found:
        raise SystemExit(result.stderr)

    return found


def main():
    zig, include, objects = sys.argv[1:]
    zig = str(pathlib.Path(shutil.which(zig) or zig).absolute())
    names = declared(zig, pathlib.Path(include).resolve())
    absent = missing(zig, list(names), objects)

    print(f"{len(names)} functions declared, {len(absent)} missing")
    for name in absent:
        print(f"  {names[name]}  {name}")

    raise SystemExit(1 if absent else 0)


if __name__ == "__main__":
    main()
