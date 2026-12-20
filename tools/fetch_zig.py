"""Downloads the pinned Zig for this machine, checks its SHA-256 and unpacks it. Usage: fetch_zig.py OUT

Prints the path of the zig program. Checksums are from https://ziglang.org/download/index.json
"""

import hashlib
import pathlib
import platform
import shutil
import sys
import urllib.request

VERSION = "0.17.1"
ARCHIVES = {
    ("Darwin", "arm64"): ("aarch64-macos", "tar.xz", "75f1bc7a1e9852f17ec9a0c1895f767c4ec56d46bc8a834920eece1d0359dd8d"),
    ("Linux", "x86_64"): ("x86_64-linux", "tar.xz", "3581863e3cbcfd0fce0efc682ce7e9e93da96668a977791d356a26d2a7e9b17a"),
    ("Windows", "AMD64"): ("x86_64-windows", "zip", "b03f477a1943673e02aca0f570e8030dffd536ce1f45cbc4d3326ec31159562e"),
}


def main():
    out = pathlib.Path(sys.argv[1]).resolve()
    target, extension, expected = ARCHIVES[platform.system(), platform.machine()]
    name = f"zig-{target}-{VERSION}"
    archive = out / f"{name}.{extension}"
    out.mkdir(parents=True, exist_ok=True)

    with urllib.request.urlopen(f"https://ziglang.org/download/{VERSION}/{archive.name}") as response:
        archive.write_bytes(response.read())

    actual = hashlib.sha256(archive.read_bytes()).hexdigest()
    if actual != expected:
        raise SystemExit(f"{archive.name}: checksum is {actual}, expected {expected}")

    shutil.unpack_archive(archive, out)
    print(out / name / ("zig.exe" if target.endswith("windows") else "zig"))


if __name__ == "__main__":
    main()
