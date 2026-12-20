"""Downloads one pinned dependency, checks its SHA-256 and unpacks it. Usage: fetch.py NAME OUT

NAME is zig, pros, doctest or one of SOURCES. Prints where the result is: the folder of the zig program, the PROS
template, the folder to include doctest from, or the source.
The PROS template contains VEX's proprietary library, so it is never committed.
"""

import functools
import hashlib
import pathlib
import platform
import shutil
import sys
import urllib.request

# From https://ziglang.org/download/index.json
ZIG_VERSION = "0.17.1"
ZIG = {
    ("Darwin", "arm64"): ("aarch64-macos", "tar.xz", "75f1bc7a1e9852f17ec9a0c1895f767c4ec56d46bc8a834920eece1d0359dd8d"),
    ("Linux", "x86_64"): ("x86_64-linux", "tar.xz", "3581863e3cbcfd0fce0efc682ce7e9e93da96668a977791d356a26d2a7e9b17a"),
    ("Windows", "AMD64"): ("x86_64-windows", "zip", "b03f477a1943673e02aca0f570e8030dffd536ce1f45cbc4d3326ec31159562e"),
}

PROS_URL = "https://github.com/purduesigbots/pros/releases/download/4.2.3/kernel%404.2.3.zip"
PROS_SHA256 = "96e3615674598a2a7de2034b43cc0ecb12c6d0f5a005e2974993c271122470fa"

DOCTEST_URL = "https://raw.githubusercontent.com/doctest/doctest/v2.5.3/doctest/doctest.h"
DOCTEST_SHA256 = "cfd518a3ef90f67e1f3ba514df23fb3627437de1a2feeba78cf5062a40021421"

# Source archives from GitHub: repository, tag or commit, folder inside, SHA-256
SOURCES = {
    "googletest": ("google/googletest", "v1.18.0", "googletest-1.18.0",
                   "6e3191c1455468b3fc35a417fb565c1c5071aee1b7e7f85e30cf48a98d37d8b5"),
    "tomlplusplus": ("marzer/tomlplusplus", "v3.4.0", "tomlplusplus-3.4.0",
                     "8517f65938a4faae9ccf8ebb36631a38c1cadfb5efa85d9a72e15b9e97d25155"),
    "glfw": ("glfw/glfw", "3.4", "glfw-3.4", "c038d34200234d071fae9345bc455e4a8f2f544ab60150765d7704e08f3dac01"),
    "imgui": ("ocornut/imgui", "v1.91.4", "imgui-1.91.4",
              "a455c28d987c78ddf56aab98ce0ff0fda791a23a2ec88ade46dd106b837f0923"),
    "implot": ("epezent/implot", "v0.17", "implot-0.17",
               "0aa3ff4fb97e553608e6758e77980eedf01745628fe6c025e647f941ae674127"),
    # A team's PROS 3 robot, ported by tests/robots/7316X_2022/pros4.patch
    "7316X_2022": ("Effo12345/7316X_2022", "32d81f147f97ed134b21f50cdabba2f6f3418be3",
                   "7316X_2022-32d81f147f97ed134b21f50cdabba2f6f3418be3",
                   "76d6c240ef1222cbb17943d9c79e96cf1b2900564a8bb1e531e830da544db3c6"),
}


def download(url, path, expected):
    if path.exists() and hashlib.sha256(path.read_bytes()).hexdigest() == expected:
        return

    path.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(url) as response:
        path.write_bytes(response.read())

    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != expected:
        path.unlink()
        raise SystemExit(f"{url}: checksum is {actual}, expected {expected}")


def fetch_zig(out):
    target, extension, checksum = ZIG[platform.system(), platform.machine()]
    name = f"zig-{target}-{ZIG_VERSION}"
    archive = out / f"{name}.{extension}"
    download(f"https://ziglang.org/download/{ZIG_VERSION}/{archive.name}", archive, checksum)
    shutil.unpack_archive(archive, out)

    return out / name


def fetch_pros(out):
    archive = out.with_suffix(".zip")
    download(PROS_URL, archive, PROS_SHA256)
    shutil.unpack_archive(archive, out)

    return out


def fetch_doctest(out):
    download(DOCTEST_URL, out / "doctest" / "doctest.h", DOCTEST_SHA256)

    return out


def fetch_source(name, out):
    repository, version, folder, checksum = SOURCES[name]
    reference = f"refs/tags/{version}" if len(version) < 40 else version
    archive = out / f"{folder}.tar.gz"
    download(f"https://github.com/{repository}/archive/{reference}.tar.gz", archive, checksum)
    shutil.unpack_archive(archive, out)

    return out / folder


if __name__ == "__main__":
    fetchers = {"zig": fetch_zig, "pros": fetch_pros, "doctest": fetch_doctest}
    fetchers |= {name: functools.partial(fetch_source, name) for name in SOURCES}
    if len(sys.argv) != 3 or sys.argv[1] not in fetchers:
        raise SystemExit(__doc__)

    print(fetchers[sys.argv[1]](pathlib.Path(sys.argv[2]).resolve()).as_posix())
