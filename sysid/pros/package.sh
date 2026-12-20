#!/bin/bash
# Builds the PROS template: sysid/pros/package.sh <unpacked kernel template> <output folder>
# Needs arm-none-eabi-gcc, make, python3 and zip on the PATH. Teams then run:
#
#     pros c fetch fire_sysid@0.1.0.zip
#     pros c apply fire_sysid
set -euo pipefail

version=0.1.0
root=$(cd "$(dirname "$0")/../.." && pwd)
kernel=$(cd "$1" && pwd)
mkdir -p "$2"
out=$(cd "$2" && pwd)

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

#=== The archive, built by the kernel's own makefile so the flags match a team's ===#
project=$work/project
cp -R "$kernel" "$project"
chmod -R u+w "$project"
rm -f "$project"/src/*
mkdir -p "$project/include/fire/sysid" "$project/src/sysid/src" "$project/src/sysid/pros"
cp "$root"/model/include/fire/*.hpp "$root"/log/include/fire/*.hpp "$project/include/fire/"
cp "$root"/sysid/include/fire/sysid/*.hpp "$project/include/fire/sysid/"
cp "$root"/sysid/include/fire_sysid.hpp "$project/include/"
cp "$root"/model/src/*.cpp "$root"/log/src/*.cpp "$root"/sysid/src/*.[ch]pp "$project/src/sysid/src/"
cp "$root"/sysid/pros/*.cpp "$project/src/sysid/pros/"

# The fit needs the speed more than the space
make -C "$project" library IS_LIBRARY=1 LIBNAME=fire_sysid ARCHTUPLE=arm-none-eabi- CXX_STANDARD=gnu++20 \
    EXTRA_CXXFLAGS="-O3 -Wall -Wextra"

#=== What teams get ===#
template=$work/template
mkdir -p "$template/firmware" "$template/include/fire"
cp "$project/bin/fire_sysid.a" "$template/firmware/"
arm-none-eabi-strip --strip-debug "$template/firmware/fire_sysid.a"
cp "$root/sysid/include/fire_sysid.hpp" "$template/include/"
cp "$root/model/include/fire/robot_config.hpp" "$template/include/fire/"
cp "$root/LICENSE" "$template/include/fire/LICENSE"

python3 - "$template" "$version" <<'PY'
import json, pathlib, sys

folder, version = pathlib.Path(sys.argv[1]), sys.argv[2]
files = sorted(str(p.relative_to(folder)) for p in folder.rglob("*") if p.is_file())
state = {"metadata": {"origin": "local"}, "name": "fire_sysid", "supported_kernels": "^4.2.3",
         "system_files": files, "target": "v5", "user_files": [], "version": version}
text = json.dumps({"py/object": "pros.conductor.templates.external_template.ExternalTemplate", "py/state": state},
                  indent=4)
(folder / "template.pros").write_text(text + "\n")
PY

rm -f "$out/fire_sysid@$version.zip"
(cd "$template" && zip -qr "$out/fire_sysid@$version.zip" .)
echo "$out/fire_sysid@$version.zip"
