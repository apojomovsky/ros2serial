#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Build the release artifacts: the Arduino library zip from the G11 bundle and
# the Python sdist and wheel. The release workflow runs this in the dev image
# and attaches what it prints to the GitHub release; a maintainer runs the same
# command locally for the dry run. Nothing here publishes anywhere.
# The Python build runs from a throwaway copy of gen/, so its staging never
# lands in the tree. Usage: build-release-artifacts.sh [--distro <name>] [--out <dir>]
set -euo pipefail
usage() { echo "usage: build-release-artifacts.sh [--distro <name>] [--out <dir>]"; exit 2; }
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
distro=jazzy
out=dist
while [ $# -gt 0 ]; do
  case $1 in
    --distro) [ $# -ge 2 ] || usage; distro=$2; shift 2 ;;
    --out) [ $# -ge 2 ] || usage; out=$2; shift 2 ;;
    *) usage ;;
  esac
done
version=$(tr -d '[:space:]' <"$root/VERSION")
printf '%s' "$version" | grep -Eq '^(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)$' || {
  echo "build-release-artifacts: VERSION '$version' is not major.minor.patch" >&2
  exit 1
}
# Every timestamp an artifact carries comes from SOURCE_DATE_EPOCH, so two
# builds of one commit agree byte for byte and a user can rebuild a release
# and compare. The default is a fixed instant, not the commit time, so a
# build from an exported tree without history reproduces too.
export SOURCE_DATE_EPOCH=${SOURCE_DATE_EPOCH:-1767225600}
rm -rf "$out"
mkdir -p "$out"
case $out in /*) ;; *) out=$PWD/$out ;; esac
PYTHONPATH="$root/gen" python3 - "$root" "$distro" "$out" <<'EOF'
import sys
from pathlib import Path

root, distro, out = (sys.argv[1], sys.argv[2], sys.argv[3])
sys.path.insert(0, str(Path(root) / "gen"))
from r2s_gen import bundle

files = bundle.bundle(distro)
staged = Path(out) / "ros2serial"
(staged / "src").mkdir(parents=True)
for name, text in files.items():
    (staged / name).parent.mkdir(parents=True, exist_ok=True)
    (staged / name).write_text(text, encoding="utf-8")
EOF
# The bundle carries only the descriptors, the sketch header and the message
# headers: the core sources, the C++ runtime layer and the Arduino port glue
# join it here, the same staging the example build uses, so the library
# compiles on its own.
mkdir -p "$out/ros2serial/src/r2s"
cp "$root"/core/include/r2s/*.h "$out/ros2serial/src/r2s/"
cp "$root"/core/src/*.c "$out/ros2serial/src/"
rm -f "$out/ros2serial/src/test_reset.c"
cp "$root/cpp/include/r2s/runtime.hpp" "$root/cpp/include/r2s/dispatch.hpp" \
  "$root/cpp/include/r2s/registry.hpp" "$out/ros2serial/src/r2s/"
cp "$root/cpp/include/r2s/service.hpp" "$root/cpp/include/r2s/action.hpp" "$out/ros2serial/src/r2s/"
cp "$root/cpp/src/runtime.cpp" "$out/ros2serial/src/"
cp "$root/cpp/src/service.cpp" "$root/cpp/src/action.cpp" "$out/ros2serial/src/"
cp "$root"/ports/arduino/r2s_arduino_port.cpp "$root"/ports/arduino/r2s_arduino_port.h "$out/ros2serial/src/"
# The licence texts ride at the library root: the MIT licence and the
# third-party notices covering every bundled upstream message package.
cp "$root/LICENSE" "$root/THIRD_PARTY_NOTICES" "$out/ros2serial/"
# The examples a first run opens from the IDE's File > Examples menu: the
# ones the shipped library configures completely, so a reader compiles them
# with no build properties (#670). The channel examples stay out, because
# each needs a feature flag and a frame limit of its own.
python3 - "$root" "$out" <<'EOF'
import shutil
import sys
from pathlib import Path

root, out = Path(sys.argv[1]), Path(sys.argv[2])
for name in ("hello", "blink", "button", "button_led", "minimal", "range", "servo", "static",
             "tutorial", "xmacro", "xmacro_c"):
    source = root / "examples" / f"arduino_{name}"
    target = out / "ros2serial" / "examples" / name
    target.mkdir(parents=True, exist_ok=True)
    for sketch in source.iterdir():
        if sketch.suffix in (".ino", ".c", ".h"):
            shutil.copy2(
                sketch,
                target / (f"{name}.ino" if sketch.suffix == ".ino" else sketch.name),
            )
EOF
python3 - "$out" "$version" <<'EOF'
import os
import sys
import time
import zipfile
from pathlib import Path

out, version = (sys.argv[1], sys.argv[2])
stamp = time.gmtime(int(os.environ["SOURCE_DATE_EPOCH"]))[:6]
zip_path = Path(out) / f"ros2serial-arduino-{version}.zip"
names = sorted(str(path.relative_to(out)) for path in sorted((Path(out) / "ros2serial").rglob("*")) if path.is_file())
with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as archive:
    for name in names:
        info = zipfile.ZipInfo(name, date_time=stamp)
        info.external_attr = 0o644 << 16
        archive.writestr(info, (Path(out) / name).read_bytes())
print(zip_path.name)
EOF
# setup.py writes egg-info and build directories next to its sources, so
# build from a throwaway copy instead. The generator package builds from its
# own directory: no sibling tree rides along.
stage=$(mktemp -d)
trap 'rm -rf "$stage"' EXIT
python3 - "$root" "$stage" <<'EOF'
import shutil
import sys
from pathlib import Path

root, stage = (Path(sys.argv[1]), Path(sys.argv[2]))
shutil.copytree(
    root / "gen", stage / "gen", ignore=shutil.ignore_patterns("__pycache__", "*.egg-info", "build", "dist")
)
# setup.py names the licence files, so they ride along once staged here; a
# plain build from gen/ alone ships without them instead of failing.
shutil.copy2(root / "LICENSE", stage / "gen" / "LICENSE")
shutil.copy2(root / "THIRD_PARTY_NOTICES", stage / "gen" / "THIRD_PARTY_NOTICES")
EOF
(cd "$stage/gen" && python3 setup.py -q sdist --dist-dir "$out" bdist_wheel --dist-dir "$out")
# setup.py rather than python -m build: the dev image carries no `build`
# package, and pinning one is a migration of its own.
# bdist_wheel stamps its entries from SOURCE_DATE_EPOCH, but sdist keeps the
# staged files' mtimes, their owner and the gzip header's wall clock. Repack
# the tarball with the members sorted, stamped and owned by nobody.
python3 - "$out" <<'EOF'
import gzip
import io
import os
import sys
import tarfile
from pathlib import Path

epoch = int(os.environ["SOURCE_DATE_EPOCH"])
for path in sorted(Path(sys.argv[1]).glob("*.tar.gz")):
    with tarfile.open(path) as source:
        members = sorted(source.getmembers(), key=lambda member: member.name)
        data = {member.name: source.extractfile(member).read() for member in members if member.isfile()}
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w", format=tarfile.PAX_FORMAT) as target:
        for member in members:
            member.mtime = epoch
            member.uid = member.gid = 0
            member.uname = member.gname = ""
            member.pax_headers = {}
            body = data.get(member.name)
            target.addfile(member, None if body is None else io.BytesIO(body))
    with open(path, "wb") as raw, gzip.GzipFile(filename="", mode="wb", fileobj=raw, mtime=0) as packed:
        packed.write(buffer.getvalue())
EOF
# The SPDX SBOM the release attaches beside the artifacts: the release
# workflow uploads the whole dist/ directory, so the SBOM publishes with no
# workflow change. Its creation timestamp is SOURCE_DATE_EPOCH, like the zip
# entries above.
python3 - "$root" "$distro" "$out" "$version" <<'EOF'
import json
import os
import re
import sys
import time
from pathlib import Path

root, distro, out, version = (Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3]), sys.argv[4])
# Every bundled message package with its upstream repository and SPDX
# licence id; a snapshot package missing here fails the build instead of
# shipping an SBOM that does not name it.
UPSTREAM = {
    "builtin_interfaces": ("https://github.com/ros2/rcl_interfaces", "Apache-2.0"),
    "geometry_msgs": ("https://github.com/ros2/common_interfaces", "Apache-2.0"),
    "rcl_interfaces": ("https://github.com/ros2/rcl_interfaces", "Apache-2.0"),
    "sensor_msgs": ("https://github.com/ros2/common_interfaces", "Apache-2.0"),
    "std_msgs": ("https://github.com/ros2/common_interfaces", "Apache-2.0"),
    "std_srvs": ("https://github.com/ros2/common_interfaces", "Apache-2.0"),
    "tf2_msgs": ("https://github.com/ros2/geometry2", "BSD-3-Clause"),
}
REPO_COLUMN = {
    "https://github.com/ros2/common_interfaces": 0,
    "https://github.com/ros2/rcl_interfaces": 1,
    "https://github.com/ros2/geometry2": 2,
}
snapshots = root / "gen" / "r2s_gen" / "snapshots"
packages = sorted(path.name for path in (snapshots / distro).iterdir() if path.is_dir())
unknown = [name for name in packages if name not in UPSTREAM]
if unknown:
    raise SystemExit(f"no upstream repository mapped for snapshot packages: {', '.join(unknown)}")
rows = {}
for line in (snapshots / "README.md").read_text(encoding="utf-8").splitlines():
    stripped = line.strip()
    if not stripped.startswith("|"):
        continue
    cells = [cell.strip().strip("`") for cell in stripped.strip("|").split("|")]
    if (
        len(cells) == 4
        and cells[0] == distro
        and all(re.fullmatch(r"[0-9a-f]{40}", cell) for cell in cells[1:])
    ):
        rows = cells[1:]
if not rows:
    raise SystemExit(f"the snapshots README pins no commits for distro '{distro}'")
REPO = "https://github.com/apojomovsky/ros2serial"
entries = [
    {
        "SPDXID": "SPDXRef-Package-ros2serial",
        "name": "ros2serial",
        "versionInfo": version,
        "supplier": "Organization: ros2serial contributors",
        "downloadLocation": REPO,
        "filesAnalyzed": False,
        "licenseConcluded": "MIT",
        "licenseDeclared": "MIT",
        "copyrightText": "NOASSERTION",
    }
]
first_party = [
    ("ros2serial-arduino", "MIT", REPO, version),
    ("r2s_gen", "MIT", REPO, version),
]
third_party = [
    (
        name,
        UPSTREAM[name][1],
        UPSTREAM[name][0],
        f"{distro} snapshot {rows[REPO_COLUMN[UPSTREAM[name][0]]]}",
    )
    for name in packages
]
for index, (name, licence, repo, info) in enumerate(first_party + third_party, start=1):
    entries.append(
        {
            "SPDXID": f"SPDXRef-Package-{index}",
            "name": name,
            "versionInfo": info,
            "supplier": "NOASSERTION",
            "downloadLocation": repo,
            "filesAnalyzed": False,
            "licenseConcluded": licence,
            "licenseDeclared": licence,
            "copyrightText": "NOASSERTION",
        }
    )
document = {
    "spdxVersion": "SPDX-2.3",
    "dataLicense": "CC0-1.0",
    "SPDXID": "SPDXRef-DOCUMENT",
    "name": "ros2serial",
    "documentNamespace": f"{REPO}/sbom/{version}/{distro}",
    "creationInfo": {
        "created": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(int(os.environ["SOURCE_DATE_EPOCH"]))),
        "creators": ["Tool: scripts/build-release-artifacts.sh"],
    },
    "packages": entries,
    "relationships": [
        {
            "spdxElementId": "SPDXRef-DOCUMENT",
            "relationshipType": "DESCRIBES",
            "relatedSpdxElement": "SPDXRef-Package-ros2serial",
        },
        *[
            {
                "spdxElementId": "SPDXRef-Package-ros2serial",
                "relationshipType": "CONTAINS",
                "relatedSpdxElement": entry["SPDXID"],
            }
            for entry in entries[1:]
        ],
    ],
    "documentDescribes": ["SPDXRef-Package-ros2serial"],
}
(out / "sbom.spdx.json").write_text(json.dumps(document, indent=2, sort_keys=True) + "\n", encoding="utf-8")
print("sbom.spdx.json")
EOF
rm -rf "$out/ros2serial"
ls "$out"
