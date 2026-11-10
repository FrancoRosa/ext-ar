#!/usr/bin/env bash
# Bundle the backend to install on another machine, no internet needed there: the backend's files
# from the last commit plus a wheel of every dependency, at the versions .venv runs, in
# dist/ext-ar-<commit>-py<version>-<platform>.tar.gz.
#
#   tools/bundle.sh                       for a machine like this one (same Python, same CPU)
#   tools/bundle.sh --python 3.12 --platform manylinux_2_28_aarch64
#                                         for another Python/CPU, e.g. a 64-bit ARM board
#   tools/bundle.sh --with-calibration    also ship this rig's calibration.json
#
# On the other machine: tar xzf <bundle>.tar.gz && cd <bundle> && ./deploy/install.sh
set -euo pipefail
cd "$(dirname "$0")/.."

py_ver="" platform="" calibration=0
while [ $# -gt 0 ]; do
  case "$1" in
    --python) py_ver=$2; shift 2 ;;
    --platform) platform=$2; shift 2 ;;
    --with-calibration) calibration=1; shift ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "unknown option: $1 (see --help)" >&2; exit 2 ;;
  esac
done

PY=.venv/bin/python
[ -x "$PY" ] || { echo "no .venv here: python -m venv .venv && .venv/bin/pip install -e ." >&2; exit 1; }
git diff --quiet HEAD || echo "note: uncommitted changes are left out, the bundle is the last commit" >&2

here_py=$($PY -c 'import sys; print("%d.%d" % sys.version_info[:2])')
here_platform=$($PY -c 'import sysconfig; print(sysconfig.get_platform().replace("-", "_").replace(".", "_"))')
py_ver=${py_ver:-$here_py}
name="ext-ar-$(git rev-parse --short HEAD)-py$py_ver-${platform:-$here_platform}"
out="dist/$name"
rm -rf "$out" "$out.tar.gz"
mkdir -p "$out"

# the backend's files, without the React client (it goes into the web app) and the stray `sys`
git archive HEAD -- . ':!client' ':!sys' | tar -x -C "$out"
if [ "$calibration" = 1 ]; then cp calibration.json "$out/"; fi
printf 'python=%s\nplatform=%s\ncommit=%s\n' "$py_ver" "${platform:-$here_platform}" \
  "$(git rev-parse HEAD)" > "$out/BUNDLE"

# pyproject's dependencies, at the versions this venv runs; pip works out what the target needs,
# and tools that are only in .venv (py-spy, ...) stay out. The backend runs from the bundle's folder.
$PY -c 'import tomllib; print("\n".join(tomllib.load(open("pyproject.toml", "rb"))["project"]["dependencies"]))' \
  > "$out/requirements.txt"
$PY -m pip freeze --exclude-editable > "$out/constraints.txt"
reqs=(-r "$out/requirements.txt" -c "$out/constraints.txt")
if [ -z "$platform" ] && [ "$py_ver" = "$here_py" ]; then
  # same machine type: wheels, building any that only come as source
  $PY -m pip wheel -q -w "$out/wheels" "${reqs[@]}"
else
  # another Python/CPU: only ready-made wheels can be used. pip takes --platform literally, so a
  # manylinux_2_N target also gets the older glibc tags it runs (2_17 = manylinux2014), which
  # many wheels are built for.
  platforms=()
  if [[ $platform =~ ^manylinux_2_([0-9]+)_(.+)$ ]]; then
    for ((v = BASH_REMATCH[1]; v >= 17; v--)); do platforms+=(--platform "manylinux_2_${v}_${BASH_REMATCH[2]}"); done
    platforms+=(--platform "manylinux2014_${BASH_REMATCH[2]}")
  elif [ -n "$platform" ]; then
    platforms=(--platform "$platform")
  fi
  $PY -m pip download -q -d "$out/wheels" "${reqs[@]}" --only-binary=:all: \
    --implementation cp --python-version "$py_ver" "${platforms[@]}"
fi

tar -czf "$out.tar.gz" -C dist "$name"
rm -rf "$out"
echo "$out.tar.gz ($(du -h "$out.tar.gz" | cut -f1))"
