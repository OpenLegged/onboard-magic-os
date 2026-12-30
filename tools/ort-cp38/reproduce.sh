#!/usr/bin/env bash
set -euo pipefail
recipe=$(cd "$(dirname "$0")" && pwd)
work=${WORK_DIR:-"$HOME/.cache/omo-ort-cp38"}
mkdir -p "$work/dist"
cd "$work"
image=quay.io/pypa/manylinux_2_28_aarch64@sha256:f79dd304dcf6a263510e85594a925cd426079546ff87cc7dcf415ea67d452054
if [[ ! -f ort.tar.gz ]]; then
  curl -fsSL --retry 3 https://codeload.github.com/microsoft/onnxruntime/tar.gz/refs/tags/v1.19.2 -o ort.tar.gz
fi
python3 "$recipe/fetch.py"
docker run --rm --platform linux/arm64 -v "$work:/inputs:ro" -v "$recipe:/recipe:ro" \
  -v "$work/dist:/export" -w /work -e JOBS="${JOBS:-6}" "$image" bash -ec '
  export PATH=/opt/python/cp38-cp38/bin:$PATH
  if [[ -d /inputs/builddeps ]]; then
    cp -r /inputs/builddeps /work/builddeps
  else
    python -m pip download --no-deps --only-binary=:all: -d /work/builddeps numpy==1.24.4 ninja==1.11.1.1 cmake==3.30.3
  fi
  (cd /work/builddeps && sha256sum -c /recipe/builddeps.sha256)
  python -m pip install --no-index --find-links=/work/builddeps numpy==1.24.4 packaging==24.1 ninja==1.11.1.1 cmake==3.30.3
  bash /recipe/build.sh
  wheel=(/work/out/Release/dist/onnxruntime-1.19.2+omo.1-cp38-cp38-*aarch64.whl)
  test "${#wheel[@]}" = 1
  auditwheel show "${wheel[0]}"
  cp "${wheel[0]}" /export/
'
