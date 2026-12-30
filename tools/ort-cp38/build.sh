#!/usr/bin/env bash
# Run inside the pinned manylinux image. /inputs and /recipe are read-only.
set -euo pipefail
export PATH=/opt/python/cp38-cp38/bin:$PATH
cd /work
if [[ ! -f ready ]]; then
  echo "870ee3772d265d1c7b0799ac7280071f8ecd55b11ee3f11868a3e79c7f4cab0f  /inputs/ort.tar.gz" | sha256sum -c -
  tar xzf /inputs/ort.tar.gz
  cd onnxruntime-1.19.2
  patch -p1 < /recipe/cpuid.patch
  # Keep upstream C API version assertions intact. Only identify the wheel as a local build.
  sed -i 's/version_number = f.readline().strip()/version_number = f.readline().strip() + "+omo.1"/' setup.py
  python /recipe/bounds.py
  cp -r /inputs/cache mirror
  # GitLab regenerated the archive. Contents matched the GitHub mirror of the same commit.
  echo "a50ef69dad8d694136806051841a382f09290c9af811b13a2955b56640484007  $(find mirror/gitlab.com -name 'eigen-*.zip')" | sha256sum -c -
  sed -i 's/be8be39fdbc6e60e94fa7870b280707069b5b81a/32b145f525a8308d7ab1c09388b2e288312d8eba/' cmake/deps.txt
  touch /work/ready
fi
cd /work/onnxruntime-1.19.2
python tools/ci_build/build.py --allow_running_as_root --build_dir /work/out \
  --config Release --build_wheel --skip_submodule_sync --skip_tests \
  --update --build --parallel "${JOBS:-6}" --cmake_generator Ninja \
  --compile_no_warning_as_error --cmake_extra_defines onnxruntime_BUILD_UNIT_TESTS=OFF
