#!/usr/bin/env bash
# Use the same Focal SDK build tree, pybind11 and ABI as franky-091-review1.
set -eu
B=$(realpath "${1:?Franky build directory required}")
R="$B/focal/root"
cd "$(dirname "$0")"
mkdir -p ../../.runtime
stage=$(mktemp -d ../../.runtime/brake-XXXXXXXX)
flags=(--sysroot="$R" --gcc-toolchain="$R/usr" -std=c++17 -O1 -Wno-unknown-warning-option
  -D_GLIBCXX_USE_CXX11_ABI=0 -DFRANKA_0_8 -DFRANKA_0_9 -fvisibility=hidden -fPIC
  -I"$B/src/include" -I"$B/src/ruckig/include" -I"$B/libfranka-0.9.2/include"
  -I/usr/include/eigen3 -I"$B/include" -I"$R/usr/include/python3.8")
libs=("$B/build20/libfranky.a" "$B/build20/ruckig/libruckig.a"
      "$B/libs/libfranka-1b28511d.so.0.9.2" -Wl,--exclude-libs,ALL -pthread)
clang++ "${flags[@]}" test.cpp -Wl,--no-as-needed "$R/lib/x86_64-linux-gnu/libpthread.so.0" "${libs[@]}" -Wl,-rpath-link,"$B/libs" -o "$stage/test"
"$R/lib/x86_64-linux-gnu/ld-2.31.so" --library-path \
  "$B/libs:$R/lib/x86_64-linux-gnu:$R/usr/lib/x86_64-linux-gnu" "$stage/test"
clang++ "${flags[@]}" -shared binding.cpp "${libs[@]}" -o "$stage/_final_brake.so"
sha256sum "$stage/_final_brake.so"
expected=$(sed -n 's/^BRAKE_SHA256 = "\([0-9a-f]*\)"$/\1/p' ../../src/panda_deployment/franky_sdk.py)
echo "$expected  $stage/_final_brake.so" | sha256sum --check
mv "$stage/_final_brake.so" ../../.runtime/_final_brake.so
unlink "$stage/test"
rmdir "$stage"
