#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
# Keep the 4C planner intact. Extend only the output window through the final sample.
test "$(sha256sum "$T/libruckig.a" | cut -d' ' -f1)" = 4873fb2019e74468ccbb1e7b16846c7169f0773fe81066d50c6ea240766280ce
sed -e '1i#include <cmath>' \
    -e 's/for (int step = 1; step <= 12;/int count = std::max(1, int(std::ceil(96 * path.get_duration()))); std::cout << count << "\\n"; for (int step = 1; step <= count;/' \
    -e 's/step == 12/step == count/' ../reach_ruckig/stream.cpp |
g++ -std=c++17 -O2 -I"$T/include" -x c++ - -x none "$T/libruckig.a" -o "$T/sync5f"
