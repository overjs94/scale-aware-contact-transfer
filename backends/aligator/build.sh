#!/usr/bin/env bash
# Arguments are the cmeel prefixes for Aligator and Pinocchio/Boost, then the output .so.
set -eu
a=$(realpath "$1")
b=$(realpath "$2")
"${CXX:-c++}" -std=c++17 -O2 -DNDEBUG -fPIC -shared \
  -DALIGATOR_ENABLE_TEMPLATE_INSTANTIATION -DALIGATOR_WITH_PINOCCHIO \
  -I"$a/include" -I"$a/include/eigen3" -I"$a/include/mimalloc-3.4" -I"$b/include" \
  "$(dirname "$0")/riccati.cpp" -L"$a/lib" -Wl,-rpath,"$a/lib:$b/lib",--disable-new-dtags \
  -laligator -o "$3"
