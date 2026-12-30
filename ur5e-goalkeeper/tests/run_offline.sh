#!/usr/bin/env bash
# Compile and run the actual C++ math core without ROS or CMake.
set -euo pipefail
package_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_dir="$(mktemp -d -t keeper-tests-XXXXXXXX)"
trap 'rm -rf "$build_dir"' EXIT
cxx_bin="${CXX:-g++}"
"$cxx_bin" -O2 -std=c++17 -Wall -Wextra -Wpedantic -Werror \
  -I"$package_dir/include" -I"$package_dir/tests" \
  "$package_dir/tests/test_main.cpp" "$package_dir/tests/core_tests.cpp" \
  "$package_dir/src/kinematics.cpp" "$package_dir/src/tracker.cpp" \
  -o "$build_dir/keeper_tests"
"$build_dir/keeper_tests"
"$cxx_bin" -O2 -std=c++17 -Wall -Wextra -Wpedantic -Werror \
  -I"$package_dir/include" -I"$package_dir/tests" \
  "$package_dir/tests/probe_main.cpp" "$package_dir/tests/probe.cpp" \
  "$package_dir/src/kinematics.cpp" -o "$build_dir/kinematics_probe"
python3 "$package_dir/tests/verify_model.py" "$build_dir/kinematics_probe"
