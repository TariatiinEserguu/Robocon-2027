#!/usr/bin/env sh
set -eu

repo_dir=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
test_dir=$(mktemp -d "${TMPDIR:-/tmp}/robocon-tests.XXXXXX")
trap 'rm -rf "$test_dir"' EXIT HUP INT TERM

"${CXX:-g++}" -std=c++11 -Wall -Wextra -Wpedantic -Werror \
  -I"$repo_dir/r1-main" "$repo_dir/tests/native_tests.cpp" \
  -o "$test_dir/native-tests"
"$test_dir/native-tests"
