#!/bin/sh
# Portable host checks for the actual control logic; produces no repo binaries.
set -eu
cd "$(dirname "$0")/.."
test_binary=$(mktemp /tmp/flysky-control.XXXXXX)
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
c++ -std=c++11 -Wall -Wextra -Werror -fsanitize=address,undefined \
  tests/control_test.cpp -o "$test_binary"
"$test_binary"
