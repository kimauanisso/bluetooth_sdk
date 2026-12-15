#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

cmake -S tests -B build/tests
cmake --build build/tests
ctest --test-dir build/tests --output-on-failure
