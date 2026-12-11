#!/usr/bin/env bash
# Build and run the display host tests inside the ESP-IDF Docker image (same as CI).
set -euo pipefail

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
IMAGE="${IDF_IMAGE:-espressif/idf:release-v5.4}"

docker run --rm --entrypoint "" -v "$REPO":/project -w /project "$IMAGE" bash -c "
    . \$IDF_PATH/export.sh > /dev/null 2>&1 &&
    cmake -S tools/display_test -B build_display_test > /dev/null &&
    cmake --build build_display_test -j > /dev/null &&
    ctest --test-dir build_display_test --output-on-failure $*
"
