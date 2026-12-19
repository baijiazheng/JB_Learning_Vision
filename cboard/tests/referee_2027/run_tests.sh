#!/usr/bin/env sh
# Run from any directory on Linux/macOS with GCC or Clang.
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
ROOT=$(CDPATH= cd -- "$HERE/../.." && pwd)
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT HUP INT TERM
printf '#include <stdint.h>\n#include <stddef.h>\n' > "$TMP/stm32f4xx.h"
${CC:-clang} -std=gnu99 -Wall -Wextra -Werror -fsanitize=address,undefined -g \
    -I"$TMP" "$HERE/test_protocol.c" "$ROOT/User/component/crc8.c" \
    "$ROOT/User/component/crc16.c" -o "$TMP/test_protocol"
"$TMP/test_protocol"
${CC:-clang} -std=gnu99 -Wall -Wextra -Werror -fsanitize=address,undefined -g \
    "$HERE/test_dashboard.c" -lm -o "$TMP/test_dashboard"
"$TMP/test_dashboard"
