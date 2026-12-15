#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

status=0
while IFS= read -r -d '' file; do
  [[ -f "$file" ]] || continue
  if ! clang-format --dry-run --Werror "$file"; then
    printf 'Formatting check failed: %s\n' "$file" >&2
    status=1
  fi
done < <(git ls-files -z --cached --others --exclude-standard -- '*.c' '*.h' '*.cpp' '*.hpp')

if [[ "$status" -eq 0 ]]; then
  printf '✅ All files are correctly formatted.\n'
fi

exit "$status"
