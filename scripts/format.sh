#!/usr/bin/env bash
# Met en forme le code C++ selon .clang-format.
#   ./scripts/format.sh           corrige les fichiers
#   ./scripts/format.sh --check   signale seulement ce qui ne va pas
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."

TOOL="${CLANG_FORMAT:-clang-format}"
if ! command -v "$TOOL" >/dev/null; then
    echo "clang-format manque : sudo apt install clang-format" >&2
    exit 1
fi
MODE=(-i)
[[ "${1:-}" == "--check" ]] && MODE=(--dry-run --Werror)

# Laissés tels quels : bno08.* (ébauche personnelle), mega_protocol.h (partagé avec le code du Mega)
find src \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' \) ! -name 'bno08.*' ! -name mega_protocol.h -print0 |
    xargs -0 "$TOOL" "${MODE[@]}"
