#!/usr/bin/env bash
# Выполняется на хосте при запуске Dev Container из локальной графической сессии.
set -euo pipefail
: "${DISPLAY:?Откройте VS Code из графической сессии Ubuntu: переменная DISPLAY пуста.}"
if ! command -v xauth >/dev/null; then
    echo 'На хосте установите xauth: sudo apt install xauth' >&2
    exit 1
fi
cache="$HOME/.cache/go2-humble-x11"
mkdir -p "$HOME/bags/humble"
install -d -m 0700 "$cache"
umask 077
tmp=$(mktemp "$cache/.cookie.XXXXXXXX")
trap 'rm -f "$tmp"' EXIT
# FamilyWild позволяет клиенту с другим hostname использовать тот же X-сокет.
xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$tmp" nmerge -
if [[ ! -s "$tmp" ]]; then
    echo 'Для текущего DISPLAY не найден cookie. Откройте терминал графического сеанса, проверьте DISPLAY и XAUTHORITY и запустите из него code.' >&2
    exit 1
fi
mv -f "$tmp" "$cache/Xauthority"
