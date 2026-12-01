#!/bin/bash
# Start cad2as (macOS / Linux). Double-click in Finder, or run ./run.command
cd "$(dirname "$0")" || exit 1
if [ ! -x .venv/bin/python ]; then
  PY=""
  for c in python3.11 python3.12 python3.13 python3.10 python3; do
    if command -v "$c" >/dev/null 2>&1 && "$c" -c 'import sys; sys.exit(not (3,10) <= sys.version_info[:2] <= (3,13))'; then PY="$c"; break; fi
  done
  if [ -z "$PY" ]; then
    echo "cad2as needs Python 3.10 to 3.13. Install it from python.org and start this again."
    read -r -n 1 -p "Press a key to close."; exit 1
  fi
  echo "First start: installing the CAD kernel (about 400 MB, a few minutes)."
  "$PY" -m venv .venv && .venv/bin/python -m pip install -q --upgrade pip && .venv/bin/python -m pip install -q -r requirements.txt || {
    rm -rf .venv; echo "Installing failed. Check the internet connection and start this again."; read -r -n 1 -p "Press a key to close."; exit 1; }
fi
exec .venv/bin/python -m cad2as "$@"
