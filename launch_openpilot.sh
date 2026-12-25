#!/bin/bash
# Run openpilot as if it were on a comma body. The bridge (bridge.py) provides the
# panda, sensors and camera, so the hardware daemons are blocked.
#
#   ./launch_openpilot.sh                     # full stack (real locationd)
#   TRUTH_LOCALIZER=1 ./launch_openpilot.sh   # pair with: bridge.py --truth_localizer

export PASSIVE="0"
export NOBOARD="1"
export SIMULATION="1"
export SKIP_FW_QUERY="1"
export FINGERPRINT="COMMA BODY"

export BLOCK="camerad,loggerd,encoderd,micd,boardd,pandad,sensord"
if [[ -n "$TRUTH_LOCALIZER" ]]; then
  export BLOCK="${BLOCK},locationd"
fi
if [[ -n "$CI" || -n "$NO_UI" ]]; then
  export BLOCK="${BLOCK},ui"
fi

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"
# openpilot checkout (this repo lives outside it)
OP_ROOT="${OPENPILOT_ROOT:-$HOME/openpilot}"
if [[ ! -d "$OP_ROOT/selfdrive" ]]; then
  echo "openpilot not found at $OP_ROOT (set OPENPILOT_ROOT)" >&2
  exit 1
fi
# manager.py runs via `/usr/bin/env python3`; make that the repo's venv if one isn't active.
if [[ -z "$VIRTUAL_ENV" && -x "$OP_ROOT/.venv/bin/python3" ]]; then
  export PATH="$OP_ROOT/.venv/bin:$PATH"
fi
export PYTHONPATH="$OP_ROOT"
cd "$OP_ROOT/selfdrive/manager" && exec ./manager.py
