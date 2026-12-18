#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/run.sh"
coursework_install
exec python3 -m coursework_v15.simulation.obstacle "$@"
