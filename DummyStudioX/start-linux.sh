#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 -m dummy_studio "$@"
