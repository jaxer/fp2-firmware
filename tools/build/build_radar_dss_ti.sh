#!/bin/sh
# Build the radar DSS application with the TI compiler (wrapper for project.py build).
set -eu
cd "$(dirname "$0")/../.."
exec python3 project.py build dss --compiler ti "$@"
