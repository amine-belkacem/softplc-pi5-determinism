#!/usr/bin/env bash
# Stop the OpenPLC runtime, e.g. before benchmarking something else on this Pi.
set -euo pipefail
sudo systemctl stop openplc-runtime.service
echo "openplc-runtime: $(systemctl is-active openplc-runtime.service || true)"
