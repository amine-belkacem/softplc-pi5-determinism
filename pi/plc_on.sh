#!/usr/bin/env bash
# Start the OpenPLC runtime for a session. It stays off at boot on purpose.
set -euo pipefail
sudo systemctl start openplc-runtime.service
sleep 2
systemctl --no-pager --lines=5 status openplc-runtime.service
