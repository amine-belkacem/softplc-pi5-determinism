#!/usr/bin/env bash
# Install OpenPLC Runtime v4 from source on the Raspberry Pi 5, pinned to one
# commit, WITHOUT leaving it running at boot.
#
# Why not the one-line Docker install: the J5 patch instruments the C core,
# so I need a source tree I can rebuild. Why disable the service: upstream
# installs it with Restart=always and enables it at boot, and this Pi is also
# used for other benchmarks. A SCHED_FIFO task running in the background would
# skew them. The runtime is started on purpose with pi/plc_on.sh.
#
# Run as the normal user (it calls sudo itself):
#     bash pi/install_openplc_runtime.sh
set -euo pipefail

readonly RUNTIME_REPO="https://github.com/Autonomy-Logic/openplc-runtime.git"
readonly RUNTIME_TAG="v4.4.1"
readonly RUNTIME_COMMIT="fe0ccceb95406c3ad35ad9aa6490966b8cd09be7"
readonly INSTALL_DIR="${HOME}/softplc/openplc-runtime"
readonly LAB_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly LOG_DIR="${LAB_DIR}/results/j0"

die() { echo "ECHEC: $*" >&2; exit 1; }

[[ "$(uname -m)" == "aarch64" ]] || die "expected a 64-bit ARM system, got $(uname -m)"
model="$(tr -d '\0' < /proc/device-tree/model 2>/dev/null || echo unknown)"
[[ "$model" == *"Raspberry Pi 5"* ]] || echo "WARNING: this is not a Raspberry Pi 5 ($model). Continuing."
[[ $EUID -ne 0 ]] || die "run as the normal user, the script calls sudo where needed"

# This project runs on its own Raspberry Pi OS medium. If another system was
# booted by mistake (the one the other projects use), stop before installing
# packages and a boot service into it.
if [[ ! -f /etc/rpi-issue ]] && [[ "${ALLOW_OTHER_OS:-0}" != "1" ]]; then
    os="$(. /etc/os-release && echo "${PRETTY_NAME:-unknown}")"
    die "this is not Raspberry Pi OS (${os}). Boot the dedicated medium, see docs/SETUP.md. Override with ALLOW_OTHER_OS=1."
fi

# Ask for the password once. The build takes far longer than sudo's 5 min
# cache, so keep the ticket alive until this script ends.
sudo -v || die "sudo is needed for the packages and the service"
( while sleep 60; do sudo -n true 2>/dev/null || exit; done ) &
readonly SUDO_KEEPALIVE=$!
trap 'kill "$SUDO_KEEPALIVE" 2>/dev/null' EXIT

mkdir -p "$LOG_DIR"
# Wi-Fi power saving off for this session too (the profile keeps it off
# after a reboot). Harmless on the cable.
if ip link show wlan0 >/dev/null 2>&1; then
    bash "${LAB_DIR}/pi/wifi_low_latency.sh" wlan0 || echo "WARNING: Wi-Fi power saving left as it is"
fi
bash "${LAB_DIR}/pi/collect_system_info.sh" > "${LOG_DIR}/pi_system_before_install.txt"
echo "System snapshot saved to ${LOG_DIR}/pi_system_before_install.txt"

if [[ -d "${INSTALL_DIR}/.git" ]]; then
    echo "Existing checkout found in ${INSTALL_DIR}, reusing it."
    git -C "$INSTALL_DIR" fetch --quiet --tags origin
else
    mkdir -p "$(dirname "$INSTALL_DIR")"
    git clone --quiet "$RUNTIME_REPO" "$INSTALL_DIR"
fi
git -C "$INSTALL_DIR" -c advice.detachedHead=false checkout --quiet "$RUNTIME_TAG"
actual="$(git -C "$INSTALL_DIR" rev-parse HEAD)"
[[ "$actual" == "$RUNTIME_COMMIT" ]] || die "tag ${RUNTIME_TAG} points to ${actual}, expected ${RUNTIME_COMMIT}"
echo "OpenPLC Runtime checked out at ${RUNTIME_TAG} (${RUNTIME_COMMIT:0:7})"

echo "Building (this takes a while on the Pi, the full log goes to ${LOG_DIR}/openplc_install.log)"
(cd "$INSTALL_DIR" && sudo ./install.sh --native) 2>&1 | tee "${LOG_DIR}/openplc_install.log"

if systemctl list-unit-files openplc-runtime.service >/dev/null 2>&1; then
    sudo systemctl disable --now openplc-runtime.service
    echo "Upstream service disabled: the runtime will NOT start at boot."
fi

bash "${LAB_DIR}/pi/collect_system_info.sh" > "${LOG_DIR}/pi_system_after_install.txt"
echo
echo "Done. Start the runtime with:  bash pi/plc_on.sh"
echo "Stop it with:                  bash pi/plc_off.sh"
