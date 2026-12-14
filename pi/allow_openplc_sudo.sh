#!/usr/bin/env bash
# Run once on the Pi, from the bench user, with sudo:
#   sudo bash pi/allow_openplc_sudo.sh
#
# Lets that user start and stop the OpenPLC runtime without a password, and
# nothing else: plc_on.sh and plc_off.sh then run without asking, while every
# other sudo command still asks. To undo it:
#   sudo rm /etc/sudoers.d/openplc-runtime
set -euo pipefail

user="${SUDO_USER:-}"
if [ -z "$user" ] || [ "$user" = "root" ]; then
    echo "ECHEC: run it with sudo from the bench user, not as root" >&2
    exit 1
fi
systemctl_path="$(command -v systemctl)"
target=/etc/sudoers.d/openplc-runtime
tmp="$(mktemp)"
trap 'rm -f "$tmp"' EXIT

cat > "$tmp" <<EOF
# Written by softplc-pi5-determinism pi/allow_openplc_sudo.sh
$user ALL=(root) NOPASSWD: $systemctl_path start openplc-runtime.service, $systemctl_path stop openplc-runtime.service
EOF

# A broken sudoers file locks sudo out: check it before it goes in place.
visudo -cf "$tmp"
install -m 0440 -o root -g root "$tmp" "$target"
visudo -c >/dev/null
echo "OK: $user can start and stop openplc-runtime.service without a password; nothing else changed"
sudo -l -U "$user" | grep -F "openplc-runtime" || true
