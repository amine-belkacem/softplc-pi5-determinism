#!/usr/bin/env bash
# Turn off Wi-Fi power saving on the Pi, now and for the active connection
# profile. With power saving on, the radio dozes between beacons and a Modbus
# request can wait tens of milliseconds before the Pi even sees it.
#
# Only matters for phase A (Wi-Fi, J0 to J4). Latency figures that go into
# results are taken on the Ethernet cable anyway.
set -euo pipefail

readonly IFACE="${1:-wlan0}"
readonly NM_POWERSAVE_DISABLE=2  # NetworkManager: 0 default, 1 ignore, 2 disable, 3 enable

die() { echo "ECHEC: $*" >&2; exit 1; }

ip link show "$IFACE" >/dev/null 2>&1 || die "no interface named $IFACE"

connection="$(nmcli -t -f NAME,DEVICE connection show --active | awk -F: -v dev="$IFACE" '$2 == dev {print $1; exit}')"
[[ -n "$connection" ]] || die "no active NetworkManager connection on $IFACE"

sudo nmcli connection modify "$connection" 802-11-wireless.powersave "$NM_POWERSAVE_DISABLE"
echo "Profile '$connection': power saving disabled (kept across reboots)"

# iw lives in /usr/sbin, which is not on a normal user's PATH on Raspberry Pi OS.
IW="$(PATH="$PATH:/usr/sbin:/sbin" command -v iw || true)"
if [[ -n "$IW" ]]; then
    sudo "$IW" dev "$IFACE" set power_save off
    echo "Now: $("$IW" dev "$IFACE" get power_save)"
else
    echo "iw not installed: the setting applies at the next reconnection (sudo nmcli connection up '$connection')"
fi
