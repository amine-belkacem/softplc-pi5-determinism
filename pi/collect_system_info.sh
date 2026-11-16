#!/usr/bin/env bash
# Print everything that can change a timing measurement on the Pi.
# Every measurement run stores this next to its data, so a result can always
# be traced back to the exact kernel, governor and clocks it was taken with.
set -uo pipefail

section() { printf '\n## %s\n' "$1"; }

section "date (UTC)";        date -u +%Y-%m-%dT%H:%M:%SZ
section "model";             tr -d '\0' < /proc/device-tree/model 2>/dev/null; echo
section "os";                grep -E '^(PRETTY_NAME|VERSION_CODENAME)=' /etc/os-release
section "raspberry pi os";   head -1 /etc/rpi-issue 2>/dev/null || echo "no /etc/rpi-issue (not Raspberry Pi OS)"
section "boot device";       findmnt -n -o SOURCE / 2>/dev/null; lsblk -d -n -o NAME,TRAN,MODEL,SIZE 2>/dev/null
section "kernel";            uname -a
section "preemption model";  { uname -v | grep -oE 'PREEMPT[_A-Z]*' || echo "not shown in uname -v"; } | head -1
section "kernel cmdline";    cat /proc/cmdline
section "cpu governors";     cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor 2>/dev/null | sort | uniq -c
section "cpu freq (kHz)";    cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq 2>/dev/null | tr '\n' ' '; echo
section "temperature";       vcgencmd measure_temp 2>/dev/null || echo "vcgencmd not available"
section "throttling";        vcgencmd get_throttled 2>/dev/null || echo "vcgencmd not available"
section "isolated cpus";     cat /sys/devices/system/cpu/isolated 2>/dev/null; echo
section "rt throttling";     cat /proc/sys/kernel/sched_rt_runtime_us /proc/sys/kernel/sched_rt_period_us 2>/dev/null
section "network";           ip -brief address 2>/dev/null
section "openplc service";   systemctl is-enabled openplc-runtime.service 2>/dev/null || echo "not installed"
                             systemctl is-active openplc-runtime.service 2>/dev/null || true
section "load average";      cat /proc/loadavg
