# Bench setup

How the bench is built and how OpenPLC Runtime v4 gets onto the Pi. Every
step is written so it can be replayed from scratch.

## 1. A dedicated system for the Pi

The Pi 5 is shared with other projects that run on their own SD card. This
project never touches that card: it runs on its own medium (a USB key or a
spare microSD) holding a fresh **Raspberry Pi OS Lite (64-bit)**.

Why Raspberry Pi OS and not whatever the Pi already runs: the measurements
have to be reproducible and comparable with what other Pi 5 users get. A
rolling distribution changes packages under my feet, and the PREEMPT_RT
kernel at J6 is built from the Raspberry Pi kernel tree, which is the
documented path on Raspberry Pi OS.

### Flash it (on the PC, Raspberry Pi Imager)

1. Device: Raspberry Pi 5. OS: Raspberry Pi OS (other) → **Raspberry Pi OS Lite (64-bit)**.
2. Storage: the USB key or spare microSD (it will be erased).
3. OS customisation:
   - hostname `softplc-pi`
   - a user name and password of your choice
   - Wi-Fi: SSID and password of the home network, country `FR`
   - Services: enable SSH (password authentication)

### Boot it

- **USB key:** take the other project's SD card out of the Pi, plug the key
  into a USB 3 (blue) port, power on. With no SD card present the Pi 5 boots
  from USB. Putting the SD card back restores the other system untouched.
- **Spare microSD:** just swap cards.

On my PC, Windows did not resolve `softplc-pi.local` (no mDNS answer), so
every command below goes through an SSH alias with the Pi's address, in
`~/.ssh/config` on the PC:

```
Host pi5
    HostName <address shown by `hostname -I` on the Pi>
    User <user>
```

The address comes from the home router and can change; the alias is the
only place to update.

Limit noted for later: on a USB key, the disk part of load profile C2
stresses a USB flash device, slower than an SD card. Every measurement
stores `pi/collect_system_info.sh` output, which records the boot device.

## 2. Network, in two phases

**Phase A, J0 to J4: Wi-Fi.** The PC and the Pi are on the same home Wi-Fi.
Fine for everything functional (sorting, faults, alarms, SCADA) and for the
scan-cycle jitter, which is measured on the Pi alone and does not involve
the network.

- Not a guest network: those often block traffic between devices.
- Turn off Wi-Fi power saving on the Pi, it adds latency spikes of tens of
  milliseconds:

```bash
bash pi/wifi_low_latency.sh
```

**Phase B, from J5: direct Ethernet cable.** Modbus response time and
end-to-end latency are only measured on a direct cable, PC `192.168.50.1/24`
↔ Pi `192.168.50.2/24`, no switch, no gateway. It needs a PC with an RJ45
port. Every probe report carries a `link` field (`wifi` or `ethernet`), so a
Wi-Fi figure can never be mistaken for a cable one.

Pi side, when the cable is there:

```bash
sudo nmcli con add type ethernet ifname eth0 con-name softplc-lab \
     ipv4.method manual ipv4.addresses 192.168.50.2/24 ipv6.method disabled
sudo nmcli con up softplc-lab
```

## 3. Copy the repository to the Pi

The GitHub repository is private, so instead of setting up credentials on
the Pi, the PC sends an archive of the exact committed state over SSH:

```bash
git archive --format=tar.gz -o softplc.tar.gz HEAD
scp softplc.tar.gz pi5:~
ssh pi5 "mkdir -p ~/softplc-lab && tar -xzf ~/softplc.tar.gz -C ~/softplc-lab"
```

`git archive` stores the commit id in the archive (`git get-tar-commit-id < softplc.tar.gz`),
so it is always known which version ran on the Pi.

Results come back the same way:

```bash
scp -r pi5:~/softplc-lab/results/j0 results/
```

## 4. Install OpenPLC Runtime v4 (pinned)

On the Pi, in `~/softplc-lab`:

```bash
bash pi/install_openplc_runtime.sh
```

It asks for the sudo password once and keeps it alive until the end: the
build takes far longer than sudo's 5-minute cache. What it does, in order:

1. checks it runs on 64-bit ARM, as a normal user, on Raspberry Pi OS
   (it refuses to run on another distribution, to protect the other
   projects' system if the wrong medium was booted);
2. saves `results/j0/pi_system_before_install.txt` (kernel, governor, clocks...);
3. clones `Autonomy-Logic/openplc-runtime` and checks out **v4.4.1**, then
   refuses to continue if the tag does not resolve to commit `fe0ccce`;
4. runs upstream `sudo ./install.sh --native` (source build, log in
   `results/j0/openplc_install.log`);
5. **disables the upstream systemd service**, which is installed with
   `Restart=always` and enabled at boot. I start it on purpose instead:

```bash
bash pi/plc_on.sh     # start the runtime for a session
bash pi/plc_off.sh    # stop it
```

Why v4 and not v3: OpenPLC v3 was archived in April 2026 with an end-of-life
notice. v4 also has what this project needs out of the box: a C core with
SCHED_FIFO tasks, per-task scan statistics, and Modbus slave, Modbus master
and OPC UA plugins.

Why a source build and not the Docker one-liner: the scan-cycle
instrumentation planned for J5 patches the C core, so I need a tree I can
rebuild.

## 5. Load the J0 program

`plc/heartbeat/` is an OpenPLC Editor 4.4.1 project: the program, its
function block, a 10 ms task and an enabled Modbus TCP server that exposes
`%QW` at holding registers 0-1023 and `%MW` at 1024-2047. It opens in the
editor, but it does not need the window: `openplc-cli`, installed with the
editor, builds and uploads it from a terminal.

```powershell
openplc-cli compile plc/heartbeat --target "OpenPLC Runtime v4" --clean
```

Upload. A fresh runtime has no account yet; `--create-user` creates the
first one with the credentials given. They live on the Pi, I choose them and
keep them out of the repository and out of the shell history:

```powershell
powershell -ExecutionPolicy Bypass -File tools/upload_plc.ps1 -Project plc/heartbeat -PiHost <Pi address> -CreateUser
```

The script asks for the user and the password (masked, typed twice), passes
them to `openplc-cli upload` through `OPENPLC_USER` / `OPENPLC_PASSWORD` and
removes both variables when the upload ends, even on failure. It works in
Windows PowerShell 5.1, where `Read-Host -MaskInput` does not exist. Drop
`-CreateUser` once the account exists.

The runtime compiles the bundle on the Pi, then the PLC is started from the
editor (Play) or with `openplc-cli debug start`.

## 6. Check it from the PC

```bash
python -m softplc_lab.modbus_probe <Pi address> --link wifi --out results/j0/probe_report_wifi.json
```

Pass criteria for J0:

| Check | Expected |
|---|---|
| heartbeat | counter moves; estimated period close to 10 ms |
| echo | `NOT(x)` returned for 0x0000, 0x1234, 0xA5A5, 0xFFFF |
| RTT sample | recorded and labelled `wifi`; a first look only, not a result |

## Typing fewer passwords (optional)

Two one-time settings, made by the bench owner, so that starting OpenPLC and
uploading a program no longer ask for passwords. No password is ever stored
in this repository.

**On the Pi: start and stop OpenPLC without sudo's password.** From the PC:

```powershell
scp pi/allow_openplc_sudo.sh pi5:softplc-lab/pi/
ssh -t pi5 "sudo bash ~/softplc-lab/pi/allow_openplc_sudo.sh"
```

It writes `/etc/sudoers.d/openplc-runtime` (checked with `visudo` before it
goes in place) allowing only `systemctl start` and `systemctl stop` of
`openplc-runtime.service`; every other sudo command still asks. Undo:
`sudo rm /etc/sudoers.d/openplc-runtime`.

**On the PC: save the accounts once, encrypted for your Windows account.**

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools\save_credentials.ps1
```

It asks for the OpenPLC runtime account and the two OPC UA passwords and
writes `%USERPROFILE%\.softplc-pi5-determinism\credentials.clixml`, where
the passwords are encrypted with Windows DPAPI: only this Windows account on
this PC can read them. `tools\with_secrets.ps1 <command>` then runs a bench
command with them in its own environment only, for example:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools\with_secrets.ps1 powershell -NoProfile -ExecutionPolicy Bypass -File tools\upload_plc.ps1 -Project plc\production -PiHost 172.23.213.105 -WithOpcUa
```

Delete the file to forget the accounts; run `save_credentials.ps1` again to
change them.
