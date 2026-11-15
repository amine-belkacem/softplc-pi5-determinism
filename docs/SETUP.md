# Bench setup (J0)

How the bench is wired and how OpenPLC Runtime v4 gets onto the Pi. Every
step here was written to be replayed from scratch on a fresh SD card.

## 1. Hardware and network

```
PC (Windows)  192.168.50.1/24  ── direct Ethernet cable ──  Raspberry Pi 5  192.168.50.2/24
```

- **Direct cable, no switch, no Wi-Fi on the measurement link.** Wi-Fi
  latency spreads over milliseconds, which would drown the effect I want to
  measure. The Pi keeps Wi-Fi for internet access during installs only.
- No gateway on the lab link, so it never carries internet traffic.

### PC side (Windows)

Settings → Network & internet → Ethernet → IP assignment → Edit → Manual,
IPv4: address `192.168.50.1`, mask `255.255.255.0`, no gateway, no DNS.

### Pi side (Raspberry Pi OS, NetworkManager)

```bash
sudo nmcli con add type ethernet ifname eth0 con-name softplc-lab \
     ipv4.method manual ipv4.addresses 192.168.50.2/24 ipv6.method disabled
sudo nmcli con up softplc-lab
ping -c 3 192.168.50.1
```

To remove it later: `sudo nmcli con delete softplc-lab`.

## 2. Back up the SD card first

This Pi is shared with other projects. Before installing anything, take a
full image of the card (power off, card into the PC, "Read" with Win32 Disk
Imager or an equivalent tool). The installer below also stores a text
snapshot of the system state before and after, in `results/j0/`.

## 3. Install OpenPLC Runtime v4 (pinned)

Copy this repository to the Pi (git clone, or a USB key), then:

```bash
bash pi/install_openplc_runtime.sh
```

What it does, in order:

1. checks it runs on 64-bit ARM, as a normal user;
2. saves `results/j0/pi_system_before_install.txt` (kernel, governor, clocks...);
3. clones `Autonomy-Logic/openplc-runtime` and checks out **v4.3.2**, then
   refuses to continue if the tag does not resolve to commit `9fb5e1a`;
4. runs upstream `sudo ./install.sh --native` (source build, log in
   `results/j0/openplc_install.log`);
5. **disables the upstream systemd service**, which is installed with
   `Restart=always` and enabled at boot. I start it on purpose instead:

```bash
bash pi/plc_on.sh     # start the runtime for a session
bash pi/plc_off.sh    # stop it before benchmarking anything else on this Pi
```

Why v4 and not v3: OpenPLC v3 was archived in April 2026 with an end-of-life
notice. v4 also has what this project needs out of the box: a C core with
SCHED_FIFO tasks, per-task scan statistics, and Modbus slave, Modbus master
and OPC UA plugins.

Why a source build and not the Docker one-liner: the scan-cycle
instrumentation planned for J5 patches the C core, so I need a tree I can
rebuild.

## 4. Load the J0 program

The v4 runtime has no web page: programs are compiled and uploaded by
OpenPLC Editor v4 on the PC.

1. Install OpenPLC Editor v4 on the PC (release page of
   `Autonomy-Logic/openplc-editor`).
2. New project, one task `MainTask` at **10 ms**, one ST POU with the content
   of `plc/heartbeat/heartbeat_fb.st` and `plc/heartbeat/heartbeat_main.st`.
3. Enable the Modbus TCP server (slave) in the project's device settings.
   *To confirm on the first run:* upstream ships every plugin disabled in
   `plugins.conf`. If the server does not answer on port 502 after upload,
   check `plugins.conf` in the runtime directory on the Pi and the runtime log
   (`sudo journalctl -u openplc-runtime -f`).
4. Connect the editor to `192.168.50.2`, upload, start the PLC.

## 5. Check it from the PC

```bash
python -m softplc_lab.modbus_probe 192.168.50.2 --out results/j0/probe_report.json
```

Pass criteria for J0:

| Check | Expected |
|---|---|
| heartbeat | counter moves; estimated period close to 10 ms |
| echo | `NOT(x)` returned for 0x0000, 0x1234, 0xA5A5, 0xFFFF |
| RTT sample | recorded (first look only: it includes Windows and Python jitter) |
