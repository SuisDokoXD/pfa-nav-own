---
name: robot-5g-wireless-remote
description: >-
  Set up ultra-low-latency, fixed-IP 5 GHz direct wireless SSH and Sunshine/Moonlight
  remote desktop between a development laptop and a headless Ubuntu robot computer
  without any external router or tether cable. Use this skill when the user wants to
  replace unstable phone hotspots, eliminate Ethernet tethers during robot driving/spinning
  tests, fix laggy Wi-Fi remote desktop (2.4 GHz congestion or rtw89 power-save spikes),
  or configure dual-subnet wired + 5 GHz wireless robot debugging.
---

# Robot 5 GHz Direct Wireless Remote Control (Zero-Router, Fixed-IP)

This skill establishes a dual-channel, non-conflicting network architecture between a **dev laptop (Host 1)** and a **headless Ubuntu robot mini-PC (Host 2)**:

| Channel | Dev Laptop (Host 1) | Robot Mini-PC (Host 2) | Purpose |
| --- | --- | --- | --- |
| Direct Ethernet (optional) | `10.42.0.1/24` | `10.42.0.151/24` | Fast code sync, incremental builds, pulling large rosbags |
| Direct 5 GHz Wi-Fi AP | `10.42.1.1/24` (`never-default`) | `10.42.1.151/24` (AP host) | Untethered driving/spinning, SSH, 1080p 60fps Moonlight RViz |

## Core Principle (Why Reversing the AP Role Works)

1. **Avoid phone hotspots**: Android/iOS hotspots randomize subnets on every toggle and prevent static IP assignment.
2. **Check which NIC supports 5 GHz AP**: Many dev laptops use Intel `iwlwifi` (AX201/AX211), whose Linux driver enforces LAR (`NO-IR`) and restricts AP mode to congested 2.4 GHz. Many robot mini-PCs use Realtek (`rtw89_8852be`), MediaTek (`mt7921e`), or Atheros cards that unlock **full-power 5 GHz AP (e.g., ch 149 / 5745 MHz)** once regulatory domain is set (`CN` / local country).
3. **Make the robot the 5 GHz AP**:
   - The robot broadcasts a dedicated 5 GHz SSID (e.g., `ROBOT-5G`) on boot with a fixed static IP (`10.42.1.151/24`).
   - Seeing the SSID on the dev laptop immediately proves the robot booted—no external monitor needed.
   - The dev laptop connects as a normal 5 GHz Wi-Fi client (`10.42.1.1/24`) with `ipv4.never-default yes`, so a secondary uplink (such as phone USB tethering) keeps internet working simultaneously.
4. **Keep heavy ROS 2 traffic local on the robot**: Run Point-LIO, Nav2, RViz2, and `ros2 bag record` locally on the robot; stream only compressed H.264/HEVC desktop video via **Sunshine (robot) → Moonlight (dev laptop)** (~10–15 Mbps). Never stream raw LiDAR PointCloud2 over Wi-Fi.

## Pre-Flight Safety Rules

- **NEVER switch the dev laptop's active Wi-Fi interface before checking `ip route`**: if that Wi-Fi interface is the laptop's only internet uplink, switching it will disconnect active cloud/AI sessions. Ask the user to either connect phone USB tethering to the dev laptop first, or apply the robot configuration over Ethernet first and let the user switch Wi-Fi locally.
- **Keep wired and wireless subnets strictly separate** (`10.42.0.0/24` vs `10.42.1.0/24`) so plugging in Ethernet while wireless is active never creates routing conflicts.

## Step-by-Step Procedure

### Step 1: Probe Hardware, Drivers, and Spectrum

Run the diagnostic script on the robot (or locally) to identify Wi-Fi drivers, 5 GHz AP availability, power-save traps, and quiet channels:

```bash
bash scripts/diagnose_wireless_link.sh
```

Decision tree based on output:
- **Robot NIC unlocks 5 GHz AP** (e.g., Realtek `rtw89`, MediaTek `mt7921`, Atheros — no `no-IR` after setting regulatory domain): proceed with **Step 2 (Robot 5 GHz AP)** — best performance (~1–3 ms ping, 0 drops @ 1080p 60fps 15 Mbps).
- **Both NICs are Intel `iwlwifi` (5 GHz AP blocked by LAR)**: see [Troubleshooting & Fallbacks](./references/troubleshooting.md) for clean 2.4 GHz empty-channel tuning (1080p 30fps 6–8 Mbps) or Type-C portable 5 GHz router setup.

### Step 2: Configure the Robot as a Persistent 5 GHz AP

Run [setup_robot_5g_ap.sh](./scripts/setup_robot_5g_ap.sh) on the robot (e.g., over Ethernet SSH during initial setup):

```bash
sudo bash scripts/setup_robot_5g_ap.sh \
  --ssid ROBOT-5G \
  --psk '<strong-wpa2-passphrase>' \
  --ip 10.42.1.151/24 \
  --channel 149 \
  --regdom CN
```

What this script does:
1. Persists regulatory domain in `/etc/modprobe.d/cfg80211-regdom.conf` and applies `iw reg set <REGDOM>` immediately.
2. If Realtek `rtw89` is detected, writes `/etc/modprobe.d/rtw89.conf` (`disable_ps_mode=Y`, `disable_aspm_l1=Y`, `disable_aspm_l1ss=Y`) to eliminate periodic 100–150 ms ping spikes.
3. Creates a high-priority (`autoconnect-priority 100`), WPA2-AES (`rsn`/`ccmp`), power-save-disabled (`powersave 2`) 5 GHz AP profile with fixed IP `10.42.1.151/24`.
4. Checks headless desktop prerequisites (GDM3 `AutomaticLoginEnable=true`, HDMI dummy plug reminder, Sunshine user service linger).

### Step 3: Configure the Dev Laptop Client & SSH Aliases

Run [setup_dev_client.sh](./scripts/setup_dev_client.sh) on the dev laptop:

```bash
bash scripts/setup_dev_client.sh \
  --ssid ROBOT-5G \
  --psk '<same-wpa2-passphrase>' \
  --dev-ip 10.42.1.1/24 \
  --robot-ip 10.42.1.151 \
  --robot-user <robot_username>
```

What this script does:
1. Creates a non-autoconnect Wi-Fi client profile (`autoconnect no`) with static IP `10.42.1.1/24`, `powersave 2`, and **`ipv4.never-default yes`** so connecting to the robot never hijacks internet traffic (e.g., USB phone tethering).
2. Adds clean `Host robot-eth` and `Host robot-wifi` aliases to `~/.ssh/config`.
3. Does **not** activate the profile automatically unless `--connect` is explicitly passed.

### Step 4: Connect and Launch Wireless Moonlight

1. Connect the dev laptop to the robot's 5 GHz AP (only after ensuring another uplink exists if internet is needed):
   ```bash
   nmcli connection up robot-5g
   ```
2. Stream the robot desktop directly over the fixed wireless IP (paired once by host certificate—no re-pairing needed between wired and wireless IPs):
   ```bash
   moonlight-qt --1080 --fps 60 --bitrate 15000 --display-mode windowed --absolute-mouse stream 10.42.1.151 Desktop
   ```
   *(Replace `moonlight-qt` with your Moonlight AppImage path if installed as AppImage.)*

## Verification Checklist

All five checks must pass before unplugging Ethernet for live untethered driving:

1. **5 GHz AP mode active on robot**:
   `iw dev <robot_wifi_iface> info` reports `type AP`, `channel 149 (5745 MHz)` (or chosen 5 GHz channel), non-zero `txpower`.
2. **Low latency & zero packet loss**:
   `ping -c 15 -i 0.1 10.42.1.151` achieves **avg < 5 ms**, **max < 15 ms**, **0% packet loss**.
3. **Passwordless SSH works over wireless**:
   `ssh robot-wifi 'hostname && ip -4 -o addr show dev <robot_wifi_iface>'` returns `10.42.1.151/24`.
4. **Zero dropped frames in Moonlight**:
   Streaming `10.42.1.151 Desktop` shows `0` occurrences of `Network dropped` in Moonlight logs while dragging a window.
5. **Dev laptop internet preserved** (when using USB tethering):
   `ip route` confirms `default` still points to the USB/uplink interface, NOT `10.42.1.x`.

## Competition & Field Safety Notes

- **Detached execution**: Launch navigation and `ros2 bag record` inside `tmux` or `setsid` on the robot so momentary Wi-Fi occlusion (e.g., entering a tunnel) never sends `SIGHUP` to running robot nodes.
- **Physical e-stop first**: Always keep the hardware RC transmitter in hand during untethered tests; never rely on wireless remote desktop as the sole emergency stop.
- **Match rules compliance**: Before official RoboMaster / competition inspection where onboard Wi-Fi must be disabled, run `sudo nmcli radio wifi off` on the robot.

## References

- [Troubleshooting, Driver Matrix & Fallbacks](./references/troubleshooting.md)
