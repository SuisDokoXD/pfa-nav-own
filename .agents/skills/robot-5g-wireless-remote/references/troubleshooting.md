# Troubleshooting, Driver Matrix & Fallbacks

## 1. Wi-Fi Card 5 GHz AP Capability Matrix (Linux)

| Chipset / Linux Driver | 5 GHz AP Support | Typical Trap & Fix |
| --- | --- | --- |
| **Realtek Wi-Fi 6** (`rtw89_8852be`, `rtw89_8852ae`, `rtw89_8852ce`) | **Yes (Excellent, up to 33 dBm on ch 149–165)** | Defaults to `country 00` (locks 5 GHz) and `disable_ps_mode=N` (causes 100–150 ms ping spikes). Fix with `ieee80211_regdom=CN` + `/etc/modprobe.d/rtw89.conf` (`disable_ps_mode=Y`, `disable_aspm_l1=Y`, `disable_aspm_l1ss=Y`). |
| **MediaTek Wi-Fi 6** (`mt7921e`, `mt7922`) | **Yes** | Set regulatory domain (`iw reg set CN` / local country) and pick non-DFS channel (36–48 or 149–165). |
| **Qualcomm Atheros** (`ath9k`, `ath10k`, `ath11k`) | **Yes** | Reliable AP support; prefer non-DFS channels 36, 44, 149, 161. |
| **Intel Wi-Fi 6/6E** (`iwlwifi` — AX200/AX201/AX210/AX211) | **No on Linux (LAR `NO-IR` firmware lock)** | Works at full speed as a **5 GHz client**, but AP mode is restricted to 2.4 GHz. **Solution**: run AP on the other machine if it has a non-Intel NIC! |

## 2. Why 2.4 GHz Choked Moonlight (and How to Diagnose It)

Symptoms of 2.4 GHz interference + power-save spikes:
- Moonlight logs hundreds of `Network dropped 1 frame` / `Unrecoverable frame ... waiting for IDR frame`.
- `ping -c 10 -i 0.2 <ip>` shows low minimum (`~1 ms`) but high average (`50–100 ms`) and periodic `120–150 ms` spikes.
- `nmcli -t -f CHAN,SIGNAL,SSID dev wifi list` shows 3–6 overlapping SSIDs on channels 1–6.

Root causes & fixes:
1. **Switch to 5 GHz non-DFS channel** (e.g., ch 149 / `5745 MHz` or ch 48 / `5240 MHz`) by putting the AP on a Realtek/MediaTek/Atheros NIC.
2. **Disable kernel driver power-save** (`rtw89` `disable_ps_mode=Y`), not just NetworkManager's `powersave 2`.
3. **If stuck on 2.4 GHz (both sides Intel `iwlwifi`)**:
   - Scan and explicitly pick the cleanest non-overlapping channel (`1`, `6`, or `11`) via `802-11-wireless.channel 11`.
   - Cap Moonlight to `--1080 --fps 30 --bitrate 6000` (6 Mbps @ 30 fps halves airtime and stays legible for RViz).
   - Or plug a compact **Type-C 5 GHz portable router** (e.g., GL.iNet) into the dev laptop's USB port (power) + Ethernet port (LAN), and connect the robot to the portable router's 5 GHz SSID with a static DHCP lease.

## 3. Headless Ubuntu Desktop + Sunshine Setup on Robot Mini-PC

So the robot boots straight into a streamable desktop with **zero external monitor**:

1. **HDMI dummy plug (4K/1080p EDID emulator)**: plug into the robot mini-PC's HDMI port so the GPU initializes a real virtual display (`1920x1080 @ 60Hz`).
2. **Enable GDM3 auto-login** (`/etc/gdm3/custom.conf`):
   ```ini
   [daemon]
   AutomaticLoginEnable = true
   AutomaticLogin = <robot_username>
   ```
3. **Enable persistent user Sunshine service**:
   ```bash
   sudo loginctl enable-linger <robot_username>
   systemctl --user enable --now sunshine.service
   ```
4. **Verify remote readiness without a monitor**:
   ```bash
   ssh robot-wifi 'pgrep -x gnome-shell >/dev/null && echo GNOME_OK; systemctl --user is-active sunshine.service'
   ```

## 4. Moonlight Recommended Stream Flags

- **Direct 5 GHz AP (`10.42.1.151`, ping ~2 ms)**:
  ```bash
  moonlight-qt --1080 --fps 60 --bitrate 15000 --display-mode windowed --absolute-mouse stream 10.42.1.151 Desktop
  ```
- **Gigabit Ethernet (`10.42.0.151`, ping ~0.15 ms)**:
  ```bash
  moonlight-qt --1080 --fps 60 --bitrate 25000 --display-mode windowed --absolute-mouse stream 10.42.0.151 Desktop
  ```
- **Fallback 2.4 GHz AP**:
  ```bash
  moonlight-qt --1080 --fps 30 --bitrate 6000 --display-mode windowed --absolute-mouse stream 10.42.1.151 Desktop
  ```
- Note: Sunshine pairs by **client certificate + host UUID**, not IP address. Once paired over Ethernet, Moonlight connects to the wireless IP with zero re-pairing.

## 5. Preserving Dev Laptop Internet While Controlling the Robot

Because the dev laptop's `robot-5g` Wi-Fi profile sets `ipv4.never-default yes`:
- Connecting a phone via **USB tethering** to the dev laptop provides internet (`default` route on `usb0`/`enx...`), while `wlp0s20f3` simultaneously maintains the 5 GHz link to `10.42.1.151`.
- When you finish wireless testing and want to return `wlp0s20f3` to normal Wi-Fi:
  ```bash
  nmcli connection down robot-5g
  nmcli connection up "<your-normal-wifi>"
  ```
