#!/bin/bash
# robot_wifi_setup.sh <sudo-password>  - runs ON a robot host (not in the container). Copied and run by hand from the
# laptop (2026-10-14). Makes the robot's Wi-Fi steady for the VDA 5050 fleet:
#   * power save OFF now (iw) and on every connect (NetworkManager connection "fleet": 802-11-wireless.powersave 2)
#   * regulatory domain India now (iw reg set IN) and at boot (cfg80211 ieee80211_regdom=IN) - in the default
#     "world" domain (00) every 5 GHz channel is passive-scan only, so the robot hardly ever uses 5 GHz
#   * boot service wifi-regdom-in.service re-applies the country at every boot
#   * auto-connect ONLY to the fleet Wi-Fi (other saved profiles kept, auto-connect off)
# The band stays AUTOMATIC on purpose: 5 GHz where it is strong, 2.4 GHz where range is the problem.
P="$1"
W=$(iw dev | awk '/Interface/{print $2; exit}')
s() { echo "$P" | sudo -S -p '' "$@"; }
s nmcli connection modify fleet 802-11-wireless.powersave 2
s iw dev "$W" set power_save off
s iw reg set IN
# Files are written as the user to a temp file and then installed with sudo: piping content into `sudo -S tee`
# does not work - sudo reads the password from that same stdin and tee gets nothing (left EMPTY files, 2026-10-14).
put() {   # put <path> <line>...
  local dst=$1 t; shift; t=$(mktemp); printf '%s\n' "$@" > "$t"; s install -m 644 "$t" "$dst"; rm -f "$t"
}
put /etc/modprobe.d/cfg80211-regdom.conf "options cfg80211 ieee80211_regdom=IN"
# The modprobe option alone may not survive a reboot (cfg80211 can be loaded from the initramfs before /etc is
# read): a boot service sets the country once the system is up.
put /etc/systemd/system/wifi-regdom-in.service '[Unit]' \
  'Description=Wi-Fi regulatory domain India (VDA 5050 fleet; 5 GHz usable, band stays automatic)' \
  'After=network-pre.target' 'Before=network-online.target' '' '[Service]' 'Type=oneshot' \
  "ExecStart=$(command -v iw) reg set IN" 'RemainAfterExit=yes' '' '[Install]' 'WantedBy=multi-user.target'
# Fleet Wi-Fi ONLY: "fleet" always preferred and retried forever; every other saved Wi-Fi profile (old "Fleet",
# "Fleet 1", phone hotspots, KLE_Tech, ...) no longer auto-connects - a router blip must never move the robot to
# another network (it would vanish from the FMS). Profiles are kept (undo: nmcli connection modify <name> connection.autoconnect yes).
s nmcli connection modify fleet connection.autoconnect yes connection.autoconnect-priority 100 connection.autoconnect-retries 0
nmcli -t -f NAME,TYPE connection show | awk -F: '$2 == "802-11-wireless" && $1 != "fleet" {print $1}' | while IFS= read -r c; do
  s nmcli connection modify "$c" connection.autoconnect no
done
s systemctl daemon-reload
s systemctl unmask wifi-regdom-in.service >/dev/null 2>&1
s systemctl enable --now wifi-regdom-in.service >/dev/null 2>&1
sleep 3
echo "if=$W $(iw dev "$W" get power_save) nm_powersave=$(nmcli -g 802-11-wireless.powersave connection show fleet)" \
     "$(iw reg get | grep -m1 -oE 'country [A-Z0-9]+') $(iw dev "$W" link | grep -oE 'freq: [0-9]+|signal: -?[0-9]+ dBm' | tr '\n' ' ')"
echo "boot service: $(systemctl is-enabled wifi-regdom-in.service 2>/dev/null)"
echo "wifi profiles: $(nmcli -t -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY connection show | awk -F: '$2 == "802-11-wireless" {printf "%s(%s,%s) ", $1, $3, $4}')"
