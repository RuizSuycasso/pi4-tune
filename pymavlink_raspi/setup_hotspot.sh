#!/usr/bin/env bash
# Bien Pi thanh diem phat WiFi (NetworkManager, Raspberry Pi OS Bookworm). Pi se co dia chi 10.42.0.1.
# Dung:  ./setup_hotspot.sh <ten WiFi> <mat khau >= 8 ky tu> [bg|a]
#        bg = 2,4 GHz (xa hon)   a = 5 GHz (dung khi tay dieu khien RC chay 2,4 GHz de tranh nhieu)
# CHU Y: neu dang SSH qua WiFi thi ket noi se rot ngay khi lenh chay; hay noi lai vao WiFi moi cua Pi.
set -e
SSID="${1:?Thieu ten WiFi}"
PASS="${2:?Thieu mat khau}"
BAND="${3:-bg}"
[ "${#PASS}" -ge 8 ] || { echo "Mat khau phai tu 8 ky tu"; exit 1; }
[ "$BAND" = bg ] || [ "$BAND" = a ] || { echo "Bang tan phai la bg hoac a"; exit 1; }

sudo nmcli connection delete uav-hotspot >/dev/null 2>&1 || true
sudo nmcli connection add type wifi ifname wlan0 con-name uav-hotspot ssid "$SSID" \
    connection.autoconnect yes connection.autoconnect-priority 100 \
    802-11-wireless.mode ap 802-11-wireless.band "$BAND" \
    ipv4.method shared ipv4.addresses 10.42.0.1/24 \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS"
sudo nmcli connection up uav-hotspot
echo "Da phat WiFi '$SSID'. Noi may mat dat vao WiFi nay roi mo http://10.42.0.1:8080"
echo "Tat hotspot (tro lai WiFi thuong): sudo nmcli connection delete uav-hotspot"
