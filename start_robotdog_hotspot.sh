#!/usr/bin/env bash
set -euo pipefail

# Switch wlan0 from client Wi-Fi mode to hostapd AP mode.
IFACE="wlan0"
HOSTAPD_SSID="RobotDog-7de6"

if ! command -v nmcli >/dev/null 2>&1; then
  echo "Error: nmcli not found. Install NetworkManager first." >&2
  exit 1
fi

if ! command -v systemctl >/dev/null 2>&1; then
  echo "Error: systemctl not found." >&2
  exit 1
fi

if [[ "${EUID}" -ne 0 ]]; then
  echo "Please run as root: sudo ./start_robotdog_hotspot.sh" >&2
  exit 1
fi

echo "[1/4] Disconnect active infrastructure Wi-Fi on ${IFACE} (if any)..."
active_wifi_names=$(nmcli -t -f NAME,TYPE,DEVICE connection show --active \
  | awk -F: -v iface="${IFACE}" '$2=="wifi" && $3==iface {print $1}')

if [[ -n "${active_wifi_names}" ]]; then
  while IFS= read -r conn_name; do
    [[ -z "${conn_name}" ]] && continue
    mode=$(nmcli -g 802-11-wireless.mode connection show "${conn_name}" 2>/dev/null || true)
    if [[ "${mode}" == "infrastructure" ]]; then
      echo "  - Disconnecting ${conn_name}"
      nmcli connection down "${conn_name}" || true
    fi
  done <<< "${active_wifi_names}"
else
  echo "  - No active Wi-Fi connection on ${IFACE}"
fi

echo "[2/4] Prevent NetworkManager from re-attaching ${IFACE} as client..."
nmcli device set "${IFACE}" managed no || true

echo "[3/4] Start/restart hostapd..."
systemctl restart hostapd

echo "[4/4] Verify hotspot status..."
service_state=$(systemctl is-active hostapd || true)
mode=$(iw dev "${IFACE}" info 2>/dev/null | awk '/type/ {print $2}' || true)
ssid=$(grep -E '^ssid=' /etc/hostapd/hostapd.conf 2>/dev/null | head -n1 | cut -d'=' -f2- || true)

echo "hostapd state: ${service_state}"
echo "${IFACE} mode: ${mode:-unknown}"
echo "hostapd ssid: ${ssid:-unknown}"

if [[ "${service_state}" != "active" ]]; then
  echo "Failed: hostapd is not active." >&2
  exit 2
fi

if [[ -n "${ssid}" && "${ssid}" != "${HOSTAPD_SSID}" ]]; then
  echo "Warning: hostapd SSID is ${ssid}, expected ${HOSTAPD_SSID}." >&2
fi

echo "Done. Hotspot startup flow completed."
