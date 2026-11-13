#!/usr/bin/env bash
set -euo pipefail

# =========================
# Fixed settings
# =========================
IFACE="wlan0"
UPLINK_IFACE="eth0"
# Client 模式要連的 Wi-Fi
# - CLIENT_SSID：要連的 Wi-Fi 名稱
# - CLIENT_PASSWORD：該 Wi-Fi 的密碼（8~63 字元）
#   留空 = 不修改密碼，沿用 NetworkManager 裡已存的設定
# 可以在 AP 模式下改好，下次執行 client 時會自動建立/更新連線設定再連線
#
# 密碼等私密設定放在同資料夾的 hotspot.env（不進 git），範本見 hotspot.env.example
HOTSPOT_ENV_FILE="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/hotspot.env"
if [[ -f "$HOTSPOT_ENV_FILE" ]]; then
  # shellcheck source=/dev/null
  source "$HOTSPOT_ENV_FILE"
fi
CLIENT_SSID="${CLIENT_SSID:-QADIR01}"
CLIENT_PASSWORD="${CLIENT_PASSWORD:22984178}"
CLIENT_PROFILE="${CLIENT_SSID}"

# 從 wlan0 MAC address 取中間四碼（第5-8碼，去除冒號，大寫）
# 例如 MAC 2c:cf:67:63:85:80 → 取 6763 → SSID: QADIR-6763
_MAC_RAW="$(cat /sys/class/net/${IFACE}/address 2>/dev/null | tr -d ':' | tr '[:lower:]' '[:upper:]')"
_MAC_MID4="${_MAC_RAW:4:4}"
AP_PROFILE_NAME="qadir-${_MAC_MID4}"
SSID="QADIR-${_MAC_MID4}"

# AP 熱點密碼：由 hotspot.env 的 PASSWORD 設定（8~63 字元）
PASSWORD="${PASSWORD:-}"
CHANNEL="6"
IPV4_SUBNET="192.168.5.1/24"
SUBNET_CIDR="192.168.5.0/24"
DHCP_RANGE_START="192.168.5.50"
DHCP_RANGE_END="192.168.5.200"
DHCP_LEASE="12h"

HOSTAPD_CONF="/etc/hostapd/hostapd-${IFACE}.conf"
DNSMASQ_CONF="/etc/dnsmasq.d/hotspot-${IFACE}.conf"
MODE_FILE="/etc/default/hotspot-mode"
BOOT_SERVICE="hotspot-mode.service"
NM_UNMANAGED_CONF="/etc/NetworkManager/conf.d/90-hotspot-unmanaged-${IFACE}.conf"

SCRIPT_PATH="$(readlink -f "$0")"

log()  { echo "[INFO] $*"; }
warn() { echo "[WARN] $*" >&2; }
err()  { echo "[ERR ] $*" >&2; exit 1; }

usage() {
  cat <<EOF
用法：sudo bash $0 <command> [mode]

commands:
  ap                 切到 AP 模式（hostapd + dnsmasq）
  client             切到 Client 模式（NetworkManager）
  status             顯示目前模式與服務狀態
  set-boot ap        設定開機自動進 AP 模式
  set-boot client    設定開機自動進 Client 模式
  boot-apply         開機服務呼叫：依 MODE_FILE 套用模式
EOF
}

require_root() {
  if [[ "${EUID}" -ne 0 ]]; then
    err "請用 sudo 執行：sudo bash $0 <command>"
  fi
}

ensure_nm_running() {
  if ! command -v nmcli >/dev/null 2>&1; then
    log "找不到 nmcli，嘗試安裝 network-manager..."
    apt-get update -y && apt-get install -y network-manager || err "安裝 network-manager 失敗"
  fi
  if ! systemctl is-active NetworkManager >/dev/null 2>&1; then
    log "NetworkManager 未啟動，正在啟用並啟動..."
    systemctl enable NetworkManager
    systemctl start NetworkManager
    sleep 3
  fi
  if systemctl is-enabled dhcpcd >/dev/null 2>&1; then
    log "停用 dhcpcd 避免與 NetworkManager 衝突"
    systemctl disable dhcpcd
    systemctl stop dhcpcd 2>/dev/null || true
  fi
}

require_base_cmds() {
  local missing=0
  for c in nmcli iw ip systemctl; do
    if ! command -v "$c" >/dev/null 2>&1; then
      warn "找不到指令：$c"
      missing=1
    fi
  done
  (( missing == 0 )) || err "缺少必要指令，請先安裝後再試"
}

require_ap_cmds() {
  local missing=()
  local c
  for c in hostapd dnsmasq sysctl iptables; do
    if ! command -v "$c" >/dev/null 2>&1; then
      warn "找不到指令：$c"
      missing+=("$c")
    fi
  done

  if (( ${#missing[@]} == 0 )); then
    return 0
  fi

  log "AP 模式缺少必要指令，嘗試自動安裝套件..."
  apt-get update -y || err "apt update 失敗，請確認網路後重試"
  apt-get install -y hostapd dnsmasq iptables || err "自動安裝 AP 套件失敗，請手動安裝後再試"

  for c in hostapd dnsmasq sysctl iptables; do
    command -v "$c" >/dev/null 2>&1 || err "安裝後仍找不到指令：$c"
  done

  log "AP 套件安裝完成"
}

wait_for_nm_iface() {
  local retries="${1:-30}"
  local delay="${2:-1}"
  local i
  for ((i=1; i<=retries; i++)); do
    if nmcli -t -f DEVICE device status | grep -Fxq "$IFACE"; then
      return 0
    fi
    sleep "$delay"
  done
  return 1
}

wait_for_nm_managed_iface() {
  local retries="${1:-30}"
  local delay="${2:-1}"
  local i
  for ((i=1; i<=retries; i++)); do
    if nmcli -t -f DEVICE device status | grep -Fxq "$IFACE" && ! iface_is_nm_unmanaged; then
      return 0
    fi
    sleep "$delay"
  done
  return 1
}

wait_for_iface_exists() {
  local retries="${1:-30}"
  local delay="${2:-1}"
  local i
  for ((i=1; i<=retries; i++)); do
    if iface_exists; then
      return 0
    fi
    sleep "$delay"
  done
  return 1
}

iface_exists() {
  ip link show "$IFACE" >/dev/null 2>&1
}

check_ap_capability() {
  iw list | grep -A 20 "Supported interface modes" | grep -qE '^[[:space:]]+\* AP$'
}

remove_legacy_units() {
  for svc in hotspot-autostart.service hotspot-seq.service; do
    if systemctl list-unit-files --type=service | grep -q "^${svc}"; then
      systemctl disable --now "$svc" || true
      rm -f "/etc/systemd/system/${svc}"
    fi
  done
}

write_hostapd_conf() {
  local country
  country="$(awk -F= '/^country=/{print $2; exit}' /etc/wpa_supplicant/wpa_supplicant.conf 2>/dev/null || true)"
  country="${country:-US}"
  mkdir -p /etc/hostapd
  cat > "$HOSTAPD_CONF" <<HOSTAPDEOF
interface=${IFACE}
driver=nl80211
ssid=${SSID}
hw_mode=g
channel=${CHANNEL}
ieee80211n=1
wmm_enabled=1
country_code=${country}
auth_algs=1
wpa=2
wpa_key_mgmt=WPA-PSK
wpa_pairwise=CCMP
rsn_pairwise=CCMP
wpa_passphrase=${PASSWORD}
HOSTAPDEOF
}

write_dnsmasq_conf() {
  cat > "$DNSMASQ_CONF" <<DNSMASQEOF
interface=${IFACE}
bind-interfaces
dhcp-range=${DHCP_RANGE_START},${DHCP_RANGE_END},${DHCP_LEASE}
dhcp-option=3,192.168.5.1
dhcp-option=6,1.1.1.1,8.8.8.8
DNSMASQEOF
}

install_boot_service() {
  local svc_path="/etc/systemd/system/${BOOT_SERVICE}"
  cat > "$svc_path" <<SVCEOF
[Unit]
Description=Apply configured Wi-Fi mode (ap/client) on boot
After=NetworkManager.service network-online.target
Wants=network-online.target
Requires=NetworkManager.service
StartLimitIntervalSec=0

[Service]
Type=oneshot
ExecStart=/usr/bin/bash ${SCRIPT_PATH} boot-apply
RemainAfterExit=yes
TimeoutStartSec=180
Restart=on-failure
RestartSec=8

[Install]
WantedBy=multi-user.target
SVCEOF
  systemctl daemon-reload
  systemctl enable "$BOOT_SERVICE"
}

ensure_boot_mode_file() {
  if [[ ! -f "$MODE_FILE" ]]; then
    echo "BOOT_MODE=client" > "$MODE_FILE"
  fi
}

set_nm_unmanaged_for_ap() {
  mkdir -p /etc/NetworkManager/conf.d
  cat > "$NM_UNMANAGED_CONF" <<NMEOF
[keyfile]
unmanaged-devices=interface-name:${IFACE}
NMEOF
}

clear_nm_unmanaged_for_ap() {
  if [[ -f "$NM_UNMANAGED_CONF" ]]; then
    rm -f "$NM_UNMANAGED_CONF"
    return 0
  fi
  return 1
}

restart_nm_and_wait() {
  systemctl restart NetworkManager
  local i=0
  until systemctl is-active NetworkManager >/dev/null 2>&1; do
    sleep 1
    (( ++i >= 15 )) && err "等待 NetworkManager 重新啟動逾時"
  done
  sleep 2
}

iface_is_nm_unmanaged() {
  nmcli -t -f DEVICE,STATE device status 2>/dev/null | grep -Fxq "${IFACE}:unmanaged"
}

set_boot_mode() {
  local mode="$1"
  if [[ "$mode" != "ap" && "$mode" != "client" ]]; then
    err "set-boot 只接受 ap 或 client"
  fi
  if [[ "$mode" == "ap" ]]; then
    set_nm_unmanaged_for_ap
  else
    clear_nm_unmanaged_for_ap || true
  fi
  echo "BOOT_MODE=$mode" > "$MODE_FILE"
  install_boot_service
  log "已設定開機模式：$mode"
}

apply_nat_rules() {
  iptables -t nat -C POSTROUTING -s "$SUBNET_CIDR" -o "$UPLINK_IFACE" -j MASQUERADE 2>/dev/null || \
    iptables -t nat -A POSTROUTING -s "$SUBNET_CIDR" -o "$UPLINK_IFACE" -j MASQUERADE
  iptables -C FORWARD -i "$UPLINK_IFACE" -o "$IFACE" -m state --state RELATED,ESTABLISHED -j ACCEPT 2>/dev/null || \
    iptables -A FORWARD -i "$UPLINK_IFACE" -o "$IFACE" -m state --state RELATED,ESTABLISHED -j ACCEPT
  iptables -C FORWARD -i "$IFACE" -o "$UPLINK_IFACE" -j ACCEPT 2>/dev/null || \
    iptables -A FORWARD -i "$IFACE" -o "$UPLINK_IFACE" -j ACCEPT
}

remove_nat_rules() {
  iptables -t nat -D POSTROUTING -s "$SUBNET_CIDR" -o "$UPLINK_IFACE" -j MASQUERADE 2>/dev/null || true
  iptables -D FORWARD -i "$UPLINK_IFACE" -o "$IFACE" -m state --state RELATED,ESTABLISHED -j ACCEPT 2>/dev/null || true
  iptables -D FORWARD -i "$IFACE" -o "$UPLINK_IFACE" -j ACCEPT 2>/dev/null || true
}

stop_ap_stack() {
  systemctl stop hostapd || true
  systemctl stop dnsmasq || true
  pkill -f "hostapd ${HOSTAPD_CONF}" >/dev/null 2>&1 || true
}

switch_to_ap() {
  log "切換到 AP 模式（hostapd + dnsmasq）"
  log "SSID：${SSID}"
  wait_for_iface_exists 45 1 || err "找不到網卡介面：$IFACE"
  check_ap_capability || err "此 Wi-Fi 裝置/驅動不支援 AP mode"
  local pass_len
  pass_len=${#PASSWORD}
  if (( pass_len < 8 || pass_len > 63 )); then
    err "Wi-Fi 密碼長度必須介於 8 到 63"
  fi
  systemctl is-active NetworkManager >/dev/null 2>&1 || err "NetworkManager 沒有啟動"
  wait_for_nm_iface 30 1 || err "NetworkManager 尚未偵測到介面：$IFACE"
  remove_legacy_units
  write_hostapd_conf
  write_dnsmasq_conf
  nmcli connection down "$CLIENT_PROFILE" >/dev/null 2>&1 || true
  nmcli device disconnect "$IFACE" >/dev/null 2>&1 || true
  nmcli device set "$IFACE" managed no >/dev/null 2>&1 || true
  sleep 2
  stop_ap_stack
  ip link set "$IFACE" down
  ip addr flush dev "$IFACE"
  ip addr add "$IPV4_SUBNET" dev "$IFACE"
  ip link set "$IFACE" up
  sysctl -w net.ipv4.ip_forward=1 >/dev/null
  apply_nat_rules
  systemctl unmask hostapd >/dev/null 2>&1 || true
  systemctl restart dnsmasq
  hostapd "$HOSTAPD_CONF" -B
  log "AP 模式啟用完成"
  log "IP：192.168.5.1"
}

ensure_client_profile() {
  [[ -n "$CLIENT_PASSWORD" ]] || return 0
  local pass_len=${#CLIENT_PASSWORD}
  if (( pass_len < 8 || pass_len > 63 )); then
    err "CLIENT_PASSWORD 長度必須介於 8 到 63"
  fi
  if nmcli -t -f NAME connection show | grep -Fxq "$CLIENT_PROFILE"; then
    log "更新 Client profile：$CLIENT_PROFILE（SSID：$CLIENT_SSID）"
  else
    log "建立 Client profile：$CLIENT_PROFILE（SSID：$CLIENT_SSID）"
    nmcli connection add type wifi ifname "$IFACE" con-name "$CLIENT_PROFILE" ssid "$CLIENT_SSID" >/dev/null \
      || err "建立 Client profile 失敗"
  fi
  nmcli connection modify "$CLIENT_PROFILE" \
    802-11-wireless.ssid "$CLIENT_SSID" \
    wifi-sec.key-mgmt wpa-psk \
    wifi-sec.psk "$CLIENT_PASSWORD" \
    connection.autoconnect yes \
    || err "更新 Client profile 失敗"
}

switch_to_client() {
  log "切換到 Client 模式（NetworkManager）"
  wait_for_iface_exists 60 1 || err "找不到網卡介面：$IFACE"
  local unmanaged_conf_removed=0
  if clear_nm_unmanaged_for_ap; then
    unmanaged_conf_removed=1
    log "已移除 NetworkManager unmanaged 設定：$NM_UNMANAGED_CONF"
  fi
  local ap_was_running=0
  systemctl is-active hostapd >/dev/null 2>&1 && ap_was_running=1
  stop_ap_stack
  remove_nat_rules
  ip link set "$IFACE" down
  ip addr flush dev "$IFACE"
  ip link set "$IFACE" up
  if (( ap_was_running || unmanaged_conf_removed )); then
    log "重新啟動 NetworkManager 以套用 managed 狀態"
    restart_nm_and_wait
  fi
  nmcli device set "$IFACE" managed yes
  if iface_is_nm_unmanaged; then
    log "NetworkManager 仍顯示 $IFACE unmanaged，再重新載入一次"
    restart_nm_and_wait
    nmcli device set "$IFACE" managed yes
  fi
  wait_for_nm_managed_iface 30 1 || err "NetworkManager 尚未重新接管介面：$IFACE"
  ensure_client_profile

  local target_profile=""
  local retries=10
  local i
  local profile_name
  local profile_type
  local profile_ssid
  for ((i=1; i<=retries; i++)); do
    if nmcli -t -f NAME connection show | grep -Fxq "$CLIENT_PROFILE"; then
      target_profile="$CLIENT_PROFILE"
      break
    fi

    # 若 profile 名稱不是 SSID（例如 preconfigured），改用 profile 的 SSID 來匹配。
    while IFS= read -r profile_name; do
      [[ -n "$profile_name" ]] || continue
      profile_type="$(nmcli -g connection.type connection show "$profile_name" 2>/dev/null || true)"
      [[ "$profile_type" == "802-11-wireless" ]] || continue

      profile_ssid="$(nmcli -g 802-11-wireless.ssid connection show "$profile_name" 2>/dev/null || true)"
      if [[ "$profile_ssid" == "$CLIENT_PROFILE" ]]; then
        target_profile="$profile_name"
        log "已透過 SSID 找到 Client profile：$target_profile -> $profile_ssid"
        break
      fi
      if [[ "$profile_ssid" == QADIR* ]]; then
        target_profile="$profile_name"
        log "已找到替代 Client profile：$target_profile -> $profile_ssid"
        break
      fi
    done < <(nmcli -t -f NAME connection show)

    if [[ -n "$target_profile" ]]; then
      break
    fi

    warn "尚未找到對應 $CLIENT_PROFILE 的已儲存 profile，等待 3 秒後重試... ($i/$retries)"
    sleep 3
  done

  if [[ -n "$target_profile" ]]; then
    local i
    for ((i=1; i<=6; i++)); do
      if nmcli -w 15 connection up "$target_profile" >/dev/null 2>&1; then
        log "已連回：$target_profile"
        return 0
      fi
      warn "連線嘗試 $i/6 失敗，3 秒後重試..."
      sleep 3
    done
    warn "無法連回 $target_profile，請手動連線"
  else
    warn "找不到可用的已儲存 Wi-Fi profile（目標 SSID：$CLIENT_PROFILE），已只恢復 NM 管理"
  fi
  log "Client 模式啟用完成"
}

status_mode() {
  echo
  log "SSID（本機 AP 名稱）：${SSID}"
  log "Client 模式目標 Wi-Fi：${CLIENT_SSID}（密碼：$([[ -n "$CLIENT_PASSWORD" ]] && echo 由腳本設定 || echo 沿用已存設定)）"
  echo
  log "目前裝置狀態："
  nmcli device status || true
  echo
  log "目前啟用中的連線："
  nmcli connection show --active || true
  echo
  log "服務狀態："
  echo "  hostapd : $(systemctl is-active hostapd 2>/dev/null || echo inactive)"
  echo "  dnsmasq : $(systemctl is-active dnsmasq 2>/dev/null || echo inactive)"
  echo "  boot svc: $(systemctl is-enabled "$BOOT_SERVICE" 2>/dev/null || echo not-installed)"
  if [[ -f "$NM_UNMANAGED_CONF" ]]; then
    warn "偵測到 NetworkManager unmanaged 設定仍存在：$NM_UNMANAGED_CONF"
  fi
  if [[ -f "$MODE_FILE" ]]; then
    log "開機模式設定：$(grep -E '^BOOT_MODE=' "$MODE_FILE" | cut -d= -f2)"
  else
    log "開機模式設定：未設定（預設 client）"
  fi
}

apply_boot_mode() {
  local mode="client"
  if [[ -f "$MODE_FILE" ]]; then
    source "$MODE_FILE"
    mode="${BOOT_MODE:-client}"
  fi
  if [[ "$mode" == "ap" ]]; then
    require_ap_cmds
    switch_to_ap
  else
    switch_to_client
  fi
}

main() {
  require_root
  ensure_nm_running
  require_base_cmds
  ensure_boot_mode_file

  local cmd="${1:-status}"

  case "$cmd" in
    ap)
      require_ap_cmds
      switch_to_ap
      ;;
    client)
      switch_to_client
      ;;
    status)
      status_mode
      ;;
    set-boot)
      local mode="${2:-}"
      [[ -n "$mode" ]] || err "請指定模式：set-boot ap 或 set-boot client"
      set_boot_mode "$mode"
      ;;
    boot-apply)
      apply_boot_mode
      ;;
    *)
      usage
      err "未知指令：$cmd"
      ;;
  esac
}

main "$@"
