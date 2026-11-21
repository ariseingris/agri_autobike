#!/usr/bin/env bash
# setup-serial-perms.sh
# Cap quyen doc/ghi cong serial cho ESP32, CH340, CP210x, FTDI, Pico... tren Linux.
# Chay lai bao nhieu lan cung duoc (idempotent).

set -euo pipefail

# --- Tu nang quyen len sudo (se hoi mat khau) ---
if [ "${EUID}" -ne 0 ]; then
  echo ">> Can quyen sudo, nhap mat khau:"
  exec sudo -E bash "$0" "$@"
fi

TARGET_USER="${SUDO_USER:-$(logname 2>/dev/null || echo root)}"
RULES_FILE="/etc/udev/rules.d/99-serial-dev.rules"

echo ">> User duoc cap quyen: ${TARGET_USER}"

# --- 1. Them user vao cac nhom truy cap serial (nhom nao ton tai thi them) ---
for grp in dialout uucp plugdev lock; do
  if getent group "${grp}" >/dev/null; then
    if id -nG "${TARGET_USER}" | tr ' ' '\n' | grep -qx "${grp}"; then
      echo "   [ok] da o trong nhom ${grp}"
    else
      usermod -aG "${grp}" "${TARGET_USER}"
      echo "   [+]  them vao nhom ${grp} (co hieu luc sau khi dang xuat/dang nhap lai)"
    fi
  fi
done

# --- 2. Cai udev rules: ai cam vao cung duoc quyen doc/ghi, chan ModemManager ---
echo ">> Ghi udev rules vao ${RULES_FILE}"
cat > "${RULES_FILE}" <<'EOF'
# Espressif (ESP32-S2/S3/C3 native USB, bootloader, JTAG)
SUBSYSTEMS=="usb", ATTRS{idVendor}=="303a", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty",  ATTRS{idVendor}=="303a", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"

# Silicon Labs CP210x
SUBSYSTEMS=="usb", ATTRS{idVendor}=="10c4", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty",  ATTRS{idVendor}=="10c4", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"

# WCH CH340 / CH9102
SUBSYSTEMS=="usb", ATTRS{idVendor}=="1a86", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty",  ATTRS{idVendor}=="1a86", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"

# FTDI
SUBSYSTEMS=="usb", ATTRS{idVendor}=="0403", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty",  ATTRS{idVendor}=="0403", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"

# Arduino
SUBSYSTEMS=="usb", ATTRS{idVendor}=="2341", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty",  ATTRS{idVendor}=="2341", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"

# Raspberry Pi Pico (RP2040 / RP2350)
SUBSYSTEMS=="usb", ATTRS{idVendor}=="2e8a", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="tty",  ATTRS{idVendor}=="2e8a", MODE="0666", TAG+="uaccess", ENV{ID_MM_DEVICE_IGNORE}="1"
EOF
chmod 644 "${RULES_FILE}"

udevadm control --reload-rules
udevadm trigger
echo "   [ok] da nap lai udev rules"

# --- 3. Cap quyen NGAY cho cac cong dang cam (khong can rut cap, khong can relogin) ---
shopt -s nullglob
ports=(/dev/ttyACM* /dev/ttyUSB*)
if [ ${#ports[@]} -eq 0 ]; then
  echo ">> Chua thay cong serial nao (/dev/ttyACM*, /dev/ttyUSB*). Hay cam board vao."
else
  for p in "${ports[@]}"; do
    chmod 666 "${p}"
    echo "   [ok] chmod 666 ${p}"
  done
fi

# --- 4. Canh bao brltty / ModemManager (hay chiem cong CH340 va ESP32) ---
if dpkg -l brltty 2>/dev/null | grep -q '^ii'; then
  echo ">> CANH BAO: brltty dang duoc cai, no hay chiem cong serial. Go bang:"
  echo "   sudo apt remove --purge brltty"
fi
if systemctl is-active --quiet ModemManager 2>/dev/null; then
  echo ">> Luu y: ModemManager dang chay (da chan cho cac chip o tren qua udev rules)."
fi

echo ">> Xong. Neu van loi 'busy', dong Serial Monitor/Teleplot truoc khi upload."