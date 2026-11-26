#!/bin/bash
# Kembali ke arsitektur LAMA: laptop = otak (dashboard, Nav2, semantic, IK); Jetson = driver/sensor/kamera.  Jalankan: sudo bash ~/kembali_ke_laptop.sh
set -u
echo "== 1. hapus drop-in 'semua di Jetson'"
for u in mrm1-telemetry-sender mrm1-teleop-tcp-client mrm1-arm-tcp-client; do rm -fv /etc/systemd/system/$u.service.d/80-dashboard-local.conf; done
rm -fv /etc/systemd/system/mrm1-web-gateway.service.d/80-port.conf
echo "== 2. matikan gateway dashboard di Jetson"
systemctl disable --now mrm1-dashboard 2>&1 | tail -1
echo "== 3. jam: kembali ke mrm1-timesync (dari laptop), matikan NTP internet"
systemctl unmask mrm1-timesync 2>&1 | tail -1
[ -f /etc/systemd/system/mrm1-timesync.service ] || cp -v /home/mrm1/backups/mrm1-timesync.service.pre-ntp-20261123 /etc/systemd/system/mrm1-timesync.service
systemctl disable --now systemd-timesyncd 2>&1 | tail -1
echo "== 4. hapus profil WiFi TA-Progres (AP kampus)"
nmcli con delete TA-Progres-USB 2>&1 | tail -1; nmcli con delete TA-Progres-internal 2>&1 | tail -1
echo "== 5. muat ulang dan mulai ulang layanan"
systemctl daemon-reload
systemctl enable --now mrm1-timesync 2>&1 | tail -1
systemctl restart mrm1-web-gateway mrm1-telemetry-sender mrm1-teleop-tcp-client mrm1-arm-tcp-client
systemctl try-restart mrm1-camera-zenoh 2>/dev/null
sleep 5
echo "== status"
for u in mrm1-dashboard mrm1-web-gateway mrm1-telemetry-sender mrm1-teleop-tcp-client mrm1-arm-tcp-client mrm1-timesync systemd-timesyncd; do printf "%-26s %-10s %s\n" $u "$(systemctl is-active $u)" "$(systemctl is-enabled $u 2>&1)"; done
echo "Selesai. Laptop: sudo systemctl enable --now mrm1-dashboard-laptop"
