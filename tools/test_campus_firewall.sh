#!/bin/bash
# UJI MENGUBAH ATURAN: menghapus lalu menerapkan firewall kampus (dengan pemutus otomatis 300 s).  Jalankan di Jetson sebagai root; butuh ip netns, python3.
# Membuat host kampus PALSU (veth wltest0 + netns): kontrol sebelum aturan, lalu sesudah; ICMP, koneksi keluar, dan penghitung paket.
# Uji firewall kampus dengan host kampus PALSU (veth + netns).  Dijalankan di Jetson sebagai root.
cleanup(){ ip netns del fwtest 2>/dev/null; ip link del wltest0 2>/dev/null; pkill -f fw_listener 2>/dev/null; }
trap cleanup EXIT
systemctl stop mrm1-fw-rollback.timer 2>/dev/null; /usr/local/sbin/mrm1-campus-firewall remove >/dev/null
cleanup
ip netns add fwtest && ip link add wltest0 type veth peer name vpeer && ip link set vpeer netns fwtest
ip addr add 10.99.0.1/24 dev wltest0 && ip link set wltest0 up
ip netns exec fwtest ip addr add 10.99.0.2/24 dev vpeer && ip netns exec fwtest ip link set vpeer up && ip netns exec fwtest ip link set lo up
probe(){ ip netns exec fwtest python3 -c "
import socket,sys
s=socket.socket(); s.settimeout(3)
try:
    s.connect(('10.99.0.1',$1)); print('TERBUKA')
except socket.timeout: print('ditolak-timeout')
except ConnectionRefusedError: print('ditolak-refused')
except Exception as e: print('galat', e)"; }
echo "SEBELUM (kontrol): 22=$(probe 22) 9091=$(probe 9091) 111=$(probe 111)"
systemd-run --on-active=300 --unit=mrm1-fw-rollback /usr/local/sbin/mrm1-campus-firewall remove >/dev/null 2>&1
/usr/local/sbin/mrm1-campus-firewall apply >/dev/null
echo "SESUDAH aturan:    22=$(probe 22) 9091=$(probe 9091) 111=$(probe 111)"
ip netns exec fwtest ping -c 2 -W 2 10.99.0.1 >/dev/null 2>&1 && echo "ping dari host kampus palsu: boleh (diharapkan)" || echo "ping dari host kampus palsu: DIBLOKIR (tidak diharapkan)"
ip netns exec fwtest python3 -c "
import socket; s=socket.socket(); s.bind(('10.99.0.2',7777)); s.listen(1); s.settimeout(8)
c,_=s.accept(); c.sendall(b'ok')" fw_listener >/dev/null 2>&1 &
sleep 1
printf "koneksi KELUAR Jetson -> host kampus palsu: "; python3 -c "
import socket; s=socket.create_connection(('10.99.0.2',7777),timeout=5); print('berhasil' if s.recv(2)==b'ok' else 'gagal')" 2>&1 | tail -1
echo "paket dibuang oleh aturan: $(iptables -L MRM1-CAMPUS -v -n | awk '/DROP/ {print $1}')"
