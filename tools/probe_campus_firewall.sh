#!/bin/bash
# PROBE TIDAK MENGUBAH ATURAN: dari host kampus PALSU (veth + netns) coba SSH 22, gateway 9091, rpcbind 111 terhadap firewall yang sedang berjalan.  Root di Jetson.
cleanup(){ ip netns del fwtest 2>/dev/null; ip link del wltest0 2>/dev/null; }
trap cleanup EXIT; cleanup
ip netns add fwtest && ip link add wltest0 type veth peer name vpeer && ip link set vpeer netns fwtest
ip addr add 10.99.0.1/24 dev wltest0 && ip link set wltest0 up
ip netns exec fwtest ip addr add 10.99.0.2/24 dev vpeer && ip netns exec fwtest ip link set vpeer up
probe(){ ip netns exec fwtest python3 -c "
import socket
s=socket.socket(); s.settimeout(3)
try: s.connect(('10.99.0.1',$1)); print('TERBUKA')
except socket.timeout: print('ditolak-timeout')
except ConnectionRefusedError: print('refused')"; }
echo "keadaan akhir, dari host kampus palsu: SSH 22=$(probe 22)  gateway 9091=$(probe 9091)  rpcbind 111=$(probe 111)"
printf "UDP DDS 7400 (penemuan ROS) dari host kampus palsu -> "; ip netns exec fwtest python3 -c "
import socket; s=socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.sendto(b'x',('10.99.0.1',7400)); print('terkirim (UDP tak berbalas; diukur lewat penghitung)')"
echo "paket dibuang total: $(iptables -L MRM1-CAMPUS -v -n | awk '/DROP/ {print $1}')"
