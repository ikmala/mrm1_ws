# Sensor media tanam dan CSV

Sensor JXBS-3001-TR-RS di Jetson dibaca oleh service pengguna `mrm1-soil-sensor.service`
setiap 2 detik melalui adaptor `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`.
Modbus 9600 baud, alamat 2; respons diverifikasi CRC. Source bridge berada di
`/home/ais/melonbot-dashboard/jetson/soil_sensor_bridge.py`, dipasang ke
`/home/mrm1/mrm1_ws/soil_sensor_bridge.py` di Jetson.

Aliran data:
`/sensors/soil` (Jetson domain 0) → telemetry TCP tipe 7 →
`/remote/sensors/soil` (laptop domain 7) → gateway → panel Pengukuran Media Tanam.

Gateway mencatat tiap pesan valid ke `~/mrm1_ws/hasil/soil_measurements.csv`.
Timestamp ISO 8601 menggunakan UTC dan berasal dari pembacaan sensor; panel
menampilkannya dalam waktu lokal. Pembacaan gagal memiliki `ok=False` dan nilai
kosong, sehingga berbeda dari hasil sensor yang benar-benar nol. Data yang
belum diperbarui lebih dari 10 detik diberi penanda data lama.

- `GET /api/soil`: nilai dan status terbaru.
- `GET /api/soil/export.csv`: seluruh catatan CSV beserta satuan pada header.
- Tombol **Unduh CSV** pada panel mengunduh catatan tersebut.
- Parameter gateway `soil_csv_path` mengatur lokasi catatan.

## Service saat penerapan 27 Oktober 2026

Gateway untuk sesi aktif berjalan sebagai service pengguna laptop
`mrm1-dashboard-session.service`. Service sistem `mrm1-dashboard-laptop.service`
masih enabled untuk boot berikutnya, tetapi saat ini inactive. Jangan jalankan
keduanya bersamaan karena memakai port yang sama. Restart gateway sesi:

```bash
systemctl --user restart mrm1-dashboard-session.service
```

Untuk kembali ke service sistem dengan hak administrator:

```bash
systemctl --user stop mrm1-dashboard-session.service
sudo systemctl start mrm1-dashboard-laptop.service
```

Restart gateway mengembalikan arm/base ke DISARMED. Aktifkan kontrol lewat
dashboard sebelum perintah gerak. Service sensor Jetson aktif dan enabled pada
user manager `mrm1` (linger aktif).
