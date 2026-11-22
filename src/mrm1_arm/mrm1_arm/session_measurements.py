"""Collect only valid readings received during the probe's in-soil dwell."""
import csv
import json
import math
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

FIELDS = ('moisture', 'temperature', 'ec', 'ph', 'nitrogen', 'phosphorus', 'potassium')
COLUMNS = ('session_id', 'plant_id', 'scan_frame', 'received_at', 'source_timestamp',
           'moisture_pct', 'temperature_c', 'ec_us_cm', 'ph',
           'nitrogen_mg_kg', 'phosphorus_mg_kg', 'potassium_mg_kg')


def validate_address(plant_id, xy, plants, max_distance=.30, min_margin=.08):
    distances = sorted((math.hypot(xy[0]-p['x'], xy[1]-p['y']), p['id']) for p in plants)
    if not distances or distances[0][1] != plant_id or distances[0][0] > max_distance:
        raise ValueError('Tanah terdeteksi tidak cocok dengan alamat polybag tujuan.')
    if len(distances) > 1 and distances[1][0] - distances[0][0] < min_margin:
        raise ValueError('Identitas polybag ambigu; periksa arah kamera/lokalisasi.')


class DwellSamples:
    def __init__(self):
        self.lock = threading.Lock()
        self.started = None
        self.rows = []
        self.settle_s = 0.0

    def begin(self, settle_s=0.0):
        # settle_s: pembacaan yang masuk sebelum waktu ini setelah penancapan dibuang
        # (EC/NPK butuh ~20 s agar stabil; sensor dibaca tiap 20 s).
        with self.lock:
            self.rows = []
            self.settle_s = float(settle_s)
            self.started = time.time()

    def record(self, text):
        now = time.time()
        try:
            data = json.loads(text)
            if not isinstance(data, dict) or data.get('ok') is not True:
                return
            if any(type(data.get(k)) not in (int, float) or not math.isfinite(data[k]) for k in FIELDS):
                return
            source = data.get('timestamp', '')
            if source:
                stamp = datetime.fromisoformat(source)
                if stamp.tzinfo is None or abs(now - stamp.timestamp()) > 10:
                    return
        except (ValueError, TypeError):
            return
        with self.lock:
            if self.started is None or now < self.started:
                return
            if source and stamp.timestamp() < self.started:
                return
            self.rows.append(dict(_t=now, received_at=datetime.fromtimestamp(now, timezone.utc).isoformat(),
                                  source_timestamp=source, **{k: data[k] for k in FIELDS}))

    def finish(self):
        with self.lock:
            t0 = self.started
            self.started = None
            rows = list(self.rows)
        if t0 is not None and self.settle_s > 0:
            rows = [r for r in rows if r['_t'] >= t0 + self.settle_s]
        for r in rows:
            r.pop('_t', None)
        return rows


def save_no_sensor(session_dir, plant_id, scan_frame):
    """Sensor opsional: catat bahwa penancapan selesai tanpa data sensor (bukan pembacaan palsu)."""
    root = Path(session_dir)
    doc = dict(session_id=root.name, plant_id=plant_id, scan_frame=str(scan_frame),
               sampled_while_inserted=True, sensor_available=False, samples=[])
    target = root / plant_id / 'soil_measurement.json'
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_suffix('.tmp')
    tmp.write_text(json.dumps(doc, indent=2))
    tmp.replace(target)


def save_samples(session_dir, plant_id, scan_frame, rows):
    if not rows:
        raise ValueError('Tidak ada pembacaan sensor valid saat sensor tertancap.')
    root = Path(session_dir)
    doc = dict(session_id=root.name, plant_id=plant_id, scan_frame=str(scan_frame),
               sampled_while_inserted=True, samples=rows)
    target = root / plant_id / 'soil_measurement.json'
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_suffix('.tmp')
    tmp.write_text(json.dumps(doc, indent=2))
    tmp.replace(target)
    path = root / 'soil_measurements.csv'
    header = not path.exists() or not path.stat().st_size
    with path.open('a', newline='') as handle:
        writer = csv.writer(handle)
        if header:
            writer.writerow(COLUMNS)
        for row in rows:
            writer.writerow([root.name, plant_id, str(scan_frame), row['received_at'],
                             row['source_timestamp']] + [row[k] for k in FIELDS])
    return len(rows)
