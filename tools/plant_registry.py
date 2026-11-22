#!/usr/bin/env python3
"""Daftar alamat tanaman (1 polybag = 1 tanaman) di atas peta 2D hasil SLAM, lewat browser.

  python3 ~/mrm1_ws/tools/plant_registry.py ~/mrm1_ws/maps/greenhouse.yaml [--port 8766]
  lalu buka http://127.0.0.1:8766

Klik tepat di pusat polybag lalu SERET ke arah tempat robot/kamera berdiri saat
scan, lepas.  Arah dari robot ke tanaman = arah pandang kamera (view_yaw) yang
dipakai semantic_plant_map untuk memutar model 3-D tanaman.  Klik tanpa seret
memakai arah tanaman sebelumnya di baris yang sama.  ID otomatis <baris>-<nomor>
(mis. GHB-R1-03).  Disimpan ke <peta>_plants.json di samping file peta.
"""
import argparse
import io
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml
from PIL import Image

PAGE = r'''<!doctype html>
<html lang="id"><head><meta charset="utf-8"><title>Alamat Tanaman</title>
<style>
 body{margin:0;font:14px system-ui,sans-serif;background:#1b1d21;color:#e6e6e6;display:flex;height:100vh}
 #side{width:300px;padding:12px;box-sizing:border-box;overflow:auto;border-right:1px solid #333}
 #main{flex:1;overflow:auto;display:flex;align-items:center;justify-content:center}
 canvas{cursor:crosshair;image-rendering:pixelated}
 input{width:110px;background:#2c3038;color:#e6e6e6;border:1px solid #444;border-radius:4px;padding:4px}
 button{background:#2c3038;color:#e6e6e6;border:1px solid #444;border-radius:4px;padding:5px 9px;margin:2px;cursor:pointer}
 li{margin:2px 0;cursor:pointer} li:hover{text-decoration:line-through} small{color:#999} #status{margin-top:8px;color:#8bc34a}
</style></head><body>
<div id="side">
 <b>Alamat tanaman</b><br><small id="mapname"></small>
 <p>Baris: <input id="row" value="GHB-R1"><br>ID berikut: <b id="next"></b></p>
 <p>Zoom: <button onclick="zoom(-1)">&minus;</button><button onclick="zoom(1)">+</button></p>
 <small>Klik pusat polybag, seret ke arah robot berdiri saat scan, lepas.
 Klik tanpa seret = arah sama dengan tanaman sebelumnya di baris ini.
 Klik item daftar untuk menghapus. Tersimpan otomatis.</small>
 <ol id="list"></ol><div id="status"></div>
</div>
<div id="main"><canvas id="cv"></canvas></div>
<script>
let meta, plants=[], img=new Image(), scale=4, drag=null;
const cv=document.getElementById('cv'), ctx=cv.getContext('2d'), rowEl=document.getElementById('row');
async function init(){
  meta=await (await fetch('/api/meta')).json(); plants=(await (await fetch('/api/plants')).json()).plants;
  document.getElementById('mapname').textContent=meta.map_yaml;
  img.onload=()=>{scale=Math.max(1,Math.floor(Math.min(innerWidth-320,innerHeight-20)/Math.max(img.width,img.height)));draw();}; img.src='/map.png';
}
const toWorld=(px,py)=>[meta.origin[0]+(px+0.5)*meta.res, meta.origin[1]+(img.height-py-0.5)*meta.res];
const toPix=(x,y)=>[(x-meta.origin[0])/meta.res-0.5, img.height-(y-meta.origin[1])/meta.res-0.5];
function nextNo(row){let n=0; for(const p of plants) if(p.row===row) n=Math.max(n,+p.id.split('-').pop()); return n+1;}
function draw(){
  cv.width=img.width*scale; cv.height=img.height*scale; ctx.imageSmoothingEnabled=false;
  ctx.drawImage(img,0,0,cv.width,cv.height); ctx.font='bold 13px sans-serif';
  for(const p of plants){ const [u,v]=toPix(p.x,p.y), X=u*scale, Y=v*scale, L=Math.max(18,0.6/meta.res*scale);
    ctx.strokeStyle='#ff9800'; ctx.lineWidth=2; ctx.beginPath();
    ctx.moveTo(X-Math.cos(p.view_yaw)*L, Y+Math.sin(p.view_yaw)*L); ctx.lineTo(X,Y); ctx.stroke();
    ctx.fillStyle='#4caf50'; ctx.beginPath(); ctx.arc(X,Y,Math.max(4,0.15/meta.res*scale),0,7); ctx.fill();
    ctx.fillStyle='#fff'; ctx.fillText(p.id,X+6,Y-6); }
  if(drag){ctx.strokeStyle='#ffeb3b';ctx.beginPath();ctx.moveTo(drag.x0,drag.y0);ctx.lineTo(drag.x1,drag.y1);ctx.stroke();}
  document.getElementById('next').textContent=`${rowEl.value}-${String(nextNo(rowEl.value)).padStart(2,'0')}`;
  const ol=document.getElementById('list'); ol.innerHTML='';
  plants.forEach((p,k)=>{const li=document.createElement('li');
    li.textContent=`${p.id}  (${p.x.toFixed(2)}, ${p.y.toFixed(2)}) arah ${(p.view_yaw*180/Math.PI).toFixed(0)}°`;
    li.onclick=()=>{if(confirm('Hapus '+p.id+'?')){plants.splice(k,1);save();draw();}}; ol.appendChild(li);});
}
function pos(e){const r=cv.getBoundingClientRect();return [e.clientX-r.left,e.clientY-r.top];}
cv.onmousedown=e=>{const [x,y]=pos(e); drag={x0:x,y0:y,x1:x,y1:y};};
cv.onmousemove=e=>{if(!drag)return; [drag.x1,drag.y1]=pos(e); draw();};
window.onmouseup=()=>{ if(!drag) return; const d=drag; drag=null;
  const row=rowEl.value.trim().toUpperCase(); if(!row){draw();return;}
  const [x,y]=toWorld(d.x0/scale,d.y0/scale); let yaw;
  if(Math.hypot(d.x1-d.x0,d.y1-d.y0)>8){ yaw=Math.atan2(-(d.y0-d.y1), d.x0-d.x1); }  // robot -> tanaman
  else { const prev=plants.filter(p=>p.row===row).pop(); if(!prev){alert('Tanaman pertama di baris harus diseret untuk menentukan arah scan.');draw();return;} yaw=prev.view_yaw; }
  const id=`${row}-${String(nextNo(row)).padStart(2,'0')}`;
  plants.push({id,row,x:+x.toFixed(3),y:+y.toFixed(3),view_yaw:+yaw.toFixed(4)}); save(); draw(); };
rowEl.oninput=draw;
function zoom(d){scale=Math.max(1,scale+d);draw();}
async function save(){const r=await fetch('/api/plants',{method:'POST',body:JSON.stringify({plants})});
  document.getElementById('status').textContent=r.ok?`Tersimpan (${plants.length} tanaman)`:'GAGAL menyimpan';}
init();
</script></body></html>'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('map_yaml')
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--out', default='', help='default <peta>_plants.json')
    args = parser.parse_args()
    map_yaml = Path(args.map_yaml).expanduser().resolve()
    meta = yaml.safe_load(map_yaml.read_text())
    out = Path(args.out).expanduser() if args.out else map_yaml.with_name(map_yaml.stem + '_plants.json')
    pgm = Image.open(map_yaml.parent / meta['image']).convert('L')
    buf = io.BytesIO()
    pgm.save(buf, 'PNG')
    png = buf.getvalue()
    if abs(float(meta['origin'][2])) > 1e-6:
        print('Peringatan: origin peta punya yaw; koordinat di alat ini mengabaikannya.')
    info = {'map_yaml': str(map_yaml), 'res': float(meta['resolution']), 'origin': [float(v) for v in meta['origin']]}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype='application/json'):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == '/':
                return self._send(200, PAGE, 'text/html; charset=utf-8')
            if self.path == '/map.png':
                return self._send(200, png, 'image/png')
            if self.path == '/api/meta':
                return self._send(200, json.dumps(info))
            if self.path == '/api/plants':
                return self._send(200, out.read_text() if out.is_file() else '{"plants": []}')
            return self._send(404, '{}')

        def do_POST(self):
            if self.path != '/api/plants':
                return self._send(404, '{}')
            plants = json.loads(self.rfile.read(int(self.headers['Content-Length'])))['plants']
            out.write_text(json.dumps({
                'format': 'mrm1_plant_registry/v1', 'map_yaml': str(map_yaml), 'frame_id': 'map',
                'note': 'x,y = pusat polybag (m, frame map); view_yaw = arah pandang kamera saat scan (rad)',
                'plants': sorted(plants, key=lambda p: (p['row'], p['id']))}, indent=2))
            return self._send(200, '{"ok":true}')

    print(f'Registry tanaman: http://127.0.0.1:{args.port}  (peta: {map_yaml}; simpan ke: {out})')
    print(f'  {math.ceil(pgm.width * info["res"])} x {math.ceil(pgm.height * info["res"])} m')
    ThreadingHTTPServer(('127.0.0.1', args.port), Handler).serve_forever()


if __name__ == '__main__':
    main()
