#!/usr/bin/env python3
"""Labeler bounding-box sederhana di browser untuk snapshot ~/mrm1_ws/captures.

  python3 ~/mrm1_ws/tools/box_labeler.py [dir_captures] [--port 8765]
  lalu buka http://127.0.0.1:8765

Kelas: 0 daun, 1 buah, 2 polybag.  Label disimpan otomatis per snapshot ke
<snapshot>/labels_yolo.txt (format YOLO: kelas cx cy w h, ternormalisasi
terhadap rgb_full.png).  Tanpa dependensi selain Python standar.
"""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

CLASSES = ['daun', 'buah', 'polybag']

PAGE = r'''<!doctype html>
<html lang="id"><head><meta charset="utf-8"><title>Box Labeler</title>
<style>
 body{margin:0;font:14px system-ui,sans-serif;background:#1b1d21;color:#e6e6e6;display:flex;height:100vh}
 #side{width:260px;padding:12px;box-sizing:border-box;overflow:auto;border-right:1px solid #333}
 #main{flex:1;display:flex;align-items:center;justify-content:center;overflow:hidden}
 canvas{cursor:crosshair;max-width:100%;max-height:100%}
 button{background:#2c3038;color:#e6e6e6;border:1px solid #444;border-radius:4px;padding:5px 9px;margin:2px;cursor:pointer}
 button.on{outline:2px solid #fff}
 .c0{background:#2e7d32}.c1{background:#ef6c00}.c2{background:#5c6bc0}
 li{margin:2px 0;cursor:pointer} li:hover{text-decoration:line-through}
 small{color:#999} #status{margin-top:8px;color:#8bc34a}
</style></head><body>
<div id="side">
 <div><b id="name"></b><br><small id="idx"></small></div>
 <p><button onclick="go(-1)">&larr; Prev (A)</button><button onclick="go(1)">Next (D) &rarr;</button></p>
 <p>Kelas:<br>
  <button id="b0" class="c0" onclick="setCls(0)">1 daun</button>
  <button id="b1" class="c1" onclick="setCls(1)">2 buah</button>
  <button id="b2" class="c2" onclick="setCls(2)">3 polybag</button></p>
 <p><button onclick="undo()">Undo (Z)</button><button onclick="toggleHide()">Sembunyikan box (H)</button><br>
  <button onclick="save()" style="background:#33691e">&#10003; Sudah dicek (Enter)</button></p>
 <small>Seret mouse untuk membuat box. Klik item daftar untuk menghapus. Tersimpan otomatis.</small>
 <ol id="list"></ol>
 <div id="status"></div>
</div>
<div id="main"><canvas id="cv"></canvas></div>
<script>
const COLORS=['#4caf50','#ff9800','#7986cb'], NAMES=['daun','buah','polybag'];
let snaps=[], i=0, boxes=[], cls=0, img=new Image(), drag=null, hide=false;
const cv=document.getElementById('cv'), ctx=cv.getContext('2d');
async function init(){ snaps=await (await fetch('/api/list')).json(); load(); setCls(0); }
async function load(){
  const s=snaps[i]; document.getElementById('name').textContent=s.name;
  document.getElementById('idx').textContent=`${i+1} / ${snaps.length} — ${s.reviewed?'SUDAH DICEK':(s.labeled?'pre-label, belum dicek':'belum ada label')} — dicek ${snaps.filter(x=>x.reviewed).length}/${snaps.length}`;
  boxes=await (await fetch('/api/labels/'+s.name)).json();
  img=new Image(); img.onload=()=>{cv.width=img.width;cv.height=img.height;draw();}; img.src='/img/'+s.name;
}
function draw(){
  ctx.drawImage(img,0,0); ctx.lineWidth=Math.max(2,img.width/600); ctx.font=`${Math.max(14,img.width/90)}px sans-serif`;
  const all=drag?boxes.concat([drag]):boxes;
  if(!hide) for(const b of all){ ctx.strokeStyle=COLORS[b.c]; ctx.strokeRect(b.x0,b.y0,b.x1-b.x0,b.y1-b.y0);
    ctx.fillStyle=COLORS[b.c]; ctx.fillText(NAMES[b.c],b.x0+3,b.y0-4); }
  const ol=document.getElementById('list'); ol.innerHTML='';
  boxes.forEach((b,k)=>{const li=document.createElement('li'); li.textContent=NAMES[b.c]; li.style.color=COLORS[b.c];
    li.onclick=()=>{boxes.splice(k,1);save();draw();}; ol.appendChild(li);});
}
function pos(e){const r=cv.getBoundingClientRect();return [(e.clientX-r.left)*cv.width/r.width,(e.clientY-r.top)*cv.height/r.height];}
cv.onmousedown=e=>{const [x,y]=pos(e); drag={c:cls,x0:x,y0:y,x1:x,y1:y,sx:x,sy:y};};
cv.onmousemove=e=>{if(!drag)return; const [x,y]=pos(e);
  drag.x0=Math.min(drag.sx,x);drag.x1=Math.max(drag.sx,x);drag.y0=Math.min(drag.sy,y);drag.y1=Math.max(drag.sy,y);draw();};
window.onmouseup=()=>{if(!drag)return; if(drag.x1-drag.x0>4&&drag.y1-drag.y0>4){boxes.push({c:drag.c,x0:drag.x0,y0:drag.y0,x1:drag.x1,y1:drag.y1});save();} drag=null;draw();};
async function save(){
  const r=await fetch('/api/labels/'+snaps[i].name,{method:'POST',body:JSON.stringify({w:img.width,h:img.height,boxes})});
  snaps[i].labeled=boxes.length>0; if(r.ok){snaps[i].reviewed=true; document.getElementById('idx').textContent=`${i+1} / ${snaps.length} — SUDAH DICEK — dicek ${snaps.filter(x=>x.reviewed).length}/${snaps.length}`;}
  document.getElementById('status').textContent=r.ok?`Tersimpan (${boxes.length} box)`:'GAGAL menyimpan';
}
function setCls(c){cls=c;[0,1,2].forEach(k=>document.getElementById('b'+k).classList.toggle('on',k===c));}
function undo(){boxes.pop();save();draw();}
function toggleHide(){hide=!hide;draw();}
function go(d){i=(i+d+snaps.length)%snaps.length;load();}
window.onkeydown=e=>{const k=e.key.toLowerCase();
  if(k==='1'||k==='2'||k==='3')setCls(+k-1); else if(k==='a')go(-1); else if(k==='d')go(1);
  else if(k==='z')undo(); else if(k==='h')toggleHide(); else if(k==='enter')save();};
init();
</script></body></html>'''


def make_handler(root):
    def snap_dir(name):
        path = (root / name).resolve()
        if path.parent != root.resolve() or not (path / 'rgb_full.png').is_file():
            return None
        return path

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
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
            if self.path == '/api/list':
                snaps = sorted(p for p in root.iterdir() if (p / 'rgb_full.png').is_file())
                return self._send(200, json.dumps([
                    {'name': p.name, 'labeled': (p / 'labels_yolo.txt').is_file()
                     and bool((p / 'labels_yolo.txt').read_text().strip()),
                     'reviewed': (p / 'reviewed').is_file()} for p in snaps]))
            kind, _, name = self.path.lstrip('/').partition('/')
            if kind == 'api' and name.startswith('labels/'):
                kind, name = 'labels', name[len('labels/'):]
            path = snap_dir(name)
            if path is None:
                return self._send(404, '{}')
            if kind == 'img':
                return self._send(200, (path / 'rgb_full.png').read_bytes(), 'image/png')
            if kind == 'labels':
                meta = path / 'labels_box.json'
                return self._send(200, meta.read_text() if meta.is_file() else '[]')
            return self._send(404, '{}')

        def do_POST(self):
            if not self.path.startswith('/api/labels/'):
                return self._send(404, '{}')
            path = snap_dir(self.path[len('/api/labels/'):])
            if path is None:
                return self._send(404, '{}')
            body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            w, h, boxes = float(body['w']), float(body['h']), body['boxes']
            # labels_box.json = piksel (untuk editor); labels_yolo.txt = format training.
            (path / 'labels_box.json').write_text(json.dumps(boxes))
            lines = [f"{int(b['c'])} {(b['x0'] + b['x1']) / 2 / w:.6f} {(b['y0'] + b['y1']) / 2 / h:.6f} "
                     f"{(b['x1'] - b['x0']) / w:.6f} {(b['y1'] - b['y0']) / h:.6f}" for b in boxes]
            (path / 'labels_yolo.txt').write_text('\n'.join(lines) + ('\n' if lines else ''))
            # Setiap simpan dari editor = label sudah dilihat manusia (bukan pre-label mentah).
            (path / 'reviewed').touch()
            return self._send(200, '{"ok":true}')

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('root', nargs='?', default=str(Path.home() / 'mrm1_ws' / 'captures'))
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    root = Path(args.root)
    print(f'Labeler: http://127.0.0.1:{args.port}  (kelas: {", ".join(CLASSES)}; data: {root})')
    ThreadingHTTPServer(('127.0.0.1', args.port), make_handler(root)).serve_forever()


if __name__ == '__main__':
    main()
