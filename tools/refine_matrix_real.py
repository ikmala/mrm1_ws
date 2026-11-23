import json, math, urllib.request
URL='http://100.124.25.87:9091/api/nav/pose/refine'
BASE=(0.0885,-0.4103,-1.309)
CASES=[
 ('tebakan benar (ulang 1)',0,0,0),
 ('tebakan benar (ulang 2)',0,0,0),
 ('geser +0,3 m x',0.3,0,0),
 ('geser -0,3 m y, yaw +20 derajat',0,-0.3,20),
 ('geser +0,4 m x, -0,3 m y, yaw -25 derajat',0.4,-0.3,-25),
 ('SALAH: geser 1,5 m',1.5,0,0),
 ('SALAH: yaw terbalik 180 derajat',0,0,180),
 ('SALAH: yaw +90 derajat',0,0,90),
 ('SALAH: tempat lain (-3, 1)',None,None,None),
]
def call(x,y,yaw):
    req=urllib.request.Request(URL,data=json.dumps(dict(x=x,y=y,yaw=yaw)).encode(),headers={'Content-Type':'application/json'},method='POST')
    try:
        with urllib.request.urlopen(req,timeout=100) as r: return json.loads(r.read())
    except urllib.error.HTTPError as e:
        return json.loads(e.read() or b'{}')
ref=None
for name,dx,dy,dyaw in CASES:
    if dx is None: x,y,yaw=-3.0,1.0,BASE[2]
    else: x,y,yaw=BASE[0]+dx,BASE[1]+dy,BASE[2]+math.radians(dyaw)
    d=call(x,y,yaw)
    p=d.get('proposal')
    if not d.get('ok') or not p:
        print('%-44s -> DITOLAK/GAGAL: %s' % (name,(d.get('error') or d.get('message') or d)[:90])); continue
    if ref is None and name.startswith('tebakan benar (ulang 1)'): ref=(p['x'],p['y'],p['yaw'])
    err=''
    if ref: err='selisih dari acuan: %.0f cm, %.1f derajat' % (100*math.hypot(p['x']-ref[0],p['y']-ref[1]), math.degrees(abs(math.atan2(math.sin(p['yaw']-ref[2]),math.cos(p['yaw']-ref[2])))))
    print('%-44s -> %-7s skor %.2f inlier %.2f ambig %.2f | %s' % (name,d.get('verdict'),d.get('score',0),d.get('inlier',0),d.get('ambiguity',0),err))
