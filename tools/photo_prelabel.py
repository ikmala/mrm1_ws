"""Pre-label foto: daun dari best.pt lama, buah & polybag dari YOLO-World. Tulis labels_box.json + labels_yolo.txt."""
import glob, json, os, sys
import torch
from torchvision.ops import nms
from ultralytics import YOLO, YOLOWorld
from PIL import Image, ImageDraw
FRUIT_T, POT_T, LEAF_T = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
old = YOLO('/home/ais/grasp_ws/runs/melon_3cls/v1/weights/best.pt')
w = YOLOWorld('/home/ais/mrm1_ws/yolov8s-worldv2.pt')
w.set_classes(['green melon fruit', 'round green fruit', 'black plant grow bag', 'black plastic pot'])
C = ['#4caf50', '#ff9800', '#5c6bc0']
tiles = []; tot = [0, 0, 0]
for d in sorted(glob.glob('/home/ais/mrm1_ws/photos_ds/*/')):
    img = d + 'rgb_full.png'; W, H = Image.open(img).size
    boxes = []
    r = old.predict(img, imgsz=640, conf=LEAF_T, iou=0.5, verbose=False)[0]
    keep = r.boxes.cls == 0
    xy, sc = r.boxes.xyxy[keep], r.boxes.conf[keep]
    for b in xy[nms(xy, sc, 0.4)].tolist(): boxes.append((0, b))
    r = w.predict(img, imgsz=1280, conf=0.05, verbose=False)[0]
    for cls, ids, t in ((1, (0, 1), FRUIT_T), (2, (2, 3), POT_T)):
        m = (sum(r.boxes.cls == i for i in ids) > 0) & (r.boxes.conf >= t)
        xy, sc = r.boxes.xyxy[m], r.boxes.conf[m]
        for b in xy[nms(xy, sc, 0.4)].tolist():
            bw, bh = b[2] - b[0], b[3] - b[1]
            if cls == 1 and not (0.6 < bw / bh < 1.6 and bw < 0.25 * W): continue
            boxes.append((cls, b))
    js = [{'c': c, 'x0': b[0], 'y0': b[1], 'x1': b[2], 'y1': b[3]} for c, b in boxes]
    open(d + 'labels_box.json', 'w').write(json.dumps(js))
    open(d + 'labels_yolo.txt', 'w').write(''.join(
        f"{c} {(b[0]+b[2])/2/W:.6f} {(b[1]+b[3])/2/H:.6f} {(b[2]-b[0])/W:.6f} {(b[3]-b[1])/H:.6f}\n" for c, b in boxes))
    open(d + 'prelabel_source.txt', 'w').write('prelabel otomatis (best.pt v1 + yolov8s-worldv2), BELUM dicek\n')
    im = Image.open(img); dr = ImageDraw.Draw(im); cnt = [0, 0, 0]
    for c, b in boxes: dr.rectangle(b, outline=C[c], width=6); cnt[c] += 1
    tot = [a + b for a, b in zip(tot, cnt)]
    tiles.append(im.resize((300, 400)))
sheet = Image.new('RGB', (2100, 1600))
for k, t in enumerate(tiles): sheet.paste(t, ((k % 7) * 300, (k // 7) * 400))
sheet.save('prelabel_sheet.jpg', quality=85); print('total daun/buah/polybag', tot)
