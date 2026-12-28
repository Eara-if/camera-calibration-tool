"""Compare the original and extended datasets using the same detector."""
import json
from pathlib import Path
import cv2 as cv
import numpy as np

import argparse

root = Path(__file__).resolve().parents[1]
examples = root / "examples" / "fisheye"
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--initial", type=Path, default=examples / "initial_40/result.json")
parser.add_argument("--extended", type=Path, default=examples / "extended_56/result.json")
parser.add_argument("--output", type=Path, default=root / "runs/comparison/distribution.png")
args = parser.parse_args()
old = json.loads(args.initial.read_text(encoding="utf8"))
new = json.loads(args.extended.read_text(encoding="utf8"))
if new["board"] != [9, 6] or new["image_size"] != [1920, 1080]:
    parser.error("This comparison uses the 9x6, 1920x1080 project dataset.")
names={Path(v["path"].replace(chr(92), "/")).name for v in old["images"]}
views=[v for v in new["images"] if v["detected"] and v["enabled"]]
first=[v for v in views if Path(v["path"].replace(chr(92), "/")).name in names]
extra=[v for v in views if Path(v["path"].replace(chr(92), "/")).name not in names]
grid=np.zeros((54,1,3))
grid[:,0,:2]=np.mgrid[:9,:6].T.reshape(-1,2) * new["square_size"]
def cells(group):
    p=np.vstack([np.array(v['corners']).reshape(-1,2) for v in group])
    return set(map(tuple,(p//120).astype(int)))
def fit(group):
    points=[np.array(v['corners']).reshape(-1,1,2) for v in group]
    k=np.array([[480.,0,960],[0,480,540],[0,0,1]])
    return cv.fisheye.calibrate([grid]*len(group),points,(1920,1080),k,np.zeros(4),
            flags=15|cv.fisheye.CALIB_FIX_K3|cv.fisheye.CALIB_FIX_K4,
            criteria=(3,100,1e-8))[0]
for label,group in [('Original with fallback',first),('Combined',views)]:
    print(label,len(group),len(cells(group)),fit(group))
print('New views',len(extra),'additional cells',sorted(cells(extra)-cells(first)))
for v in new["images"]:
    if v['method'] not in ('direct','remapped'):
        print(v['path'],v['method'],round(v.get('rms_px',-1),3))
for group in (first,extra):
    p=np.vstack([np.array(v['corners']).reshape(-1,2) for v in group])
    print('Range',p.min(0),p.max(0),'RMS',np.sqrt(np.mean([v['rms_px']**2 for v in group])))
    radius=np.linalg.norm(p-np.array([960,540]),axis=1)
    print("Points beyond 400 px:",sum(radius>400),"of",len(p),"max radius",radius.max())

# Overlay both point clouds in original sensor coordinates.
plot=np.full((660,960,3),(32,25,19),np.uint8)
for x in range(0,960,60):
    for y in range(80,620,60):
        cv.rectangle(plot,(x,y),(x+60,y+60),(56,47,41),1)
cv.circle(plot,(480,350),200,(149,143,137),1,cv.LINE_AA)
for group,color,x,label in [(first,(238,189,93),24,"Original"),(extra,(64,155,255),350,"Added")]:
    for view in group:
        for u,v in np.array(view["corners"]).reshape(-1,2):
            cv.circle(plot,(round(u/2),80+round(v/2)),2,color,-1,cv.LINE_AA)
    cv.putText(plot,f"{label}  /  {len(group)} views",(x,49),0,.8,color,2,cv.LINE_AA)
cv.putText(plot,"Reference circle: 400 px from image center     |     Grid: 120 x 120 px",(24,646),0,.55,(200,200,200),1,cv.LINE_AA)

args.output.parent.mkdir(parents=True, exist_ok=True)
if not cv.imwrite(str(args.output), plot):
    raise OSError(f"Cannot write {args.output}")
