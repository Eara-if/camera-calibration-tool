"""Check the first view's projected outer squares against the saved preview."""
import json
import sys
from pathlib import Path
import cv2 as cv
import numpy as np

directory = Path(sys.argv[1])
data = json.loads((directory / 'result.json').read_text(encoding='utf8'))
view = next(v for v in data['images'] if 'rvec' in v)
w,h = data['image_size']
cols,rows = data['board']
balance = float(sys.argv[2]) if len(sys.argv)>2 else 1.0
f = w/2/np.tan(np.deg2rad((95+46*balance)/2))
P = np.array([[f,0,w/2],[0,f,h/2],[0,0,1]])
outer = np.array([[x,y,0.] for x in (-1,cols) for y in (-1,rows)])*data['square_size']
corners = cv.projectPoints(outer,np.array(view['rvec']),np.array(view['tvec']),P,None)[0].reshape(-1,2)
margin = np.minimum(corners,[w-1,h-1]-corners).min()
print('Minimum projected grid clearance (px):',round(margin,1))
assert margin>0, 'Outer grid clipped'
preview = cv.imread(str(directory / 'rectified.png'),0)
assert preview.shape == (h,w)
assert cv.findChessboardCornersSB(preview,(cols,rows))[0], 'Full corner pattern not detected'
print('Full inner corner pattern detected')
