"""Independently check the exported JSON with Python OpenCV and NumPy."""
import json
from pathlib import Path
import sys
import cv2
import numpy as np

data = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
w, h = data["image_size"]
cols, rows = data["board"]
K = np.array(data["K"]["data"]).reshape(3, 3)
D = np.array(data["D"]["data"])
grid = np.zeros((rows*cols, 1, 3))
grid[:, 0, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2) * data["square_size"]
counts = np.zeros((9, 16), dtype=int)
errors = []
for view in data["images"]:
    if not (view["enabled"] and view["detected"]):
        assert "rms_px" not in view
        continue
    p = np.array(view["corners"]).reshape(-1, 2)
    q, _ = cv2.fisheye.projectPoints(grid, np.array(view["rvec"]), np.array(view["tvec"]), K, D)
    rms = np.linalg.norm(p-q[:, 0])/np.sqrt(len(p))
    np.testing.assert_allclose(rms, view["rms_px"], atol=1e-5)
    errors.append((rms, view["path"]))
    np.add.at(counts, ((p[:, 1]*9/h).astype(int), (p[:, 0]*16/w).astype(int)), 1)
values = np.array([x for x, _ in errors])
np.testing.assert_allclose(np.sqrt(np.mean(values**2)), data["rms_px"], atol=1e-5)
np.testing.assert_allclose(values.mean(), data["mean_view_rms_px"], atol=1e-5)
np.testing.assert_array_equal(counts.flatten(), data["grid"]["data"])
np.testing.assert_allclose(np.count_nonzero(counts)/counts.size, data["coverage"])
print("Passed:", len(values), "views,", counts.sum(), "points,", np.count_nonzero(counts), "cells")
print("Mean:", values.mean(), "Highest:", sorted(errors, reverse=True)[:3])
