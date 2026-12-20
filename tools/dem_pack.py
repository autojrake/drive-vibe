import json, numpy as np
a = np.load("/tmp/dem/window.npy"); m = json.load(open("/tmp/dem/window.json"))
w, h = m["w"], m["h"]
rx = (m["east"] - m["west"]) / w; ry = (m["north"] - m["south"]) / h
base = float(np.floor(a.min()))
q = np.clip(np.round((a - base) * 100), 0, 65535).astype("<u2")
import base64
json.dump({"format": "uint16 little-endian centimetres above base, base64", "data": base64.b64encode(q.tobytes()).decode()},
          open("/mnt/project-files/drive-vibe/web/terrain.json", "w"))
info = {"w": w, "h": h, "south": m["south"] + ry / 2, "north": m["north"] - ry / 2,
        "west": m["west"] + rx / 2, "east": m["east"] - rx / 2, "base": base, "scale": 0.01,
        "source": "USGS 3DEP 1/3 arc-second (public domain)"}
json.dump(info, open("/tmp/dem/terrain_info.json", "w"))
print(info, q.nbytes)
