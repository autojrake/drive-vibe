import os, json, numpy as np, rasterio
from rasterio.windows import from_bounds
os.environ["CURL_CA_BUNDLE"] = "/root/.ccr/ca-bundle.crt"
url = "/vsicurl/https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/13/TIFF/current/n40w087/USGS_13_n40w087.tif"
S, W, N, E = 39.5532, -86.2013, 39.5971, -86.1657   # OSM bounds plus ~200 m
with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR", CPL_VSIL_CURL_ALLOWED_EXTENSIONS=".tif"):
    with rasterio.open(url) as src:
        print(src.crs, src.res, src.dtypes, src.nodata, src.shape)
        win = from_bounds(W, S, E, N, src.transform).round_offsets().round_lengths()
        a = src.read(1, window=win).astype("float32")
        t = src.window_transform(win)
h, w = a.shape
west, north = t.c, t.f
east, south = west + t.a * w, north + t.e * h
print("grid", w, h, "bounds", south, west, north, east, "min/max", a.min(), a.max())
np.save("/tmp/dem/window.npy", a)
json.dump({"w": w, "h": h, "south": south, "west": west, "north": north, "east": east}, open("/tmp/dem/window.json", "w"))
