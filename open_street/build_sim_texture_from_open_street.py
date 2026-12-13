import io
import math
import os
import time
import requests
from PIL import Image

# --- 1. Square Bounds (South Oakkalapa <-> ShweDagon) ---
MIN_LAT = 16.807570902636
MAX_LAT = 16.863149366700
MIN_LON = 96.136897991057
MAX_LON = 96.194965159431

ZOOM = 15
TILE_SIZE = 256
OUT_SIZE = 2048
CACHE_DIR = "./tile_cache"
OUT_FILE = "yangon_sim_square.png"

# OpenStreetMap default template (လိုအပ်ပါက အခြား {z}/{x}/{y} tile URL ပြောင်းနိုင်သည်)
TILE_URL_TEMPLATE = "https://tile.openstreetmap.org/{z}/{x}/{y}.png"

# OSM usage policy အရ descriptive User-Agent နှင့် request delay ထည့်ထားသည်
USER_AGENT = "MuJoCo-Drone-Sim-TextureBuilder/1.0 (local-simulation-cache)"
REQUEST_DELAY_SEC = 0.25


def latlon_to_global_pixel(lat: float, lon: float, zoom: int, tile_size: int = 256):
    """Web Mercator global pixel coordinates (px, py)"""
    lat = max(min(lat, 85.05112878), -85.05112878)
    lat_rad = math.radians(lat)
    n = 2.0 ** zoom
    xtile = (lon + 180.0) / 360.0 * n
    ytile = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n
    return xtile * tile_size, ytile * tile_size


def get_cached_or_fetch_tile(z: int, x: int, y: int) -> Image.Image:
    """Local cache ရှိလျှင် ဖတ်မည်၊ မရှိမှသာ တစ်ခါ download လုပ်ပြီး cache သိမ်းမည်"""
    cache_path = os.path.join(CACHE_DIR, str(z), str(x), f"{y}.png")
    if os.path.exists(cache_path):
        return Image.open(cache_path).convert("RGB")

    os.makedirs(os.path.dirname(cache_path), exist_ok=True)
    url = TILE_URL_TEMPLATE.format(z=z, x=x, y=y)
    headers = {"User-Agent": USER_AGENT}

    resp = requests.get(url, headers=headers, timeout=15)
    resp.raise_for_status()

    img = Image.open(io.BytesIO(resp.content)).convert("RGB")
    img.save(cache_path, format="PNG")
    time.sleep(REQUEST_DELAY_SEC)
    return img


def build_sim_square_texture():
    px_left, py_top = latlon_to_global_pixel(MAX_LAT, MIN_LON, ZOOM, TILE_SIZE)
    px_right, py_bottom = latlon_to_global_pixel(MIN_LAT, MAX_LON, ZOOM, TILE_SIZE)

    x_min_tile = int(math.floor(px_left / TILE_SIZE))
    x_max_tile = int(math.floor(px_right / TILE_SIZE))
    y_min_tile = int(math.floor(py_top / TILE_SIZE))
    y_max_tile = int(math.floor(py_bottom / TILE_SIZE))

    cols = x_max_tile - x_min_tile + 1
    rows = y_max_tile - y_min_tile + 1
    canvas = Image.new("RGB", (cols * TILE_SIZE, rows * TILE_SIZE))

    total_tiles = cols * rows
    done = 0
    for ty in range(y_min_tile, y_max_tile + 1):
        for tx in range(x_min_tile, x_max_tile + 1):
            tile_img = get_cached_or_fetch_tile(ZOOM, tx, ty)
            canvas.paste(tile_img, ((tx - x_min_tile) * TILE_SIZE, (ty - y_min_tile) * TILE_SIZE))
            done += 1
            print(f"\rProcessing tiles: {done}/{total_tiles}", end="", flush=True)
    print()

    crop_box = (
        int(round(px_left - x_min_tile * TILE_SIZE)),
        int(round(py_top - y_min_tile * TILE_SIZE)),
        int(round(px_right - x_min_tile * TILE_SIZE)),
        int(round(py_bottom - y_min_tile * TILE_SIZE)),
    )
    cropped = canvas.crop(crop_box)

    resample_filter = getattr(Image, "Resampling", Image).LANCZOS
    square_tex = cropped.resize((OUT_SIZE, OUT_SIZE), resample_filter)
    square_tex.save(OUT_FILE, format="PNG")
    print(f"Saved local simulation texture: {OUT_FILE} ({OUT_SIZE}x{OUT_SIZE})")


if __name__ == "__main__":
    build_sim_square_texture()