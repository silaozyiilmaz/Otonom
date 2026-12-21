"""Seed'li rastgele görev üretici (genellenebilirlik / dayanıklılık testi için)."""
import math
import random
from typing import Dict, List

from shapely.geometry import Polygon, box


def random_mission(seed: int) -> Dict:
    """Yıldız biçimli (içbükey olabilen) rastgele bir alan ve alanın içinde 0–3 yasak bölge üretir.
    Aynı seed her zaman aynı görevi verir."""
    rng = random.Random(seed)
    n = rng.randint(5, 12)
    angles = sorted(rng.uniform(0, 2 * math.pi) for _ in range(n))
    r_max = rng.uniform(60, 150)
    pts = [(round(r_max * rng.uniform(0.45, 1.0) * math.cos(a), 2),
            round(r_max * rng.uniform(0.45, 1.0) * math.sin(a), 2)) for a in angles]
    area = Polygon(pts)
    if not area.is_valid:
        area = area.buffer(0)
    width = round(rng.uniform(6, 16), 1)

    nfz: List = []
    minx, miny, maxx, maxy = area.bounds
    for _ in range(rng.randint(0, 3)):
        for _attempt in range(20):
            w, h = rng.uniform(8, 30), rng.uniform(8, 30)
            x, y = rng.uniform(minx, maxx - w), rng.uniform(miny, maxy - h)
            b = box(x, y, x + w, y + h)
            if area.contains(b):
                nfz.append([[round(c[0], 2), round(c[1], 2)] for c in list(b.exterior.coords)[:-1]])
                break

    return {
        "name": f"Rastgele seed={seed}",
        "area_polygon": [list(c) for c in list(area.exterior.coords)[:-1]],
        "no_fly_zones": nfz,
        "parameters": {
            "swath_width": width,
            "drone_speed": round(rng.uniform(4, 10), 1),
            "turn_cost_sec": round(rng.uniform(1, 5), 1),
            "scan_angle_deg": 0.0,
            "safety_margin": round(rng.uniform(0, 4), 1),
        },
    }
