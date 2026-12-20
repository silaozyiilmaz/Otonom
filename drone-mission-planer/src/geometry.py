import json
from dataclasses import dataclass
from typing import List, Tuple
from shapely.geometry import Polygon
from shapely.ops import unary_union
from shapely.validation import explain_validity


@dataclass
class MissionConfig:
    name: str
    area: Polygon
    no_fly_zones: List[Polygon]
    flyable_area: Polygon
    swath_width: float
    drone_speed: float
    turn_cost_sec: float
    scan_angle_deg: float


def load_mission(filepath: str) -> MissionConfig:
    with open(filepath, "r", encoding="utf-8") as f:
        data = json.load(f)

    # 1. Ana çalışma alanını oluştur ve doğrula
    area = Polygon(data["area_polygon"])
    if not area.is_valid or area.area <= 0:
        raise ValueError(f"Geçersiz alan poligonu: {explain_validity(area)}")

    # 2. Yasak bölgeleri oluştur ve doğrula
    nfz_list = []
    for idx, coords in enumerate(data.get("no_fly_zones", [])):
        nfz = Polygon(coords)
        if not nfz.is_valid or nfz.area <= 0:
            raise ValueError(f"Geçersiz yasak bölge #{idx + 1}: {explain_validity(nfz)}")
        nfz_list.append(nfz)

    # 3. Uçulabilir net alanı hesapla (Alan - Yasak Bölgeler)
    if nfz_list:
        combined_nfz = unary_union(nfz_list)
        flyable_area = area.difference(combined_nfz)
    else:
        flyable_area = area

    if flyable_area.is_empty:
        raise ValueError("Yasak bölgeler tüm çalışma alanını kaplıyor, uçulabilir alan yok!")

    params = data["parameters"]
    return MissionConfig(
        name=data.get("name", "Isimsiz Gorev"),
        area=area,
        no_fly_zones=nfz_list,
        flyable_area=flyable_area,
        swath_width=float(params["swath_width"]),
        drone_speed=float(params["drone_speed"]),
        turn_cost_sec=float(params["turn_cost_sec"]),
        scan_angle_deg=float(params["scan_angle_deg"]),
    )