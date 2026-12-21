"""Görev girdilerinin (alan poligonu, yasak bölgeler, uçuş parametreleri) yüklenmesi ve doğrulanması."""
import json
from dataclasses import dataclass, field
from typing import List, Optional

from shapely.geometry import MultiPolygon, Polygon
from shapely.ops import unary_union
from shapely.validation import explain_validity

# Mitre birleşimi: buffer köşeleri yuvarlatmaz, köşe sayısı (ve görünürlük grafı) küçük kalır.
_MITRE = 2


@dataclass
class MissionConfig:
    name: str
    area: Polygon                       # Çalışma alanı (iç boşluklar dâhil)
    no_fly_zones: List[Polygon]         # Kullanıcının tanımladığı yasak bölgeler
    swath_width: float                  # Tarama şeridi genişliği (m)
    drone_speed: float                  # Seyir hızı (m/s)
    turn_cost_sec: float                # Her dönüşte harcanan ek süre (s)
    scan_angle_deg: float = 0.0         # Varsayılan tarama yönü (derece, x eksenine göre)
    safety_margin: float = 2.0          # Yasak bölgelerden bırakılacak güvenlik mesafesi (m)
    overlap_pct: float = 0.0            # Komşu şeritler arası istenen bindirme (sidelap) yüzdesi
    battery_sec: Optional[float] = None # Tek batarya ile uçuş süresi (s); None = sınırsız
    warnings: List[str] = field(default_factory=list)

    @property
    def keep_out(self):
        """Güvenlik payı eklenmiş yasak bölge birleşimi (rota buraya giremez)."""
        if not self.no_fly_zones:
            return Polygon()
        nfz = unary_union(self.no_fly_zones)
        if self.safety_margin > 0:
            nfz = nfz.buffer(self.safety_margin, join_style=_MITRE)
        return nfz

    @property
    def flyable_area(self):
        """Uçulabilir net alan = çalışma alanı − (yasak bölgeler ⊕ güvenlik payı)."""
        flyable = self.area.difference(self.keep_out) if self.no_fly_zones else self.area
        return flyable.buffer(0)

    @property
    def regions(self) -> List[Polygon]:
        """Birbirine alan içinden bağlı olmayan uçulabilir bölgeler (büyükten küçüğe)."""
        geom = self.flyable_area
        polys = [geom] if isinstance(geom, Polygon) else [g for g in getattr(geom, "geoms", []) if isinstance(g, Polygon)]
        polys = [p for p in polys if p.area > 1e-6]
        return sorted(polys, key=lambda p: -p.area)


def _make_polygon(coords, label: str, holes=None) -> Polygon:
    if coords is None or len(coords) < 3:
        raise ValueError(f"{label}: en az 3 köşe gerekli.")
    poly = Polygon(coords, holes or None)
    if not poly.is_valid:
        raise ValueError(f"{label} geçersiz: {explain_validity(poly)}")
    if poly.area <= 0:
        raise ValueError(f"{label} alanı sıfır.")
    return poly


def mission_from_dict(data: dict) -> MissionConfig:
    """JSON sözlüğünden görev oluşturur; geçersiz girdide açıklayıcı ValueError fırlatır."""
    area = _make_polygon(data.get("area_polygon"), "Alan poligonu", data.get("area_holes"))

    warnings: List[str] = []
    nfz_list: List[Polygon] = []
    for idx, coords in enumerate(data.get("no_fly_zones", [])):
        nfz = _make_polygon(coords, f"Yasak bölge #{idx + 1}")
        if not nfz.intersects(area):
            warnings.append(f"Yasak bölge #{idx + 1} çalışma alanının dışında, etkisi yok.")
        nfz_list.append(nfz)

    p = data.get("parameters", {})
    def num(key, default=None, positive=False):
        if key not in p:
            if default is None:
                raise ValueError(f"Eksik parametre: '{key}'")
            return float(default)
        val = float(p[key])
        if positive and val <= 0:
            raise ValueError(f"'{key}' pozitif olmalı (verilen: {val}).")
        if val < 0:
            raise ValueError(f"'{key}' negatif olamaz (verilen: {val}).")
        return val

    overlap = num("overlap_pct", 0.0)
    if overlap >= 90:
        raise ValueError("overlap_pct %90'dan küçük olmalı.")
    battery = p.get("battery_sec")

    mission = MissionConfig(
        name=data.get("name", "Isimsiz Gorev"),
        area=area,
        no_fly_zones=nfz_list,
        swath_width=num("swath_width", positive=True),
        drone_speed=num("drone_speed", positive=True),
        turn_cost_sec=num("turn_cost_sec", 0.0),
        scan_angle_deg=num("scan_angle_deg", 0.0),
        safety_margin=num("safety_margin", 2.0),
        overlap_pct=overlap,
        battery_sec=float(battery) if battery else None,
        warnings=warnings,
    )
    if not mission.regions:
        raise ValueError("Yasak bölgeler (güvenlik payıyla) tüm çalışma alanını kaplıyor, uçulabilir alan yok!")
    return mission


def load_mission(filepath: str) -> MissionConfig:
    with open(filepath, "r", encoding="utf-8") as f:
        return mission_from_dict(json.load(f))
