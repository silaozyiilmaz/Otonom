import heapq
import math
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np
from shapely.affinity import rotate
from shapely.geometry import LineString, MultiLineString, MultiPolygon, Point, Polygon

from src.geometry import MissionConfig

Coord = Tuple[float, float]


@dataclass
class MissionResult:
    scan_angle_deg: float
    waypoints: List[Coord]
    total_distance_m: float
    num_turns: int
    estimated_time_sec: float
    coverage_ratio_pct: float
    nfz_violation_m: float


def _extract_polygon_vertices(geom) -> List[Coord]:
    """Polygon veya MultiPolygon içindeki tüm dış ve iç (delik) köşeleri toplar."""
    vertices = []
    polys = [geom] if isinstance(geom, Polygon) else list(geom.geoms)
    for poly in polys:
        vertices.extend(list(poly.exterior.coords)[:-1])
        for interior in poly.interiors:
            vertices.extend(list(interior.coords)[:-1])
    return vertices


def _shortest_safe_path(p1: Coord, p2: Coord, flyable_area) -> List[Coord]:
    """İki nokta arası direkt geçiş yasak bölgeye çarpıyorsa köşelerden en kısa güvenli yolu bulur."""
    safe_zone = flyable_area.buffer(1e-4)
    direct = LineString([p1, p2])
    if direct.within(safe_zone):
        return [p1, p2]

    # Görünürlük grafı (Visibility Graph) düğümleri
    nodes = [p1, p2] + _extract_polygon_vertices(flyable_area)
    n = len(nodes)
    adj = {i: [] for i in range(n)}

    for i in range(n):
        for j in range(i + 1, n):
            seg = LineString([nodes[i], nodes[j]])
            if seg.within(safe_zone):
                dist = math.hypot(nodes[i][0] - nodes[j][0], nodes[i][1] - nodes[j][1])
                adj[i].append((j, dist))
                adj[j].append((i, dist))

    # Dijkstra ile 0 (p1) -> 1 (p2) en kısa yol
    pq = [(0.0, 0)]
    dist_map = {0: 0.0}
    parent = {0: None}

    while pq:
        d, u = heapq.heappop(pq)
        if u == 1:
            break
        if d > dist_map.get(u, float("inf")):
            continue
        for v, w in adj[u]:
            nd = d + w
            if nd < dist_map.get(v, float("inf")):
                dist_map[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd, v))

    if 1 not in parent:
        return [p1, p2]  # Ulaşılamayan uç durum (ihlal metriğinde yakalanır)

    path_idx = []
    curr = 1
    while curr is not None:
        path_idx.append(curr)
        curr = parent[curr]
    path_idx.reverse()
    return [nodes[i] for i in path_idx]


def _count_turns(waypoints: List[Coord], angle_threshold_deg: float = 15.0) -> int:
    """Ardışık segmentler arasındaki yön değişimlerinden dönüş sayısını hesaplar."""
    if len(waypoints) < 3:
        return 0
    turns = 0
    for i in range(1, len(waypoints) - 1):
        v1 = (waypoints[i][0] - waypoints[i - 1][0], waypoints[i][1] - waypoints[i - 1][1])
        v2 = (waypoints[i + 1][0] - waypoints[i][0], waypoints[i + 1][1] - waypoints[i][1])
        n1 = math.hypot(*v1)
        n2 = math.hypot(*v2)
        if n1 < 1e-6 or n2 < 1e-6:
            continue
        cos_a = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)))
        angle = math.degrees(math.acos(cos_a))
        if angle >= angle_threshold_deg:
            turns += 1
    return turns


def plan_mission(mission: MissionConfig, scan_angle_deg: float | None = None) -> MissionResult:
    angle = mission.scan_angle_deg if scan_angle_deg is None else scan_angle_deg
    origin = mission.area.centroid

    # 1. Alanı yatay tarama yapabilmek için -angle kadar döndür
    rotated_flyable = rotate(mission.flyable_area, -angle, origin=origin)
    min_x, min_y, max_x, max_y = rotated_flyable.bounds

    # 2. Paralel tarama çizgilerini oluştur ve uçulabilir alanla kes
    y_coords = np.arange(min_y + mission.swath_width / 2.0, max_y, mission.swath_width)
    if len(y_coords) == 0:
        y_coords = [(min_y + max_y) / 2.0]

    ordered_segments: List[Tuple[Coord, Coord]] = []
    for row_idx, y in enumerate(y_coords):
        scan_line = LineString([(min_x - 10.0, y), (max_x + 10.0, y)])
        intersection = rotated_flyable.intersection(scan_line)

        row_segs = []
        if isinstance(intersection, LineString) and intersection.length > 1e-3:
            row_segs.append(intersection)
        elif isinstance(intersection, MultiLineString):
            for geom in intersection.geoms:
                if geom.length > 1e-3:
                    row_segs.append(geom)

        # Boustrophedon (zig-zag) sıralaması
        row_segs.sort(key=lambda s: min(s.coords[0][0], s.coords[-1][0]))
        if row_idx % 2 == 1:
            row_segs.reverse()

        for seg in row_segs:
            c0, c1 = seg.coords[0], seg.coords[-1]
            # Çift satırlarda soldan sağa, tek satırlarda sağdan sola
            if (row_idx % 2 == 0 and c0[0] > c1[0]) or (row_idx % 2 == 1 and c0[0] < c1[0]):
                c0, c1 = c1, c0
            ordered_segments.append((c0, c1))

    # 3. Segmentleri orijinal açıya geri döndür
    world_segments = []
    for c0, c1 in ordered_segments:
        p0 = rotate(Point(c0), angle, origin=origin)
        p1 = rotate(Point(c1), angle, origin=origin)
        world_segments.append(((p0.x, p0.y), (p1.x, p1.y)))

    # 4. Segmentleri güvenli geçişlerle birleştir
    waypoints: List[Coord] = []
    for p0, p1 in world_segments:
        if not waypoints:
            waypoints.extend([p0, p1])
        else:
            connector = _shortest_safe_path(waypoints[-1], p0, mission.flyable_area)
            waypoints.extend(connector[1:])
            waypoints.append(p1)

    # Ardışık tekrar eden noktaları temizle
    cleaned_waypoints: List[Coord] = []
    for wp in waypoints:
        if not cleaned_waypoints or math.hypot(wp[0] - cleaned_waypoints[-1][0], wp[1] - cleaned_waypoints[-1][1]) > 1e-4:
            cleaned_waypoints.append(wp)

    # 5. Görev metriklerini hesapla
    flight_line = LineString(cleaned_waypoints)
    total_distance = flight_line.length
    num_turns = _count_turns(cleaned_waypoints)
    est_time = (total_distance / mission.drone_speed) + (num_turns * mission.turn_cost_sec)

    # Kapsama oranı: Uçuş rotasının şerit genişliği kadar taranan alanı / net uçulabilir alan
    swath_area = flight_line.buffer(mission.swath_width / 2.0, cap_style=2)
    covered = swath_area.intersection(mission.flyable_area).area
    coverage_pct = min(100.0, (covered / mission.flyable_area.area) * 100.0)

    # Yasak bölge ihlali kontrolü (0.0 olmalı)
    nfz_violation = 0.0
    for nfz in mission.no_fly_zones:
        # Sadece sınır teğetlerini değil, gerçekten içine giren kısmı ölçmek için minik negatif buffer
        inner_nfz = nfz.buffer(-1e-3)
        if not inner_nfz.is_empty:
            nfz_violation += flight_line.intersection(inner_nfz).length

    return MissionResult(
        scan_angle_deg=angle,
        waypoints=cleaned_waypoints,
        total_distance_m=total_distance,
        num_turns=num_turns,
        estimated_time_sec=est_time,
        coverage_ratio_pct=coverage_pct,
        nfz_violation_m=nfz_violation,
    )
def compare_angles(mission: MissionConfig, angles: List[float]) -> List[MissionResult]:
    """Verilen tarama açılarını aynı haritada çalıştırıp sonuçları döndürür."""
    return [plan_mission(mission, scan_angle_deg=a) for a in angles]


def find_optimal_angle(mission: MissionConfig, step_deg: float = 15.0) -> Tuple[MissionResult, List[MissionResult]]:
    """0-180 derece arasını tarayıp tahmini uçuş süresi en kısa olan optimal açıyı bulur."""
    angles = list(np.arange(0.0, 180.0, step_deg))
    results = compare_angles(mission, angles)
    # Önce ihlalsiz (0 m) olanlar içinden en kısa süreli olanı seç
    valid = [r for r in results if r.nfz_violation_m < 1e-3]
    best = min(valid if valid else results, key=lambda r: r.estimated_time_sec)
    return best, results