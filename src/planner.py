"""Kapsama rotası planlayıcı (Boustrophedon hücre ayrıştırma + görünürlük grafı ile güvenli bağlantılar).

Akış (her tarama açısı için):
  1. Uçulabilir alan, tarama yönü yatay olacak şekilde -açı kadar döndürülür.
  2. Alan, içinden geçilerek birbirine ulaşılamayan bölgelere ayrılır (her biri ayrı kalkış / sortie).
  3. Her bölge eşit aralıklı paralel tarama satırlarıyla kesilir; satır parçaları x-ekseninde
     örtüşmelerine göre hücrelere (boustrophedon cell) gruplanır.
  4. Her hücre kendi içinde zig-zag taranır; hücreler açgözlü (en yakın giriş noktası) sırayla gezilir.
  5. Ardışık iki nokta arasındaki doğrudan geçiş uçulabilir alanın dışına çıkıyorsa, alanın köşelerinden
     kurulan görünürlük grafında Dijkstra ile en kısa güvenli yol bulunur.
  6. Rota geri döndürülür; mesafe, dönüş, süre, kapsama, bindirme ve ihlal metrikleri hesaplanır.
"""
import heapq
import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from shapely import affinity
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.prepared import prep
from shapely.strtree import STRtree

from src.geometry import MissionConfig

Coord = Tuple[float, float]
EPS = 1e-3          # geometrik tolerans (m)
TURN_THRESHOLD = 15.0


# --------------------------------------------------------------------------------------------
# Sonuç veri yapısı
# --------------------------------------------------------------------------------------------
@dataclass
class MissionResult:
    scan_angle_deg: float
    sorties: List[List[Coord]]                 # Her ayrık bölge için ayrı uçuş (waypoint listesi)
    sweep_segments: List[Tuple[Coord, Coord]]  # Tarama yapılan şerit merkez çizgileri
    total_distance_m: float
    sweep_distance_m: float
    transit_distance_m: float
    num_turns: int
    estimated_time_sec: float
    coverage_ratio_pct: float                  # Uçulabilir alanın (güvenlik payı hariç) kapsanma oranı
    field_coverage_pct: float                  # Net tarlanın (alan − yasak bölge) kapsanma oranı
    overlap_ratio_pct: float                   # Bindirmeli (iki kez taranan) alanın uçulabilir alana oranı
    nfz_violation_m: float                     # Rotanın yasak bölge içinde kalan uzunluğu (0 olmalı)
    outside_violation_m: float                 # Rotanın çalışma alanı dışında kalan uzunluğu (0 olmalı)
    min_clearance_m: Optional[float]           # Rotanın yasak bölgelere en yakın mesafesi
    num_cells: int
    battery_sorties: Optional[int]             # Batarya bütçesine göre gereken minimum kalkış sayısı
    plan_time_ms: float
    warnings: List[str] = field(default_factory=list)
    swath_geom: object = None                  # Görselleştirme: taranan alan
    overlap_geom: object = None                # Görselleştirme: bindirme alanı

    @property
    def waypoints(self) -> List[Coord]:
        return [p for s in self.sorties for p in s]

    @property
    def num_sorties(self) -> int:
        return len(self.sorties)

    @property
    def is_safe(self) -> bool:
        return self.nfz_violation_m < EPS and self.outside_violation_m < EPS

    def summary(self) -> Dict[str, float]:
        return {
            "angle_deg": round(self.scan_angle_deg, 1),
            "distance_m": round(self.total_distance_m, 1),
            "sweep_m": round(self.sweep_distance_m, 1),
            "transit_m": round(self.transit_distance_m, 1),
            "turns": self.num_turns,
            "time_s": round(self.estimated_time_sec, 1),
            "coverage_pct": round(self.coverage_ratio_pct, 2),
            "field_coverage_pct": round(self.field_coverage_pct, 2),
            "overlap_pct": round(self.overlap_ratio_pct, 2),
            "nfz_violation_m": round(self.nfz_violation_m, 3),
            "outside_violation_m": round(self.outside_violation_m, 3),
            "min_clearance_m": None if self.min_clearance_m is None else round(self.min_clearance_m, 2),
            "cells": self.num_cells,
            "sorties": self.num_sorties,
            "battery_sorties": self.battery_sorties,
            "waypoints": len(self.waypoints),
            "plan_ms": round(self.plan_time_ms, 1),
        }


# --------------------------------------------------------------------------------------------
# Görünürlük grafı: engel köşeleri üzerinden en kısa güvenli yol
# --------------------------------------------------------------------------------------------
class SafePathFinder:
    """Bir bölge (Polygon) içinde iki nokta arasında en kısa güvenli poligonal yolu bulur."""

    def __init__(self, region: Polygon):
        self.region = region
        self.zone = prep(region.buffer(EPS))
        self._nodes: Optional[List[Coord]] = None
        self._adj: Optional[Dict[int, List[Tuple[int, float]]]] = None
        self._cache: Dict[Tuple[Coord, Coord], float] = {}

    def visible(self, a: Coord, b: Coord) -> bool:
        if math.dist(a, b) < 1e-9:
            return True
        return self.zone.covers(LineString([a, b]))

    def _build(self):
        nodes: List[Coord] = list(self.region.exterior.coords)[:-1]
        for ring in self.region.interiors:
            nodes.extend(list(ring.coords)[:-1])
        adj: Dict[int, List[Tuple[int, float]]] = {i: [] for i in range(len(nodes))}
        for i in range(len(nodes)):
            for j in range(i + 1, len(nodes)):
                if self.visible(nodes[i], nodes[j]):
                    d = math.dist(nodes[i], nodes[j])
                    adj[i].append((j, d))
                    adj[j].append((i, d))
        self._nodes, self._adj = nodes, adj

    def length(self, a: Coord, b: Coord) -> float:
        """Güvenli yol uzunluğu (önbellekli); yol yoksa sonsuz."""
        key = (a, b) if a <= b else (b, a)
        if key not in self._cache:
            p = self.path(a, b)
            self._cache[key] = math.inf if p is None else sum(math.dist(p[i], p[i + 1]) for i in range(len(p) - 1))
        return self._cache[key]

    def path(self, a: Coord, b: Coord) -> Optional[List[Coord]]:
        """En kısa yol (a ve b dâhil). Yol yoksa None döner — sessizce düz çizgi DÖNMEZ."""
        if self.visible(a, b):
            return [a, b]
        if self._nodes is None:
            self._build()
        nodes, n = self._nodes, len(self._nodes)
        A, B = n, n + 1                     # geçici düğümler
        adj = {k: list(v) for k, v in self._adj.items()}
        adj[A], adj[B] = [], []
        for idx, q in ((A, a), (B, b)):
            for i, v in enumerate(nodes):
                if self.visible(q, v):
                    d = math.dist(q, v)
                    adj[idx].append((i, d))
                    adj[i].append((idx, d))
        coords = nodes + [a, b]

        dist = {A: 0.0}
        parent = {A: None}
        pq = [(0.0, A)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == B:
                break
            if d > dist.get(u, math.inf):
                continue
            for v, w in adj[u]:
                nd = d + w
                if nd < dist.get(v, math.inf):
                    dist[v], parent[v] = nd, u
                    heapq.heappush(pq, (nd, v))
        if B not in parent:
            return None
        out, cur = [], B
        while cur is not None:
            out.append(coords[cur])
            cur = parent[cur]
        return out[::-1]


# --------------------------------------------------------------------------------------------
# Tarama satırları ve hücre ayrıştırma (döndürülmüş koordinatlarda, tarama yönü = +x)
# --------------------------------------------------------------------------------------------
def _row_positions(min_y: float, max_y: float, width: float, overlap_pct: float) -> List[float]:
    """Satırları alanın iki kenarına w/2 mesafede başlayıp biten eşit aralıklarla yerleştirir.
    Aralık ≤ w·(1−bindirme) olduğundan dikey yönde boşluk kalmaz."""
    h = max_y - min_y
    if h <= width + 1e-9:
        return [(min_y + max_y) / 2.0]
    spacing = width * (1.0 - overlap_pct / 100.0)
    n = int(math.ceil((h - width) / spacing - 1e-9)) + 1
    step = (h - width) / (n - 1)
    return [min_y + width / 2.0 + i * step for i in range(n)]


def _lines_of(geom) -> List[LineString]:
    if geom.is_empty:
        return []
    if isinstance(geom, LineString):
        return [geom]
    if hasattr(geom, "geoms"):
        out = []
        for g in geom.geoms:
            out.extend(_lines_of(g))
        return out
    return []  # Point vb. (köşeye teğet) yok sayılır


def _row_segments(region: Polygon, y: float, min_x: float, max_x: float) -> List[Tuple[float, float]]:
    line = LineString([(min_x - 1.0, y), (max_x + 1.0, y)])
    segs = []
    for ls in _lines_of(region.intersection(line)):
        xs = [c[0] for c in ls.coords]
        x0, x1 = min(xs), max(xs)
        if x1 - x0 > EPS:
            segs.append((x0, x1))
    segs.sort()
    # Aynı satırda birbirine değen parçaları birleştir
    merged: List[List[float]] = []
    for x0, x1 in segs:
        if merged and x0 <= merged[-1][1] + EPS:
            merged[-1][1] = max(merged[-1][1], x1)
        else:
            merged.append([x0, x1])
    return [(a, b) for a, b in merged]


def _decompose_cells(rows: List[Tuple[float, List[Tuple[float, float]]]]) -> List[List[Tuple[float, float, float]]]:
    """Ardışık satır parçalarını x-örtüşmesine göre hücrelere gruplar.
    Bir parça, önceki satırda TEK bir parçayla örtüşüyor ve o parça da yalnız onunla örtüşüyorsa
    aynı hücreye eklenir; aksi hâlde (bölünme/birleşme olayı) yeni hücre başlar."""
    cells: List[List[Tuple[float, float, float]]] = []
    prev: List[Tuple[Tuple[float, float], int]] = []   # (parça, hücre indeksi)
    for y, segs in rows:
        def ov(a, b):
            return min(a[1], b[1]) - max(a[0], b[0]) > EPS
        cur = []
        for s in segs:
            parents = [k for k, (p, _) in enumerate(prev) if ov(p, s)]
            cell_idx = None
            if len(parents) == 1:
                p = prev[parents[0]][0]
                children = [t for t in segs if ov(p, t)]
                if len(children) == 1:
                    cell_idx = prev[parents[0]][1]
            if cell_idx is None:
                cells.append([])
                cell_idx = len(cells) - 1
            cells[cell_idx].append((y, s[0], s[1]))
            cur.append((s, cell_idx))
        prev = cur
    return cells


def _cell_route(cell, from_top: bool, start_left: bool) -> List[Coord]:
    rows = cell[::-1] if from_top else cell
    pts: List[Coord] = []
    left = start_left
    for y, x0, x1 in rows:
        pts.extend([(x0, y), (x1, y)] if left else [(x1, y), (x0, y)])
        left = not left
    return pts


EXACT_ORDER_MAX_CELLS = 7


def _order_cells(cells, start: Optional[Coord], dist_fn=math.dist) -> List[List[Coord]]:
    """Hücrelerin gezilme sırasını ve her hücrenin 4 giriş varyantından (alt/üst × sol/sağ) hangisinin
    kullanılacağını seçer; hücreler arası geçiş maliyeti dist_fn ile (varsayılan: güvenli yol uzunluğu) hesaplanır.
    ≤ EXACT_ORDER_MAX_CELLS hücrede alt küme dinamik programlaması (Held–Karp) ile kesin en iyi sıra,
    daha fazlasında açgözlü en-yakın-giriş sezgiseli kullanılır."""
    variants = [[_cell_route(c, ft, sl) for ft in (False, True) for sl in (True, False)] for c in cells]
    n = len(cells)

    def start_cost(pts):
        return 0.0 if start is None else dist_fn(start, pts[0])

    if n <= EXACT_ORDER_MAX_CELLS:
        # dp[(mask, i, v)] = (maliyet, önceki durum)
        dp: Dict[Tuple[int, int, int], Tuple[float, Optional[Tuple[int, int, int]]]] = {}
        for i in range(n):
            for v in range(4):
                dp[(1 << i, i, v)] = (start_cost(variants[i][v]), None)
        for mask in range(1, 1 << n):
            for i in range(n):
                if not mask & (1 << i):
                    continue
                for v in range(4):
                    key = (mask, i, v)
                    if key not in dp:
                        continue
                    cost, _ = dp[key]
                    end = variants[i][v][-1]
                    for j in range(n):
                        if mask & (1 << j):
                            continue
                        for u in range(4):
                            nk = (mask | (1 << j), j, u)
                            nc = cost + dist_fn(end, variants[j][u][0])
                            if nk not in dp or nc < dp[nk][0] - 1e-9:
                                dp[nk] = (nc, key)
        full = (1 << n) - 1
        state = min((k for k in dp if k[0] == full), key=lambda k: dp[k][0])
        order = []
        while state is not None:
            order.append(variants[state[1]][state[2]])
            state = dp[state][1]
        return order[::-1]

    # Açgözlü sezgisel
    order, todo, pos = [], set(range(n)), start
    while todo:
        best = None
        for i in todo:
            for v in range(4):
                pts = variants[i][v]
                d = (pts[0][1], pts[0][0]) if pos is None else (dist_fn(pos, pts[0]),)
                if best is None or d < best[0]:
                    best = (d, i, pts)
        _, i, pts = best
        todo.remove(i)
        order.append(pts)
        pos = pts[-1]
    return order


# --------------------------------------------------------------------------------------------
# Yardımcı metrikler
# --------------------------------------------------------------------------------------------
def _clean(points: List[Coord]) -> List[Coord]:
    out: List[Coord] = []
    for p in points:
        if not out or math.dist(p, out[-1]) > 1e-6:
            out.append(p)
    # Aynı doğru üzerindeki ara noktaları at (dönüş sayımını bozmasın)
    i = 1
    while 0 < i < len(out) - 1:
        a, b, c = out[i - 1], out[i], out[i + 1]
        cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        dot = (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1])
        if abs(cross) < 1e-6 and dot > 0:
            out.pop(i)
        else:
            i += 1
    return out


def count_turns(waypoints: List[Coord], threshold_deg: float = TURN_THRESHOLD) -> int:
    """Yön değişimi threshold'dan büyük olan her ara nokta bir dönüş sayılır."""
    turns = 0
    for i in range(1, len(waypoints) - 1):
        v1 = (waypoints[i][0] - waypoints[i - 1][0], waypoints[i][1] - waypoints[i - 1][1])
        v2 = (waypoints[i + 1][0] - waypoints[i][0], waypoints[i + 1][1] - waypoints[i][1])
        n1, n2 = math.hypot(*v1), math.hypot(*v2)
        if n1 < 1e-9 or n2 < 1e-9:
            continue
        c = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)))
        if math.degrees(math.acos(c)) >= threshold_deg:
            turns += 1
    return turns


def _rot(p: Coord, angle: float, origin) -> Coord:
    q = affinity.rotate(Point(p), angle, origin=origin)
    return (q.x, q.y)


# --------------------------------------------------------------------------------------------
# Ana planlayıcı
# --------------------------------------------------------------------------------------------
def _naive_order(rows) -> List[List[Coord]]:
    """Karşılaştırma tabanı (baseline): hücre ayrıştırma YOK. Her satırdaki tüm parçalar sırayla,
    satırlar zig-zag gezilir (engelin iki yanındaki parçalar arasında her satırda transit yapılır)."""
    pts: List[Coord] = []
    for r, (y, segs) in enumerate(rows):
        seq = segs if r % 2 == 0 else segs[::-1]
        for x0, x1 in seq:
            pts.extend([(x0, y), (x1, y)] if r % 2 == 0 else [(x1, y), (x0, y)])
    return [pts]


def plan_mission(mission: MissionConfig, scan_angle_deg: Optional[float] = None,
                 compute_geometry: bool = True, method: str = "cells") -> MissionResult:
    """method: "cells" (boustrophedon hücre ayrıştırma, varsayılan) veya "naive" (karşılaştırma tabanı)."""
    angle = float(mission.scan_angle_deg if scan_angle_deg is None else scan_angle_deg) % 180.0
    origin = mission.area.centroid
    w = mission.swath_width
    warnings = list(mission.warnings)

    t0 = time.perf_counter()
    regions = mission.regions
    if len(regions) > 1:
        warnings.append(
            f"Uçulabilir alan {len(regions)} ayrık bölgeye bölünmüş: alan içinden güvenli geçiş yok. "
            f"Her bölge ayrı kalkışla (sortie) planlandı."
        )

    sorties_rot: List[List[Coord]] = []
    sweep_rot: List[Tuple[Coord, Coord]] = []
    num_cells = 0
    cursor: Optional[Coord] = None
    remaining = [affinity.rotate(r, -angle, origin=origin) for r in regions]

    while remaining:
        # Bölge sırası: bir önceki uçuşun bitişine en yakın bölge
        if cursor is not None:
            remaining.sort(key=lambda r: r.distance(Point(cursor)))
        region = remaining.pop(0)
        min_x, min_y, max_x, max_y = region.bounds
        rows = [(y, _row_segments(region, y, min_x, max_x))
                for y in _row_positions(min_y, max_y, w, mission.overlap_pct)]
        rows = [(y, s) for y, s in rows if s]
        cells = [c for c in _decompose_cells(rows) if c]
        if not rows:
            warnings.append("Şerit genişliğine göre çok küçük bir bölge taranamadı.")
            continue
        finder = SafePathFinder(region)
        if method == "naive":
            ordered = _naive_order(rows)
            num_cells += 1
        else:
            ordered = _order_cells(cells, cursor, finder.length)
            num_cells += len(cells)

        # Hücre gezme sırası ve her hücrenin giriş köşesi
        route: List[Coord] = []
        for pts in ordered:
            for k in range(0, len(pts), 2):
                sweep_rot.append((pts[k], pts[k + 1]))
            # Hücre içi ve hücreler arası tüm bağlantıları güvenli yola çevir
            seq = ([route[-1]] if route else []) + pts
            for k in range(len(seq) - 1):
                a, b = seq[k], seq[k + 1]
                path = finder.path(a, b)
                if path is None:
                    warnings.append("Güvenli bağlantı bulunamadı; bağlantı düz çizgiyle işaretlendi (ihlal olarak raporlanır).")
                    path = [a, b]
                if not route:
                    route.append(path[0])
                route.extend(path[1:])
        sorties_rot.append(route)
        cursor = route[-1]

    plan_ms = (time.perf_counter() - t0) * 1000.0

    # Dünya koordinatlarına geri döndür
    sorties = [_clean([_rot(p, angle, origin) for p in s]) for s in sorties_rot]
    sweeps = [(_rot(a, angle, origin), _rot(b, angle, origin)) for a, b in sweep_rot]

    # --- Metrikler ---
    lines = [LineString(s) for s in sorties if len(s) >= 2]
    total = sum(l.length for l in lines)
    sweep_len = sum(math.dist(a, b) for a, b in sweeps)
    turns = sum(count_turns(s) for s in sorties)
    est_time = total / mission.drone_speed + turns * mission.turn_cost_sec

    flyable = mission.flyable_area
    field_net = mission.area.difference(unary_union(mission.no_fly_zones)) if mission.no_fly_zones else mission.area
    strips = [LineString([a, b]).buffer(w / 2.0, cap_style=2) for a, b in sweeps]
    strips_clip = [s.intersection(flyable) for s in strips]
    swath = unary_union(strips_clip) if strips_clip else Polygon()
    coverage = 100.0 * swath.area / flyable.area if flyable.area > 0 else 0.0
    field_cov = 100.0 * swath.intersection(field_net).area / field_net.area if field_net.area > 0 else 0.0
    overlap_area = max(0.0, sum(s.area for s in strips_clip) - swath.area)
    overlap_pct = 100.0 * overlap_area / flyable.area if flyable.area > 0 else 0.0

    overlap_geom = None
    if compute_geometry and len(strips_clip) > 1:
        tree = STRtree(strips_clip)
        parts = []
        for i, s in enumerate(strips_clip):
            for j in tree.query(s):
                if j > i:
                    inter = s.intersection(strips_clip[j])
                    if inter.area > 1e-6:
                        parts.append(inter)
        overlap_geom = unary_union(parts) if parts else None

    nfz_violation = 0.0
    min_clear = None
    if mission.no_fly_zones:
        nfz_union = unary_union(mission.no_fly_zones)
        inner = nfz_union.buffer(-EPS)
        nfz_violation = sum(l.intersection(inner).length for l in lines) if not inner.is_empty else 0.0
        min_clear = min(l.distance(nfz_union) for l in lines) if lines else None
    area_tol = mission.area.buffer(EPS)
    outside = sum(l.difference(area_tol).length for l in lines)

    if nfz_violation > EPS:
        warnings.append(f"UYARI: Rota yasak bölgeye {nfz_violation:.2f} m giriyor!")
    if outside > EPS:
        warnings.append(f"UYARI: Rota çalışma alanı dışına {outside:.2f} m çıkıyor!")
    if coverage < 95.0:
        warnings.append(f"Kapsama %{coverage:.1f}: köşe/ince bölgeler şerit genişliğine göre taranamıyor.")

    battery_sorties = None
    if mission.battery_sec:
        battery_sorties = max(len(sorties), int(math.ceil(est_time / mission.battery_sec)))
        if battery_sorties > len(sorties):
            warnings.append(
                f"Batarya bütçesi ({mission.battery_sec:.0f} s) görev süresine ({est_time:.0f} s) yetmiyor: "
                f"en az {battery_sorties} kalkış gerekir (eve dönüş yolu hesaba katılmadı)."
            )

    return MissionResult(
        scan_angle_deg=angle,
        sorties=sorties,
        sweep_segments=sweeps,
        total_distance_m=total,
        sweep_distance_m=sweep_len,
        transit_distance_m=max(0.0, total - sweep_len),
        num_turns=turns,
        estimated_time_sec=est_time,
        coverage_ratio_pct=min(100.0, coverage),
        field_coverage_pct=min(100.0, field_cov),
        overlap_ratio_pct=overlap_pct,
        nfz_violation_m=nfz_violation,
        outside_violation_m=outside,
        min_clearance_m=min_clear,
        num_cells=num_cells,
        battery_sorties=battery_sorties,
        plan_time_ms=plan_ms,
        warnings=list(dict.fromkeys(warnings)),
        swath_geom=swath if compute_geometry else None,
        overlap_geom=overlap_geom,
    )


def compare_angles(mission: MissionConfig, angles: List[float], compute_geometry: bool = False,
                   method: str = "cells") -> List[MissionResult]:
    """Verilen tarama açılarını aynı haritada çalıştırıp sonuçları döndürür."""
    return [plan_mission(mission, a, compute_geometry=compute_geometry, method=method) for a in angles]


def find_optimal_angle(mission: MissionConfig, step_deg: float = 5.0) -> Tuple[MissionResult, List[MissionResult]]:
    """0–180° aralığını tarar. Güvenli (ihlalsiz) ve en yüksek kapsamaya 1 puan yakın planlar içinden
    tahmini uçuş süresi en kısa olanı seçer. (180° simetri: θ ve θ+180° aynı şeritleri verir.)"""
    angles = list(np.arange(0.0, 180.0, step_deg))
    results = compare_angles(mission, angles)
    safe = [r for r in results if r.is_safe] or results
    best_cov = max(r.coverage_ratio_pct for r in safe)
    pool = [r for r in safe if r.coverage_ratio_pct >= best_cov - 1.0]
    best = min(pool, key=lambda r: r.estimated_time_sec)
    best = plan_mission(mission, best.scan_angle_deg, compute_geometry=True)
    return best, results
