"""Ortak çizim fonksiyonları (CLI, deney betiği ve Streamlit arayüzü aynı görselleri kullanır)."""
from typing import List

import matplotlib.pyplot as plt
from matplotlib.patches import Patch, PathPatch
from matplotlib.path import Path
from matplotlib.lines import Line2D
from shapely.geometry import Polygon
from shapely.geometry.polygon import orient

from src.geometry import MissionConfig
from src.planner import MissionResult

SORTIE_COLORS = ["#1f3a93", "#d35400", "#8e44ad", "#16a085", "#c0392b", "#2c3e50"]


def _polys(geom) -> List[Polygon]:
    if geom is None or geom.is_empty:
        return []
    if isinstance(geom, Polygon):
        return [geom]
    return [g for g in getattr(geom, "geoms", []) if isinstance(g, Polygon)]


def _fill(ax, poly: Polygon, **kw):
    """İç boşlukları (delikleri) doğru gösteren dolgu: halkalar tek bir Path olarak çizilir."""
    poly = orient(poly, 1.0)  # dış halka CCW, delikler CW (nonzero dolgu kuralı)
    verts, codes = [], []
    for ring in [poly.exterior, *poly.interiors]:
        pts = list(ring.coords)
        verts.extend(pts)
        codes.extend([Path.MOVETO] + [Path.LINETO] * (len(pts) - 2) + [Path.CLOSEPOLY])
    ax.add_patch(PathPatch(Path(verts, codes), **kw))


def draw_mission(ax, mission: MissionConfig, res: MissionResult, title_prefix: str = "",
                 show_swath: bool = True, show_overlap: bool = True, show_waypoints: bool = True):
    _fill(ax, mission.area, fc="#cde8c4", ec="darkgreen", lw=2)

    if show_swath:
        for p in _polys(res.swath_geom):
            _fill(ax, p, fc="#7fb3d5", alpha=0.35, ec="none")
    if show_overlap:
        for p in _polys(res.overlap_geom):
            _fill(ax, p, fc="#f4d03f", alpha=0.8, ec="none")

    keep = mission.keep_out
    for p in _polys(keep):
        ax.plot(*p.exterior.xy, color="darkred", lw=1, ls="--")
    for nfz in mission.no_fly_zones:
        _fill(ax, nfz, fc="#e74c3c", alpha=0.6, ec="darkred", lw=1.5, hatch="//")

    for k, s in enumerate(res.sorties):
        if len(s) < 2:
            continue
        c = SORTIE_COLORS[k % len(SORTIE_COLORS)]
        xs, ys = zip(*s)
        ax.plot(xs, ys, color=c, lw=1.4, marker="o" if show_waypoints else None, markersize=2.5)
        ax.plot(xs[0], ys[0], marker="^", color="lime", markersize=10, mec="black", zorder=5)
        ax.plot(xs[-1], ys[-1], marker="s", color="orange", markersize=8, mec="black", zorder=5)

    sortie_txt = f" | Kalkış: {res.num_sorties}" if res.num_sorties > 1 else ""
    ax.set_title(
        f"{title_prefix}Açı {res.scan_angle_deg:.0f}° | Süre {res.estimated_time_sec:.0f} s | {res.total_distance_m:.0f} m\n"
        f"Dönüş {res.num_turns} | Kapsama %{res.coverage_ratio_pct:.1f} | Bindirme %{res.overlap_ratio_pct:.1f} | "
        f"İhlal {res.nfz_violation_m + res.outside_violation_m:.2f} m{sortie_txt}",
        fontsize=9,
    )
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    minx, miny, maxx, maxy = mission.area.bounds
    pad = 0.06 * max(maxx - minx, maxy - miny)
    ax.set_xlim(minx - pad, maxx + pad)
    ax.set_ylim(miny - pad, maxy + pad)
    ax.set_aspect("equal")
    ax.grid(True, ls="--", alpha=0.4)

    handles = [
        Patch(fc="#cde8c4", ec="darkgreen", label="Çalışma alanı"),
        Patch(fc="#7fb3d5", alpha=0.5, label="Taranan şerit"),
        Patch(fc="#f4d03f", label="Bindirme (çakışan şerit)"),
        Patch(fc="#e74c3c", alpha=0.6, hatch="//", label="Yasak bölge"),
        Line2D([0], [0], color="darkred", ls="--", label="Güvenlik payı"),
        Line2D([0], [0], color=SORTIE_COLORS[0], marker="o", ms=3, label="Rota / waypoint"),
        Line2D([0], [0], marker="^", color="w", mfc="lime", mec="k", ms=9, label="Başlangıç"),
        Line2D([0], [0], marker="s", color="w", mfc="orange", mec="k", ms=8, label="Bitiş"),
    ]
    ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=7, frameon=False)


def plot_comparison(mission, res_a, res_b, label_a="", label_b=""):
    fig, axes = plt.subplots(1, 2, figsize=(15, 6))
    draw_mission(axes[0], mission, res_a, label_a)
    draw_mission(axes[1], mission, res_b, label_b)
    fig.suptitle(f"Tarama yönü karşılaştırması — {mission.name}", fontsize=12, fontweight="bold")
    fig.tight_layout()
    return fig


def plot_angle_sweep(mission, results, best=None):
    """Tarama açısına göre süre / mesafe / dönüş / kapsama değişimi."""
    a = [r.scan_angle_deg for r in results]
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.5), sharex=True)
    series = [
        ("Tahmini süre (s)", [r.estimated_time_sec for r in results]),
        ("Toplam mesafe (m)", [r.total_distance_m for r in results]),
        ("Dönüş sayısı", [r.num_turns for r in results]),
        ("Kapsama (%)", [r.coverage_ratio_pct for r in results]),
    ]
    for ax, (label, vals) in zip(axes.flat, series):
        ax.plot(a, vals, color="#1f3a93", marker="o", ms=3, lw=1.5)
        if best is not None:
            ax.axvline(best.scan_angle_deg, color="#d35400", ls="--", lw=1.2, label=f"Seçilen {best.scan_angle_deg:.0f}°")
            ax.legend(fontsize=8, frameon=False)
        ax.set_ylabel(label)
        ax.grid(True, ls="--", alpha=0.4)
    for ax in axes[1]:
        ax.set_xlabel("Tarama açısı (°)")
    fig.suptitle(f"Açı taraması — {mission.name}", fontsize=12, fontweight="bold")
    fig.tight_layout()
    return fig
