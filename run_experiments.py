"""Tüm deneyleri çalıştırır ve sonuçları results/ klasörüne yazar.

    python run_experiments.py               # tüm deneyler
    python run_experiments.py --quick       # hızlı kontrol (rastgele test sayısı azaltılır)

Üretilen dosyalar:
  results/summary.csv            her senaryo için 0°, 90° ve optimal açı sonuçları
  results/angle_sweep.csv        her senaryo için 0–175° (5° adım) tüm açıların metrikleri
  results/baseline_vs_cells.csv  hücre ayrıştırmasız (naive) yöntem ile karşılaştırma
  results/swath_sensitivity.csv  şerit genişliği duyarlılığı
  results/random_stress.csv      seed'li rastgele poligon testi (seed'ler kayıtlı)
  results/timing.csv             planlama süresi (5 tekrar ortalama ± std)
  results/figures/*.png          rota, açı taraması ve özet grafikleri
"""
import argparse
import csv
import glob
import os
import statistics
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from src.geometry import load_mission, mission_from_dict
from src.planner import find_optimal_angle, plan_mission
from src.random_scenarios import random_mission
from src.visualize import draw_mission, plot_angle_sweep

OUT = "results"
FIG = os.path.join(OUT, "figures")
ANGLE_STEP = 5.0
TIMING_REPEATS = 5


def slug(path):
    return os.path.splitext(os.path.basename(path))[0]


def write_csv(path, rows):
    if not rows:
        return
    keys = list(rows[0].keys())
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print(f"  -> {path} ({len(rows)} satır)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="Rastgele testi 10 örnekle çalıştır")
    ap.add_argument("--seed", type=int, default=2026, help="Rastgele test başlangıç seed'i")
    ap.add_argument("--n-random", type=int, default=100)
    args = ap.parse_args()
    os.makedirs(FIG, exist_ok=True)

    files = sorted(glob.glob("scenarios/*.json"))
    summary, sweep_rows, base_rows, timing_rows = [], [], [], []

    print("1) Senaryolar: 0° / 90° / optimal açı + açı taraması")
    for path in files:
        m = load_mission(path)
        best, sweep = find_optimal_angle(m, step_deg=ANGLE_STEP)
        r0 = plan_mission(m, 0.0)
        r90 = plan_mission(m, 90.0)
        for tag, r in (("0", r0), ("90", r90), ("optimal", best)):
            summary.append({"scenario": slug(path), "variant": tag, **r.summary(), "warnings": " | ".join(r.warnings)})
        for r in sweep:
            sweep_rows.append({"scenario": slug(path), **r.summary()})

        fig, axes = plt.subplots(1, 2, figsize=(15, 6))
        draw_mission(axes[0], m, r0, "0° | ")
        draw_mission(axes[1], m, best, "Optimal | ")
        fig.suptitle(m.name, fontsize=12, fontweight="bold")
        fig.tight_layout()
        fig.savefig(os.path.join(FIG, f"route_{slug(path)}.png"), dpi=110)
        plt.close(fig)
        fig = plot_angle_sweep(m, sweep, best)
        fig.savefig(os.path.join(FIG, f"angles_{slug(path)}.png"), dpi=110)
        plt.close(fig)

        # Baseline karşılaştırması (aynı açı: optimal)
        rn = plan_mission(m, best.scan_angle_deg, compute_geometry=False, method="naive")
        base_rows.append({
            "scenario": slug(path), "angle_deg": best.scan_angle_deg,
            "naive_distance_m": round(rn.total_distance_m, 1), "cells_distance_m": round(best.total_distance_m, 1),
            "naive_time_s": round(rn.estimated_time_sec, 1), "cells_time_s": round(best.estimated_time_sec, 1),
            "naive_transit_m": round(rn.transit_distance_m, 1), "cells_transit_m": round(best.transit_distance_m, 1),
            "naive_safe": rn.is_safe, "cells_safe": best.is_safe,
            "time_gain_pct": round(100 * (rn.estimated_time_sec - best.estimated_time_sec) / rn.estimated_time_sec, 1),
        })

        # Planlama süresi (çizim hariç, yalnızca planlama)
        ts = []
        for _ in range(TIMING_REPEATS):
            t = time.perf_counter()
            plan_mission(m, best.scan_angle_deg, compute_geometry=False)
            ts.append((time.perf_counter() - t) * 1000)
        timing_rows.append({"scenario": slug(path), "repeats": TIMING_REPEATS,
                            "mean_ms": round(statistics.mean(ts), 2), "std_ms": round(statistics.stdev(ts), 2)})
        print(f"  {slug(path):28s} optimal={best.scan_angle_deg:5.1f}°  süre={best.estimated_time_sec:7.1f}s  "
              f"kapsama=%{best.coverage_ratio_pct:5.1f}  ihlal={best.nfz_violation_m + best.outside_violation_m:.2f}m")

    write_csv(os.path.join(OUT, "summary.csv"), summary)
    write_csv(os.path.join(OUT, "angle_sweep.csv"), sweep_rows)
    write_csv(os.path.join(OUT, "baseline_vs_cells.csv"), base_rows)
    write_csv(os.path.join(OUT, "timing.csv"), timing_rows)

    print("2) Şerit genişliği duyarlılığı (01_ic_bosluklu)")
    sens = []
    m = load_mission("scenarios/01_ic_bosluklu.json")
    for w in (4, 6, 8, 10, 12, 15, 20, 25):
        m.swath_width = float(w)
        best, _ = find_optimal_angle(m, step_deg=15.0)
        sens.append({"swath_width_m": w, **best.summary()})
    write_csv(os.path.join(OUT, "swath_sensitivity.csv"), sens)
    fig, ax1 = plt.subplots(figsize=(7, 4))
    ax1.plot([r["swath_width_m"] for r in sens], [r["time_s"] for r in sens], "o-", color="#1f3a93", label="Süre (s)")
    ax1.set_xlabel("Şerit genişliği (m)"); ax1.set_ylabel("Tahmini süre (s)", color="#1f3a93")
    ax2 = ax1.twinx()
    ax2.plot([r["swath_width_m"] for r in sens], [r["coverage_pct"] for r in sens], "s--", color="#d35400")
    ax2.set_ylabel("Kapsama (%)", color="#d35400")
    ax1.grid(True, ls="--", alpha=0.4); ax1.set_title("Şerit genişliği duyarlılığı — İç Boşluklu Arazi")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "swath_sensitivity.png"), dpi=110); plt.close(fig)

    n_rand = 10 if args.quick else args.n_random
    print(f"3) Rastgele dayanıklılık testi: {n_rand} görev, seed {args.seed}..{args.seed + n_rand - 1}")
    rand_rows = []
    for k in range(n_rand):
        seed = args.seed + k
        data = random_mission(seed)
        try:
            m = mission_from_dict(data)
            best, _ = find_optimal_angle(m, step_deg=15.0)
            r0 = plan_mission(m, 0.0, compute_geometry=False)
            rand_rows.append({"seed": seed, "status": "OK", "vertices": len(data["area_polygon"]),
                              "nfz": len(data["no_fly_zones"]), "swath_width": m.swath_width,
                              "safe": best.is_safe and r0.is_safe,
                              "time_0deg_s": round(r0.estimated_time_sec, 1),
                              "time_opt_s": round(best.estimated_time_sec, 1),
                              "opt_gain_pct": round(100 * (r0.estimated_time_sec - best.estimated_time_sec) / r0.estimated_time_sec, 1),
                              **{k2: v for k2, v in best.summary().items() if k2 in
                                 ("angle_deg", "coverage_pct", "cells", "sorties", "plan_ms")}})
        except ValueError as e:
            rand_rows.append({"seed": seed, "status": f"GEÇERSİZ GİRDİ: {e}"})
    write_csv(os.path.join(OUT, "random_stress.csv"), rand_rows)
    ok = [r for r in rand_rows if r["status"] == "OK"]
    if ok:
        print(f"  güvenli: {sum(r['safe'] for r in ok)}/{len(ok)}  "
              f"ort. kapsama: %{statistics.mean(r['coverage_pct'] for r in ok):.1f}  "
              f"min kapsama: %{min(r['coverage_pct'] for r in ok):.1f}  "
              f"ort. optimal açı kazancı: %{statistics.mean(r['opt_gain_pct'] for r in ok):.1f}")
    print("Tamamlandı.")


if __name__ == "__main__":
    main()
