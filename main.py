"""Komut satırı arayüzü.

Örnekler:
  python main.py scenarios/01_ic_bosluklu.json                    # senaryodaki açıyla planla ve göster
  python main.py scenarios/05_duzensiz_poligon.json --angle 45
  python main.py scenarios/07_U_icbukey.json --compare 0 90       # iki açıyı yan yana karşılaştır
  python main.py scenarios/07_U_icbukey.json --optimal            # 0–180° tara, en iyi açıyı seç
  python main.py scenarios/01_ic_bosluklu.json --swath 8 --margin 3 --save cikti.png --export rota.json
"""
import argparse
import json

import matplotlib.pyplot as plt

from src.geometry import load_mission
from src.planner import find_optimal_angle, plan_mission
from src.visualize import draw_mission, plot_angle_sweep, plot_comparison


def print_result(name, r):
    s = r.summary()
    print(f"--- {name} | açı {s['angle_deg']}° ---")
    print(f"Waypoint / hücre / kalkış : {s['waypoints']} / {s['cells']} / {s['sorties']}")
    print(f"Toplam mesafe            : {s['distance_m']} m (tarama {s['sweep_m']} m + transit {s['transit_m']} m)")
    print(f"Dönüş sayısı             : {s['turns']}")
    print(f"Tahmini süre             : {s['time_s']} s")
    print(f"Kapsama (uçulabilir/net) : %{s['coverage_pct']} / %{s['field_coverage_pct']}")
    print(f"Bindirme                 : %{s['overlap_pct']}")
    print(f"İhlal (yasak/dış)        : {s['nfz_violation_m']} m / {s['outside_violation_m']} m")
    print(f"Yasak bölgeye min. mesafe: {s['min_clearance_m']} m")
    if s["battery_sorties"]:
        print(f"Batarya ile kalkış       : {s['battery_sorties']}")
    print(f"Planlama süresi          : {s['plan_ms']} ms")
    for w in r.warnings:
        print(f"[!] {w}")


def main():
    ap = argparse.ArgumentParser(description="P4 Autonomous Drone Mission Planner")
    ap.add_argument("scenario", help="Senaryo JSON dosyası")
    ap.add_argument("--angle", type=float, help="Tarama açısı (°)")
    ap.add_argument("--compare", type=float, nargs=2, metavar=("A1", "A2"), help="İki açıyı karşılaştır")
    ap.add_argument("--optimal", action="store_true", help="0–180° tarayıp en kısa süreli açıyı seç")
    ap.add_argument("--step", type=float, default=5.0, help="Optimal arama adımı (°)")
    ap.add_argument("--swath", type=float, help="Şerit genişliği (m)")
    ap.add_argument("--speed", type=float, help="Hız (m/s)")
    ap.add_argument("--turn-cost", type=float, help="Dönüş maliyeti (s)")
    ap.add_argument("--margin", type=float, help="Yasak bölge güvenlik payı (m)")
    ap.add_argument("--overlap", type=float, help="Şerit bindirmesi (%%)")
    ap.add_argument("--method", choices=["cells", "naive"], default="cells")
    ap.add_argument("--save", help="Grafiği PNG olarak kaydet")
    ap.add_argument("--export", help="Waypoint'leri ve metrikleri JSON olarak kaydet")
    ap.add_argument("--no-show", action="store_true", help="Pencere açma")
    args = ap.parse_args()

    m = load_mission(args.scenario)
    for attr, val in (("swath_width", args.swath), ("drone_speed", args.speed), ("turn_cost_sec", args.turn_cost),
                      ("safety_margin", args.margin), ("overlap_pct", args.overlap)):
        if val is not None:
            setattr(m, attr, val)

    if args.compare:
        ra, rb = (plan_mission(m, a, method=args.method) for a in args.compare)
        print_result(m.name, ra)
        print_result(m.name, rb)
        fig = plot_comparison(m, ra, rb, "1. ", "2. ")
        result = rb
    elif args.optimal:
        result, sweep = find_optimal_angle(m, step_deg=args.step)
        print_result(m.name + " (optimal)", result)
        fig = plot_angle_sweep(m, sweep, result)
        fig2, ax = plt.subplots(figsize=(10, 7))
        draw_mission(ax, m, result, "Optimal | ")
        fig2.tight_layout()
    else:
        result = plan_mission(m, args.angle, method=args.method)
        print_result(m.name, result)
        fig, ax = plt.subplots(figsize=(10, 7))
        draw_mission(ax, m, result)
        fig.tight_layout()

    if args.save:
        fig.savefig(args.save, dpi=150, bbox_inches="tight")
        print(f"Grafik kaydedildi: {args.save}")
    if args.export:
        with open(args.export, "w", encoding="utf-8") as f:
            json.dump({"scenario": m.name, "metrics": result.summary(), "warnings": result.warnings,
                       "sorties": [[[round(x, 3), round(y, 3)] for x, y in s] for s in result.sorties]},
                      f, ensure_ascii=False, indent=2)
        print(f"Waypoint'ler kaydedildi: {args.export}")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
