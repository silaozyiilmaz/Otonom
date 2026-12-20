import glob
import matplotlib.pyplot as plt
from src.geometry import load_mission
from src.planner import plan_mission, find_optimal_angle


def plot_comparison(mission, res_a, res_b):
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))

    for ax, res in zip(axes, [res_a, res_b]):
        x, y = mission.area.exterior.xy
        ax.fill(x, y, alpha=0.2, fc="green", ec="darkgreen", lw=2)

        for nfz in mission.no_fly_zones:
            nx, ny = nfz.exterior.xy
            ax.fill(nx, ny, alpha=0.55, fc="red", ec="darkred", lw=2, hatch="//")

        wx = [p[0] for p in res.waypoints]
        wy = [p[1] for p in res.waypoints]
        ax.plot(wx, wy, color="navy", lw=1.6, marker="o", markersize=2.5)
        ax.plot(wx[0], wy[0], marker="^", color="lime", markersize=9, mec="black")
        ax.plot(wx[-1], wy[-1], marker="s", color="orange", markersize=8, mec="black")

        ax.set_title(
            f"Açı: {res.scan_angle_deg:.0f}° | Süre: {res.estimated_time_sec:.1f} sn\n"
            f"Mesafe: {res.total_distance_m:.1f} m | Dönüş: {res.num_turns} | Kapsama: %{res.coverage_ratio_pct:.1f}"
        )
        ax.set_aspect("equal")
        ax.grid(True, linestyle="--", alpha=0.5)

    fig.suptitle(f"Tarama Yönü Karşılaştırması: {mission.name}", fontsize=13, fontweight="bold")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    scenario_files = sorted(glob.glob("scenarios/*.json"))
    print(f"{'Senaryo':<30} | {'Açı':>5} | {'Mesafe(m)':>9} | {'Dönüş':>5} | {'Süre(sn)':>8} | {'Kapsama':>8} | {'İhlal':>6}")
    print("-" * 90)

    last_mission = None
    for path in scenario_files:
        mission = load_mission(path)
        r0 = plan_mission(mission, 0.0)
        r90 = plan_mission(mission, 90.0)
        best, _ = find_optimal_angle(mission, step_deg=15.0)

        for tag, r in [("0°", r0), ("90°", r90), (f"Opt({best.scan_angle_deg:.0f}°)", best)]:
            print(
                f"{mission.name:<30} | {tag:>5} | {r.total_distance_m:>9.1f} | "
                f"{r.num_turns:>5} | {r.estimated_time_sec:>8.1f} | %{r.coverage_ratio_pct:>6.1f} | {r.nfz_violation_m:>6.2f}"
            )
        print("-" * 90)
        last_mission = (mission, r0, best)

    # Son senaryo (Düzensiz Poligon) için 0° vs Optimal Açı yan yana grafiği
    if last_mission:
        plot_comparison(*last_mission)