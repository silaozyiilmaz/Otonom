# import matplotlib.pyplot as plt
# from src.geometry import load_mission


# def plot_mission_area(mission):
#     fig, ax = plt.subplots(figsize=(8, 6))

#     # Ana alanı çiz
#     x, y = mission.area.exterior.xy
#     ax.fill(x, y, alpha=0.25, fc="green", ec="darkgreen", lw=2, label="Çalışma Alanı")

#     # Yasak bölgeleri çiz
#     for i, nfz in enumerate(mission.no_fly_zones):
#         nx, ny = nfz.exterior.xy
#         label = "Yasak Bölge (No-Fly)" if i == 0 else None
#         ax.fill(nx, ny, alpha=0.5, fc="red", ec="darkred", lw=2, hatch="//", label=label)

#     ax.set_title(f"{mission.name} | Net Uçulabilir Alan: {mission.flyable_area.area:.1f} m²")
#     ax.set_xlabel("X (metre)")
#     ax.set_ylabel("Y (metre)")
#     ax.set_aspect("equal")
#     ax.grid(True, linestyle="--", alpha=0.5)
#     ax.legend()
#     plt.tight_layout()
#     plt.show()


# if __name__ == "__main__":
#     mission = load_mission("scenarios/01_ic_bosluklu.json")
#     print(f"Yüklendi: {mission.name}")
#     print(f"Toplam Alan: {mission.area.area:.1f} m² | Net Uçulabilir Alan: {mission.flyable_area.area:.1f} m²")
#     plot_mission_area(mission)

    #PART2 
import matplotlib.pyplot as plt
from shapely.geometry import LineString
from src.geometry import load_mission
from src.planner import plan_mission


def plot_mission_result(mission, result):
    fig, ax = plt.subplots(figsize=(9, 7))

    # 1. Ana çalışma alanı
    x, y = mission.area.exterior.xy
    ax.fill(x, y, alpha=0.2, fc="green", ec="darkgreen", lw=2, label="Çalışma Alanı")

    # 2. Taranan şerit (swath) görselleştirmesi
    flight_line = LineString(result.waypoints)
    swath = flight_line.buffer(mission.swath_width / 2.0, cap_style=2).intersection(mission.flyable_area)
    if swath.geom_type == "Polygon":
        sx, sy = swath.exterior.xy
        ax.fill(sx, sy, alpha=0.25, fc="skyblue", ec="none", label="Taranan Alan (Swath)")
    elif swath.geom_type == "MultiPolygon":
        for i, poly in enumerate(swath.geoms):
            sx, sy = poly.exterior.xy
            ax.fill(sx, sy, alpha=0.25, fc="skyblue", ec="none", label="Taranan Alan (Swath)" if i == 0 else None)

    # 3. Yasak bölgeler
    for i, nfz in enumerate(mission.no_fly_zones):
        nx, ny = nfz.exterior.xy
        ax.fill(nx, ny, alpha=0.55, fc="red", ec="darkred", lw=2, hatch="//", label="Yasak Bölge" if i == 0 else None)

    # 4. Uçuş rotası ve waypoint'ler
    wx = [p[0] for p in result.waypoints]
    wy = [p[1] for p in result.waypoints]
    ax.plot(wx, wy, color="navy", lw=1.8, marker="o", markersize=3, label="Drone Rotası")
    ax.plot(wx[0], wy[0], marker="^", color="lime", markersize=10, mec="black", label="Başlangıç")
    ax.plot(wx[-1], wy[-1], marker="s", color="orange", markersize=9, mec="black", label="Bitiş")

    ax.set_title(
        f"{mission.name} (Açı: {result.scan_angle_deg}°)\n"
        f"Kapsama: %{result.coverage_ratio_pct:.1f} | Mesafe: {result.total_distance_m:.1f} m | "
        f"Dönüş: {result.num_turns} | Süre: {result.estimated_time_sec:.1f} sn | İhlal: {result.nfz_violation_m:.2f} m"
    )
    ax.set_xlabel("X (metre)")
    ax.set_ylabel("Y (metre)")
    ax.set_aspect("equal")
    ax.grid(True, linestyle="--", alpha=0.5)
    ax.legend(loc="upper right", fontsize=8)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    mission = load_mission("scenarios/01_ic_bosluklu.json")
    result = plan_mission(mission, scan_angle_deg=0.0)

    print(f"--- {mission.name} (Açı: {result.scan_angle_deg}°) ---")
    print(f"Waypoint Sayısı : {len(result.waypoints)}")
    print(f"Kapsama Oranı   : %{result.coverage_ratio_pct:.2f}")
    print(f"Toplam Mesafe   : {result.total_distance_m:.2f} m")
    print(f"Dönüş Sayısı    : {result.num_turns}")
    print(f"Tahmini Süre    : {result.estimated_time_sec:.2f} sn")
    print(f"Yasak Alan İhlal: {result.nfz_violation_m:.4f} m")

    plot_mission_result(mission, result)