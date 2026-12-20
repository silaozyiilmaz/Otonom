import glob
import io
import json
import os
import tempfile

import matplotlib.pyplot as plt
import streamlit as st
from shapely.geometry import LineString

from src.geometry import load_mission
from src.planner import find_optimal_angle, plan_mission

st.set_page_config(page_title="P4 | Autonomous Drone Mission Planner", layout="wide")
st.title("Autonomous Drone Mission Planner (P4)")


def draw_mission(mission, res, ax, title_prefix=""):
    x, y = mission.area.exterior.xy
    ax.fill(x, y, alpha=0.2, fc="green", ec="darkgreen", lw=2, label="Çalışma Alanı")

    # Taranan şerit (swath)
    flight_line = LineString(res.waypoints)
    swath = flight_line.buffer(mission.swath_width / 2.0, cap_style=2).intersection(mission.flyable_area)
    if swath.geom_type == "Polygon":
        sx, sy = swath.exterior.xy
        ax.fill(sx, sy, alpha=0.25, fc="skyblue", ec="none", label="Taranan Alan")
    elif swath.geom_type == "MultiPolygon":
        for i, poly in enumerate(swath.geoms):
            sx, sy = poly.exterior.xy
            ax.fill(sx, sy, alpha=0.25, fc="skyblue", ec="none", label="Taranan Alan" if i == 0 else None)

    # Yasak bölgeler
    for i, nfz in enumerate(mission.no_fly_zones):
        nx, ny = nfz.exterior.xy
        ax.fill(nx, ny, alpha=0.55, fc="red", ec="darkred", lw=2, hatch="//", label="Yasak Bölge" if i == 0 else None)

    # Rota
    wx = [p[0] for p in res.waypoints]
    wy = [p[1] for p in res.waypoints]
    ax.plot(wx, wy, color="navy", lw=1.6, marker="o", markersize=2.5, label="Rota")
    ax.plot(wx[0], wy[0], marker="^", color="lime", markersize=9, mec="black", label="Başlangıç")
    ax.plot(wx[-1], wy[-1], marker="s", color="orange", markersize=8, mec="black", label="Bitiş")

    ax.set_title(
        f"{title_prefix}Açı: {res.scan_angle_deg:.0f}° | Süre: {res.estimated_time_sec:.1f} sn\n"
        f"Mesafe: {res.total_distance_m:.1f} m | Dönüş: {res.num_turns} | Kapsama: %{res.coverage_ratio_pct:.1f}"
    )
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_aspect("equal")
    ax.grid(True, linestyle="--", alpha=0.5)
    ax.legend(loc="upper right", fontsize=7)


# --- SOL PANEL: SENARYO VE PARAMETRELER ---
st.sidebar.header("1. Harita / Senaryo Seçimi")
source_mode = st.sidebar.radio("Girdi Kaynağı", ["Hazır Senaryolar", "JSON Dosyası Yükle"])

mission = None
if source_mode == "Hazır Senaryolar":
    files = sorted(glob.glob("scenarios/*.json"))
    selected = st.sidebar.selectbox("Senaryo", files, format_func=os.path.basename)
    if selected:
        mission = load_mission(selected)
else:
    uploaded = st.sidebar.file_uploader("Senaryo JSON Yükle", type=["json"])
    if uploaded:
        with tempfile.NamedTemporaryFile(delete=False, suffix=".json") as tmp:
            tmp.write(uploaded.read())
            tmp_path = tmp.name
        try:
            mission = load_mission(tmp_path)
        except Exception as e:
            st.error(f"Poligon / Dosya Hatası: {e}")
        finally:
            os.remove(tmp_path)

if mission is None:
    st.info("Devam etmek için sol panelden bir senaryo seçin veya JSON dosyası yükleyin.")
    st.stop()

st.sidebar.header("2. Uçuş Parametreleri")
mission.swath_width = st.sidebar.slider("Tarama Şeridi Genişliği (m)", 3.0, 25.0, float(mission.swath_width), 1.0)
mission.drone_speed = st.sidebar.slider("Drone Hızı (m/s)", 1.0, 15.0, float(mission.drone_speed), 0.5)
mission.turn_cost_sec = st.sidebar.slider("Dönüş Maliyeti (sn)", 0.0, 10.0, float(mission.turn_cost_sec), 0.5)

st.sidebar.header("3. Tarama Açısı Karşılaştırması")
angle_1 = st.sidebar.slider("1. Tarama Açısı (°)", 0, 175, 0, 5)
compare_mode = st.sidebar.radio("2. Rota Seçimi", ["Manuel Açı", "Otomatik Optimal Açı"])
if compare_mode == "Manuel Açı":
    angle_2 = st.sidebar.slider("2. Tarama Açısı (°)", 0, 175, 90, 5)
    res_2 = plan_mission(mission, float(angle_2))
    label_2 = "Alternatif | "
else:
    res_2, _ = find_optimal_angle(mission, step_deg=15.0)
    label_2 = "Optimal | "

res_1 = plan_mission(mission, float(angle_1))

# --- ÜST METRİK KARTLARI ---
st.subheader(f"Senaryo: {mission.name} (Net Uçulabilir Alan: {mission.flyable_area.area:.1f} m²)")
c1, c2, c3, c4, c5 = st.columns(5)
c1.metric("1. Rota Süresi", f"{res_1.estimated_time_sec:.1f} sn")
c2.metric("2. Rota Süresi", f"{res_2.estimated_time_sec:.1f} sn", f"{res_2.estimated_time_sec - res_1.estimated_time_sec:+.1f} sn", delta_color="inverse")
c3.metric("Kapsama (1 / 2)", f"%{res_1.coverage_ratio_pct:.1f} / %{res_2.coverage_ratio_pct:.1f}")
c4.metric("Dönüş (1 / 2)", f"{res_1.num_turns} / {res_2.num_turns}")
c5.metric("Yasak Alan İhlali", f"{res_1.nfz_violation_m:.2f} m / {res_2.nfz_violation_m:.2f} m")

# --- YAN YANA GRAFİK ---
fig, axes = plt.subplots(1, 2, figsize=(14, 6))
draw_mission(mission, res_1, axes[0], "1. Rota | ")
draw_mission(mission, res_2, axes[1], label_2)
plt.tight_layout()
st.pyplot(fig)

# --- ÇIKTI KAYDETME (PDF ZORUNLULUĞU) ---
st.subheader("Çıktıları İndir")
col_d1, col_d2 = st.columns(2)

# Waypoint JSON indir
export_data = {
    "scenario": mission.name,
    "scan_angle_deg": res_2.scan_angle_deg,
    "metrics": {
        "total_distance_m": round(res_2.total_distance_m, 2),
        "num_turns": res_2.num_turns,
        "estimated_time_sec": round(res_2.estimated_time_sec, 2),
        "coverage_ratio_pct": round(res_2.coverage_ratio_pct, 2),
        "nfz_violation_m": round(res_2.nfz_violation_m, 4),
    },
    "waypoints": [[round(x, 2), round(y, 2)] for x, y in res_2.waypoints],
}
col_d1.download_button(
    "2. Rota Waypoint'lerini İndir (JSON)",
    data=json.dumps(export_data, indent=2),
    file_name=f"{mission.name.lower().replace(' ', '_')}_waypoints.json",
    mime="application/json",
)

# Grafiği PNG indir
buf = io.BytesIO()
fig.savefig(buf, format="png", dpi=150, bbox_inches="tight")
col_d2.download_button(
    "Karşılaştırma Grafiğini İndir (PNG)",
    data=buf.getvalue(),
    file_name=f"{mission.name.lower().replace(' ', '_')}_comparison.png",
    mime="image/png",
)