"""Streamlit arayüzü:  streamlit run app.py"""
import csv
import glob
import io
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import streamlit as st

from src.geometry import mission_from_dict
from src.planner import find_optimal_angle, plan_mission
from src.visualize import draw_mission, plot_angle_sweep

st.set_page_config(page_title="P4 | Autonomous Drone Mission Planner", layout="wide")
st.title("Autonomous Drone Mission Planner (P4)")
st.caption("Boustrophedon hücre ayrıştırma · görünürlük grafı ile güvenli bağlantılar · tarama açısı optimizasyonu")

# ------------------------------------------------------------------ 1. Girdi
st.sidebar.header("1. Alan / Senaryo")
source = st.sidebar.radio("Girdi kaynağı", ["Hazır senaryo", "JSON dosyası yükle", "Poligonu elle düzenle"])

files = sorted(glob.glob("scenarios/*.json"))
raw = None
if source == "Hazır senaryo":
    sel = st.sidebar.selectbox("Senaryo", files, format_func=os.path.basename)
    raw = json.load(open(sel, encoding="utf-8"))
elif source == "JSON dosyası yükle":
    up = st.sidebar.file_uploader("Senaryo JSON", type=["json"])
    if up:
        try:
            raw = json.loads(up.read().decode("utf-8"))
        except json.JSONDecodeError as e:
            st.error(f"JSON okunamadı: {e}")
else:
    base = st.sidebar.selectbox("Şablon", files, format_func=os.path.basename)
    template = json.load(open(base, encoding="utf-8"))
    st.sidebar.markdown("Köşeleri `[x, y]` listesi olarak düzenleyin (metre).")
    area_txt = st.sidebar.text_area("Alan poligonu", json.dumps(template["area_polygon"]), height=110)
    nfz_txt = st.sidebar.text_area("Yasak bölgeler (poligon listesi)", json.dumps(template.get("no_fly_zones", [])), height=110)
    try:
        raw = {**template, "name": "Kullanıcı tanımlı alan",
               "area_polygon": json.loads(area_txt), "no_fly_zones": json.loads(nfz_txt)}
    except json.JSONDecodeError as e:
        st.error(f"Koordinat listesi okunamadı: {e}")

if raw is None:
    st.info("Sol panelden bir senaryo seçin, JSON yükleyin veya poligonu elle girin.")
    st.stop()

p = raw.get("parameters", {})
st.sidebar.header("2. Uçuş parametreleri")
params = {
    "swath_width": st.sidebar.number_input("Tarama şeridi genişliği (m)", 0.5, 500.0, float(p.get("swath_width", 10)), 0.5),
    "drone_speed": st.sidebar.number_input("Drone hızı (m/s)", 0.1, 50.0, float(p.get("drone_speed", 5)), 0.5),
    "turn_cost_sec": st.sidebar.number_input("Dönüş maliyeti (s)", 0.0, 60.0, float(p.get("turn_cost_sec", 3)), 0.5),
    "safety_margin": st.sidebar.number_input("Yasak bölge güvenlik payı (m)", 0.0, 100.0, float(p.get("safety_margin", 2)), 0.5),
    "overlap_pct": st.sidebar.slider("Şerit bindirmesi (%)", 0, 50, int(p.get("overlap_pct", 0)), 5),
    "scan_angle_deg": float(p.get("scan_angle_deg", 0)),
}
use_batt = st.sidebar.checkbox("Batarya bütçesi uygula", value=bool(p.get("battery_sec")))
if use_batt:
    params["battery_sec"] = st.sidebar.number_input("Tek batarya uçuş süresi (s)", 30.0, 20000.0, float(p.get("battery_sec") or 900), 30.0)

try:
    mission = mission_from_dict({**raw, "parameters": params})
except (ValueError, KeyError, TypeError) as e:
    st.error(f"Geçersiz görev girdisi: {e}")
    st.stop()

st.sidebar.header("3. Tarama açısı karşılaştırması")
method = st.sidebar.radio("Yöntem", ["cells", "naive"], format_func=lambda m: {
    "cells": "Hücre ayrıştırmalı (önerilen)", "naive": "Ayrıştırmasız (karşılaştırma tabanı)"}[m])
angle_1 = st.sidebar.slider("1. rota açısı (°)", 0, 175, int(params["scan_angle_deg"]) % 180, 5)
mode_2 = st.sidebar.radio("2. rota", ["Otomatik optimal açı", "Manuel açı"])
show_wp = st.sidebar.checkbox("Waypoint noktalarını göster", True)

res_1 = plan_mission(mission, float(angle_1), method=method)
sweep = None
if mode_2 == "Manuel açı":
    angle_2 = st.sidebar.slider("2. rota açısı (°)", 0, 175, 90, 5)
    res_2, label_2 = plan_mission(mission, float(angle_2), method=method), "Alternatif | "
else:
    step = st.sidebar.select_slider("Arama adımı (°)", [1, 2, 5, 10, 15], 5)
    res_2, sweep = find_optimal_angle(mission, step_deg=float(step))
    label_2 = "Optimal | "

# ------------------------------------------------------------------ 2. Uyarılar ve metrikler
st.subheader(f"{mission.name} — uçulabilir alan {mission.flyable_area.area:,.0f} m², {len(mission.regions)} bölge")
for w in dict.fromkeys(res_1.warnings + res_2.warnings):
    (st.error if w.startswith("UYARI") else st.warning)(w)
if res_1.is_safe and res_2.is_safe:
    st.success("Her iki rota da yasak bölge ve alan sınırı ihlali içermiyor.")

c = st.columns(6)
c[0].metric("Süre (1 / 2)", f"{res_1.estimated_time_sec:.0f} / {res_2.estimated_time_sec:.0f} s",
            f"{res_2.estimated_time_sec - res_1.estimated_time_sec:+.0f} s", delta_color="inverse")
c[1].metric("Mesafe (1 / 2)", f"{res_1.total_distance_m:.0f} / {res_2.total_distance_m:.0f} m")
c[2].metric("Dönüş (1 / 2)", f"{res_1.num_turns} / {res_2.num_turns}")
c[3].metric("Kapsama (1 / 2)", f"%{res_1.coverage_ratio_pct:.1f} / %{res_2.coverage_ratio_pct:.1f}")
c[4].metric("Bindirme (1 / 2)", f"%{res_1.overlap_ratio_pct:.1f} / %{res_2.overlap_ratio_pct:.1f}")
c[5].metric("İhlal (1 / 2)", f"{res_1.nfz_violation_m + res_1.outside_violation_m:.2f} / "
                              f"{res_2.nfz_violation_m + res_2.outside_violation_m:.2f} m")

fig, axes = plt.subplots(1, 2, figsize=(16, 6.5))
draw_mission(axes[0], mission, res_1, "1. rota | ", show_waypoints=show_wp)
draw_mission(axes[1], mission, res_2, label_2, show_waypoints=show_wp)
fig.tight_layout()
st.pyplot(fig)

with st.expander("Tüm metrikler (tablo)", expanded=False):
    st.dataframe([{"rota": "1", **res_1.summary()}, {"rota": "2", **res_2.summary()}])

if sweep:
    st.subheader("Açıya göre görev metrikleri")
    fig_s = plot_angle_sweep(mission, sweep, res_2)
    st.pyplot(fig_s)

# ------------------------------------------------------------------ 3. Çıktılar
st.subheader("Çıktıları kaydet")
d = st.columns(4)
slug = mission.name.lower().replace(" ", "_")
export = {"scenario": mission.name, "parameters": params, "metrics": res_2.summary(), "warnings": res_2.warnings,
          "sorties": [[[round(x, 3), round(y, 3)] for x, y in s] for s in res_2.sorties]}
d[0].download_button("2. rota waypoint'leri (JSON)", json.dumps(export, ensure_ascii=False, indent=2),
                     f"{slug}_waypoints.json", "application/json")
buf = io.BytesIO()
fig.savefig(buf, format="png", dpi=150, bbox_inches="tight")
d[1].download_button("Karşılaştırma grafiği (PNG)", buf.getvalue(), f"{slug}_comparison.png", "image/png")
rows = [r.summary() for r in (sweep or [res_1, res_2])]
sio = io.StringIO()
wr = csv.DictWriter(sio, fieldnames=list(rows[0].keys()))
wr.writeheader(); wr.writerows(rows)
d[2].download_button("Metrikler (CSV)", sio.getvalue(), f"{slug}_metrics.csv", "text/csv")
d[3].download_button("Senaryo (JSON)", json.dumps({**raw, "parameters": params}, ensure_ascii=False, indent=2),
                     f"{slug}_scenario.json", "application/json")
