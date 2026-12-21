# P4 | Autonomous Drone Mission Planner

2D poligonal bir çalışma alanı (ör. tarım arazisi) için yasak bölgeleri (No-Fly Zone) ve güvenlik payını dikkate alarak
**tam kapsama** uçuş rotası (Coverage Path Planning) üreten, farklı tarama açılarını karşılaştıran ve görev metriklerini
hesaplayan yazılım tabanlı görev planlayıcı.

**Yöntem özeti:** paralel şeritlerle (boustrophedon / lawnmower) tarama · içbükey alanlar ve engeller için
**boustrophedon hücre ayrıştırma** · hücre sırası için alt küme dinamik programlaması · yasak bölgeleri dolaşan
bağlantılar için **görünürlük grafı + Dijkstra** · 0–180° **tarama açısı optimizasyonu** · batarya bütçesi.

## Sistem gereksinimleri

- Python **3.10+** (geliştirme/test: Python 3.13, Linux ve Windows)
- Bağımlılıklar (`requirements.txt`): shapely ≥ 2.0, numpy ≥ 1.24, matplotlib ≥ 3.7, streamlit ≥ 1.30, pytest ≥ 7
  (test edilen sürümler: shapely 2.2.0, numpy 2.5.3, matplotlib 3.11.2, streamlit 1.68.0, pytest 9.1.1)
- GPU, internet veya özel donanım gerekmez.

## Kurulum

```bash
python -m venv venv
# Windows:
venv\Scripts\activate
# macOS / Linux:
source venv/bin/activate

pip install -r requirements.txt
```

## Çalıştırma

| Amaç | Komut |
|---|---|
| Görsel arayüz (önerilen) | `streamlit run app.py` → tarayıcıda `http://localhost:8501` |
| Tek senaryo planla ve göster | `python main.py scenarios/01_ic_bosluklu.json` |
| Belirli açıyla planla | `python main.py scenarios/05_duzensiz_poligon.json --angle 45` |
| İki açıyı karşılaştır | `python main.py scenarios/07_U_icbukey.json --compare 0 90` |
| Optimal açıyı bul | `python main.py scenarios/07_U_icbukey.json --optimal` |
| Parametre değiştir + çıktı kaydet | `python main.py scenarios/01_ic_bosluklu.json --swath 8 --margin 3 --save rota.png --export rota.json` |
| Tüm deneyler (CSV + grafikler) | `python run_experiments.py` (≈ 40 s) → `results/` |
| Otomatik testler | `python -m pytest -q` (82 test, ≈ 2 s) |

### Arayüz (app.py)

- **Girdi:** hazır senaryo seçimi, JSON yükleme veya alan/yasak bölge köşelerini elle düzenleme.
- **Parametreler:** şerit genişliği, hız, dönüş maliyeti, güvenlik payı, şerit bindirmesi, batarya bütçesi.
- **Karşılaştırma:** 1. rota (manuel açı) ↔ 2. rota (manuel veya otomatik optimal açı); hücre ayrıştırmalı ve
  ayrıştırmasız yöntem seçimi; açıya göre süre/mesafe/dönüş/kapsama grafikleri.
- **Görselleştirme:** rota ve waypoint'ler, taranan şeritler, **çakışan (bindirmeli) şeritler** (sarı), yasak bölge ve
  güvenlik payı, ayrık bölgeler için farklı renkli kalkışlar.
- **Uyarılar:** ayrık bölgeler, düşük kapsama, ihlal, batarya yetersizliği arayüzde açıkça gösterilir.
- **Çıktı kaydetme:** waypoint JSON, karşılaştırma PNG, metrik CSV, düzenlenmiş senaryo JSON.

## Senaryo dosyası biçimi

```json
{
  "name": "Ic Bosluklu Tarim Arazisi",
  "area_polygon": [[0, 0], [100, 0], [100, 80], [0, 80]],
  "area_holes": [],
  "no_fly_zones": [[[35, 25], [65, 25], [65, 55], [35, 55]]],
  "parameters": {
    "swath_width": 10.0,
    "drone_speed": 5.0,
    "turn_cost_sec": 3.0,
    "scan_angle_deg": 0.0,
    "safety_margin": 2.0,
    "overlap_pct": 0.0,
    "battery_sec": null
  }
}
```

Zorunlu: `area_polygon`, `swath_width`, `drone_speed`. Diğerleri isteğe bağlıdır (varsayılanlar: dönüş 0 s, açı 0°,
güvenlik payı 2 m, bindirme %0, batarya sınırsız). Koordinatlar metre cinsindendir. Geçersiz (kendini kesen,
< 3 köşeli, sıfır alanlı) poligonlar ve tüm alanı kaplayan yasak bölgeler açıklayıcı hata mesajıyla reddedilir.

## Test senaryoları (`scenarios/`)

| # | Senaryo | Test ettiği durum |
|---|---|---|
| 01 | İç boşluklu arazi | Alanın ortasında yasak bölge |
| 02 | Dikdörtgen | Temel durum, analitik olarak doğrulanabilir metrikler |
| 03 | L biçimi | İçbükey köşe |
| 04 | Dar–uzun | Tarama yönünün dönüş sayısına etkisi |
| 05 | Düzensiz çok köşeli | Eğik kenarlar, köşelerde kapsama kaybı |
| 06 | Alanı bölen yasak bölge | Ayrık bölgeler → ayrı kalkışlar, ihlal olmamalı |
| 07 | U biçimi | Derin içbükeylik, hücre ayrıştırma etkisi |
| 08 | Çoklu yasak bölge | Eğik, sınırdan taşan ve alan dışındaki yasak bölgeler, bindirme |
| 09 | Göllü arazi | `area_holes` ile alan içi boşluklar |
| 10 | Batarya kısıtlı büyük tarla | Batarya bütçesi aşımı uyarısı |

Ek olarak `run_experiments.py`, **seed'leri kayıtlı 100 rastgele görev** (seed 2026–2125) üretip planlayıcının
güvenliğini ve kapsamasını ölçer; aynı seed her zaman aynı görevi üretir (`src/random_scenarios.py`).

## Proje yapısı

```
app.py                  Streamlit arayüzü
main.py                 Komut satırı arayüzü
run_experiments.py      Deneyler → results/*.csv, results/figures/*.png
src/geometry.py         Girdi okuma, doğrulama, uçulabilir alan ve ayrık bölgeler
src/planner.py          Kapsama planlayıcı ve metrikler
src/visualize.py        Ortak çizim fonksiyonları
src/random_scenarios.py Seed'li rastgele görev üretici
scenarios/              10 test senaryosu (JSON)
tests/test_planner.py   Otomatik testler (pytest)
```

## Varsayımlar ve sınırlar

- 2D düzlemsel model; irtifa, rüzgâr, gerçek uçuş dinamiği ve mevzuat dikkate alınmaz.
- Drone sabit hızla uçar; her dönüş (≥ 15° yön değişimi) sabit `turn_cost_sec` ekler.
- Şeridin tamamı (genişlik `swath_width`) taranmış kabul edilir; şerit uçları alan sınırında kesilir, bu yüzden
  eğik kenarlarda ve sivri köşelerde küçük taranmamış üçgenler kalır (kapsama < %100 olarak raporlanır).
- Güvenlik payı bölgesi uçulamaz kabul edilir; bu nedenle "net tarla kapsaması", güvenlik payı alanı kadar düşüktür.
- Ayrık bölgeler arası taşıma (drone'un bir bölgeden diğerine götürülmesi) mesafe/süreye dâhil edilmez.
- Batarya hesabı: gereken kalkış = ⌈görev süresi / batarya süresi⌉; eve dönüş yolu hesaba katılmaz.
- Hücre sırası ≤ 7 hücrede kesin (Held–Karp), daha fazlasında açgözlü sezgiselle seçilir.

## Kaynaklar

- H. Choset, "Coverage of Known Spaces: The Boustrophedon Cellular Decomposition", *Autonomous Robots*, 9, 2000.
- E. Galceran, M. Carreras, "A survey on coverage path planning for robotics", *Robotics and Autonomous Systems*, 61(12), 2013.
- Shapely dokümantasyonu: https://shapely.readthedocs.io/
- PythonRobotics (fikir kaynağı, kod kopyalanmadı): https://github.com/AtsushiSakai/PythonRobotics
