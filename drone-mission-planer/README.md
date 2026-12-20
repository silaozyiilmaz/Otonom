# P4 | Autonomous Drone Mission Planner

2D poligonal çalışma alanları için yasak bölgeleri (No-Fly Zone) dışlayarak tam kapsama (Coverage Path Planning - Boustrophedon) rotası üreten, farklı tarama açılarını karşılaştıran ve görev metriklerini hesaplayan yazılım tabanlı görev planlayıcı.

## Sistem Gereksinimleri
- Python 3.10+
- Bağımlılıklar: `shapely>=2.0.0`, `numpy>=1.24.0`, `matplotlib>=3.7.0`, `streamlit>=1.30.0`

## Kurulum
```bash
python -m venv venv
# Windows:
venv\Scripts\activate
# macOS / Linux:
source venv/bin/activate

pip install -r requirements.txt

# Çalıştırma
# 1. Etkileşimli Web Arayüzü (Önerilen)
# Bash
# streamlit run app.py
# Arayüz üzerinden hazır 5 senaryodan biri seçilebilir veya özel bir .json harita dosyası yüklenebilir. Parametreler (şerit genişliği, hız, dönüş maliyeti, tarama açıları) anlık değiştirilebilir; waypoint listesi (JSON) ve karşılaştırma grafiği (PNG) indirilebilir.

# 2. Tüm Senaryoların Otomatik Toplu Testi
# Bash
# python compare.py
# scenarios/ klasöründeki 5 zorunlu senaryoyu 0°, 90° ve Optimal Açı (15° adımlarla) için çalıştırıp nicel metrik tablosunu terminale basar.

# Proje Yapısı
# src/geometry.py: JSON okuma, poligon geçerlilik kontrolü ve net uçulabilir alan hesabı.

# src/planner.py: Boustrophedon tarama algoritması, Visibility Graph + Dijkstra tabanlı güvenli geçiş, metrik hesaplama ve optimal açı arama.

# app.py: Streamlit tabanlı etkileşimli simülasyon ve görselleştirme arayüzü.

# compare.py: 5 test senaryosu için toplu karşılaştırma ve doğrulama betiği.

# scenarios/: 5 zorunlu test senaryosu (01_ic_bosluklu.json – 05_duzensiz_poligon.json).


### 2. Teknik Rapor (4–6 Sayfa PDF) ve AI Özeti Planı
# PDF'teki rubriğe göre raporunuzda şu bölümler mutlaka yer almalı:
# 1. **Problem Tanımı ve Varsayımlar:** 2D düzlem, sabit drone hızı, sabit dönüş maliyeti, rüzgâr/uçuş dinamiğinin ihmal edildiği varsayımları.
# 2. **Yöntem ve Sistem Akışı:**
#    * Poligon doğrulama ve `area.difference(no_fly_zones)` ile net alan çıkarımı.
#    * **Boustrophedon (Çim Biçme) Algoritması:** Alanı $-\theta$ döndürme $\rightarrow$ `swath_width` aralıklı yatay kesim $\rightarrow$ zig-zag sıralama $\rightarrow$ $+\theta$ geri döndürme.
#    * **Güvenli Geçiş:** Yasak bölgeyle kesişen şerit bağlantılarında **Visibility Graph + Dijkstra** ile çarpışmasız en kısa yol hesabı.
#    * **Optimal Açı Arama:** 0°–180° aralığında en düşük toplam süreyi veren açının seçimi.
# 3. **Deney Tasarımı ve Bulgular:** `python compare.py` çıktısındaki 5 senaryonun tam tablosu + `app.py` üzerinden indirdiğiniz 2–3 karşılaştırma grafiği (özellikle *Dar-Uzun Koridor* ve *İç Boşluklu* senaryoları).
# 4. **Başarısızlık ve Sınır Durum Analizi (Çok Önemli):** Örneğin çok dar şeritlerde veya yasak bölgenin alanı iki tamamen kopuk parçaya böldüğü durumlarda sistemin nasıl davrandığını ve kenar boşluklarından kaynaklı %97–99 kapsama farklarının nedenini dürüstçe tartışın.
# 5. **Ek – AI Kullanım Özeti (En fazla 1 sayfa) & Ekip Katkı Tablosu:** Hangi aşamalarda AI kullanıldığı, kodların `compare.py` ve görsel simülasyonla nasıl doğrulandığı ve iki ekip üyesinin görev dağılımı[cite: 2, 3, 7].

# ---

# ### 3. 3–5 Dakikalık Demo Kaydı Akışı
# Ekran kaydını tek seferde temiz almak için şu sırayı izleyin:
# * **0:00 – 0:45:** Terminalde `streamlit run app.py` ile uygulamayı başlatma, arayüz tanıtımı.
# * **0:45 – 2:00:** *İç Boşluklu* ve *Dar-Uzun Koridor* senaryolarında 0° vs 90° ve **Otomatik Optimal Açı** karşılaştırması; parametre kaydırıcılarının (şerit genişliği, dönüş maliyeti) rotayı anlık değiştirmesini gösterme.
# * **2:00 – 3:00:** `JSON Dosyası Yükle` seçeneğiyle dışarıdan bir harita yükleme ve **JSON Waypoint + PNG Grafik** indirme butonlarını gösterme.
# * **3:00 – 4:00:** Terminalde `python compare.py` çalıştırıp 5 senaryonun tamamında `0.00 m` ihlal çıktısını göstererek kapanış.

# ---