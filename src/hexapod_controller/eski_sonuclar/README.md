# Eski sonuçlar (arşiv)

Bu dosyalar ölçüm düzeltmesinden (Aralık 2026) önceki formatta. Yeni sonuçlarla (`gorev_<kullanıcı>.csv`, `planlama_<kullanıcı>.csv`) karşılaştırmayın:

* Her satır bir yeniden planlama, görev değil. Deneme kimliği, zaman damgası ve başarı bilgisi yok.
* A\*, Dijkstra ve D\* Lite süreleri duvar saatiyle, RRT\* simülasyon saatiyle ölçüldü.
* Dijkstra ve D\* Lite sürelerine RViz mesajının kurulması da karıştı.

| Dosya | Kim | Parkur | İçerik |
|---|---|---|---|
| `2026-06_ortak_labirent.csv` | ekip (eski ortak dosya) | labirent | 4 algoritma, 3.924 satır |
| `2026-12-15_selim_labirent_astar.csv` | selim | labirent | yalnızca A\*, 671 satır |
| `2026-12-16_selim_sera_astar.csv` | selim | çilek serası | yalnızca A\*, 84 satır |

Sütunlar: `Algoritma,Hesaplama_Suresi_ms,Ziyaret_Edilen_Dugum,Yol_Uzunlugu_m`.
