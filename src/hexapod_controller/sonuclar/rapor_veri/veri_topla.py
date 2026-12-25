#!/usr/bin/env python3
"""Rapor veri setini kaynaklardan baştan kurar ve denetler (ROS ve Gazebo gerekmez).

Kullanım: python3 veri_topla.py
Kaynaklar (yalnızca okunur): ../deney{1,2,3}_*.csv, ../../gorev_selim.csv, ../../planlama_selim.csv ve
~/rospider_ham_veri/{d2,d3}. Çıktılar bu klasöre yazılır: gorevler, planlamalar, yorungeler, olcekleme,
ozet, kontroller (.csv). Sütunların anlamı RAPOR.md'nin veri sözlüğünde.
"""
import csv
import json
import math
import os
import re
from collections import Counter, defaultdict

import numpy as np

BURASI = os.path.dirname(os.path.abspath(__file__))
SONUCLAR = os.path.dirname(BURASI)
PAKET = os.path.dirname(SONUCLAR)
HAM = os.path.expanduser('~/rospider_ham_veri')

AD = {'astar': 'A*', 'dijkstra': 'Dijkstra', 'dlite': 'D* Lite', 'rrtstar': 'RRT*'}
SIRA = list(AD.values())
IZGARA = ('A*', 'Dijkstra', 'D* Lite')
SICRAMA_M = 0.5      # art arda iki planlamanın rota boyu bundan çok farklıysa rota sıçraması
ADIM_M = 0.005       # yürünen yol: son sayılan noktadan en az bu kadar uzaklaşınca eklenir
SISIRME_M = 0.15     # planner_base.py, inflation varsayılanı
ZAMAN = re.compile(r'\[(\d{10}\.\d+)\]')

# gorevler.csv'nin sayısal sütunları -> birim (ozet.csv aynı adları metrik olarak kullanır)
GOREV_METRIK = {
    'Basari': '0/1', 'Gorev_Suresi_s': 's', 'Yurunen_Yol_m': 'm', 'Odometre_Yolu_m': 'm', 'Ilk_Rota_m': 'm',
    'Yurunen_Planlanan_Orani': 'oran', 'Ortalama_Hiz_m_s': 'm/s', 'Yeniden_Planlama_Sayisi': 'adet',
    'Ilk_Planlama_ms': 'ms', 'Medyan_Planlama_ms': 'ms', 'P95_Planlama_ms': 'ms', 'Maks_Planlama_ms': 'ms',
    'Toplam_Planlama_ms': 'ms', 'Medyan_Dugum': 'adet', 'Rotasiz_Planlama_Sayisi': 'adet',
    'Rota_Sicramasi_Sayisi': 'adet', 'En_Kucuk_Diz_Payi_m': 'm', 'En_Kucuk_Ayak_Payi_m': 'm',
    'En_Kucuk_Merkez_Payi_m': 'm', 'Kutu_Gorulme_s': 's', 'Yeni_Rota_s': 's', 'Durma_s': 's',
    'Engel_Ani_Planlama_ms': 'ms', 'Engel_Ani_Dugum': 'adet'}
KIMLIK = ['Deney', 'Kosul', 'Planlayici', 'Kosu']

kontroller = []


def oku(yol):
    with open(yol, encoding='utf-8', newline='') as f:
        return list(csv.DictReader(f))


def yaz(ad, basliklar, satirlar):
    with open(os.path.join(BURASI, ad), 'w', encoding='utf-8', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(basliklar)
        w.writerows(satirlar)


def kontrol(ad, beklenen, bulunan, gecti, aciklama=''):
    """gecti: True/False; None = geçme ölçütü yok, yalnızca bilgi."""
    durum = 'bilgi' if gecti is None else ('evet' if gecti else 'hayir')
    kontroller.append((len(kontroller) + 1, ad, beklenen, bulunan, durum, aciklama))


def liste(ogeler):
    return '; '.join(ogeler) if ogeler else 'yok'


def yurunen_yol(x, y):
    toplam, a, b = 0.0, x[0], y[0]
    for p, q in zip(x, y):
        d = math.hypot(p - a, q - b)
        if d >= ADIM_M:
            toplam, a, b = toplam + d, p, q
    return toplam


def log_oku(yol):
    with open(yol, encoding='utf-8') as f:
        return re.sub(r'\x1b\[[0-9;]*m', '', f.read()).splitlines()


def zaman(satir):
    return float(ZAMAN.search(satir).group(1))


# ---------------------------------------------------------------------- ham klasörler
def kosu_oku(kok, klasor):
    """Bir ham klasörden görev satırını, planlamaları, yörüngeyi ve denetim bilgilerini çıkarır."""
    d = os.path.join(HAM, kok, klasor)
    kod, kosu = klasor.split('_')
    gorev, planlar = oku(f'{d}/gorev_olcum.csv'), oku(f'{d}/planlama_olcum.csv')
    iz = np.genfromtxt(f'{d}/iz.csv', delimiter=',', names=True)
    with open(f'{d}/ayak.json', encoding='utf-8') as f:
        ayak = json.load(f)
    engel = None
    if kok == 'd2':
        with open(f'{d}/engel.json', encoding='utf-8') as f:
            engel = json.load(f)

    g = gorev[0]
    basari = int(g['Basari'])
    ms = np.array([float(p['Hesaplama_Suresi_ms']) for p in planlar])
    dugum = np.array([int(p['Ziyaret_Edilen_Dugum']) for p in planlar])
    rota = np.array([float(p['Yol_Uzunlugu_m']) for p in planlar])
    fark = np.diff(rota)
    uzama = np.nonzero(fark > SICRAMA_M)[0]
    j = int(uzama[0]) + 1 if engel and len(uzama) else None
    yol, sure = yurunen_yol(iz['x'], iz['y']), float(g['Toplam_Sure_s'])
    kosul = 'normal' if kok == 'd3' else ('eski_unutma' if kosu == 'eski' else 'kapanan_gecit')

    r = {
        'Deney': kok[1], 'Kosul': kosul, 'Planlayici': AD[kod], 'Kosu': kosu, 'Ham_Klasor': f'{kok}/{klasor}',
        'Basari': basari,
        'Gorev_Suresi_s': f'{sure:.2f}' if basari else '',
        'Yurunen_Yol_m': f'{yol:.4f}',
        'Odometre_Yolu_m': g['Gidilen_Yol_m'],
        'Ilk_Rota_m': f'{rota[0]:.4f}',
        'Yurunen_Planlanan_Orani': f'{yol / rota[0]:.4f}' if basari else '',
        'Ortalama_Hiz_m_s': f'{yol / sure:.5f}' if basari else '',
        'Yeniden_Planlama_Sayisi': len(planlar),
        'Ilk_Planlama_ms': f'{ms[0]:.4f}', 'Medyan_Planlama_ms': f'{np.median(ms):.4f}',
        'P95_Planlama_ms': f'{np.percentile(ms, 95):.4f}', 'Maks_Planlama_ms': f'{ms.max():.4f}',
        'Toplam_Planlama_ms': f'{ms.sum():.4f}', 'Medyan_Dugum': f'{np.median(dugum):g}',
        'Rotasiz_Planlama_Sayisi': int((rota == 0).sum()),
        'Rota_Sicramasi_Sayisi': int((np.abs(fark) > SICRAMA_M).sum()),
        'En_Kucuk_Diz_Payi_m': f"{iz['diz_m'].min():.4f}", 'En_Kucuk_Ayak_Payi_m': f"{iz['ayak_m'].min():.4f}",
        'En_Kucuk_Merkez_Payi_m': f"{iz['merkez_m'].min():.4f}",
        'Kutu_Gorulme_s': engel['gorme_s'] if engel else '', 'Yeni_Rota_s': engel['yeni_rota_s'] if engel else '',
        'Durma_s': engel['durma_s'] if engel else '',
        'Engel_Ani_Planlama_ms': f'{ms[j]:.4f}' if j else '', 'Engel_Ani_Dugum': int(dugum[j]) if j else '',
        'Not': '' if basari else f'180 s sınırında kesildi (kayıt {sure:.1f} s); görev süresi, hız ve oran bu yüzden boş',
    }
    kimlik = [r[k] for k in KIMLIK]
    plan_satir = [kimlik + [i + 1, p['Hesaplama_Suresi_ms'], p['Ziyaret_Edilen_Dugum'], p['Yol_Uzunlugu_m']]
                  for i, p in enumerate(planlar)]

    # Yörünge: aynı zaman damgasını paylaşan satırlardan ilki (saat 0,1 s adımla ilerliyor)
    t = np.round(iz['t'], 1)
    u, ilk = np.unique(t, return_index=True)
    iz_satir = [kimlik + [f'{u[k] - u[0]:.1f}'] + [f'{iz[s][i]:.4f}' for s in ('x', 'y')] + [f"{iz['yaw'][i]:.3f}"] +
                [f'{iz[s][i]:.4f}' for s in ('merkez_m', 'ayak_m', 'diz_m')] for k, i in enumerate(ilk)]

    # Loglar
    gz, pl = log_oku(f'{d}/gazebo.log'), log_oku(f'{d}/planner.log.err')
    hazir = max(i for i, s in enumerate(gz) if 'hexapod_joint_group_controller' in s)
    loglar = {ad: log_oku(f'{d}/{ad}') for ad in sorted(os.listdir(d)) if '.log' in ad or ad.endswith('.err')}
    varis = np.nonzero(np.hypot(iz['x'] - 0.3, iz['y'] + 0.6) < 0.1)[0]
    ek = {
        'gorev_satir': len(gorev), 'gorev': g, 'plan_kimlik': {p['Deneme_ID'] for p in planlar} == {g['Deneme_ID']},
        'plan_tekrar': len(planlar) - len({tuple(p.values()) for p in planlar}), 'ayak': ayak, 'engel': engel,
        'ms': ms, 'dugum': dugum, 'rota': rota, 'j': j,
        'zaman_bosluk': float(np.diff(iz['t']).max()), 'zaman_geri': bool((np.diff(iz['t']) < 0).any()),
        'eksik_deger': any(np.isnan(iz[s]).any() for s in iz.dtype.names),
        'en_buyuk_adim': float(np.hypot(np.diff(iz['x'][ilk]), np.diff(iz['y'][ilk])).max()),
        'damga_satir': int(np.bincount(np.searchsorted(u, t)).max()),
        'varis_s': float(t[varis[0]] - t[0]) if basari else None,
        'plan_log': [s for s in pl if 'Planlanan Rota:' in s],
        'plan_aralik': np.diff([zaman(s) for s in pl if 'Planlanan Rota:' in s]),
        'gorev_yazildi': zaman(next(s for s in pl if 'Görev sonucu' in s)),
        'kapanis': zaman(next(s for s in log_oku(f'{d}/rsp.log.err') if 'signal_handler' in s)),
        'lcp_yuruyus': sum('LCP internal error' in s for s in gz[hazir:]), 'loglar': loglar,
    }
    return r, plan_satir, iz_satir, ek


# ---------------------------------------------------------------------- özet
def istatistik(degerler):
    v = np.array(degerler, float)
    std = f'{v.std(ddof=1):.5f}' if len(v) > 1 else ''
    return [len(v), f'{v.mean():.5f}', std, f'{np.median(v):.5f}', f'{v.min():.5f}', f'{v.max():.5f}']


def ozet_satirlari(gorevler, olcek):
    out = []
    grup = defaultdict(list)
    for r in gorevler:
        grup[r['Deney'], r['Kosul'], r['Planlayici']].append(r)

    # Deney 1: aynı harita ve durumda A*'a göre oranlar eşlenmiş olarak hesaplanır
    astar = {(r['Kenar_m'], r['Harita'], r['Durum']): r for r in olcek if r['Algoritma'] == 'A*'}
    grup1 = defaultdict(lambda: defaultdict(list))
    for r in olcek:
        k = (r['Algoritma'], r['Kenar_m'], r['Durum'], r['Iterasyon'], r['Adim_m'])
        m, a = grup1[k], astar[r['Kenar_m'], r['Harita'], r['Durum']]
        m['Sure_ms', 'ms'].append(float(r['Sure_ms']))
        m['Dugum', 'adet'].append(float(r['Dugum']))
        m['Rota_Bulundu', '0/1'].append(1.0 if r['Yol_m'] else 0.0)
        if r['Algoritma'] != 'A*':
            m['Sure_A*_Orani', 'oran'].append(float(r['Sure_ms']) / float(a['Sure_ms']))
        if r['Yol_m']:
            m['Yol_m', 'm'].append(float(r['Yol_m']))
            if r['Algoritma'] != 'A*':
                m['Yol_A*_Orani', 'oran'].append(float(r['Yol_m']) / float(a['Yol_m']))
    durumlar = ['ilk', 'ayni', 'gurultu', 'engel']
    for k in sorted(grup1, key=lambda k: (durumlar.index(k[2]), float(k[1]), SIRA.index(k[0]),
                                          int(k[3] or 0), float(k[4] or 0))):
        for (metrik, birim), v in grup1[k].items():
            out.append(['1', 'rastgele_harita', *k, metrik, *istatistik(v), birim])
    for k in sorted(grup, key=lambda k: (k[0], k[1] == 'eski_unutma', SIRA.index(k[2]))):
        for metrik, birim in GOREV_METRIK.items():
            v = [float(r[metrik]) for r in grup[k] if r[metrik] != '']
            if v:
                out.append([*k, '', '', '', '', metrik, *istatistik(v), birim])
    return out


# ---------------------------------------------------------------------- kontroller
def aykirilar(adli):
    """Tukey kuralı: çeyrekler arası açıklığın 1,5 katından uzaktaki değerler. adli: [(ad, değer)]."""
    v = np.array([x for _, x in adli])
    q1, q3 = np.percentile(v, [25, 75])
    pay = 1.5 * (q3 - q1) + 1e-9
    return [(ad, x) for ad, x in adli if x < q1 - pay or x > q3 + pay]


def karsilastir(deney, csv_adi, ozet_csv, bul, sutunlar):
    """Özet CSV'nin sütunlarını ham dosyalardan yeniden hesaplanan değerlerle karşılaştırır."""
    for sutun, hesap, tolerans in sutunlar:
        farklar = []
        for s in ozet_csv:
            r, ek = bul[deney, s['Algoritma'], s['Kosu']]
            farklar.append((r['Ham_Klasor'], abs(float(s[sutun]) - float(hesap(r, ek)))))
        kotu = [f'{ad} (fark {f:.4g})' for ad, f in farklar if f > tolerans + 1e-9]
        kontrol(f'Deney {deney}: {csv_adi} {sutun} = ham dosyadan hesaplanan', f'fark en çok {tolerans:g}',
                f'{len(farklar) - len(kotu)}/{len(farklar)} koşu uyuyor, en büyük fark {max(f for _, f in farklar):.4g}',
                not kotu, liste(kotu) if kotu else '')


def kontroller_deney23(bul):
    tum = list(bul.values())
    d3 = [x for x in tum if x[0]['Deney'] == '3']
    d2 = [x for x in tum if x[0]['Kosul'] == 'kapanan_gecit']
    eski = [x for x in tum if x[0]['Kosul'] == 'eski_unutma']

    def sayim(k):
        return ', '.join(f"{p} {sum(r['Planlayici'] == p for r, _ in k)}" for p in SIRA)
    kontrol('Deney 3: koşu sayısı', '40 (planlayıcı başına 10)', f'{len(d3)} ({sayim(d3)})',
            len(d3) == 40 and all(sum(r['Planlayici'] == p for r, _ in d3) == 10 for p in SIRA))
    kontrol('Deney 3: başarılı koşu', '40', sum(r['Basari'] for r, _ in d3), sum(r['Basari'] for r, _ in d3) == 40)
    kontrol('Deney 2: ana koşu sayısı', '20 (planlayıcı başına 5)', f'{len(d2)} ({sayim(d2)})',
            len(d2) == 20 and all(sum(r['Planlayici'] == p for r, _ in d2) == 5 for p in SIRA))
    kontrol('Deney 2: başarılı ana koşu', '20', sum(r['Basari'] for r, _ in d2), sum(r['Basari'] for r, _ in d2) == 20)
    b = [r['Planlayici'] for r, _ in eski if r['Basari']]
    kontrol('Deney 2: eski kontrol koşuları', '3 koşu, 1 başarılı', f'{len(eski)} koşu, {len(b)} başarılı',
            len(eski) == 3 and len(b) == 1, f'başarılı: {liste(b)}')

    def hepsi(ad, beklenen, olcut, aciklama=''):
        kotu = [r['Ham_Klasor'] for r, ek in tum if not olcut(r, ek)]
        kontrol(ad, beklenen, f'{len(tum) - len(kotu)}/{len(tum)} klasör uyuyor', not kotu, liste(kotu) if kotu else aciklama)
    hepsi('Ham klasör: görev satırı sayısı', 'her klasörde 1', lambda r, e: e['gorev_satir'] == 1)
    hepsi('Ham klasör: Yeniden_Planlama = planlama_olcum.csv satır sayısı', 'eşit',
          lambda r, e: int(e['gorev']['Yeniden_Planlama']) == len(e['ms']))
    hepsi('Ham klasör: planlama satırlarının Deneme_ID değeri görevinkiyle aynı', 'eşit', lambda r, e: e['plan_kimlik'])
    hepsi('Ham klasör: planner.log planlama satırları = planlama_olcum.csv satırları', 'eşit',
          lambda r, e: len(e['plan_log']) == len(e['ms']))
    hepsi('Ham klasör: ayak.json en küçük diz ve ayak payı = iz.csv en küçüğü', 'eşit (4 basamak)',
          lambda r, e: abs(e['ayak']['diz']['mesafe_m'] - float(r['En_Kucuk_Diz_Payi_m'])) < 1.5e-4 and
          abs(e['ayak']['ayak']['mesafe_m'] - float(r['En_Kucuk_Ayak_Payi_m'])) < 1.5e-4)

    karsilastir('3', 'deney3_sera.csv', oku(f'{SONUCLAR}/deney3_sera.csv'), bul, [
        ('Basari', lambda r, e: r['Basari'], 0),
        ('Toplam_Sure_s', lambda r, e: r['Gorev_Suresi_s'], 0.005),
        ('Gidilen_Yol_m', lambda r, e: r['Odometre_Yolu_m'], 0.0005),
        ('Gercek_Yol_m', lambda r, e: r['Yurunen_Yol_m'], 0.01),
        ('Ilk_Rota_m', lambda r, e: r['Ilk_Rota_m'], 0.0001),
        ('Yeniden_Planlama', lambda r, e: r['Yeniden_Planlama_Sayisi'], 0),
        ('Medyan_Planlama_ms', lambda r, e: r['Medyan_Planlama_ms'], 0.0001),
        ('En_Uzun_Planlama_ms', lambda r, e: r['Maks_Planlama_ms'], 0.0001),
        ('Ilk_Planlama_ms', lambda r, e: r['Ilk_Planlama_ms'], 0.0001),
        ('Medyan_Dugum', lambda r, e: r['Medyan_Dugum'], 0.5),
        ('Rotasiz_Planlama', lambda r, e: r['Rotasiz_Planlama_Sayisi'], 0),
        ('En_Kucuk_Diz_m', lambda r, e: r['En_Kucuk_Diz_Payi_m'], 0.0001),
        ('En_Kucuk_Ayak_m', lambda r, e: r['En_Kucuk_Ayak_Payi_m'], 0.0001)])
    karsilastir('2', 'deney2_kapanan_gecit.csv', oku(f'{SONUCLAR}/deney2_kapanan_gecit.csv'), bul, [
        ('Basari', lambda r, e: r['Basari'], 0),
        ('Toplam_Sure_s', lambda r, e: e['gorev']['Toplam_Sure_s'], 0.005),
        ('Gidilen_Yol_m', lambda r, e: r['Odometre_Yolu_m'], 0.0005),
        ('Medyan_Planlama_ms', lambda r, e: r['Medyan_Planlama_ms'], 0.0001),
        ('Engel_Ani_Planlama_ms', lambda r, e: r['Engel_Ani_Planlama_ms'], 0.0001),
        ('Engel_Ani_Dugum', lambda r, e: r['Engel_Ani_Dugum'], 0),
        ('Yeni_Rota_s', lambda r, e: r['Yeni_Rota_s'], 0.005),
        ('Rota_Atlama', lambda r, e: r['Rota_Sicramasi_Sayisi'], 0),
        ('En_Kucuk_Diz_m', lambda r, e: r['En_Kucuk_Diz_Payi_m'], 0.0001),
        ('En_Kucuk_Ayak_m', lambda r, e: r['En_Kucuk_Ayak_Payi_m'], 0.0001)])

    kotu = [r['Ham_Klasor'] for r, e in d2 + eski if abs(e['engel']['yeni_rota_m'] - e['rota'][e['j']]) > 0.0051]
    kontrol('Deney 2: engel.json yeni rota boyu = sıçrama anındaki planlamanın rota boyu', 'fark en çok 0.005 m',
            f'{23 - len(kotu)}/23 koşu uyuyor', not kotu, liste(kotu) if kotu else '')
    f = [(r['Ham_Klasor'], float(r['Gorev_Suresi_s']) - e['varis_s'] - e['ms'][0] / 1000) for r, e in tum if r['Basari']]
    kontrol('Görev süresi = iz.csv varış süresi + ilk planlama süresi', 'fark en çok 0.3 s',
            f'{len(f)} başarılı koşu, fark {min(x for _, x in f):.2f} ile {max(x for _, x in f):.2f} s arası',
            all(abs(x) <= 0.3 for _, x in f),
            'iz.csv ilk hareket komutuyla, görev süresi ilk planlamayla başlar; varış: gerçek konum hedefe 0,1 m')

    # Aralık ve boşluk
    kotu = [r['Ham_Klasor'] for r, e in tum if e['zaman_bosluk'] > 0.11 or e['zaman_geri'] or e['eksik_deger']]
    kontrol('iz.csv: zaman boşluğu, geri giden zaman ya da boş değer', 'yok (adım en çok 0.1 s)', liste(kotu), not kotu,
            f"bir zaman damgasını en çok {max(e['damga_satir'] for _, e in tum)} satır paylaşıyor")
    for ad, k in (('ana koşular', d2 + d3), ('eski kontrol koşuları', eski)):
        m = {r['Ham_Klasor']: e['en_buyuk_adim'] for r, e in k}
        kotu = [f'{a} ({x:.4f} m)' for a, x in m.items() if x > 0.02]
        kontrol(f'iz.csv: 0,1 s içindeki en büyük yer değiştirme, {ad}', 'en çok 0.02 m (sıçrama yok)',
                f'{max(m.values()):.4f} m', not kotu, liste(kotu) + ('; tarha dayanan diz kurtulurken' if kotu else ''))
    g = max(float(e['plan_aralik'].max()) for _, e in tum)
    kontrol('planner.log: iki planlama arasındaki en uzun süre (duvar saati)', 'en çok 1.5 s', f'{g:.2f} s', g <= 1.5,
            'aralık 1 s; RRT* planlama süresi buna eklenebilir')
    kotu = [r['Ham_Klasor'] for r, e in tum if e['plan_tekrar']]
    kontrol('planlama_olcum.csv: birebir aynı satır', 'yok', liste(kotu), not kotu)
    kotu = [r['Ham_Klasor'] for r, e in tum if (e['ms'] <= 0).any() or (e['rota'] < 0).any() or
            float(e['gorev']['Toplam_Sure_s']) <= 0 or float(e['gorev']['Gidilen_Yol_m']) <= 0]
    kontrol('Deney 2 ve 3: sıfır ya da negatif süre, negatif rota boyu', 'yok', liste(kotu), not kotu)
    n = sum(r['Rotasiz_Planlama_Sayisi'] for r, _ in tum)
    kontrol('Deney 2 ve 3: rota bulunamayan yeniden planlama', '0', n, n == 0)
    kotu = [f"{r['Ham_Klasor']} (diz {r['En_Kucuk_Diz_Payi_m']} m)" for r, _ in d2 + d3 if float(r['En_Kucuk_Diz_Payi_m']) <= 0]
    kontrol('Ana koşularda tarh ya da duvar teması (diz payı <= 0)', 'yok', liste(kotu), not kotu)
    t = [f"{r['Ham_Klasor']} ({r['En_Kucuk_Diz_Payi_m']} m)" for r, _ in eski if float(r['En_Kucuk_Diz_Payi_m']) <= 0]
    kontrol('Eski kontrol koşularında temas (diz payı <= 0)', 'ölçüt yok', f'{len(t)}/3 koşu', None, liste(t))
    t = [f"{r['Planlayici']} {r['Rota_Sicramasi_Sayisi']}" for r, _ in eski]
    s = {r['Rota_Sicramasi_Sayisi'] for r, _ in d2}
    kontrol('Deney 2: rota sıçraması, ana koşular', 'her koşuda 1', f'değerler {sorted(s)}', s == {1},
            f'eski kontrol koşuları: {liste(t)}')
    e = [e['ayak']['ayak_erisimi_m'] for _, e in tum]
    kontrol('Ayağın gövde merkezinden en büyük uzaklığı', f'karşılaştırma: şişirme payı {SISIRME_M} m',
            f'{min(e):.3f} ile {max(e):.3f} m arası', None, 'ayak.json ayak_erisimi_m; şişirme payından büyükse planlayıcının '
            'geçilebilir saydığı yerde bacak tarha ulaşabilir')

    q = np.array([(float(r['En_Kucuk_Merkez_Payi_m']), float(r['En_Kucuk_Diz_Payi_m'])) for r, _ in d2 + d3])
    f = q[:, 0] - q[:, 1]
    kontrol('En küçük merkez payı ile en küçük diz payı arasındaki fark (ana koşular)', 'ölçüt yok',
            f'n = {len(q)}, fark {f.min():.4f}-{f.max():.4f} m, Pearson r = {np.corrcoef(q.T)[0, 1]:.3f}', None,
            'fark neredeyse sabitse diz payını yürüyüş değil, gövdenin izlediği yol belirler')
    a = [f"{r['Ham_Klasor']} ({r['En_Kucuk_Diz_Payi_m']} m, {e['ayak']['diz']['parca']}, {e['ayak']['diz']['engel'].split('/')[0]})"
         for r, e in d2 + d3 if float(r['En_Kucuk_Diz_Payi_m']) < 0.02]
    kontrol('Diz payı 2 cm hedefinin altında kalan ana koşular', 'ölçüt yok', f'{len(a)}/{len(d2 + d3)}', None, liste(a))

    # Bilinen tuzaklar
    o = sorted(float(r['Odometre_Yolu_m']) for r, _ in d3)
    y = sorted(float(r['Yurunen_Yol_m']) for r, _ in d3)
    ara_bos = max(b - a for a, b in zip(o, o[1:]))
    kontrol('Tuzak: odometre yolu yaklaşık 0,1 m adımla artıyor (Deney 3)', 'ölçüt yok',
            f'{sum(v < 2.16 for v in o)} koşu {o[0]:.3f}-{max(v for v in o if v < 2.16):.3f} m, {sum(v >= 2.16 for v in o)} koşu '
            f'{min(v for v in o if v >= 2.16):.3f}-{o[-1]:.3f} m', None,
            f'iki küme arasındaki boşluk {ara_bos:.3f} m; iz.csv yolu {y[0]:.3f}-{y[-1]:.3f} m arasında, en büyük boşluğu '
            f'{max(b - a for a, b in zip(y, y[1:])):.3f} m')
    n = np.concatenate([e['dugum'] for r, e in d3 if r['Planlayici'] == 'D* Lite'])
    kontrol('Tuzak: D* Lite düğüm sayısı yalnızca o onarımı sayıyor (Deney 3)', 'ölçüt yok',
            f'{(n == 0).sum()}/{len(n)} planlamada 0 düğüm', None, f'en büyük değer {n.max()}')
    t = [float(e['engel'][k]) for _, e in d2 + eski for k in ('gorme_s', 'yeni_rota_s')]
    kontrol('Tuzak: engel tepki süreleri 0,1 s katı', 'hepsi', f'{sum(abs(v * 10 - round(v * 10)) < 1e-6 for v in t)}/{len(t)}',
            all(abs(v * 10 - round(v * 10)) < 1e-6 for v in t), 'simülasyon saati 0,1 s adımla ilerliyor')
    s2 = oku(f'{SONUCLAR}/deney2_kapanan_gecit.csv')
    a = {(s['Kosu'] == 'eski', s['Harita_Unutma_Tarama']) for s in s2}
    kontrol('Tuzak: forget_scans ana koşularda 30, eski koşularda 1', 'evet', liste(sorted(f"{'eski' if e else 'ana'} {n}" for e, n in a)),
            a == {(False, '30'), (True, '1')}, 'yalnızca deney2_kapanan_gecit.csv yazıyor; ham klasörde parametre kaydı yok')
    a = [(r['Ham_Klasor'], float(e['gorev']['Toplam_Sure_s'])) for r, e in eski if not r['Basari']]
    kontrol('Tuzak: başarısız eski koşular 180 s sınırında bitiyor', '179-181 s', liste([f'{k}: {v:.1f} s' for k, v in a]),
            all(179 <= v <= 181 for _, v in a), 'görev süresi sayılmaz')

    # Aykırı değerler
    for ad, k in (('Deney 2 ana koşular', d2), ('Deney 3', d3)):
        for metrik in GOREV_METRIK:
            bulunan, n = [], 0
            for p in SIRA:
                v = [(r['Ham_Klasor'], float(r[metrik])) for r, _ in k if r['Planlayici'] == p and r[metrik] != '']
                if v:
                    n += len(v)
                    bulunan += [f'{a} ({x:g})' for a, x in aykirilar(v)]
            if n:
                kontrol(f'Aykırı değer: {ad}, {metrik}', '1,5 x çeyrekler arası açıklık içinde', f'{len(bulunan)}/{n}',
                        None, liste(bulunan))

    # Loglar
    def ara(desen, dosya=None):
        return {r['Ham_Klasor']: n for r, e in tum if (n := sum(
            len(re.findall(desen, s)) for ad, satirlar in e['loglar'].items() if dosya in (None, ad) for s in satirlar))}
    t = ara('Traceback')
    w = ara('Traceback', 'walker.log.err')
    kontrol('Log: walker.py kapanışta traceback yazmıyor', '0 klasör', f'{len(w)}/{len(tum)} klasör', not w,
            'kapanış hatası; ayrıntı RAPOR.md bölüm 5')
    kontrol('Log: walker.py dışında traceback', 'yok', liste([k for k in t if t[k] != w.get(k)]), t == w)
    f = [e['kapanis'] - e['gorev_yazildi'] for _, e in tum]
    kontrol('Log: kapanış sinyali görev satırı yazıldıktan sonra geliyor', 'her klasörde sonra',
            f'{min(f):.1f} ile {max(f):.1f} s sonra', min(f) > 0, 'rsp.log.err signal_handler - planner.log.err görev satırı')
    v = [k for k in w if not any('raise ExternalShutdownException' in s for s in bul_klasor(bul, k)['loglar']['walker.log.err'])]
    kontrol('Log: walker traceback türü', 'ölçüt yok', f'{len(w) - len(v)} ExternalShutdownException, {len(v)} RCLError', None,
            f'RCLError (wait set) ile kapananlar: {liste(v)}')
    c = ara('LCP internal error')
    y = {r['Ham_Klasor']: e['lcp_yuruyus'] for r, e in tum}
    kontrol('Log: Gazebo ODE "LCP internal error" iletisi', '0 klasör', f'{len(c)}/{len(tum)} klasör, {sum(c.values())} ileti',
            not c, f'klasör başına {min(c.values())}-{max(c.values())}; {sum(y.values())} ileti ({sum(n > 0 for n in y.values())} '
            'klasör) eklem denetleyicisi yüklendikten sonra')
    x, dt, dd = [], [], []
    for p in SIRA:
        for k in (d2, d3):
            q = [(e['lcp_yuruyus'], float(r['Gorev_Suresi_s']), float(r['En_Kucuk_Diz_Payi_m'])) for r, e in k if r['Planlayici'] == p]
            o = np.mean(q, axis=0)
            x += [a[0] - o[0] for a in q]
            dt += [a[1] - o[1] for a in q]
            dd += [a[2] - o[2] for a in q]
    kontrol('LCP ileti sayısı ile sonuçların ilişkisi (planlayıcı ortalamasından sapmalar, ana koşular)', 'ölçüt yok',
            f'n = {len(x)}, görev süresi r = {np.corrcoef(x, dt)[0, 1]:.2f}, en küçük diz payı r = {np.corrcoef(x, dd)[0, 1]:.2f}',
            None, 'Pearson; n = 60 için |r| < 0,25 sıfırdan ayırt edilemez')
    f = ara('ff_velocity_scale|allow_nonzero_velocity_at_trajectory_end')
    kontrol('Log: eklem denetleyicisi parametre uyarıları', 'ölçüt yok', f'{len(f)}/{len(tum)} klasör, {sum(f.values())} uyarı',
            None, "'ff_velocity_scale' tanımsız ve 'allow_nonzero_velocity_at_trajectory_end' eskiyor; her koşuda aynı")
    p = ara(r'\[(WARN|ERROR|FATAL)\]|Rota hesaplanamadı|kaydedilemedi', 'planner.log.err')
    kontrol('Log: planlayıcı uyarısı ya da hatası', 'yok', liste(list(p)), not p)
    x = ara('cannot use Destroyable')
    sonra = all(next(i for i, s in enumerate(q) if 'cannot use Destroyable' in s) > next(i for i, s in enumerate(q) if 'Görev sonucu' in s)
                for q in (bul_klasor(bul, k)['loglar']['planner.log.err'] for k in x))
    kontrol('Log: planlayıcı kapanışında "cannot use Destroyable" iletisi', '0 klasör', f'{len(x)}/{len(tum)} klasör', not x,
            f"{liste(list(x))}; {'hepsi görev satırından sonra' if sonra else 'bazıları görev satırından önce'}")
    bilinen = re.compile(r'LCP internal error|ff_velocity_scale|allow_nonzero_velocity_at_trajectory_end|cannot use Destroyable')
    diger = Counter()
    for r, e in tum:
        for ad, satirlar in e['loglar'].items():
            if ad != 'walker.log.err':
                diger.update(ad for s in satirlar if re.search(r'error|warn|fatal|fail|exception|hata', s, re.I) and not bilinen.search(s))
    kontrol('Log: yukarıdakiler dışında hata ya da uyarı', 'yok', liste([f'{a}: {n}' for a, n in sorted(diger.items())]), not diger)


def bul_klasor(bul, klasor):
    return next(e for r, e in bul.values() if r['Ham_Klasor'] == klasor)


def kontroller_deney1(olcek):
    kontrol('Deney 1: satır sayısı', '1905', len(olcek), len(olcek) == 1905)
    kenarlar = sorted({r['Kenar_m'] for r in olcek}, key=float)
    n = {k: len({r['Harita'] for r in olcek if r['Kenar_m'] == k}) for k in kenarlar}
    kontrol('Deney 1: boyut başına harita', '3, 6, 12, 24 m için 30', ', '.join(f'{float(k):g} m: {v}' for k, v in n.items()),
            list(n.values()) == [30] * 4 and [float(k) for k in kenarlar] == [3, 6, 12, 24])
    for durum, beklenen in (('ilk', []), ('ayni', []), ('gurultu', []), ('engel', None)):
        eksik = []
        for k in kenarlar:
            var = {r['Harita'] for r in olcek if r['Kenar_m'] == k and r['Durum'] == durum}
            eksik += [(float(k), h) for h in map(str, range(30)) if h not in var]
        c = Counter(k for k, _ in eksik)
        kontrol(f'Deney 1: "{durum}" durumu eksik haritalar', 'yok' if beklenen == [] else '5 (3 m: 1, 6 m: 2, 24 m: 2)',
                f'{len(eksik)}' + (f" ({', '.join(f'{k:g} m: {v}' for k, v in sorted(c.items()))})" if eksik else ''),
                not eksik if beklenen == [] else c == {3.0: 1, 6.0: 2, 24.0: 2},
                liste([f'{k:g} m harita {h}' for k, h in eksik]) if eksik else '')
    bos = Counter((float(r['Kenar_m']), r['Iterasyon'], r['Adim_m']) for r in olcek if r['Algoritma'] == 'RRT*' and not r['Yol_m'])
    kontrol('Deney 1: rotasız RRT* satırı', '112', sum(bos.values()), sum(bos.values()) == 112,
            liste([f'{k:g} m, {i} iterasyon, {a} m adım: {v}/30' for (k, i, a), v in sorted(bos.items(), key=lambda x: (x[0][0], int(x[0][1]), x[0][2]))]))
    a = {(r['Durum'], r['Iterasyon'], r['Adim_m']) for r in olcek if r['Algoritma'] == 'RRT*'}
    kontrol('Tuzak: RRT* yalnızca "ilk" durumunda, dört ayarla', '4 ayar', f'{len(a)} ayar, durum {liste(sorted({d for d, _, _ in a}))}',
            len(a) == 4 and {d for d, _, _ in a} == {'ilk'}, liste(sorted(f'{i} iterasyon / {s} m' for _, i, s in a)))
    m = sum(1 for r in olcek if r['Algoritma'] in IZGARA and not r['Yol_m'])
    kontrol('Deney 1: rotasız ızgara planlayıcı satırı', '0', m, m == 0)
    boy = defaultdict(dict)
    for r in olcek:
        if r['Algoritma'] in IZGARA:
            boy[r['Kenar_m'], r['Harita'], r['Durum']][r['Algoritma']] = float(r['Yol_m'])
    kotu = [k for k, v in boy.items() if len(v) != 3 or max(v.values()) - min(v.values()) > 1e-4]
    kontrol('Deney 1: A*, Dijkstra ve D* Lite aynı rota boyunu buluyor', 'her harita ve durumda',
            f'{len(boy) - len(kotu)}/{len(boy)}', not kotu, liste([' '.join(k) for k in kotu]) if kotu else '')
    kim = Counter(tuple(r[k] for k in ('Kenar_m', 'Harita', 'Durum', 'Algoritma', 'Iterasyon', 'Adim_m')) for r in olcek)
    t = [' '.join(k) for k, v in kim.items() if v > 1]
    kontrol('Deney 1: tekrar eden satır', 'yok', liste(t), not t)
    kotu = [r for r in olcek if float(r['Sure_ms']) <= 0 or int(r['Dugum']) < 0 or (r['Yol_m'] and float(r['Yol_m']) <= 0)]
    kontrol('Deney 1: sıfır ya da negatif süre ve rota boyu', 'yok', liste([str(r) for r in kotu]), not kotu)
    for k in kenarlar:
        grup = defaultdict(list)
        for r in olcek:
            if r['Kenar_m'] == k:
                ayar = f" {r['Iterasyon']}/{r['Adim_m']}" if r['Iterasyon'] else ''
                grup[f"{r['Algoritma']}{ayar} {r['Durum']}"].append((f"h{r['Harita']}", float(r['Sure_ms'])))
        bulunan = [f"{g}: {', '.join(f'{h} ({x:.4g})' for h, x in a)}" for g, v in grup.items() if (a := aykirilar(v))]
        kontrol(f'Aykırı değer: Deney 1, Sure_ms, {float(k):g} m', '1,5 x çeyrekler arası açıklık içinde',
                f"{sum(len(aykirilar(v)) for v in grup.values())}/{sum(map(len, grup.values()))}", None, liste(bulunan))


def kontroller_elle(gorevler):
    gorev, plan = oku(f'{PAKET}/gorev_selim.csv'), oku(f'{PAKET}/planlama_selim.csv')
    n = Counter(p['Deneme_ID'] for p in plan)
    kotu = [f"{g['Algoritma']} {g['Deneme_ID']}" for g in gorev if n[g['Deneme_ID']] != int(g['Yeniden_Planlama'])]
    kontrol('Elle koşular: Yeniden_Planlama = planlama_selim.csv satır sayısı', 'eşit', f'{len(gorev) - len(kotu)}/{len(gorev)}',
            not kotu, liste(kotu) if kotu else '')
    sifir = [f"{g['Algoritma']} {g['Deneme_ID']} (Basari={g['Basari']}, {g['Toplam_Sure_s']} s, {g['Gidilen_Yol_m']} m)"
             for g in gorev if float(g['Toplam_Sure_s']) <= 0]
    kontrol('Elle koşular: sıfır saniyelik görev', 'yok', f'{len(sifir)}', not sifir,
            liste(sifir) + '; geçersiz satır. Elle koşular veri setine girmez')
    a = []
    for p in SIRA:
        e = [float(g['Medyan_Planlama_ms']) for g in gorev if g['Algoritma'] == p and float(g['Toplam_Sure_s']) > 0]
        d = np.mean([float(r['Medyan_Planlama_ms']) for r in gorevler if r['Deney'] == '3' and r['Planlayici'] == p])
        a.append(f"{p}: {', '.join(f'{v:.2f}' for v in e)} ms (Deney 3: {d:.2f} ms)")
    kontrol('Tuzak: elle koşuların medyan planlama süresi deneylerden uzun', 'ölçüt yok', liste(a), None,
            'elle koşular bir işlemci çekirdeğine sabitlenmedi')


def main():
    klasorler = {k: sorted(os.listdir(os.path.join(HAM, k))) for k in ('d2', 'd3')}
    kontrol('Ham veri: klasör sayısı', 'd2: 23, d3: 40', ', '.join(f'{k}: {len(v)}' for k, v in klasorler.items()),
            [len(v) for v in klasorler.values()] == [23, 40])

    bul, planlamalar, yorungeler = {}, [], []
    def sira(k):
        kod, kosu = k.split('_')
        return kosu == 'eski', list(AD).index(kod), int(kosu) if kosu != 'eski' else 0
    for kok in ('d2', 'd3'):
        for klasor in sorted(klasorler[kok], key=sira):
            r, p, z, ek = kosu_oku(kok, klasor)
            bul[r['Deney'], r['Planlayici'], r['Kosu']] = (r, ek)
            planlamalar += p
            yorungeler += z
    gorevler = [r for r, _ in bul.values()]
    olcek = oku(f'{SONUCLAR}/deney1_olcekleme.csv')

    kontroller_deney23(bul)
    kontroller_deney1(olcek)
    kontroller_elle(gorevler)

    yaz('gorevler.csv', list(gorevler[0]), [list(r.values()) for r in gorevler])
    yaz('planlamalar.csv', KIMLIK + ['Planlama_Sirasi', 'Planlama_Suresi_ms', 'Dugum_Sayisi', 'Rota_Boyu_m'], planlamalar)
    yaz('yorungeler.csv', KIMLIK + ['Zaman_s', 'X_m', 'Y_m', 'Yaw_rad', 'Merkez_Payi_m', 'Ayak_Payi_m', 'Diz_Payi_m'], yorungeler)
    yaz('olcekleme.csv', list(olcek[0]) + ['Rota_Bulundu'], [list(r.values()) + [int(r['Yol_m'] != '')] for r in olcek])
    yaz('ozet.csv', ['Deney', 'Kosul', 'Planlayici', 'Kenar_m', 'Durum', 'RRT_Iterasyon', 'RRT_Adim_m', 'Metrik', 'n',
                     'Ortalama', 'Std_Sapma', 'Medyan', 'Min', 'Maks', 'Birim'], ozet_satirlari(gorevler, olcek))
    yaz('kontroller.csv', ['No', 'Kontrol', 'Beklenen', 'Bulunan', 'Gecti', 'Not'], kontroller)

    c = Counter(k[4] for k in kontroller)
    print(f"{len(gorevler)} görev, {len(planlamalar)} planlama, {len(yorungeler)} yörünge örneği, {len(olcek)} ölçekleme satırı")
    print(f"Kontroller: {c['evet']} geçti, {c['hayir']} geçmedi, {c['bilgi']} bilgi")
    for k in kontroller:
        if k[4] == 'hayir':
            print(f'  geçmedi #{k[0]} {k[1]}: {k[3]}')


if __name__ == '__main__':
    main()
