#!/usr/bin/env python3
"""Dört planlayıcının arama çekirdeğini aynı rastgele haritalarda karşılaştırır (Gazebo gerekmez).

Kullanım: python3 planlayici_karsilastir.py <sonuc.csv> [harita_sayisi]   (varsayılan 30, boyut başına)

Haritalar sera ölçeğinde: 0,05 m hücre, rastgele yerleştirilmiş 0,15 x 0,75 m tarhlar, 0,15 m şişirme.
Kenar 3, 6, 12, 24 m. Robot bir köşeden karşı köşeye gider. Ölçülen durumlar:
  ilk       boş bellekle ilk planlama
  ayni      robot 2 hücre ilerledi, harita aynı
  gurultu   robot 2 hücre ilerledi, 6 m içindeki tarh kenarları 1 cm konum gürültüsüyle oynadı
  engel     robot 2 hücre ilerledi, rotanın 1 m ilerisine yeni bir tarh kondu
RRT* belleksizdir, yalnızca "ilk" durumunda, farklı iterasyon sayılarıyla ölçülür.
Süre: planlayıcı düğümündeki gibi iş parçacığının işlemci süresi, ızgara dönüşümü dahil.
"""
import csv
import math
import multiprocessing as mp
import os
import sys
import time

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from astar_planner import astar  # noqa: E402
from dijkstra_planner import dijkstra  # noqa: E402
from dlite_planner import DStarLite  # noqa: E402
from planner_base import inflate  # noqa: E402
from rrtstar_planner import rrt_star  # noqa: E402

RES = 0.05
INFLATION_CELLS = 3
SIZES = (3.0, 6.0, 12.0, 24.0)
COVERAGE = 0.08                  # tarhların şişirmeden önce kapladığı alan oranı
ODOM_NOISE = 0.01
VIEW = 6.0
# (iterasyon, adım): 5000/0,2 düğümün varsayılanı
RRT_SETTINGS = ((1000, 0.2), (5000, 0.2), (15000, 0.2), (5000, 0.8))
FAST_CPUS = (0, 2, 4, 6)         # i5-13500H'nin hızlı çekirdekleri, çekirdek başına bir iş


def random_beds(size, rng):
    beds = []
    for _ in range(round(COVERAGE * size * size / (0.15 * 0.75))):
        w, h = (0.15, 0.75) if rng.random() < 0.5 else (0.75, 0.15)
        x, y = rng.uniform(0, size - w), rng.uniform(0, size - h)
        near = [math.hypot(max(x - px, 0, px - x - w), max(y - py, 0, py - y - h)) for px, py in
                ((0.3, 0.3), (size - 0.3, size - 0.3))]
        if min(near) > 0.4:
            beds.append((x, y, x + w, y + h))
    return beds


def rasterize(beds, n, shift=(0.0, 0.0)):
    hits = np.zeros((n, n), dtype=bool)
    for x0, y0, x1, y1 in beds:
        a, b, c, d = (max(0, int(math.floor(v / RES))) for v in
                      (x0 + shift[0], y0 + shift[1], x1 + shift[0], y1 + shift[1]))
        hits[a:c + 1, b:d + 1] = True
    return hits


def to_grid(hits):
    return inflate(hits, INFLATION_CELLS).astype(np.uint8)


def length(path):
    p = np.asarray(path, float)
    return float(np.hypot(*np.diff(p, axis=0).T).sum())


def timed(f):
    t0 = time.thread_time()
    out = f()
    return (time.thread_time() - t0) * 1000.0, out


def one_map(job):
    size, seed = job
    os.sched_setaffinity(0, {FAST_CPUS[(mp.current_process()._identity or (1,))[0] % len(FAST_CPUS)]})
    rng = np.random.default_rng([seed, int(size)])
    n = round(size / RES)
    rows = []
    rejected = 0
    s, goal = (6, 6), (n - 7, n - 7)
    while True:                                       # rotası olan bir harita bul
        beds = random_beds(size, rng)
        hits = rasterize(beds, n)
        grid = to_grid(hits)
        path0 = astar(grid.tolist(), s, goal)[0]
        if path0:
            break
        rejected += 1

    def add(case, alg, ms, nodes, path_m, iters='', step=''):
        rows.append((size, seed, rejected, round(float(grid.mean()), 3), case, alg, iters, step,
                     round(ms, 4), nodes, '' if path_m is None else round(path_m, 4)))

    def grid_planners(case, grid, start, changed_from, dstar):
        """Üç ızgara planlayıcı; D* Lite, verildiyse eski durumundan devam eder."""
        ms, (pa, na) = timed(lambda: astar(grid.tolist(), start, goal))
        add(case, 'A*', ms, na, length(pa) * RES)
        ms, (pd, nd, _) = timed(lambda: dijkstra(grid.tolist(), start, goal))
        add(case, 'Dijkstra', ms, nd, length(pd) * RES)

        def lite():
            occ = grid.tolist()
            if dstar is None:
                d, changed = DStarLite(occ, start, goal), []
            else:
                d, changed = dstar, [tuple(c) for c in np.argwhere(grid != changed_from).tolist()]
            return d, d.replan(occ, start, changed)
        ms, (d, (pl, nl)) = timed(lite)
        add(case, 'D* Lite', ms, nl, length(pl) * RES)
        assert abs(length(pa) - length(pd)) < 1e-6 and abs(length(pa) - length(pl)) < 1e-6, (job, case)
        return d

    warm = DStarLite(grid.tolist(), s, goal)          # ilk çağrı ısınması ölçüme girmesin
    warm.replan(warm.occ, s, [])
    grid_planners('ilk', grid, s, None, None)

    offset = size / 2
    world = [((c[0] + 0.5) * RES - offset, (c[1] + 0.5) * RES - offset) for c in (s, goal)]
    for iters, step in RRT_SETTINGS:
        ms, (p, tree) = timed(lambda: rrt_star(grid, RES, offset, *world, iters, step, 0.05, rng))
        add('ilk', 'RRT*', ms, tree[3], length(p) if p else None, iters, step)

    # Yeniden planlama: robot rotada 2 hücre ilerledi
    s2 = path0[2]
    cx, cy = path0[min(22, len(path0) - 1)]
    i, j = np.ogrid[:n, :n]
    shifted = rasterize(beds, n, rng.normal(0, ODOM_NOISE, 2))
    seen = (i - s2[0]) ** 2 + (j - s2[1]) ** 2 <= (VIEW / RES) ** 2
    dx, dy = cx - path0[20][0] if len(path0) > 22 else 1, cy - path0[20][1] if len(path0) > 22 else 1
    new_bed = hits.copy()                             # rotaya dik, 3 x 15 hücre
    hx, hy = (1, 7) if abs(dx) >= abs(dy) else (7, 1)
    new_bed[max(0, cx - hx):cx + hx + 1, max(0, cy - hy):cy + hy + 1] = True
    for case, h in (('ayni', hits), ('gurultu', np.where(seen, shifted, hits)), ('engel', new_bed)):
        g2 = to_grid(h)
        # Düğümdeki gibi robotun çevresi (clear_radius, 3 hücre) boş sayılır
        g2[(i - s2[0]) ** 2 + (j - s2[1]) ** 2 <= 9] = 0
        if g2[goal] or not astar(g2.tolist(), s2, goal)[0]:
            continue                                  # değişiklik hedefi kapattı
        base = grid.copy()
        base[(i - s[0]) ** 2 + (j - s[1]) ** 2 <= 9] = 0
        d = DStarLite(base.tolist(), s, goal)
        d.replan(d.occ, s, [])
        grid_planners(case, g2, s2, base, d)
    return rows


def main():
    out = sys.argv[1]
    maps = int(sys.argv[2]) if len(sys.argv) > 2 else 30
    jobs = [(size, seed) for size in reversed(SIZES) for seed in range(maps)]
    with mp.Pool(len(FAST_CPUS)) as pool:
        rows = [r for rs in pool.imap_unordered(one_map, jobs, chunksize=1) for r in rs]
    rows.sort(key=lambda r: (r[0], r[1]))
    with open(out, 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['Kenar_m', 'Harita', 'Elenen_Harita', 'Dolu_Oran', 'Durum', 'Algoritma', 'Iterasyon', 'Adim_m',
                    'Sure_ms', 'Dugum', 'Yol_m'])
        w.writerows(rows)


if __name__ == '__main__':
    main()
