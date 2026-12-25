#!/usr/bin/env python3
"""D* Lite (Koenig & Likhachev 2002, optimize edilmiş sürüm) 8 komşulu ızgarada.

Arama hedeften robota doğru yapılır ve durum (g, rhs, öncelik kuyruğu, km) planlamalar arasında
saklanır. Her planlamada yalnızca haritada değişen hücrelerin çevresi onarılır; robotun yer
değiştirmesi km ile karşılanır. İlk planlama geriye A* kadar, sonrakiler çok daha az düğüm genişletir.
Genişletilen hücreler RViz'e /dstar_explored olarak, kronometre durduktan sonra gönderilir.
Harita, güvenlik, sürüş ve kayıt planner_base.py'de.
"""
import heapq

import numpy as np
from geometry_msgs.msg import Point
from nav_msgs.msg import GridCells

from planner_base import NEIGHBORS, PlannerBase, octile, run, successors

INF = float('inf')


class DStarLite:
    """occ[x][y] = 1 dolu. Kenarlar planner_base.successors ile (simetrik, tamsayı maliyet), sezgisel octile."""

    def __init__(self, occ, start, goal):
        self.occ = occ
        self.w, self.h = len(occ), len(occ[0])
        self.start = self.last = start
        self.goal = goal
        self.km = 0
        self.g = {}
        self.rhs = {goal: 0}
        self.queue = []           # (k1, k2, hücre); eski kayıtlar tembel silinir
        self.in_queue = {}        # hücre -> geçerli anahtar
        self.expanded = set()     # son compute_shortest_path'te genişletilen hücreler
        self._push(goal, (octile(start, goal), 0))

    def _g(self, s):
        return self.g.get(s, INF)

    def _rhs(self, s):
        return self.rhs.get(s, INF)

    def calculate_key(self, s):
        m = min(self._g(s), self._rhs(s))
        return (m + octile(self.start, s) + self.km, m)

    def _push(self, s, key):
        self.in_queue[s] = key
        heapq.heappush(self.queue, (key[0], key[1], s))

    def _top(self):
        while self.queue:
            k1, k2, s = self.queue[0]
            if self.in_queue.get(s) == (k1, k2):
                return (k1, k2), s
            heapq.heappop(self.queue)
        return (INF, INF), None

    def update_vertex(self, u):
        if self._g(u) != self._rhs(u):
            self._push(u, self.calculate_key(u))       # ekle ya da anahtarı güncelle
        else:
            self.in_queue.pop(u, None)                 # kuyruktan çıkar

    def _recompute_rhs(self, s):
        self.rhs[s] = min((c + self._g(n) for n, c in successors(self.occ, s)), default=INF)

    def compute_shortest_path(self):
        self.expanded = set()
        count = 0
        while True:
            k_old, u = self._top()
            if u is None:
                break
            if not (k_old < self.calculate_key(self.start) or self._rhs(self.start) > self._g(self.start)):
                break
            k_new = self.calculate_key(u)
            if k_old < k_new:
                self._push(u, k_new)
            elif self._g(u) > self._rhs(u):
                self.g[u] = self._rhs(u)
                self.in_queue.pop(u, None)
                count += 1
                self.expanded.add(u)
                for s, c in successors(self.occ, u):   # kenarlar simetrik: komşular = öncüller
                    if s != self.goal:
                        self.rhs[s] = min(self._rhs(s), c + self.g[u])
                    self.update_vertex(s)
            else:
                g_old = self._g(u)
                self.g[u] = INF
                count += 1
                self.expanded.add(u)
                for s, c in successors(self.occ, u):
                    if s != self.goal and self._rhs(s) == c + g_old:
                        self._recompute_rhs(s)
                    self.update_vertex(s)
                if u != self.goal:
                    self._recompute_rhs(u)
                self.update_vertex(u)
        return count

    def replan(self, occ, start, changed):
        """Yeni harita (occ), robotun yeni hücresi ve dolu/boş durumu değişen hücrelerle yeniden planlar.

        Döndürür: (başlangıçtan hedefe hücre listesi ya da None, genişletilen düğüm sayısı).
        """
        if start != self.start:
            self.km += octile(self.last, start)
            self.last = self.start = start
        self.occ = occ
        # Bir hücrenin durumu, ona ve (köşe kuralı yüzünden) komşuları arasındaki çaprazlara bağlı
        # kenarları değiştirir; bu kenarların uçları hücrenin kendisi ve 8 komşusudur.
        affected = set()
        for x, y in changed:
            affected.add((x, y))
            for dx, dy, _ in NEIGHBORS:
                if 0 <= x + dx < self.w and 0 <= y + dy < self.h:
                    affected.add((x + dx, y + dy))
        for v in affected:
            if v != self.goal:
                self._recompute_rhs(v)
            self.update_vertex(v)
        count = self.compute_shortest_path()
        return self.extract_path(), count

    def extract_path(self):
        # Makaledeki gibi: rhs(start) = inf ise bilinen yol yok. (Optimize sürüm start aşırı tutarlıyken
        # durur; g(start) güncel olmayabilir, rota komşuların g değerleriyle çıkarılır.)
        if self._rhs(self.start) == INF:
            return None
        path = [self.start]
        s = self.start
        for _ in range(self.w * self.h):
            if s == self.goal:
                return path
            best, best_cost = None, INF
            for n, c in successors(self.occ, s):
                if c + self._g(n) < best_cost:
                    best, best_cost = n, c + self._g(n)
            if best is None:
                return None
            s = best
            path.append(s)
        return None


class GolemDStarLitePlanner(PlannerBase):
    def __init__(self):
        super().__init__('golem_dstar_lite_planner', 'D* Lite')
        self.explored_pub = self.create_publisher(GridCells, '/dstar_explored', 10)
        self.dstar = None
        self.prev_grid = None
        self.get_logger().info("GOLEM D* LITE Hazır.")

    def plan(self, grid, start, goal):
        s, g = self.world_to_grid(*start), self.world_to_grid(*goal)
        occ = grid.tolist()
        if self.dstar is None or self.dstar.goal != g:
            self.dstar = DStarLite(occ, s, g)
            changed = []
        else:
            changed = [tuple(c) for c in np.argwhere(grid != self.prev_grid).tolist()]
        self.prev_grid = grid
        cells, expanded = self.dstar.replan(occ, s, changed)
        return (self.cells_to_path(cells, start, goal) if cells else None), expanded

    def publish_debug(self):
        msg = GridCells()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.cell_width = msg.cell_height = self.res
        for c in self.dstar.expanded if self.dstar else ():
            x, y = self.grid_to_world(*c)
            msg.cells.append(Point(x=x, y=y, z=0.0))
        self.explored_pub.publish(msg)


def main():
    run(GolemDStarLitePlanner)


if __name__ == '__main__':
    main()
