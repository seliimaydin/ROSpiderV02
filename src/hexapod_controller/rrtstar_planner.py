#!/usr/bin/env python3
"""RRT* (Karaman & Frazzoli 2011, Algoritma 6) sürekli düzlemde, ızgara haritası çarpışma kontrolü için.

Sabit sayıda iterasyon çalışır (ilk temasta durmaz). Her iterasyonda: örnek al, en yakın düğümden
en fazla eta kadar ilerle, r = min(gamma * sqrt(log n / n), eta) yarıçapındaki komşular arasından
en ucuz çarpışmasız ebeveyni seç, sonra komşuları yeni düğüm üzerinden daha ucuzsa yeniden bağla
(maliyet farkı alt ağaca yayılır). Bitince hedefe çarpışmasız bağlanabilen en ucuz düğüm seçilir.
Hedef yanlılığı (rrt_goal_bias) OMPL'nin RRT* varsayılanıyla aynı: 0.05.
Ağaç RViz'e /rrt_tree olarak, kronometre durduktan sonra gönderilir.
Harita, güvenlik, sürüş ve kayıt planner_base.py'de.
"""
import math

import numpy as np
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from planner_base import PlannerBase, run


def segment_free(grid, res, offset, a, b):
    """a'dan b'ye doğru parçası boş hücrelerden mi geçiyor (uçlar dahil, yarım hücre aralıkla)."""
    n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (res / 2))))
    t = np.linspace(0.0, 1.0, n + 1)
    gx = np.floor((a[0] + t * (b[0] - a[0]) + offset) / res).astype(int)
    gy = np.floor((a[1] + t * (b[1] - a[1]) + offset) / res).astype(int)
    w = grid.shape[0]
    if gx.min() < 0 or gy.min() < 0 or gx.max() >= w or gy.max() >= w:
        return False
    return not grid[gx, gy].any()


def rrt_star(grid, res, offset, start, goal, iterations, eta, goal_bias, rng):
    """Döndürür: (başlangıçtan hedefe nokta listesi ya da None, ağaç: (xy, parent, cost, n))."""
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    # gamma > gamma* = 2 (1 + 1/d)^(1/d) (mu(X_free) / zeta_d)^(1/d), d = 2 (makale, Teorem 38)
    free_area = float((grid == 0).sum()) * res * res
    gamma = 1.01 * 2.0 * math.sqrt(1.5) * math.sqrt(free_area / math.pi)

    xy = np.empty((iterations + 1, 2))
    cost = np.empty(iterations + 1)
    parent = np.full(iterations + 1, -1, dtype=int)
    children = [[] for _ in range(iterations + 1)]
    xy[0], cost[0], n = start, 0.0, 1

    for _ in range(iterations):
        rnd = goal if rng.random() < goal_bias else rng.uniform(-offset, offset, 2)
        d2 = ((xy[:n] - rnd) ** 2).sum(axis=1)
        i_nearest = int(np.argmin(d2))
        dist = math.sqrt(d2[i_nearest])
        if dist == 0.0:
            continue
        new = xy[i_nearest] + (rnd - xy[i_nearest]) * min(1.0, eta / dist)
        if not segment_free(grid, res, offset, xy[i_nearest], new):
            continue

        r = min(gamma * math.sqrt(math.log(n) / n), eta) if n > 1 else eta
        dn2 = ((xy[:n] - new) ** 2).sum(axis=1)
        near = np.nonzero(dn2 <= r * r)[0]
        dn = np.sqrt(dn2[near])

        # En ucuz çarpışmasız ebeveyn (en yakın düğüm zaten çarpışmasız)
        best_p = i_nearest
        best_c = cost[i_nearest] + math.sqrt(dn2[i_nearest])
        cand = cost[near] + dn
        for k in np.argsort(cand):
            if cand[k] >= best_c:
                break
            j = int(near[k])
            if segment_free(grid, res, offset, xy[j], new):
                best_p, best_c = j, float(cand[k])
                break

        v = n
        xy[v], cost[v], parent[v] = new, best_c, best_p
        children[best_p].append(v)
        n += 1

        # Yeniden bağlama: komşu, yeni düğüm üzerinden daha ucuza ulaşılıyorsa
        for j, dj in zip(near.tolist(), dn.tolist()):
            c = best_c + dj
            if j != best_p and c < cost[j] and segment_free(grid, res, offset, new, xy[j]):
                children[parent[j]].remove(j)
                parent[j] = v
                children[v].append(j)
                delta = c - cost[j]
                stack = [j]
                while stack:                      # maliyet farkını alt ağaca yay
                    u = stack.pop()
                    cost[u] += delta
                    stack.extend(children[u])

    # Hedefe eta mesafesinde ve çarpışmasız bağlanabilen en ucuz düğüm
    dg = np.sqrt(((xy[:n] - goal) ** 2).sum(axis=1))
    best, best_total = -1, math.inf
    for k in np.argsort(cost[:n] + dg):
        k = int(k)
        if cost[k] + dg[k] >= best_total:
            break
        if dg[k] <= eta and segment_free(grid, res, offset, xy[k], goal):
            best, best_total = k, cost[k] + dg[k]
            break
    tree = (xy, parent, cost, n)
    if best < 0:
        return None, tree
    path = [tuple(goal)]
    k = best
    while k >= 0:
        path.append((float(xy[k][0]), float(xy[k][1])))
        k = int(parent[k])
    return path[::-1], tree


class GolemRRTStarVisual(PlannerBase):
    def __init__(self):
        super().__init__('golem_rrt_star_visual', 'RRT*')
        self.iterations = self.declare_parameter('rrt_iterations', 5000).value
        self.eta = self.declare_parameter('rrt_step', 0.2).value
        self.goal_bias = self.declare_parameter('rrt_goal_bias', 0.05).value
        seed = self.declare_parameter('seed', -1).value
        self.rng = np.random.default_rng(None if seed < 0 else seed)
        self.tree_pub = self.create_publisher(Marker, '/rrt_tree', 10)
        self.tree = None
        self.get_logger().info("GOLEM RRT* Hazır.")

    def plan(self, grid, start, goal):
        path, self.tree = rrt_star(grid, self.res, self.offset, start, goal,
                                   self.iterations, self.eta, self.goal_bias, self.rng)
        return path, self.tree[3]

    def publish_debug(self):
        if self.tree is None:
            return
        xy, parent, _, n = self.tree
        m = Marker()
        m.header.frame_id = self.frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = 'rrt_tree', 0
        m.type, m.action = Marker.LINE_LIST, Marker.ADD
        m.scale.x = 0.005
        m.pose.orientation.w = 1.0
        m.color = ColorRGBA(r=0.0, g=0.0, b=1.0, a=0.5)
        for k in range(1, n):
            p = parent[k]
            m.points.append(Point(x=float(xy[k][0]), y=float(xy[k][1]), z=0.05))
            m.points.append(Point(x=float(xy[p][0]), y=float(xy[p][1]), z=0.05))
        self.tree_pub.publish(m)


def main():
    run(GolemRRTStarVisual)


if __name__ == '__main__':
    main()
