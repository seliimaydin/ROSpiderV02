#!/usr/bin/env python3
"""A* (Hart, Nilsson, Raphael 1968) 8 komşulu ızgarada, octile sezgiseliyle.

Sezgisel tutarlı olduğu için her hücre en fazla bir kez genişletilir ve bulunan rota en kısadır.
Harita, güvenlik, sürüş ve kayıt planner_base.py'de.
"""
import heapq

from planner_base import PlannerBase, octile, run, successors


def astar(occ, start, goal):
    """occ[x][y] = 1 dolu. Döndürür: (başlangıçtan hedefe hücre listesi ya da None, genişletilen düğüm sayısı)."""
    g = {start: 0}
    came_from = {}
    closed = set()
    heap = [(octile(start, goal), 0, start)]
    expanded = 0
    while heap:
        _, gc, current = heapq.heappop(heap)
        if current in closed:
            continue                      # aynı hücrenin daha pahalı eski kopyası
        closed.add(current)
        expanded += 1
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return path[::-1], expanded
        for nb, c in successors(occ, current):
            if nb in closed:
                continue
            tg = gc + c
            if tg < g.get(nb, float('inf')):
                g[nb] = tg
                came_from[nb] = current
                heapq.heappush(heap, (tg + octile(nb, goal), tg, nb))
    return None, expanded


class GolemStrategicPlanner(PlannerBase):
    def __init__(self):
        super().__init__('golem_strategic_planner', 'A*')
        self.get_logger().info("GOLEM A* Hazır.")

    def plan(self, grid, start, goal):
        s, g = self.world_to_grid(*start), self.world_to_grid(*goal)
        cells, expanded = astar(grid.tolist(), s, g)
        return (self.cells_to_path(cells, start, goal) if cells else None), expanded


def main():
    run(GolemStrategicPlanner)


if __name__ == '__main__':
    main()
