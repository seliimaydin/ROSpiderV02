#!/usr/bin/env python3
"""Dijkstra (1959) 8 komşulu ızgarada: sezgiselsiz, hedef genişletilince durur.

Her hücre en fazla bir kez genişletilir; bulunan rota en kısadır. Keşfedilen hücreler RViz'e
/dijkstra_explored olarak, kronometre durduktan sonra gönderilir.
Harita, güvenlik, sürüş ve kayıt planner_base.py'de.
"""
import heapq

from geometry_msgs.msg import Point
from nav_msgs.msg import GridCells

from planner_base import PlannerBase, run, successors


def dijkstra(occ, start, goal):
    """occ[x][y] = 1 dolu. Döndürür: (hücre rotası ya da None, genişletilen düğüm sayısı, kapalı küme)."""
    dist = {start: 0}
    came_from = {}
    closed = set()
    heap = [(0, start)]
    while heap:
        d, current = heapq.heappop(heap)
        if current in closed:
            continue                      # aynı hücrenin daha pahalı eski kopyası
        closed.add(current)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return path[::-1], len(closed), closed
        for nb, c in successors(occ, current):
            if nb in closed:
                continue
            nd = d + c
            if nd < dist.get(nb, float('inf')):
                dist[nb] = nd
                came_from[nb] = current
                heapq.heappush(heap, (nd, nb))
    return None, len(closed), closed


class GolemDijkstraPlanner(PlannerBase):
    def __init__(self):
        super().__init__('golem_dijkstra_planner', 'Dijkstra')
        self.explored_pub = self.create_publisher(GridCells, '/dijkstra_explored', 10)
        self.explored = set()
        self.get_logger().info("GOLEM DIJKSTRA Hazır.")

    def plan(self, grid, start, goal):
        s, g = self.world_to_grid(*start), self.world_to_grid(*goal)
        cells, expanded, self.explored = dijkstra(grid.tolist(), s, g)
        return (self.cells_to_path(cells, start, goal) if cells else None), expanded

    def publish_debug(self):
        msg = GridCells()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.cell_width = msg.cell_height = self.res
        for c in self.explored:
            x, y = self.grid_to_world(*c)
            msg.cells.append(Point(x=x, y=y, z=0.0))
        self.explored_pub.publish(msg)


def main():
    run(GolemDijkstraPlanner)


if __name__ == '__main__':
    main()
