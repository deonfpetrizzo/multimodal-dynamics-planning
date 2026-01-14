import numpy as np
import heapq
from scipy.spatial import KDTree
from map import Map


class Planner:
    def __init__(self, map, n_samples=200, k=10):
        self.map = map
        self.n_samples = n_samples
        self.k = k

        self.samples = []
        self.graph = {}


    def sample(self):
        self.samples = [self.map.x0, self.map.xf]

        while len(self.samples) < self.n_samples:
            x = np.array([
                np.random.uniform(*self.map.xlim),
                np.random.uniform(*self.map.ylim)
            ])
            if self.map.collision_free_point(x):
                self.samples.append(x)

        self.samples = np.array(self.samples)


    def build_roadmap(self):
        self.graph = {i: [] for i in range(len(self.samples))}
        tree = KDTree(self.samples)

        for i, x in enumerate(self.samples):
            dists, idxs = tree.query(x, k=self.k + 1)

            for j in idxs[1:]:
                if self.map.collision_free_edge(x, self.samples[j]):
                    cost = np.linalg.norm(x - self.samples[j])
                    self.graph[i].append((j, cost))
                    self.graph[j].append((i, cost))


    def heuristic(self, i):
        return np.linalg.norm(self.samples[i] - self.map.xf)


    def astar(self):
        start = 0
        goal = 1

        open_set = []
        heapq.heappush(open_set, (0, start))

        g = {start: 0}
        parent = {}

        while open_set:
            _, current = heapq.heappop(open_set)

            if current == goal:
                return self.extract_path(parent, current)

            for neighbor, cost in self.graph[current]:
                tentative_g = g[current] + cost

                if neighbor not in g or tentative_g < g[neighbor]:
                    g[neighbor] = tentative_g
                    f = tentative_g + self.heuristic(neighbor)
                    heapq.heappush(open_set, (f, neighbor))
                    parent[neighbor] = current

        return None


    def extract_path(self, parent, node):
        path = [node]
        while node in parent:
            node = parent[node]
            path.append(node)
        return path[::-1]