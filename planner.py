import numpy as np
import heapq
from scipy.spatial import KDTree
from map import Map


class Planner:
    def __init__(self, map, n_samples=200, k=10):
        self.map = map
        self.n_samples = n_samples
        self.k = k

        self.ground_samples = []
        self.air_samples = [] 
        self.samples = []

        self.ground_graph = {}
        self.air_graph = {}
        self.graph = {}
        

    def _sample(self, z_val=10):
        self.ground_samples = [self.map.x0, self.map.xf]

        # randomly sample ground samples
        while len(self.ground_samples) < self.n_samples:
            x_ground = np.array([
                np.random.uniform(*self.map.xlim),
                np.random.uniform(*self.map.ylim),
                0
            ])
            self.ground_samples.append(x_ground)
            
        # project ground samples into the air
        self.air_samples = [
            np.array([g[0], g[1], z_val]) for g in self.ground_samples
        ]  

        # remove points that are in collision
        self._remove_collision_free_points(self.ground_samples)
        self._remove_collision_free_points(self.air_samples)

        self.ground_samples = np.array(self.ground_samples)
        self.air_samples = np.array(self.air_samples)


    def _remove_collision_free_points(self, samples):
        samples[:] = [x for x in samples if self.map.collision_free_point(x)]


    def _build_roadmap(self, samples, graph):
        for i in range(len(samples)):
            graph[i] = []

        tree = KDTree(samples)

        for i, x in enumerate(samples):
            dists, idxs = tree.query(x, k=self.k + 1)

            for j in idxs[1:]:
                if self.map.collision_free_edge(x, samples[j]):
                    cost = np.linalg.norm(x - samples[j])
                    graph[i].append((j, cost))
                    graph[j].append((i, cost))



    def build_roadmap(self):
        self._sample()

        self._build_roadmap(self.ground_samples, self.ground_graph)
        self._build_roadmap(self.air_samples, self.air_graph)

        Ng = len(self.ground_samples)
        Na = len(self.air_samples)

        # ground nodes
        for i, edges in self.ground_graph.items():
            self.graph[i] = [(j, c) for j, c in edges]

        # air nodes
        for i, edges in self.air_graph.items():
            self.graph[i + Ng] = [(j + Ng, c) for j, c in edges]

        air_lookup = {
            (a[0], a[1]): i for i, a in enumerate(self.air_samples)
        }

        # add vertical connections to the graph
        for gi, g in enumerate(self.ground_samples):
            key = (g[0], g[1])

            if key in air_lookup:
                ai = air_lookup[key] + Ng
                cost = abs(self.air_samples[air_lookup[key]][2] - g[2])
                self.graph[gi].append((ai, cost))
                self.graph[ai].append((gi, cost))

        self.samples = np.vstack((self.ground_samples, self.air_samples))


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