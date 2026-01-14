import matplotlib.pyplot as plt
from map import Map
from planner import Planner


class Simulator:
    def __init__(self, map, planner):
        self.map = map
        self.planner = planner


    def draw(self, path=None):
        fig, ax = plt.subplots(figsize=(8, 6))

        # obstacles
        for xo, yo, ro in self.map.obstacles:
            circle = plt.Circle((xo, yo), ro, color='k', alpha=0.3)
            ax.add_patch(circle)

        # samples
        samples = self.planner.samples
        ax.scatter(samples[:, 0], samples[:, 1], s=10, c='blue')

        # graph
        for i, edges in self.planner.graph.items():
            for j, _ in edges:
                x = samples[[i, j], 0]
                y = samples[[i, j], 1]
                ax.plot(x, y, 'gray', linewidth=0.5)

        # start and goal nodes
        ax.scatter(*self.map.x0, c='green', s=100, label='Start')
        ax.scatter(*self.map.xf, c='red', s=100, label='Goal')

        # path
        if path is not None:
            path_pts = samples[path]
            ax.plot(path_pts[:, 0], path_pts[:, 1], 'r-', linewidth=3)

        ax.set_xlim(self.map.xlim)
        ax.set_ylim(self.map.ylim)
        ax.set_aspect('equal')
        ax.legend()
        ax.grid(True)
        plt.show()