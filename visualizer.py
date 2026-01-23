import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from map import Map
from planner import Planner


class Visualizer:
    def __init__(self, map, planner):
        self.map = map
        self.planner = planner


    def draw(self, path=None):
        fig = plt.figure(figsize=(10, 8))
        ax = fig.add_subplot(111, projection='3d')

        for xo, yo, zo, ro in self.map.obstacles:
            self._draw_cylinder(ax, xo, yo, ro, 0, zo, color='k', alpha=0.3)

        samples = self.planner.samples
        if samples is not None and len(samples) > 0:
            ground_mask = np.isclose(samples[:, 2], 0)
            ax.scatter(samples[ground_mask, 0], samples[ground_mask, 1], samples[ground_mask, 2],
                       c='blue', s=20, label='Ground samples')

            air_mask = ~ground_mask
            ax.scatter(samples[air_mask, 0], samples[air_mask, 1], samples[air_mask, 2],
                       c='orange', s=20, label='Air samples')

        if self.planner.graph is not None:
            for i, edges in self.planner.graph.items():
                for j, _ in edges:
                    x = samples[[i, j], 0]
                    y = samples[[i, j], 1]
                    z = samples[[i, j], 2]
                    ax.plot(x, y, z, color='gray', linewidth=0.5)

        x0, y0, z0 = self.map.x0[:3]
        xf, yf, zf = self.map.xf[:3]
        ax.scatter(x0, y0, z0, c='green', s=100, label='Start', zorder=5)
        ax.scatter(xf, yf, zf, c='red', s=100, label='Goal', zorder=5)

        if path is not None:
            path_pts = samples[path]
            ax.plot(path_pts[:, 0], path_pts[:, 1], path_pts[:, 2],
                    'k-', linewidth=3, label='Path', zorder=10)

        ax.set_xlim(self.map.xlim)
        ax.set_ylim(self.map.ylim)
        ax.set_zlim(0, max(samples[:, 2].max() if samples is not None else 1,
                           max([o[2] for o in self.map.obstacles], default=1)))
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.set_zlabel('Z')
        ax.legend()
        ax.grid(True)
        plt.show()


    def _draw_cylinder(self, ax, x_center, y_center, radius, z_bottom, z_top, color='k', alpha=0.3, n_points=30):
        theta = np.linspace(0, 2 * np.pi, n_points)
        x_circle = radius * np.cos(theta) + x_center
        y_circle = radius * np.sin(theta) + y_center
        z = np.array([z_bottom, z_top])

        X, Z = np.meshgrid(x_circle, z)
        Y, Z = np.meshgrid(y_circle, z)
        ax.plot_surface(X, Y, Z, color=color, alpha=alpha, linewidth=0, shade=True)

        verts_bottom = [[(x_circle[i], y_circle[i], z_bottom) for i in range(n_points)]]
        verts_top = [[(x_circle[i], y_circle[i], z_top) for i in range(n_points)]]
        ax.add_collection3d(Poly3DCollection(verts_bottom, facecolors=color, alpha=alpha))
        ax.add_collection3d(Poly3DCollection(verts_top, facecolors=color, alpha=alpha))