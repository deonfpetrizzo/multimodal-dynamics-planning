import numpy as np


class Map: 
	def __init__(self, xlim, ylim, x0, xf, obstacles):
		self.xlim = xlim
		self.ylim = ylim
		self.x0 = x0
		self.xf = xf
		self.obstacles = obstacles # cylinders: list of (x,y,z,r) tuples
		

	def in_bounds(self, x):
		return (self.xlim[0] <= x[0] <= self.xlim[1] and
				self.ylim[0] <= x[1] <= self.ylim[1])


	def collision_free_point(self, x):
		for xo, yo, zo, ro in self.obstacles:
			if x[2] > zo:
				continue
			if np.linalg.norm(np.array([x[0], x[1]]) - np.array([xo, yo])) <= ro:
				return False
		return self.in_bounds(x)


	def collision_free_edge(self, x1, x2, n=20):
		for alpha in np.linspace(0, 1, n):
			x = (1 - alpha)*x1 + alpha*x2
			if not self.collision_free_point(x):
				return False
		return True