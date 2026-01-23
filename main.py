from map import Map
from planner import Planner
from simulator import Simulator


if __name__ == "__main__":
    obstacles = [
        (2.5, 3.0, 11.0, 0.6),
        (4.0, 3.0, 12.0, 1.0),
        (3.0, 1.5, 3.0, 0.5),
        (1.0, 3.0, 3.0, 1.0)
    ]

    # obstacles = [
    #     (2.5, 2.5, 3.0, 2.5)
    # ]

    map = Map(
        xlim=(0, 5),
        ylim=(0, 5),
        obstacles=obstacles,
        x0=[0.5, 0.5, 0.0],
        xf=[4.5, 4.5, 0.0]
    )

    planner = Planner(map, n_samples=300, k=10)
    planner.build_roadmap()
    path = planner.astar()

    sim = Simulator(map, planner)
    sim.draw(path)
