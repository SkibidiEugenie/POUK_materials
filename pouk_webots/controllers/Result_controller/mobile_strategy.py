from init_controller import step
import math
import networkx as nx

class Strategy():
    
    def __init__(self):
        self.G = nx.Graph()
        self.nodes = {
            "A": (-2.895, -1.937), "B1": (-0.45, 0.7), "B2": (-0.45, 1.7), "B3": (-0.45, 2.7),
            "C1": (-0.395+0.5, 0.7), "C2": (-0.395+0.5, 1.7), "C3": (-0.395+0.5, 2.7),
            "D1": (-0.395+1, 0.7), "D2": (-0.395+1, 1.7), "D3": (-0.395+1, 2.7),
            "E1": (-0.395+1.7, 0.7), "E2": (-0.395+1.7, 1.7), "E3": (-0.395+1.7, 2.7),
            "F": (-0.395+2.5, 0.7)
        }

        for n, p in self.nodes.items():
            self.G.add_node(n, pos=p)

        for u, v in [("A","B1"), ("B1","B2"), ("B2","B3"), ("B1","C1"), ("C1","D1"), ("D1","E1"), ("B2","C2"), ("C2","D2"), ("D2","E2"), ("B3","C3"), ("C3","D3"), ("D3","E3"), ("E1","E2"), ("E2","E3"), ("E1","F")]:
            self.G.add_edge(u, v, weight=math.dist(self.nodes[u], self.nodes[v]))

    def plan(self, start, goal):
        path = nx.astar_path(self.G, start, goal,
            heuristic=lambda a, b: math.dist(self.nodes[a], self.nodes[b]),
            weight="weight")
        return [self.nodes[n] for n in path]

    def nearest_node(self, x, y):
        return min(self.nodes, key=lambda n: math.dist(self.nodes[n], (x, y)))