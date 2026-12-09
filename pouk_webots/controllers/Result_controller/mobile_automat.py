import math
import networkx as nx
from mobile_funct import init_wheels, step, to_point

G = nx.Graph()
nodes = {
    "A": (-2.895, -1.937), "B1": (-0.395, 0.563), "B2": (-0.395, 1.563), "B3": (-0.395, 2.563),
    "C1": (-0.395+0.5, 0.563), "C2": (-0.395+0.5, 1.563), "C3": (-0.395+0.5, 2.563),
    "D1": (-0.395+1, 0.563), "D2": (-0.395+1, 1.563), "D3": (-0.395+1, 2.563),
    "E1": (-0.395+1.5, 0.563), "E2": (-0.395+1.5, 1.563), "E3": (-0.395+1.5, 2.563),
    "F": (-0.395+2.5, 0.563)
}

for n, p in nodes.items():
    G.add_node(n, pos=p)

for u, v in [("A","B1"), ("B1","B2"), ("B2","B3"), ("B1","C1"), ("C1","D1"), ("D1","E1"), ("B2","C2"), ("C2","D2"), ("D2","E2"), ("B3","C3"), ("C3","D3"), ("D3","E3"), ("E1","E2"), ("E2","E3"), ("E1","F")]:
    G.add_edge(u, v, weight=math.dist(nodes[u], nodes[v]))

def plan(start, goal):
    path = nx.astar_path(G, start, goal,
        heuristic=lambda a, b: math.dist(nodes[a], nodes[b]),
        weight="weight")
    return [nodes[n] for n in path]

def nearest_node(x, y):
    return min(nodes, key=lambda n: math.dist(nodes[n], (x, y)))

def main():
    if not init_wheels():
        return
    step()
    
    route = plan("A", "C3")
    
    for i in range(len(route)):
        to_point(route[i][0], route[i][1])

    while True:
        step()

main()