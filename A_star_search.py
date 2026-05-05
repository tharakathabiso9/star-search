import heapq
import time


# 1. Map of Mahikeng local municipality 
# complete the graph

graph = {
    "disaneng": ["mahikeng", "madibogo"],
    "madibogo" :["sannieshof","mahikeng", "disaneng"],
    "mahikeng" :["mmabatho", "disaneng", "madibogo", "slurry","bakerville"],
    "mmabatho":["mahikeng","slurry"],
    "slurry" :["mmabatho", "mahikeng", "bakerville","zeerust","groot marico"],
    "bakerville" :["slurry","mahikeng","lichtenburg"],
    "zeerust":["groot marico","slurry"],
    "groot marico" :["zeerust", "slurry"],
    "lichtenburg":["bakerville","coligny"],
    "coligny" :["ottosdal","lichtenburg"],
    "ottosdal":["coligny","sannieshof"],
    "sannieshof":["ottosdal", "delareyville"],
    "delareyville":["sannieshof"]
    

}


# 2. Distance between areas (km/h)

weights = {
    ("disaneng", "mahikeng"): 25,
    ("disaneng", "madibogo"): 35,
    ("mahikeng", "mmabatho"): 10,
    ("mahikeng", "slurry"): 20,
    ("mahikeng", "bakerville"): 35,
    ("mahikeng", "madibogo"): 30,
    ("mmabatho", "slurry"): 15,
    ("slurry", "zeerust"): 35,
    ("slurry", "groot marico"): 40,
    ("slurry", "bakerville"): 25,
    ("zeerust", "groot marico"): 20,
    ("bakerville", "lichtenburg"): 20,
    ("lichtenburg", "coligny"): 30,
    ("coligny", "ottosdal"): 35,
    ("ottosdal", "sannieshof"): 25,
    ("sannieshof", "delareyville"): 30,
    ("madibogo", "sannieshof"): 35
}


# 3. Heuristic to goal = Coligny
# add the heuristics here 

heuristic = {
    "disaneng": 70,
    "mahikeng":50,
    "mmabatho":55,
    "slurry":45,
    "zeerust":65,
    "groot marico":75,
    "bakerville":30,
    "lichtenburg":20,
    "coligny":0,
    "ottosdale":25,
    "sannieshof":40,
    "delareyville":55,
    "madibogo":60
}


# 4. Undirected edge cost

def get_cost(a, b, weights):
    if (a, b) in weights:
        return weights[(a, b)]
    elif (b, a) in weights:
        return weights[(b, a)]
    else:
        raise ValueError(f"No weight found between '{a}' and '{b}'")


# A* Search code

def astar(graph, weights, heuristic, start, goal):
    open_set = []
    heapq.heappush(open_set, (heuristic[start], start))

    came_from = {}
    g_score = {node: float("inf") for node in graph}
    g_score[start] = 0

    f_score = {node: float("inf") for node in graph}
    f_score[start] = heuristic[start]

    visited_order = []

    while open_set:
        _, current = heapq.heappop(open_set)

        if current not in visited_order:
            visited_order.append(current)

        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path, visited_order, g_score[goal]

        for neighbor in graph[current]:
            cost = get_cost(current, neighbor, weights)
            tentative_g = g_score[current] + cost

            if tentative_g < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f_score[neighbor] = tentative_g + heuristic[neighbor]
                heapq.heappush(open_set, (f_score[neighbor], neighbor))

    return None, visited_order, float("inf")


# 6. Run

start = "disaneng"
goal = "coligny"

path, visited_order, total_cost = astar(graph, weights, heuristic, start, goal)
