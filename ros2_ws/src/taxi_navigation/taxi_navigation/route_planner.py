import heapq
import math
import sys
import yaml


def load_map(filename):
    with open(filename, encoding="utf-8") as file:
        data = yaml.safe_load(file)

    nodes = data["nodes"]
    graph = {node: [] for node in nodes}

    for start, end in data["edges"]:
        graph[start].append(end)
        graph[end].append(start)

    return nodes, graph


def distance(a, b):
    return math.dist(a, b)


def astar(nodes, graph, start, goal):
    if start not in nodes or goal not in nodes:
        raise ValueError("Origem ou destino inexistente")

    queue = [(distance(nodes[start], nodes[goal]), start)]
    costs = {start: 0.0}
    previous = {}

    while queue:
        _, current = heapq.heappop(queue)

        if current == goal:
            path = [current]

            while current in previous:
                current = previous[current]
                path.append(current)

            return list(reversed(path))

        for neighbor in graph[current]:
            new_cost = costs[current] + distance(
                nodes[current], nodes[neighbor]
            )

            if new_cost < costs.get(neighbor, math.inf):
                costs[neighbor] = new_cost
                previous[neighbor] = current

                priority = new_cost + distance(
                    nodes[neighbor], nodes[goal]
                )

                heapq.heappush(queue, (priority, neighbor))

    raise ValueError("Nenhuma rota encontrada")


if __name__ == "__main__":
    nodes, graph = load_map(sys.argv[1])

    route = astar(nodes, graph, sys.argv[2], sys.argv[3])

    total_distance = sum(
        distance(nodes[a], nodes[b])
        for a, b in zip(route, route[1:])
    )

    print("Rota:", " → ".join(route))
    print(f"Distância: {total_distance:.2f} m")