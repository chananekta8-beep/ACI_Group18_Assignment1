# ACI Assignment 1 - PS02 - Warehouse Robot Energy-Efficient Navigation
# Group G018
#
# We use A* search to find the route with the least energy from the
# loading station (START) to the dispatch station (GOAL).
#   f(n) = g(n) + h(n)
#   g(n) = energy used so far from START to n
#   h(n) = heuristic value given in the input file
#
# Input is read from inputPS02.txt and the result is written to outputPS02.txt

import heapq
import sys

INPUT_FILE = "inputPS02.txt"
OUTPUT_FILE = "outputPS02.txt"


# Our own error type so that all input problems can be caught in one place
class InputError(Exception):
    pass


# ---------------- Reading the input file ----------------

def read_file(filename):
    # Read all lines and remove empty lines and extra spaces
    try:
        with open(filename, "r", encoding="utf-8") as file:
            lines = file.readlines()

    except FileNotFoundError:
        raise InputError(f"Input file {filename} not found")

    except OSError:
        raise InputError(f"Could not read {filename}")

    lines = [line.strip() for line in lines if line.strip()]

    if len(lines) == 0:
        raise InputError("Input file is empty")

    return lines


def to_int(value, name):
    # Convert text to a number, give a clear message if it is not a number
    try:
        return int(value)

    except ValueError:
        raise InputError(f"{name} should be a number but got '{value}'")


def get_header(lines, i, keyword):
    # Checks that line i looks like "KEYWORD value" and returns the value
    if i >= len(lines):
        raise InputError(f"{keyword} line is missing")

    data = lines[i].split()

    if len(data) != 2 or data[0] != keyword:
        raise InputError(
            f"Expected '{keyword} <value>' but found '{lines[i]}'"
        )

    return data[1]


def parse_input(lines):
    # The file is read in this fixed order:
    # NODES, node names, EDGES, edge lines, START, GOAL, HEURISTICS, heuristic lines

    i = 0

    # Reading warehouse locations
    total_nodes = to_int(get_header(lines, i, "NODES"), "NODES count")

    if total_nodes < 1:
        raise InputError("There should be at least 1 node")

    i += 1

    if i >= len(lines):
        raise InputError("Line with node names is missing")

    nodes = lines[i].split()

    if len(nodes) != total_nodes:
        raise InputError(
            f"NODES count is {total_nodes} but {len(nodes)} names are given"
        )

    i += 1

    # Reading connections and their energy costs
    total_edges = to_int(get_header(lines, i, "EDGES"), "EDGES count")

    if total_edges < 0:
        raise InputError("EDGES count cannot be negative")

    i += 1

    edges = []

    for j in range(total_edges):
        if i >= len(lines):
            raise InputError(
                f"Expected {total_edges} edges but only {j} found"
            )

        data = lines[i].split()

        if len(data) != 3:
            raise InputError(
                f"Wrong edge line '{lines[i]}' "
                "(should be: node1 node2 cost)"
            )

        source, destination = data[0], data[1]
        cost = to_int(data[2], "Edge cost")

        edges.append((source, destination, cost))
        i += 1

    # Reading start and goal locations
    start = get_header(lines, i, "START")
    i += 1

    goal = get_header(lines, i, "GOAL")
    i += 1

    # Reading heuristic values
    total_heuristics = to_int(
        get_header(lines, i, "HEURISTICS"), "HEURISTICS count"
    )

    if total_heuristics < 0:
        raise InputError("HEURISTICS count cannot be negative")

    i += 1

    heuristics = {}

    for j in range(total_heuristics):
        if i >= len(lines):
            raise InputError(
                f"Expected {total_heuristics} heuristic values "
                f"but only {j} found"
            )

        data = lines[i].split()

        if len(data) != 2:
            raise InputError(
                f"Wrong heuristic line '{lines[i]}' "
                "(should be: node value)"
            )

        node = data[0]

        if node in heuristics:
            raise InputError(f"Heuristic for {node} is given twice")

        heuristics[node] = to_int(data[1], "Heuristic value")
        i += 1

    # Nothing should be left after the heuristics
    if i != len(lines):
        raise InputError(f"Extra line found at the end: '{lines[i]}'")

    return nodes, edges, start, goal, heuristics


# ---------------- Checking the data ----------------

def check_data(nodes, edges, start, goal, heuristics):

    # Node names should not repeat
    if len(set(nodes)) != len(nodes):
        raise InputError("Node names should be unique")

    # Checking every edge
    seen = set()

    for source, destination, cost in edges:

        if source not in nodes or destination not in nodes:
            raise InputError(
                f"Edge {source} -> {destination} uses a node that is not listed"
            )

        if source == destination:
            raise InputError(
                f"Edge {source} -> {destination} connects a node to itself"
            )

        if cost <= 0:
            raise InputError(
                f"Cost of edge {source} -> {destination} should be positive"
            )

        if (source, destination) in seen:
            raise InputError(f"Edge {source} -> {destination} is repeated")

        seen.add((source, destination))

    # Start and goal must be real locations
    if start not in nodes:
        raise InputError(f"START {start} is not in the node list")

    if goal not in nodes:
        raise InputError(f"GOAL {goal} is not in the node list")

    # Every node needs exactly one heuristic value
    if len(heuristics) != len(nodes):
        raise InputError(
            "Number of heuristic values should be equal to number of nodes"
        )

    for node in nodes:

        if node not in heuristics:
            raise InputError(f"Heuristic value missing for {node}")

        if heuristics[node] < 0:
            raise InputError(f"Heuristic value of {node} cannot be negative")

    if heuristics[goal] != 0:
        raise InputError("Heuristic value of GOAL should be 0")

    # Heuristic should be consistent: h(u) <= cost(u, v) + h(v)
    for source, destination, cost in edges:

        if heuristics[source] > cost + heuristics[destination]:
            raise InputError(
                f"Heuristic is not consistent on edge {source} -> {destination}"
            )


# ---------------- Creating the graph ----------------

def make_graph(nodes, edges):

    # Adjacency list: each node keeps a list of (neighbour, cost)
    # Only one direction is added because the aisles are one-way

    graph = {}

    for node in nodes:
        graph[node] = []

    for source, destination, cost in edges:
        graph[source].append((destination, cost))

    return graph


# ---------------- A* search ----------------

def astar(graph, start, goal, heuristics):

    cost = {start: 0}          # best g(n) found so far
    parent = {start: None}     # to rebuild the path at the end
    visited = set()            # nodes that are already expanded
    count = 0                  # used to break ties (first added comes first)

    # Priority queue stores (f, count, node)
    open_list = [(heuristics[start], count, start)]

    while open_list:

        # Selecting the node with the lowest f value
        f, _, current = heapq.heappop(open_list)

        # An old entry of a node we already expanded, so ignore it
        if current in visited:
            continue

        # Goal test is done when the node is taken out of the queue
        if current == goal:
            return get_path(parent, goal), cost[goal]

        visited.add(current)

        # Visiting the neighbouring nodes
        for neighbour, weight in graph[current]:

            if neighbour in visited:
                continue

            new_cost = cost[current] + weight

            # Checking whether a cheaper path is found
            if neighbour not in cost or new_cost < cost[neighbour]:

                cost[neighbour] = new_cost
                parent[neighbour] = current

                count += 1

                heapq.heappush(
                    open_list,
                    (new_cost + heuristics[neighbour], count, neighbour)
                )

    # Queue became empty, so the goal cannot be reached
    return None, -1


def get_path(parent, goal):

    # Going back from goal to start using parents, then reversing
    path = []
    current = goal

    while current is not None:
        path.append(current)
        current = parent[current]

    path.reverse()

    return path


# ---------------- Writing the output ----------------

def write_output(filename, path, total_cost):

    with open(filename, "w", encoding="utf-8") as file:

        if path is None:
            file.write("STATUS: FAILURE\n")
            file.write("PATH: NONE\n")
            file.write("TOTAL_COST: -1\n")

        else:
            file.write("STATUS: SUCCESS\n")
            file.write("PATH: " + " -> ".join(path) + "\n")
            file.write("TOTAL_COST: " + str(total_cost) + "\n")


# Used only while testing, kept commented for submission
# def print_graph(graph):
#     for node in graph:
#         print(node, ":", graph[node])


def main():

    try:
        lines = read_file(INPUT_FILE)

        nodes, edges, start, goal, heuristics = parse_input(lines)

        check_data(nodes, edges, start, goal, heuristics)

        graph = make_graph(nodes, edges)

        best_path, total_cost = astar(graph, start, goal, heuristics)

        write_output(OUTPUT_FILE, best_path, total_cost)

    except InputError as e:
        print("Error:", e)
        sys.exit(1)

    except OSError:
        print("Error: could not write", OUTPUT_FILE)
        sys.exit(1)


if __name__ == "__main__":
    main()