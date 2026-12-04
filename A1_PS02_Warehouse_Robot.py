import os
import sys

def parse_input(filename="inputPS02.txt"):
    """Reads and validates the graph, start/goal nodes, and heuristics from inputPS02.txt."""
    if not os.path.exists(filename):
        raise FileNotFoundError(f"Input file '{filename}' not found in the current directory.")

    with open(filename, "r", encoding="utf-8") as f:
        # Strip whitespace and ignore empty lines
        lines = [line.strip() for line in f if line.strip()]

    if len(lines) < 6:
        raise ValueError("Malformed input file: missing required sections.")

    idx = 0

    # 1. Parse NODES N
    parts = lines[idx].split()
    if len(parts) != 2 or parts[0] != "NODES" or not parts[1].isdigit():
        raise ValueError(f"Expected 'NODES <N>', got: '{lines[idx]}'")
    num_nodes = int(parts[1])
    if num_nodes < 1:
        raise ValueError("Number of nodes N must be >= 1.")
    idx += 1

    # 2. Parse N distinct node identifiers
    node_list = lines[idx].split()
    if len(node_list) != num_nodes or len(set(node_list)) != num_nodes:
        raise ValueError(f"Expected {num_nodes} unique node identifiers, got: '{lines[idx]}'")
    nodes = set(node_list)
    graph = {node: [] for node in nodes}
    idx += 1

    # 3. Parse EDGES M
    parts = lines[idx].split()
    if len(parts) != 2 or parts[0] != "EDGES" or not parts[1].isdigit():
        raise ValueError(f"Expected 'EDGES <M>', got: '{lines[idx]}'")
    num_edges = int(parts[1])
    if num_edges < 0:
        raise ValueError("Number of edges M must be >= 0.")
    idx += 1

    # 4. Parse M directed edges
    if idx + num_edges > len(lines):
        raise ValueError("Malformed input: fewer edge lines than specified by M.")
    seen_edges = set()
    for _ in range(num_edges):
        edge_parts = lines[idx].split()
        if len(edge_parts) != 3:
            raise ValueError(f"Malformed edge record: '{lines[idx]}'")
        u, v, cost_str = edge_parts
        if u not in nodes or v not in nodes:
            raise ValueError(f"Edge references undefined node: '{lines[idx]}'")
        if u == v:
            raise ValueError(f"Self-loop not allowed: '{lines[idx]}'")
        if (u, v) in seen_edges:
            raise ValueError(f"Duplicate directed edge: '{lines[idx]}'")
        if not cost_str.isdigit() or int(cost_str) <= 0:
            raise ValueError(f"Edge energy cost must be a positive integer: '{lines[idx]}'")
        
        seen_edges.add((u, v))
        graph[u].append((v, int(cost_str)))
        idx += 1

    # 5. Parse START S
    if idx >= len(lines):
        raise ValueError("Missing START section.")
    parts = lines[idx].split()
    if len(parts) != 2 or parts[0] != "START" or parts[1] not in nodes:
        raise ValueError(f"Invalid START declaration: '{lines[idx]}'")
    start_node = parts[1]
    idx += 1

    # 6. Parse GOAL G
    if idx >= len(lines):
        raise ValueError("Missing GOAL section.")
    parts = lines[idx].split()
    if len(parts) != 2 or parts[0] != "GOAL" or parts[1] not in nodes:
        raise ValueError(f"Invalid GOAL declaration: '{lines[idx]}'")
    goal_node = parts[1]
    idx += 1

    # 7. Parse HEURISTICS N
    if idx >= len(lines):
        raise ValueError("Missing HEURISTICS section.")
    parts = lines[idx].split()
    if len(parts) != 2 or parts[0] != "HEURISTICS" or not parts[1].isdigit() or int(parts[1]) != num_nodes:
        raise ValueError(f"Expected 'HEURISTICS {num_nodes}', got: '{lines[idx]}'")
    idx += 1

    # 8. Parse N heuristic entries
    if idx + num_nodes != len(lines):
        raise ValueError("Heuristic entry count does not match N or extra trailing lines exist.")
    heuristics = {}
    for _ in range(num_nodes):
        h_parts = lines[idx].split()
        if len(h_parts) != 2:
            raise ValueError(f"Malformed heuristic entry: '{lines[idx]}'")
        node, h_str = h_parts
        if node not in nodes or node in heuristics:
            raise ValueError(f"Invalid or duplicate heuristic node: '{lines[idx]}'")
        if not h_str.isdigit() or int(h_str) < 0:
            raise ValueError(f"Heuristic value must be a non-negative integer: '{lines[idx]}'")
        heuristics[node] = int(h_str)
        idx += 1

    if heuristics[goal_node] != 0:
        raise ValueError(f"Heuristic for GOAL node '{goal_node}' must be 0.")

    # Optional: Validate heuristic consistency h(u) <= w(u,v) + h(v)
    for u in graph:
        for v, w in graph[u]:
            if heuristics[u] > w + heuristics[v]:
                raise ValueError(f"Inconsistent heuristic on edge {u}->{v}: {heuristics[u]} > {w} + {heuristics[v]}")

    return graph, start_node, goal_node, heuristics
