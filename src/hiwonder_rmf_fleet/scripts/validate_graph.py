#!/usr/bin/env python3
"""Nav-graph validator — catches the exact defects that cost us days in sim.
Checks: dead-end vertices (no outgoing lane), unreachable named waypoints
(BFS from every charger), and lists all names for dispatch verification.
Usage: python3 validate_graph.py nav_graph/0.yaml
"""
import sys, yaml, math

def main(path):
    g = yaml.safe_load(open(path))
    lvl = list(g['levels'].values())[0]
    verts, lanes = lvl['vertices'], lvl['lanes']
    out = {i: [] for i in range(len(verts))}
    for l in lanes:
        out[l[0]].append(l[1])
        if l[2].get('is_bidirectional'):
            out[l[1]].append(l[0])
    names = {i: v[2].get('name') for i, v in enumerate(verts) if v[2].get('name')}
    print(f"{len(verts)} vertices, {len(lanes)} lanes, {len(names)} named")
    print("NAMED:", ", ".join(sorted(names.values())))

    dead = [i for i in range(len(verts)) if not out[i]]
    if dead:
        print(f"!! DEAD-END vertices (robot gets TRAPPED): {dead}")
    chargers = [i for i, n in names.items() if 'charger' in n or 'dock' in n]
    for c in chargers:
        seen, q = {c}, [c]
        while q:
            n = q.pop(0)
            for nb in out[n]:
                if nb not in seen:
                    seen.add(nb); q.append(nb)
        missing = [nm for i, nm in names.items() if i not in seen]
        print(f"from {names[c]}: unreachable = {missing or 'none'}")
    if not dead:
        print("OK: no dead-ends")


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'nav_graph/0.yaml')
