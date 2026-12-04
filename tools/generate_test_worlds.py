"""Generate four deterministic practice worlds using the supplied eLLo model.

Run from any directory: python tools/generate_test_worlds.py
Validation concerns geometry/connectivity, not simulated controller success.
"""
from collections import deque
import math
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
COLORS = {"GREEN": "0.42 0.86 0.42", "RED": "0.95 0.12 0.10",
          "BLUE": "0.42 0.52 0.98", "YELLOW": "1 0.82 0.10"}
START = (-5.0, -3.0)


def segments(*paths):
    return [(tuple(a), tuple(b)) for path in paths for a, b in zip(path, path[1:])]


def grid(xs, ys):
    return segments(*[[(x, y) for x in xs] for y in ys],
                    *[[(x, y) for y in ys] for x in xs])


SCENARIOS = [
    dict(name="test_01_loops_dead_ends", title="Loops and dead-end recovery",
         purpose="Repeated junctions, symmetric loops, and bare line endings requiring a U-turn.",
         edges=segments(
             [START, (-3.6, -3)],
             [(-3.6, -3), (3.6, -3), (3.6, 3), (-3.6, 3), (-3.6, -3)],
             [(-3.6, 0), (3.6, 0)], [(0, -3), (0, 3)],
             [(-3.6, 1.5), (-5, 1.5)], [(3.6, -1.5), (5, -1.5)],
             [(0, 3), (0, 4.1)], [(0, -3), (0, -4.1)]),
         pads={"GREEN": (-1.8, -3), "RED": (-3.6, 2.25),
               "BLUE": (1.8, 0), "YELLOW": (3.6, 2.25)}, rocks=[]),
    dict(name="test_02_rock_detours", title="Blocked shortcuts and safe detours",
         purpose="Three blocked edges, alternate routes, and a harmless nearby rock.",
         edges=segments([START, (-3.6, -3)]) + grid([-3.6, 0, 3.6], [-3, 0, 3]),
         pads={"GREEN": (-1.8, -3), "RED": (3.6, 1.5),
               "BLUE": (1.8, 3), "YELLOW": (-3.6, 1.5)},
         rocks=[((0, -1.5), .26, True), ((1.8, 0), .26, True),
                ((-1.8, 3), .26, True), ((.8, -1.5), .18, False)]),
    dict(name="test_03_checkpoint_order", title="Reverse checkpoint order and direction bias",
         purpose="The initial eastbound route encounters YELLOW, BLUE, RED before GREEN; later targets require west/south travel.",
         edges=segments(
             [START, (-3.6, -3), (3.6, -3), (3.6, 3), (-3.6, 3), (-3.6, -3)],
             [(0, 3), (0, 0), (3.6, 0)], [(-3.6, 1), (-1.8, 1)]),
         pads={"GREEN": (3.6, 1.5), "RED": (2.4, -3),
               "BLUE": (0, -3), "YELLOW": (-2.4, -3)}, rocks=[]),
    dict(name="test_04_irregular_junctions", title="Irregular spacing and repeated turns",
         purpose="Non-0.60-m spacing, many T/cross junctions, repeated turns and a blocked interior link stress odometry and mapping.",
         edges=segments([START, (-3.65, -3)], [(3.55, 1.05), (4.95, 1.05)])
               + grid([-3.65, -1.1, .95, 3.55], [-3, -1.15, 1.05, 3.15]),
         pads={"GREEN": (-2.375, -3), "RED": (3.55, -.05),
               "BLUE": (-.075, 3.15), "YELLOW": (-3.65, 2.1)},
         rocks=[((.95, -.05), .24, True)]),
]


def on_segment(p, a, b):
    return (abs((p[0]-a[0])*(b[1]-a[1]) - (p[1]-a[1])*(b[0]-a[0])) < 1e-8
            and min(a[0], b[0])-1e-8 <= p[0] <= max(a[0], b[0])+1e-8
            and min(a[1], b[1])-1e-8 <= p[1] <= max(a[1], b[1])+1e-8)


def distance_to_segment(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = max(0, min(1, ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)


def validate(s):
    edges = s["edges"]
    points = {START, *s["pads"].values(), *(p for edge in edges for p in edge)}
    for a, b in edges:
        assert a != b and (a[0] == b[0] or a[1] == b[1])
        for c, d in edges:
            if a[1] == b[1] and c[0] == d[0]:
                p = (c[0], a[1])
                if on_segment(p, a, b) and on_segment(p, c, d):
                    points.add(p)
    graph = {p: set() for p in points}
    for a, b in edges:
        ordered = sorted((p for p in points if on_segment(p, a, b)),
                         key=lambda p: math.dist(a, p))
        for u, v in zip(ordered, ordered[1:]):
            if any(distance_to_segment(r, u, v) < radius + .24 for r, radius, _ in s["rocks"]):
                continue
            graph[u].add(v)
            graph[v].add(u)
    reached, pending = {START}, deque([START])
    while pending:
        for p in graph[pending.popleft()]:
            if p not in reached:
                reached.add(p)
                pending.append(p)
    assert all(p in reached for p in s["pads"].values()), "Unreachable checkpoint"
    for p in points:
        assert abs(p[0]) + .4 < 6 and abs(p[1]) + .4 < 4.8, "Arena clearance"
    for color, p in s["pads"].items():
        assert any(on_segment(p, a, b) for a, b in edges), color
        # Pads stay away from turns/junctions; line continues through each pad.
        for q in points - set(s["pads"].values()):
            assert math.dist(p, q) > .6, (color, "pad too close to junction", q)
    for r, radius, blocking in s["rocks"]:
        assert any(on_segment(r, a, b) for a, b in edges) == blocking
        assert all(math.dist(r, p) > radius + .65 for p in s["pads"].values())
        assert all(math.dist(r, p) > radius + .65 for p in points)
    return len(points), len(reached)


def box(name, xy, z, size, color):
    return f'''DEF {name} Transform {{
  translation {xy[0]:g} {xy[1]:g} {z:g}
  children [ Shape {{
    appearance PBRAppearance {{ baseColor {color} roughness 0.85 metalness 0 }}
    geometry Box {{ size {' '.join(f'{v:g}' for v in size)} }}
  }} ]
}}
'''


def rock(i, xy, radius):
    return f'''DEF TEST_ROCK_{i} Solid {{
  translation {xy[0]:g} {xy[1]:g} {radius:g}
  children [ Shape {{
    appearance PBRAppearance {{ baseColor 0.30 0.13 0.075 roughness 0.85 metalness 0 }}
    geometry Sphere {{ radius {radius:g} subdivision 2 }}
  }} ]
  name "test_rock_{i}"
  boundingObject Sphere {{ radius {radius:g} subdivision 2 }}
}}
'''


def preview(s):
    # Repository-native SVG overview, not a simulated screenshot.
    def xy(p):
        return (60 + (p[0]+6)*70, 50 + (4.8-p[1])*70)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="960" height="800" viewBox="0 0 960 800">',
           '<rect width="960" height="800" fill="#faf7f2"/>',
           f'<text x="60" y="28" font-family="sans-serif" font-size="20">{s["title"]}</text>',
           '<rect x="60" y="50" width="840" height="672" fill="#aa7556"/>']
    for color, p in s["pads"].items():
        x, y = xy(p)
        out.append(f'<rect x="{x-25.2}" y="{y-25.2}" width="50.4" height="50.4" fill="{color.lower()}"/>')
    for a, b in s["edges"]:
        x, y = xy(a); xx, yy = xy(b)
        out.append(f'<path d="M{x},{y} L{xx},{yy}" stroke="#111" stroke-width="2.8" fill="none"/>')
    for p, radius, _ in s["rocks"]:
        x, y = xy(p)
        out.append(f'<circle cx="{x}" cy="{y}" r="{radius*70}" fill="#593b31" stroke="white"/>')
    for label, p in {"START →": START, **s["pads"]}.items():
        x, y = xy(p)
        out.append(f'<text x="{x}" y="{y-31}" text-anchor="middle" font-family="sans-serif" font-size="13" fill="white">{label}</text>')
    out.append('<text x="60" y="760" font-family="sans-serif" font-size="15">Required: GREEN → RED → BLUE → YELLOW. Brown circles: solid rocks.</text></svg>')
    return '\n'.join(out)


def main():
    source = (ROOT / "worlds/mission_k391_round01.wbt").read_text(encoding="utf-8")
    header = source[:source.index("DEF START_BORDER")]
    robot = source[source.index('\nRobot {') + 1:]
    robot = robot.replace("translation -5.05 -3.65 0.15", "translation -5 -3 0.15", 1)
    previews = ROOT / "docs/test_worlds"
    previews.mkdir(parents=True, exist_ok=True)
    for s in SCENARIOS:
        counts = validate(s)
        content = re.sub(r'title "[^"]*"', f'title "K-391 Test: {s["title"]}"', header)
        content += f'# {s["purpose"]}\n# Generated by tools/generate_test_worlds.py\n'
        content += box("START_BORDER", START, .0008, (1.02, .76, .002), "0.94 0.94 0.94")
        content += box("START_ZONE", START, .002, (.91, .65, .002), "0.42 0.16 0.075")
        for color, p in s["pads"].items():
            content += box(f"STATION_{color}", p, .0012, (.72, .72, .002), COLORS[color])
        for i, (a, b) in enumerate(s["edges"]):
            content += box(f"TRACK_{i:03}", ((a[0]+b[0])/2, (a[1]+b[1])/2), .0032,
                           (abs(b[0]-a[0]) or .04, abs(b[1]-a[1]) or .04, .004), "0.012 0.012 0.014")
        for i, (p, radius, _) in enumerate(s["rocks"]):
            content += rock(i, p, radius)
        content += robot
        # Basic output checks; these are not a substitute for Webots loading.
        assert content.count('{') == content.count('}')
        assert content.count('[') == content.count(']')
        defs = re.findall(r'\bDEF\s+(\w+)', content)
        assert len(defs) == len(set(defs))
        assert content.count('\nRobot {') == 1
        assert 'controller "ello_starter"' in content
        (ROOT / "worlds" / (s["name"] + ".wbt")).write_text(content, encoding="utf-8")
        (previews / (s["name"] + ".svg")).write_text(preview(s), encoding="utf-8")
        print(f'{s["name"]}: validated; {counts[1]}/{counts[0]} graph points reachable, all four checkpoints reachable')


if __name__ == "__main__":
    main()
