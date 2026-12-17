# Writes the match autons as ATTICUS Terminal routine files (the JSON its Save/Load uses).
# Waypoints are the ones in src/match_autons.cpp, turned into ATTICUS pixels: 600 px = 144 in,
# x_px = (72 - y/k) * PPI, y_px = (72 + x/k) * PPI with k = 140.41/144 (the inverse of field::fromAtticus).
import json, math, os, sys
K = 140.41 / 144.0; PPI = 100.0 / 24.0
out = sys.argv[1]
kStartX, kStartY, kPullY = -37.40, 59.94, 56.95
kGoalX, kGoalY, kLaneY, kLaneInX = -23.40, 46.80, 58.50, -38.50
kToggleX, kPreGapY, kOffWallY, kCupX, kCupY = -3.00, 60.20, 55.00, -46.80, 46.80
GAP = 2.7; FRONT = 6.50; HALF = 140.41 / 2
kToggleY = HALF - GAP - FRONT          # robot origin while the paddle spins (toggle::kGapIn)
STOP = 6.5                             # origin to Goal centre at the release, about (the code works it out per level)
def tf(x, y, mirrored, blue, flipped):
    if mirrored: x, y = -y, -x
    if blue: x, y = -x, -y
    if flipped: y = -y
    return x, y
def hd(h, mirrored, blue, flipped):
    if mirrored: h = 270.0 - h
    if blue: h += 180.0
    if flipped: h = 180.0 - h
    return h % 360.0
def px(p): return [round((72.0 - p[1] / K) * PPI, 2), round((72.0 + p[0] / K) * PPI, 2)]
def toward(a, b, stop):
    d = math.hypot(b[0] - a[0], b[1] - a[1]); t = (d - stop) / d
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
def node(p, reverse=False, wait=0.0):
    acts = [{"type": "wait", "s": wait}] if wait > 0 else []
    return {"pos": px(p), "path_to_next": {}, "reverse": reverse, "actions": acts, "actions_out": list(acts), "turn_mode": "turn", "swing_dir": "auto", "move_to_pose": False}
def routine(name, mirrored, blue, flipped, preload, cup):
    T = lambda x, y: tf(x, y, mirrored, blue, flipped)
    start, pull, goal = T(kStartX, kStartY), T(kStartX, kPullY), T(kGoalX, kGoalY)
    nodes = [node(start), node(pull)]
    if preload:
        nodes += [node(toward(pull, goal, STOP), wait=0.4), node(pull, reverse=True)]
    if cup:
        c = T(kCupX, kCupY); grab = toward(pull, c, 5.65)
        nodes += [node(grab, wait=0.4), node(toward(grab, goal, STOP), wait=0.4), node(toward(goal, grab, STOP + 8.0), reverse=True)]
    nodes += [node(T(kLaneInX, kLaneY)), node(T(kToggleX, kLaneY)), node(T(kToggleX, kPreGapY)), node(T(kToggleX, kToggleY), wait=2.0), node(T(kToggleX, kOffWallY), reverse=True)]
    display = hd(180.0, mirrored, blue, flipped)            # ATTICUS display heading = the heading in the robot code
    data = {"initial": {"position": px(start), "heading": (180.0 - display) % 360.0}, "nodes": nodes}
    json.dump(data, open(os.path.join(out, name + ".json"), "w"), indent=4)
    print(f"{name:22s} start px {px(start)}  display heading {display:5.1f}  {len(nodes)} nodes")
for nm, m, b in (("red1", 0, 0), ("red2", 1, 0), ("blue1", 0, 1), ("blue2", 1, 1)):
    routine(f"match_{nm}_safe", m, b, 0, True, False)
    routine(f"match_{nm}_full", m, b, 0, True, True)
for nm, m, b in (("blueW_by_audience", 0, 0), ("audW_by_blue", 1, 0), ("redW_by_far", 0, 1), ("farW_by_red", 1, 1)):
    routine(f"match_corner_{nm}", m, b, 1, False, False)
