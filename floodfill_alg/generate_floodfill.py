#!/usr/bin/env python3
"""
generate_micromouse_outputs.py

Place this script in the same folder as:
 - TEST_BACKTRACKING_ALG.ino
 - Movement.h
 - EncoderMicroMouse.h

Then run:
 python3 -m pip install pandas openpyxl matplotlib imageio pillow numpy
 python3 generate_micromouse_outputs.py

Outputs:
 - micromouse_backtracking_animation.gif
 - micromouse_backtracking_steps.xlsx
"""

import re
import os
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
import imageio
from collections import deque
from PIL import Image, ImageDraw, ImageFont
import pandas as pd

# ---------- Configuration / filenames ----------
INO_FILE = "TEST_PROGRAM_MICROMOUSE.ino"
H1_FILE = "Movement.h"
H2_FILE = "EncoderMicroMouse.h"
H3_FILE = "FloodFill.h"


OUT_GIF = "micromouse_floodfill_animation.gif"
OUT_XLSX = "micromouse_floodfill_steps.xlsx"


# ---------- Helpers to parse the Arduino files ----------
def read_source_files():
    files = [INO_FILE, H1_FILE, H2_FILE, H3_FILE]
    content = {}
    for f in files:
        p = Path(f)
        if not p.exists():
            raise FileNotFoundError(f"Required file not found: {f}. Place it in the same folder.")
        content[f] = p.read_text()
    return content


def find_maze_size(all_text):
    m = re.search(r"\bMAZE_N\s*=\s*(\d+)", all_text)
    if not m:
        m = re.search(r"#define\s+MAZE_N\s+(\d+)", all_text)
    if m:
        return int(m.group(1))
    return 4  # fallback


def parse_initMaze_wall_calls(ino_text):
    m = re.search(r"\binitMaze\s*\(\s*\)\s*\{", ino_text)
    if not m:
        body = ino_text
    else:
        start = m.start()
        i = ino_text.find("{", start)
        depth = 1
        j = i + 1
        while j < len(ino_text) and depth > 0:
            if ino_text[j] == "{":
                depth += 1
            elif ino_text[j] == "}":
                depth -= 1
            j += 1
        body = ino_text[start:j]

    calls = re.findall(
        r"setWallKnown\s*\(\s*(\d+)\s*,\s*(\d+)\s*,\s*(?:[A-Za-z_0-9:]+::)?([A-Za-z_0-9]+)\s*,\s*true\s*\)",
        body)
    return [(int(x), int(y), dirc) for x, y, dirc in calls]


def parse_targets(ino_text):
    targets = []
    for m in re.finditer(r"targetCells\s*\[\s*\d+\s*\]\s*=\s*linearize\s*\(\s*(\d+)\s*,\s*(\d+)\s*\)", ino_text):
        targets.append((int(m.group(1)), int(m.group(2))))
    # for m in re.finditer(r"target\s*=\s*linearize\s*\(\s*(\d+)\s*,\s*(\d+)\s*\)", ino_text):
    #     targets.append((int(m.group(1)), int(m.group(2))))
    return targets


# ---------- Build maze representation ----------
def build_wall_grid(maze_n, wall_calls):
    walls = {(x, y): {'N': False, 'S': False, 'E': False, 'W': False}
             for x in range(maze_n) for y in range(maze_n)}

    dir_map = {
        "N": "N", "NORTH": "N",
        "S": "S", "SOUTH": "S",
        "E": "E", "EAST": "E",
        "W": "W", "WEST": "W"
    }

    for x, y, dirc in wall_calls:
        d = dir_map.get(dirc.upper(), None)
        if d is None:
            for k in dir_map:
                if k in dirc:
                    d = dir_map[k]
                    break
        if d is None:
            continue
        walls[(x, y)][d] = True

        nx, ny = x, y
        opp = None
        if d == 'N':
            nx, ny = x, y + 1
            opp = 'S'
        elif d == 'S':
            nx, ny = x, y - 1
            opp = 'N'
        elif d == 'E':
            nx, ny = x + 1, y
            opp = 'W'
        elif d == 'W':
            nx, ny = x - 1, y
            opp = 'E'

        if (nx, ny) in walls and opp:
            walls[(nx, ny)][opp] = True

    for x in range(maze_n):
        walls[(x, 0)]['S'] = True
        walls[(x, maze_n - 1)]['N'] = True
    for y in range(maze_n):
        walls[(0, y)]['W'] = True
        walls[(maze_n - 1, y)]['E'] = True
    return walls


# ---------- Backtracking DFS ----------
def cell_neighbors(x, y, maze_n, walls):
    nbrs = []
    if not walls[(x, y)]['N'] and y + 1 < maze_n: nbrs.append((x, y + 1))
    if not walls[(x, y)]['E'] and x + 1 < maze_n: nbrs.append((x + 1, y))
    if not walls[(x, y)]['S'] and y - 1 >= 0: nbrs.append((x, y - 1))
    if not walls[(x, y)]['W'] and x - 1 >= 0: nbrs.append((x - 1, y))
    return nbrs

def snapshot_cost_grid(dist, N, INF=10**9):
    grid = []
    for y in range(N):
        row = []
        for x in range(N):
            v = dist.get((x, y), INF)
            row.append(v)
        grid.append(row)
    return grid


def floodfill(maze_n, walls, start, targets, max_steps=2000):
    """
    Static flood-fill:
    - compute dist[(x,y)] from all targets (BFS)
    - simulate robot from start: at each step choose neighbor with strictly smaller dist
    - log each step into steps[]
    """
    # normalize targets: ensure list of (x,y)
    if not targets:
        targets = [(maze_n-1, maze_n-1)]
    target_set = set(targets)
    print(f"Targets: {target_set}")

    # --- 1) compute distances from targets (BFS) ---
    INF = 999
    cost_cell = list()
    dist = { (x,y): INF for x in range(maze_n) for y in range(maze_n) }
    q = deque()
    for t in target_set:
        if 0 <= t[0] < maze_n and 0 <= t[1] < maze_n:
            dist[t] = 0
            q.append(t)

    while q:
        cx, cy = q.popleft()
        for nx, ny in cell_neighbors(cx, cy, maze_n, walls):
            if dist[(nx,ny)] > dist[(cx,cy)] + 1:
                dist[(nx,ny)] = dist[(cx,cy)] + 1
                q.append((nx,ny))
    # --- 2) helper: priority for tie-breaking (N,E,S,W) ---
    def dir_priority(from_cell, to_cell):
        fx, fy = from_cell
        tx, ty = to_cell
        dx = tx - fx
        dy = ty - fy
        if dy == 1 and dx == 0:   # North
            return 0
        if dx == 1 and dy == 0:   # East
            return 1
        if dy == -1 and dx == 0:  # South
            return 2
        if dx == -1 and dy == 0:  # West
            return 3
        return 4

    # --- 3) simulate robot movement following dist map ---
    steps = []
    cur = start
    path_stack = [cur]  # track visited path for the stack field
    step_idx = 0

    # If start unreachable, return single entry
    if dist.get(cur, INF) >= INF:
        steps.append({
            "step": step_idx,
            "current": cur,
            "action": "Start unreachable",
            "stack": snapshot_cost_grid(dist, maze_n)
        })
        return steps

    while step_idx < max_steps:
        step_idx += 1
        # log before moving
        steps.append({
            "step": step_idx,
            "current": cur,
            "action": "Choose next",
            "stack": path_stack.copy(),
                "cost": snapshot_cost_grid(dist, maze_n)
        })

        # reached?
        if cur in target_set:
            steps.append({
                "step": step_idx + 1,
                "current": cur,
                "action": "Target Reached",
                "stack": path_stack.copy(),
                "cost": snapshot_cost_grid(dist, maze_n)
            })
            break

        # gather reachable neighbors
        nbrs = cell_neighbors(cur[0], cur[1], maze_n, walls)

        # choose neighbors that strictly reduce distance
        cur_dist = dist[cur]
        candidates = [n for n in nbrs if dist.get(n, INF) < cur_dist]

        if not candidates:
            # no better neighbor -> stuck
            steps.append({
                "step": step_idx + 1,
                "current": cur,
                "action": "Stuck (no lower neighbor)",
                "stack": path_stack.copy(),
                "cost": cur_dist
            })
            break

        # pick best: sort by dist then by direction priority (N,E,S,W)
        candidates.sort(key=lambda n: (dist[n], dir_priority(cur, n)))
        chosen = candidates[0]

        # move
        cur = chosen
        path_stack.append(cur)

    return steps


# ---------- Visualization ----------
def draw_frame(maze_n, walls, step, targets, cell_size=80, margin=20):
    W = maze_n * cell_size + margin * 2
    H = maze_n * cell_size + margin * 2 + 100  # extra fix
    img = Image.new("RGB", (W, H), "white")
    draw = ImageDraw.Draw(img)

    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 14)
    except:
        font = ImageFont.load_default()

    def cell_px(x, y):
        return margin + x * cell_size, margin + (maze_n - 1 - y) * cell_size

    for x in range(maze_n):
        for y in range(maze_n):
            px, py = cell_px(x, y)
            w = walls[(x, y)]
            T = 4
            if w['N']: draw.rectangle([px, py-T, px+cell_size, py], fill="black")
            if w['S']: draw.rectangle([px, py+cell_size, px+cell_size, py+cell_size+T], fill="black")
            if w['W']: draw.rectangle([px-T, py, px, py+cell_size], fill="black")
            if w['E']: draw.rectangle([px+cell_size, py, px+cell_size+T, py+cell_size], fill="black")

            draw.text((px + 25, py + 25), f"({x},{y})", font=font, fill="black")
            draw.text((px + 20, py + 40), f"cost:{step['cost'][y][x]}", font=font, fill="black")
            
    start_cells = [(0,0)]
    for tx, ty in start_cells:
        px, py = cell_px(tx, ty)
        draw.rectangle([px+6, py+6, px+cell_size-6, py+cell_size-6], outline="blue", width=4)
    
    for tx, ty in targets:
        px, py = cell_px(tx, ty)
        draw.rectangle([px+6, py+6, px+cell_size-6, py+cell_size-6], outline="red", width=4)
        # draw.ellipse([px+6, py+6, px+cell_size-6, py+cell_size-6], fill="black")

    cur = step["current"]
    px, py = cell_px(cur[0], cur[1])
    cx, cy = px + cell_size/2, py + cell_size/2
    draw.ellipse([cx-12, cy-12, cx+12, cy+12], fill="black")

    fy = margin + maze_n*cell_size + 10
    draw.text((margin, fy), f"Step: {step['step']}", font=font, fill="black")
    # draw.text((margin, fy + 20), f"Stack size: {len(step['stack'])}", font=font, fill="black")

    return img


# ---------- Excel export ----------
def export_steps_to_excel(steps, out_filename):
    rows = []
    for s in steps:
        rows.append({
            "step": s["step"],
            "current": str(s["current"]),
            "action": s["action"],
            "stack_size": len(s["stack"])
        })
    df = pd.DataFrame(rows)
    df.to_excel(out_filename, index=False)


# ---------- Main ----------
def main():
    print("Reading source files...")
    files = read_source_files()
    ino_text = files[INO_FILE]
    combined = ino_text + files[H1_FILE] + files[H2_FILE]

    maze_n = find_maze_size(combined)
    targets = parse_targets(ino_text)
  
    if not targets:
        targets = [(maze_n-1, maze_n-1)]

    walls = build_wall_grid(maze_n, parse_initMaze_wall_calls(ino_text))

 
    steps = floodfill(maze_n, walls, start=(0,0), targets=targets)
    print(f"Generated {len(steps)} steps.")
    print("Steps preview:")
    for s in steps:
        print(s)
    print("Generating frames...")
    frames = [draw_frame(maze_n, walls, s, targets) for s in steps]

    print("Saving GIF...")
    frames[0].save(OUT_GIF, save_all=True, append_images=frames[1:], duration=400, loop=0)

    print("Saving Excel...")
    export_steps_to_excel(steps, OUT_XLSX)

    print("Done!")


if __name__ == "__main__":
    main()

