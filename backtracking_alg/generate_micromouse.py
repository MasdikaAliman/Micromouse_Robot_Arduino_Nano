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

Note: The script parses setWallKnown(x, y, DIR, true) from initMaze() to reconstruct walls.
It also searches for targetCells[...] = linearize(x, y) to determine the target(s).
It implements a stack-based depth-first search (backtracking) that only moves where walls are absent.
The visual animation shows coordinates inside cells with (0,0) bottom-left.
"""

import re
import os
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
import imageio
from PIL import Image, ImageDraw, ImageFont
import pandas as pd
from openpyxl import Workbook

# ---------- Configuration / filenames ----------
INO_FILE = "TEST_BACKTRACKING_ALG.ino"
H1_FILE = "Movement.h"
H2_FILE = "EncoderMicroMouse.h"

OUT_GIF = "micromouse_backtracking_animation.gif"
OUT_XLSX = "micromouse_backtracking_steps.xlsx"
target_set = set()
# ---------- Helpers to parse the Arduino files ----------
def read_source_files():
    files = [INO_FILE, H1_FILE, H2_FILE]
    content = {}
    for f in files:
        p = Path(f)
        if not p.exists():
            raise FileNotFoundError(f"Required file not found: {f}. Place it in the same folder.")
        content[f] = p.read_text()
    return content

def find_maze_size(all_text):
    # Try to find MAZE_N or similar constant
    m = re.search(r"\bMAZE_N\s*=\s*(\d+)", all_text)
    if not m:
        m = re.search(r"#define\s+MAZE_N\s+(\d+)", all_text)
    if m:
        return int(m.group(1))
    # fallback to 4 (common in examples if not defined)
    return 4

def parse_initMaze_wall_calls(ino_text):
    # Extract initMaze body first
    m = re.search(r"\binitMaze\s*\(\s*\)\s*\{", ino_text)
    if not m:
        # fallback: search for setWallKnown calls anywhere
        body = ino_text
    else:
        start = m.start()
        # crude brace match to capture function body
        i = ino_text.find("{", start)
        depth = 1
        j = i+1
        while j < len(ino_text) and depth>0:
            if ino_text[j] == "{":
                depth += 1
            elif ino_text[j] == "}":
                depth -= 1
            j+=1
        body = ino_text[start:j]
    # find all setWallKnown(x, y, DIR, true) calls
    calls = re.findall(
    r"setWallKnown\s*\(\s*(\d+)\s*,\s*(\d+)\s*,\s*(?:[A-Za-z_0-9:]+::)?([A-Za-z_0-9]+)\s*,\s*true\s*\)",
    body)
    walls = []
    for x,y,dirc in calls:
        walls.append((int(x), int(y), dirc))
    return walls

def parse_targets(ino_text):
    # look for targetCells[...] = linearize(x, y)
    targets = []
    for m in re.finditer(r"targetCells\s*\[\s*\d+\s*\]\s*=\s*linearize\s*\(\s*(\d+)\s*,\s*(\d+)\s*\)", ino_text):
        targets.append((int(m.group(1)), int(m.group(2))))
    # also try target = linearize(...)
    for m in re.finditer(r"target\s*=\s*linearize\s*\(\s*(\d+)\s*,\s*(\d+)\s*\)", ino_text):
        targets.append((int(m.group(1)), int(m.group(2))))
    # if empty, fallback to top-right (MAZE_N-1)
    return targets

# ---------- Build maze representation ----------
def build_wall_grid(maze_n, wall_calls):
    # We'll represent walls per cell: walls[cell_index] = dict of booleans for 'N','S','E','W'
    # cell coords: (x,y) with x in [0,maze_n-1], y in [0,maze_n-1], origin bottom-left
    walls = {}
    for x in range(maze_n):
        for y in range(maze_n):
            walls[(x,y)] = {'N': False, 'S': False, 'E': False, 'W': False}
    # Map direction tokens found in source to N/S/E/W
    dir_map = {
    "N": "N", "NORTH": "N",
    "S": "S", "SOUTH": "S",
    "E": "E", "EAST": "E",
    "W": "W", "WEST": "W"
}
    for x,y,dirc in wall_calls:
        d = dir_map.get(dirc.upper(), None)
        if d is None:
            # try uppercase letters inside dirc e.g. NORTH
            for k in dir_map:
                if k in dirc:
                    d = dir_map[k]; break
        if d is None:
            continue
        if (x,y) in walls:
            walls[(x,y)][d] = True
            # also set neighbor's opposite wall when applicable
            nx, ny = x, y
            opp = None
            if d == 'N':
                nx, ny = x, y+1
                opp = 'S'
            elif d == 'S':
                nx, ny = x, y-1
                opp = 'N'
            elif d == 'E':
                nx, ny = x+1, y
                opp = 'W'
            elif d == 'W':
                nx, ny = x-1, y
                opp = 'E'
            if (nx,ny) in walls and opp:
                walls[(nx,ny)][opp] = True
    # Ensure outer borders if not explicitly set: set outer walls True
    for x in range(maze_n):
        walls[(x,0)]['S'] = True
        walls[(x,maze_n-1)]['N'] = True
    for y in range(maze_n):
        walls[(0,y)]['W'] = True
        walls[(maze_n-1,y)]['E'] = True
    return walls

# ---------- Backtracking DFS algorithm (stack-based) ----------
def cell_neighbors(x,y,maze_n,walls):
    # returns list of neighbor coords that are reachable (no wall between)
    nbrs = []
    # North
    if not walls[(x,y)]['N'] and y+1 < maze_n:
        nbrs.append((x,y+1))
    # East
    if not walls[(x,y)]['E'] and x+1 < maze_n:
        nbrs.append((x+1,y))
    # South
    if not walls[(x,y)]['S'] and y-1 >= 0:
        nbrs.append((x,y-1))
    # West
    if not walls[(x,y)]['W'] and x-1 >= 0:
        nbrs.append((x-1,y))
    return nbrs

def linearize(x,y,maze_n):
    return y*maze_n + x

def delinearize(idx, maze_n):
    x = idx % maze_n
    y = idx // maze_n
    return x,y

def run_backtracking(maze_n, walls, start=(0,0), targets=None, max_steps=2000):
    """
    Stack-based DFS backtracking algorithm that:
    1) Goes to target using DFS.
    2) After reaching target, continues popping and returning to start.
    3) Every action (push/pop) is stored for visualization.
    """
    if targets is None or len(targets)==0:
        targets = [(maze_n-1, maze_n-1)]
    target_set = set(targets)

    visited = set()
    stack = [start]
    visited.add(start)
    steps = []
    parent = {start: None}

    step_idx = 0
    found = False

    while stack and step_idx < max_steps:
        cur = stack[-1]
        step_info = {
            "step": step_idx,
            "stack": list(stack),
            "current": cur,
            "visited": set(visited),
            "action": None,
            "neighbors": []
        }

        # Store the state before any modification
        steps.append(step_info)

        # ====== PHASE 1: Searching for target ======
        if not found:
            if cur in target_set:
                found = True
                step_info["action"] = f"TARGET {cur}"
                step_idx += 1
                continue

            nbrs = cell_neighbors(cur[0], cur[1], maze_n, walls)
            unvisited = [n for n in nbrs if n not in visited]
            step_info["neighbors"] = unvisited

            if unvisited:
                nxt = unvisited[0]  # preserve your NE-SW priority
                parent[nxt] = cur
                stack.append(nxt)
                visited.add(nxt)
                step_info["action"] = f"push {nxt}"
            else:
                popped = stack.pop()
                step_info["action"] = f"pop {popped}"

        # ====== PHASE 2: RETURN TO START (continue popping) ======
        else:
            # After target found, only pop until stack empty
            if len(stack) > 0:
                popped = stack.pop()
                step_info["action"] = f"return pop {popped}"

        step_idx += 1

    # Build forward path from parent (not return path)
    path = []
    if found:
        node = targets[0]
        while node is not None:
            path.append(node)
            node = parent.get(node, None)
        path.reverse()

    return steps, path

# ---------- Visualization: GIF frames ----------
def draw_frame(maze_n, walls, step, path_so_far, cell_size=80, margin=20, targets=None):
    # Produce PIL image visualizing the maze, coordinates, stack, and robot
    W = maze_n * cell_size + margin*2
    H = maze_n * cell_size + margin*2 + 80  # extra footer area
    img = Image.new("RGB", (W,H), "white")
    draw = ImageDraw.Draw(img)
    # Use default font
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 14)
    except Exception:
        font = ImageFont.load_default()
    # grid origin bottom-left, but PIL draws from top-left; compute y flip
    def cell_to_pixel(x,y):
        px = margin + x*cell_size
        py = margin + (maze_n-1 - y)*cell_size
        return px, py

    start_cells = [(0,0)]
    for tx, ty in start_cells:
        px, py = cell_to_pixel(tx, ty)
        draw.rectangle([px+6, py+6, px+cell_size-6, py+cell_size-6], outline="blue", width=4)
    
    for tx, ty in targets:
        px, py = cell_to_pixel(tx, ty)
        draw.rectangle([px+6, py+6, px+cell_size-6, py+cell_size-6], outline="red", width=4)
        # draw.ellipse([px+6, py+6, px+cell_size-6, py+cell_size-6], fill="black")
    
    # Draw cell borders based on walls
    for x in range(maze_n):
        for y in range(maze_n):
            px, py = cell_to_pixel(x,y)
            # cell rect
            # draw walls if True
          # draw walls if True (thick and fully inside cell)
            w = walls[(x,y)]
            T = 5  # thickness

            # top (north)
            if w['N']:
                draw.rectangle([px, py-T, px+cell_size, py], fill="black")

            # bottom (south)
            if w['S']:
                draw.rectangle([px, py+cell_size, px+cell_size, py+cell_size+T], fill="black")

            # left (west)
            if w['W']:
                draw.rectangle([px-T, py, px, py+cell_size], fill="black")

            # right (east)
            if w['E']:
                draw.rectangle([px+cell_size, py, px+cell_size+T, py+cell_size], fill="black")

            # write coordinate inside cell (x,y) with Cartesian (0,0 bottom-left)
            coord_text = f"({x},{y})"
            # optionally write small cost placeholder
            # center text
            bbox = font.getbbox(coord_text)
            tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
            draw.text((px + (cell_size - tw)/2, py + (cell_size - th)/2), coord_text, fill="black", font=font)
            # highlight target(s)
            for tx,ty in target_set:
                px, py = cell_to_pixel(tx,ty)
                draw.rectangle([px+8, py+8, px+cell_size-8, py+cell_size-8], outline="red", width=4)


    # draw stack cells with light overlay and numbering
    stack = step["stack"]
    for i, (sx,sy) in enumerate(stack):
        px, py = cell_to_pixel(sx,sy)
        # semi-transparent box: approximate with light gray rectangle
        draw.rectangle([px+4, py+4, px+cell_size-4, py+cell_size-4], outline=None)
        # write stack index in corner
        stext = f"#{i}"
        draw.text((px+4, py+4), stext, fill="black", font=font)

    # draw visited path so far
    for (x,y) in path_so_far:
        px, py = cell_to_pixel(x,y)
        # small centered dot
        cx = px + cell_size/2
        cy = py + cell_size/2
        # draw.ellipse([cx-6, cy-6, cx+6, cy+6], outline="black")

    # draw robot current position as a filled circle on top of stack current
    cur = step["current"]
    px, py = cell_to_pixel(cur[0], cur[1])
    cx = px + cell_size/2
    cy = py + cell_size/2
    draw.ellipse([cx-12, cy-12, cx+12, cy+12], fill="black")

    # Footer info
    footer_y = margin + maze_n*cell_size + 10
    draw.text((margin, footer_y), f"Step: {step['step']}", font=font, fill="black")
    draw.text((margin+140, footer_y), f"Action: {step['action']}", font=font, fill="black")
    draw.text((margin+340, footer_y), f"Stack size: {len(stack)}", font=font, fill="black")
    # neighbors
    ntext = "Neighbors: " + ", ".join([f"({a},{b})" for (a,b) in step.get("neighbors",[])])
    draw.text((margin, footer_y+20), ntext, font=font, fill="black")

    return img

# ---------- Build Excel from steps ----------
def export_steps_to_excel(steps, path, maze_n, walls, out_filename):
    # Create DataFrame rows
    rows = []
    for s in steps:
        stepnum = s["step"]
        cur = s["current"]
        stack_str = ";".join([f"({a},{b})" for (a,b) in s["stack"]])
        visited_str = ";".join(sorted([f"({a},{b})" for (a,b) in s["visited"]]))
        neighbors_str = ";".join([f"({a},{b})" for (a,b) in s.get("neighbors",[])])
        rows.append({
            "step": stepnum,
            "current": f"({cur[0]},{cur[1]})",
            "action": s["action"],
            "stack": stack_str,
            "stack_size": len(s["stack"]),
            "visited": visited_str,
            "neighbors": neighbors_str
        })
    df = pd.DataFrame(rows)
    # Write Excel with a sheet for steps and a sheet for maze static layout
    with pd.ExcelWriter(out_filename, engine="openpyxl") as writer:
        df.to_excel(writer, sheet_name="backtracking_steps", index=False)
        # Create a grid sheet for the maze with coordinates and wall flags
        maze_rows = []
        for y in range(maze_n-1, -1, -1):  # top-to-bottom so Excel shows top row first
            row = []
            for x in range(maze_n):
                w = walls[(x,y)]
                cell_txt = f"({x},{y}) N:{int(w['N'])} E:{int(w['E'])} S:{int(w['S'])} W:{int(w['W'])}"
                row.append(cell_txt)
            maze_rows.append(row)
        mdf = pd.DataFrame(maze_rows)
        mdf.to_excel(writer, sheet_name="maze_layout", index=False, header=False)

# ---------- Main ----------
def main():
    print("Reading source files...")
    all_texts = read_source_files()
    ino_text = all_texts[INO_FILE]
    combined_text = ino_text + "\n" + all_texts[H1_FILE] + "\n" + all_texts[H2_FILE]

    maze_n = find_maze_size(combined_text)
    print(f"Detected maze size MAZE_N = {maze_n}")

    walls_calls = parse_initMaze_wall_calls(ino_text)
    print("Parsed setWallKnown calls:", walls_calls)
    targets = parse_targets(ino_text)
    print("Parsed targets:", targets)
    if not targets:
        print("No targets parsed — defaulting to (MAZE_N-1, MAZE_N-1)")
        targets = [(maze_n-1, maze_n-1)]

    walls = build_wall_grid(maze_n, walls_calls)
    print("Built walls structure. Running backtracking simulation...")
    steps, path = run_backtracking(maze_n, walls, start=(0,0), targets=targets, max_steps=5000)
    print(f"Simulation produced {len(steps)} steps. Path length: {len(path)}")

    # Create frames
    frames = []
    # We also want to show path progressed — extract the stack's first-to-last visited order to mark path_so_far
    visited_order = []
    visited_set = set()
    for s in steps:
        for v in s["stack"]:
            if v not in visited_set:
                visited_order.append(v)
                visited_set.add(v)
    # Build frames for each step
    for s in steps:
        # path_so_far = visited nodes up to that step
        upto = s["step"]
        path_so_far = []
        # approximate by taking visited nodes from step record
        path_so_far = sorted(list(s["visited"]))  # not ordered ideal but represents visited set
        img = draw_frame(maze_n, walls, s, path_so_far, targets=targets)
        frames.append(img)
       
    # Save GIF
    print("Saving GIF...", OUT_GIF)
    frames[0].save(OUT_GIF, save_all=True, append_images=frames[1:], duration=400, loop=0)
    print("Saved GIF to", OUT_GIF)

    # Save Excel
    print("Saving Excel...", OUT_XLSX)
    export_steps_to_excel(steps, path, maze_n, walls, OUT_XLSX)
    print("Saved Excel to", OUT_XLSX)

if __name__ == "__main__":
    main()

