# Creating Flood Fill step-by-step tables, Excel workbook (one sheet per step), and a GIF animation
# Files used from conversation: TEST_PROGRAM_MICROMOUSE.ino and FloodFill.h
# We'll read them to confirm initial maze, but use the maze layout derived earlier.
# This cell will:
# - implement the flood-fill iterations (replicating the Arduino logic)
# - record each iteration's cost grid
# - save an Excel workbook with one sheet per step and a summary sheet
# - create a GIF that visualizes the maze, wall layout, cost updates per iteration, and robot path
#
# After running, the generated files will be saved under  and links will be given.

import re
from pathlib import Path
import numpy as np
import imageio
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import pandas as pd
from openpyxl import Workbook
from openpyxl.utils.dataframe import dataframe_to_rows
from icecream import ic
# --- Helper functions ---
def linearize(x,y,n):
    return x + y*n

def neighbors(x,y,n):
    res = []
    if y+1 < n: res.append((x,y+1,'N'))
    if x+1 < n: res.append((x+1,y,'E'))
    if y-1 >=0: res.append((x,y-1,'S'))
    if x-1 >=0: res.append((x-1,y,'W'))
    return res

# --- Maze size and walls ---
MAZE_N = 4

# We'll attempt to read the actual files but fallback to known layout if not present
txt_init = ""
try:
    txt_init = Path("TEST_PROGRAM_MICROMOUSE.ino").read_text()
except Exception as e:
    txt_init = ""

# Based on earlier extraction from initMaze() in the conversation, define the walls bitwise:
# Bit: 1=N,2=E,4=S,8=W
walls = np.zeros((MAZE_N,MAZE_N), dtype=int)

# Set all outer borders (consistent with many micromouse implementations)
for x in range(MAZE_N):
    walls[x, MAZE_N-1] |= 1  # top row has NORTH wall
    walls[x, 0] |= 4         # bottom row has SOUTH wall
for y in range(MAZE_N):
    walls[0, y] |= 8         # left column has WEST wall
    walls[MAZE_N-1, y] |= 2  # right column has EAST wall

# Now apply the specific setWallKnown entries described earlier (coordinate system: x across, y up)
# From the conversation the following were set:
# setWallKnown(0, 0, WEST, true);
# setWallKnown(0, 0, SOUTH, true);
# setWallKnown(1, 0, SOUTH, true);
# setWallKnown(2, 0, SOUTH, true);
# setWallKnown(3, 0, SOUTH, true);
# setWallKnown(3, 0, EAST, true);
# setWallKnown(3, 1, EAST, true);
# setWallKnown(3, 2, EAST, true);
# setWallKnown(3, 3, EAST, true);
# setWallKnown(0, 3, NORTH, true);
# setWallKnown(1, 3, NORTH, true);
# setWallKnown(2, 3, NORTH, true);
# setWallKnown(3, 3, NORTH, true);
# setWallKnown(1, 2, SOUTH, true);
# setWallKnown(1, 2, WEST, true);

# Apply these (bits same as above)
def set_wall_bit(x,y,direction):
    global walls
    if direction == 'N':
        walls[x,y] |= 1
    elif direction == 'E':
        walls[x,y] |= 2
    elif direction == 'S':
        walls[x,y] |= 4
    elif direction == 'W':
        walls[x,y] |= 8

# Apply explicitly (but note we may double-set outer walls; that's fine)
set_wall_bit(0,0,'W')
set_wall_bit(0,0,'S')
set_wall_bit(1,0,'S')
set_wall_bit(2,0,'S')  # target cell bottom has south wall
set_wall_bit(3,0,'S')
set_wall_bit(3,0,'E')

set_wall_bit(3,1,'E')
set_wall_bit(3,2,'E')
set_wall_bit(3,3,'E')

set_wall_bit(0,3,'N')
set_wall_bit(1,3,'N')
set_wall_bit(2,3,'N')
set_wall_bit(3,3,'N')



set_wall_bit(1,2,'S')
set_wall_bit(1,2,'W')
set_wall_bit(1,2,'E')

set_wall_bit(0,1,'E')
set_wall_bit(0,2,'E')
set_wall_bit(0,2,'N')

set_wall_bit(1,0,'E')
set_wall_bit(2,0,'E')

set_wall_bit(3,1,'N')



# Convert walls array to standard orientation for use (we store walls[x,y]). For display easier to index by [x,y].

# --- Flood fill algorithm replication ---
INF = 999
target_x, target_y = 3,0
target_lin = linearize(target_x,target_y,MAZE_N)

# Initialize costs: use INF and set target 0
cost = np.full((MAZE_N,MAZE_N), INF, dtype=int)
cost[target_x, target_y] = 0

# We'll store step snapshots (cost grids) including initial and after each full relaxation iteration
steps = []
# Step 0 initial
steps.append(cost.copy())

# Implement relaxation loop similar to relabel until stable
iteration = 0
while True:
    iteration += 1
    changed = False
    new_cost = cost.copy()
    # Iterate over all cells
    for x in range(MAZE_N):
        for y in range(MAZE_N):
            # skip target
            if x==target_x and y==target_y:
                continue
            # For each reachable neighbor (i.e., no wall between cell and neighbor)
            min_neighbor = INF
            for nx,ny,dirc in neighbors(x,y,MAZE_N):
                # check whether current cell has wall in direction 'dirc' or neighbor has opposite wall
                # direction bits: N=1,E=2,S=4,W=8
                blocked = False
                if dirc == 'N':
                    if walls[x,y] & 1: blocked = True
                elif dirc == 'E':
                    if walls[x,y] & 2: blocked = True
                elif dirc == 'S':
                    if walls[x,y] & 4: blocked = True
                elif dirc == 'W':
                    if walls[x,y] & 8: blocked = True
                # Also check neighbor's opposite wall (should be consistent)
                # Opposite mapping
                opp = {'N':'S','S':'N','E':'W','W':'E'}[dirc]
                if opp == 'N' and (walls[nx,ny] & 1): blocked = True
                if opp == 'E' and (walls[nx,ny] & 2): blocked = True
                if opp == 'S' and (walls[nx,ny] & 4): blocked = True
                if opp == 'W' and (walls[nx,ny] & 8): blocked = True
                if not blocked:
                    # reachable neighbor, consider its cost
                    if cost[nx,ny] < min_neighbor:
                        min_neighbor = cost[nx,ny]
            # update rule: new_cost = min_neighbor + 1 (if min_neighbor not INF)
            if min_neighbor < INF:
                candidate = min_neighbor + 1
                if candidate != cost[x,y]:
                    new_cost[x,y] = candidate
                    changed = True
    cost = new_cost
    ic(cost)
    steps.append(cost.copy())
    if not changed or iteration > 50:
        break

# Final stabilized cost grid is cost
final_cost = cost.copy()

# Determine path from start (0,0) to target following decreasing cost
path = []
cur = (0,0)
path.append(cur)
while cur != (target_x,target_y):
    x,y = cur
    # find reachable neighbor with smallest cost
    best = None
    best_val = INF
    for nx,ny,dirc in neighbors(x,y,MAZE_N):
        # check walls same as above
        blocked = False
        if dirc == 'N':
            if walls[x,y] & 1: blocked = True
        elif dirc == 'E':
            if walls[x,y] & 2: blocked = True
        elif dirc == 'S':
            if walls[x,y] & 4: blocked = True
        elif dirc == 'W':
            if walls[x,y] & 8: blocked = True
        opp = {'N':'S','S':'N','E':'W','W':'E'}[dirc]
        if opp == 'N' and (walls[nx,ny] & 1): blocked = True
        if opp == 'E' and (walls[nx,ny] & 2): blocked = True
        if opp == 'S' and (walls[nx,ny] & 4): blocked = True
        if opp == 'W' and (walls[nx,ny] & 8): blocked = True
        if not blocked:
            if final_cost[nx,ny] < best_val:
                best_val = final_cost[nx,ny]
                best = (nx,ny)
    if best is None:
        # no path found (should not happen)
        break
    cur = best
    path.append(cur)
    if len(path) > 50:
        break

# --- Create GIF frames ---
frames = []
figsize = (4,4)
cell_size = 1
# Colors (user allowed any)
wall_color = 'black'
bg_color = 'white'
text_color = 'black'
robot_color = 'red'
target_color = 'green'
path_color = 'blue'

# Prepare sequence: show each step grid, then after stabilized show path and robot movement frames
for step_idx, g in enumerate(steps):
    fig, ax = plt.subplots(figsize=figsize)
    ax.set_xlim(0, MAZE_N)
    ax.set_ylim(0, MAZE_N)
    ax.set_aspect('equal')
    ax.axis('off')
    # draw cells background
    for x in range(MAZE_N):
        for y in range(MAZE_N):
            rect = Rectangle((x,y),1,1,facecolor=bg_color,edgecolor='gray',linewidth=0.5)
            ax.add_patch(rect)
    # draw walls (for each cell, draw segments)
    for x in range(MAZE_N):
        for y in range(MAZE_N):
            w = walls[x,y]
            # NORTH (top edge of cell)
            if w & 1:
                ax.plot([x, x+1],[y+1,y+1], color=wall_color, linewidth=4)
            if w & 2:
                ax.plot([x+1,x+1],[y, y+1], color=wall_color, linewidth=4)
            if w & 4:
                ax.plot([x, x+1],[y,y], color=wall_color, linewidth=4)
            if w & 8:
                ax.plot([x,x],[y,y+1], color=wall_color, linewidth=4)
    # draw cost numbers
    for x in range(MAZE_N):
        for y in range(MAZE_N):
            val = g[x,y]
            if val >= INF:
                s = "∞"
            else:
                s = str(int(val))
            ax.text(x+0.5, y+0.5, f"{s}", ha='center', va='center', color='red', fontsize=12)
            ax.text(x+0.5, y+0.3, f"({x},{y})", ha='center', va='center', color=text_color, fontsize=10)
            
    ax.set_title(f"FloodFill - Step {step_idx}", pad=6)
    # save to buffer
    fig.canvas.draw()
    w, h = fig.canvas.get_width_height()
    argb = np.frombuffer(fig.canvas.tostring_argb(), dtype='uint8').reshape(h, w, 4)
    rgb = argb[:,:,1:4]
    frames.append(rgb)
    plt.close(fig)

# After showing steps, add frames showing path highlight and robot movement
# Create a frame that highlights final costs and path
fig, ax = plt.subplots(figsize=figsize)
ax.set_xlim(0, MAZE_N)
ax.set_ylim(0, MAZE_N)
ax.set_aspect('equal')
ax.axis('off')
for x in range(MAZE_N):
    for y in range(MAZE_N):
        rect = Rectangle((x,y),1,1,facecolor=bg_color,edgecolor='gray',linewidth=0.5)
        ax.add_patch(rect)
# draw walls
for x in range(MAZE_N):
    for y in range(MAZE_N):
        w = walls[x,y]
        if w & 1:
            ax.plot([x, x+1],[y+1,y+1], color=wall_color, linewidth=4)
        if w & 2:
            ax.plot([x+1,x+1],[y, y+1], color=wall_color, linewidth=4)
        if w & 4:
            ax.plot([x, x+1],[y,y], color=wall_color, linewidth=4)
        if w & 8:
            ax.plot([x,x],[y,y+1], color=wall_color, linewidth=4)
# draw final costs
for x in range(MAZE_N):
    for y in range(MAZE_N):
        val = final_cost[x,y]
        s = "∞" if val>=INF else str(int(val))
        ax.text(x+0.5, y+0.5, f"{s}", ha='center', va='center', color='red', fontsize=12)
    
        ax.text(x+0.5, y+0.3, f"({x},{y})", ha='center', va='center', color=text_color, fontsize=10)
# draw path
for (px,py) in path:
    rect = Rectangle((px,py),1,1,facecolor='none',edgecolor=path_color,linewidth=3)
    ax.add_patch(rect)
# mark target
tx,ty = target_x, target_y
ax.add_patch(Rectangle((tx,ty),1,1,facecolor=target_color,alpha=0.3))
ax.set_title("Final costs and path", pad=6)
fig.canvas.draw()
# image = np.frombuffer(fig.canvas.tostring_rgb(), dtype='uint8')
# image = image.reshape(fig.canvas.get_width_height()[::-1] + (3,))
w, h = fig.canvas.get_width_height()
argb = np.frombuffer(fig.canvas.tostring_argb(), dtype='uint8').reshape(h, w, 4)
rgb = argb[:,:,1:4]
frames.append(rgb)
plt.close(fig)

# Robot movement frames: simple interpolation along centers of cells in path
for i, (px,py) in enumerate(path):
    fig, ax = plt.subplots(figsize=figsize)
    ax.set_xlim(0, MAZE_N)
    ax.set_ylim(0, MAZE_N)
    ax.set_aspect('equal')
    ax.axis('off')
    for x in range(MAZE_N):
        for y in range(MAZE_N):
            rect = Rectangle((x,y),1,1,facecolor=bg_color,edgecolor='gray',linewidth=0.5)
            ax.add_patch(rect)
    # walls
    for x in range(MAZE_N):
        for y in range(MAZE_N):
            w = walls[x,y]
            if w & 1:
                ax.plot([x, x+1],[y+1,y+1], color=wall_color, linewidth=4)
            if w & 2:
                ax.plot([x+1,x+1],[y, y+1], color=wall_color, linewidth=4)
            if w & 4:
                ax.plot([x, x+1],[y,y], color=wall_color, linewidth=4)
            if w & 8:
                ax.plot([x,x],[y,y+1], color=wall_color, linewidth=4)
    # final costs
    for x in range(MAZE_N):
        for y in range(MAZE_N):
            val = final_cost[x,y]
            s = "∞" if val>=INF else str(int(val))
            ax.text(x+0.5, y+0.5, f"{s}", ha='center', va='center', color='red', fontsize=12)
            ax.text(x+0.5, y+0.3, f"({x},{y})", ha='center', va='center', color=text_color, fontsize=10)
    # draw path rectangles
    for (qx,qy) in path:
        ax.add_patch(Rectangle((qx,qy),1,1,facecolor='none',edgecolor=path_color,linewidth=2))
    # draw robot as circle at current cell center
    cx,cy = px+0.5, py+0.5
    ax.plot(cx,cy, marker='o', markersize=18, color=robot_color)
    ax.set_title(f"Robot moving: step {i}", pad=6)
    fig.canvas.draw()
    w, h = fig.canvas.get_width_height()
    argb = np.frombuffer(fig.canvas.tostring_argb(), dtype='uint8').reshape(h, w, 4)
    rgb = argb[:,:,1:4]
    frames.append(rgb)
    plt.close(fig)

# Save GIF
gif_path = "floodfill_animation.gif"
imageio.mimsave(gif_path, frames, fps=1, loop=0, duration=0.2)

# --- Create Excel workbook with one sheet per step ---
xlsx_path = "floodfill_steps.xlsx"
wb = Workbook()
# Remove default sheet
default_sheet = wb.active
wb.remove(default_sheet)

# Sheet for maze initial walls (bitwise)
ws = wb.create_sheet("Maze_Walls")
# Create header
ws.append(["x","y","wall_bits (N=1,E=2,S=4,W=8)"])
for x in range(MAZE_N):
    for y in range(MAZE_N):
        ws.append([x,y,int(walls[x,y])])

# Create sheets for each step
for idx, g in enumerate(steps):
    name = f"Step_{idx}"
    ws = wb.create_sheet(name)
    # Build dataframe with x across columns and y across rows (Cartesian bottom-left)
    # We'll create table with Y descending (top to bottom) to help Excel view, but since user chose Cartesian bottom-left,
    # we will add a note and also include coordinate mapping.
    df = pd.DataFrame(index=range(MAZE_N-1,-1,-1), columns=range(MAZE_N))
    df.index.name = 'y'
    df.columns.name = 'x'
    for x in range(MAZE_N):
        for y in range(MAZE_N):
            val = g[x,y]
            df.at[y, x] = "∞" if val>=INF else int(val)
    # Write dataframe to sheet
    # top-left corner
    ws.append([f"FloodFill - Step {idx} (Cartesian; (0,0) bottom-left)"])
    for r in dataframe_to_rows(df.reset_index(), index=False, header=True):
        ws.append(r)
    # add small legend
    ws.append([])
    ws.append(["Legend: '∞' means unreachable/unknown"])
    ws.append(["Note: walls are in 'Maze_Walls' sheet as bitwise values."])

# Path sheet
ws = wb.create_sheet("Path")
ws.append(["Start","(0,0)"])
ws.append(["Target",f"({target_x},{target_y})"])
ws.append([])
ws.append(["Path sequence (x,y)"])
for p in path:
    ws.append([f"({p[0]},{p[1]})"])

# Save workbook
wb.save(xlsx_path)

# Provide outputs
print("Created files:")
print("GIF:", gif_path)
print("Excel:", xlsx_path)

# Return paths so the front-end can make them available for download
gif_path, xlsx_path

