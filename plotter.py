# plotter.py
import os
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import rclpy
from mapUtilities import mapManipulator

# ---- Load the map straight from room.yaml and its image ----
info = {}
with open("room.yaml") as f:
    for line in f:
        if ":" in line:
            key, value = line.split(":", 1)
            info[key.strip()] = value.strip()

img = plt.imread(os.path.join(os.path.dirname("room.yaml"), info["image"]))
res = float(info["resolution"])
ox, oy = [float(v) for v in info["origin"].strip("[]").split(",")][:2]
h, w = img.shape[:2]

# Black walls, white everywhere else
dark = img < 0.4 * img.max()
walls = np.where(dark, 0.0, 1.0)

# ---- Risk map from mapUtilities ----
rclpy.init()
mm = mapManipulator("room.yaml", 0.6)      # 0.6 = laser_sig, must match planner.py
cost = np.asarray(mm.make_likelihood_field())
rclpy.shutdown()

# Try every flip/transpose and keep the one whose cost is highest on the walls
options = {}
for t_name, arr in (("as is", cost), ("transposed", cost.T)):
    if arr.shape != (h, w):
        continue
    options[t_name] = arr
    options[t_name + " + flip up/down"] = np.flipud(arr)
    options[t_name + " + flip left/right"] = np.fliplr(arr)
    options[t_name + " + rotate 180"] = np.flipud(np.fliplr(arr))
if not options:
    raise SystemExit(f"cost shape {cost.shape} does not match map shape {(h, w)}")

best = max(options, key=lambda name: options[name][dark].mean())
risk = options[best]
print(f"cost orientation used: {best}")
print(f"mean cost on walls: {risk[dark].mean():.2f}, over whole map: {risk.mean():.2f}")

# ---- Load the paths ----
path_df = pd.read_csv("path.csv")
pose_df = pd.read_csv("robotPose.csv")
path_df.columns = path_df.columns.str.strip()
pose_df.columns = pose_df.columns.str.strip()

fig, ax = plt.subplots(figsize=(9, 10))

# Same view as your RViz screenshot: +x points up, +y points left
extent = [oy + h * res, oy, ox, ox + w * res]

# Gray risk map; vmax above the peak keeps the paths easy to see
im = ax.imshow(np.rot90(risk), cmap="gray_r", vmin=0, vmax=1.6 * risk.max(),
               origin="upper", extent=extent)
fig.colorbar(im, ax=ax, label="Cost (darker = closer to a wall)",
             location="bottom", shrink=0.8, pad=0.08)

# Black walls on top of the risk map
ax.imshow(np.ma.masked_where(np.rot90(walls) == 1, np.rot90(walls)), cmap="gray",
          vmin=0, vmax=1, interpolation="nearest", origin="upper", extent=extent)


def draw(x, y, *args, **kwargs):
    ax.plot(y, x, *args, **kwargs)   # y goes across, x goes up


# ---- Coloured paths ----
draw(path_df["x"], path_df["y"], color="blue", linestyle="--", linewidth=1.8,
     label="Planned path")
draw(pose_df["kf_x"], pose_df["kf_y"], color="red", linestyle="-",
     linewidth=1.8, label="Kalman filter estimate")

# ---- Coloured markers ----
draw(path_df["x"].iloc[0], path_df["y"].iloc[0], "o", color="cyan",
     markeredgecolor="black", markersize=9, label="Planned start")
draw(pose_df["kf_x"].iloc[-1], pose_df["kf_y"].iloc[-1], "X", color="magenta",
     markeredgecolor="black", markersize=11, label="Kalman filter end")
draw(path_df["x"].iloc[-1], path_df["y"].iloc[-1], "*", color="gold",
     markeredgecolor="black", markersize=14, label="Planned goal")
draw(0, 0, "+", color="darkorange", markersize=16, markeredgewidth=2,
     linestyle="none", label="Map origin (0, 0)")

# Crop to the walls
rows, cols = np.nonzero(dark)
xs = ox + (cols + 0.5) * res
ys = oy + (h - rows - 0.5) * res
ax.set_xlim(ys.max() + 0.5, ys.min() - 0.5)
ax.set_ylim(min(xs.min(), 0) - 0.5, xs.max() + 0.5)

ax.set_xlabel("y [m]")
ax.set_ylabel("x [m]")
ax.set_title("Cost map with planned path\nand Kalman filter estimate",
             fontsize=20, fontweight="bold", pad=15)
ax.set_aspect("equal")
ax.legend(loc="upper left", bbox_to_anchor=(1.02, 1),
          fontsize=18,          # text size
          markerscale=1.5,      # marker size in the legend
          handlelength=3,       # length of the sample lines
          labelspacing=1.0,     # space between entries
          borderpad=1.0)        # space inside the box

fig.savefig("costmap_overlay_color.png", dpi=200, bbox_inches="tight")
plt.show()