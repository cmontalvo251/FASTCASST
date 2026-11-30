import os
import re
import sys
import csv
import shutil
import subprocess
import numpy as np
import matplotlib.pyplot as plt

# 1. Ensure we are in the FASTCASST root directory
REPO_DIR = r"C:\Users\asarh\Documents\FASTCASST"
if os.path.isdir(REPO_DIR):
    os.chdir(REPO_DIR)

OUT_DIR = "paper_data"
os.makedirs(OUT_DIR, exist_ok=True)

# (vehicle_name, legend_label, line_color)
VEHICLES = [
    ("airplane",   "Airplane",   "tab:red"),
    ("car",        "Car",        "tab:green"),
    ("boat",       "Boat",       "tab:purple"),
    ("quadcopter", "Quadcopter", "tab:blue"),
    ("x8",         "Octocopter", "tab:orange"),
]


def unwrap_heading_deg(hdg_deg: np.ndarray) -> np.ndarray:
    """Unwraps 0/360 compass discontinuities and aligns the initial branch near 0 deg."""
    unwrapped = np.degrees(np.unwrap(np.radians(hdg_deg)))
    unwrapped -= 360.0 * np.round(unwrapped[0] / 360.0)
    return unwrapped


def load_model_log(csv_path: str):
    """Loads Time, X/Y (m), Forward Velocity, and Unwrapped Heading (Model Data)."""
    with open(csv_path, "r", newline="") as f:
        reader = csv.reader(f)
        headers = [h.strip() for h in next(reader)]
        rows = [row for row in reader if row]

    data = np.array(rows, dtype=float)
    norm_cols = {re.sub(r"\s+", "", name).lower(): i for i, name in enumerate(headers)}

    return {
        "time": data[:, norm_cols["time(sec)"]],
        "x":    data[:, norm_cols["modelx(m)"]],
        "y":    data[:, norm_cols["modely(m)"]],
        "vel":  data[:, norm_cols["modelu(m/s)"]],
        "hdg":  unwrap_heading_deg(data[:, norm_cols["modelcompass(deg)"]]),
    }


# 2. Run all 5 vehicles sequentially using your existing files on disk
results = []
for vehicle, label, color in VEHICLES:
    print(f"Running {vehicle}...")
    subprocess.run([sys.executable, "src/fast.py", "SIMONLY", vehicle], check=True)

    saved_csv = os.path.join(OUT_DIR, f"Model_{vehicle}_10ms.csv")
    shutil.copy("logs/0.csv", saved_csv)

    d = load_model_log(saved_csv)
    results.append((label, color, d))

# 3. Plot 1: X/Y Trajectory in Meters
fig1, ax1 = plt.subplots(figsize=(8.0, 7.5), dpi=150)
for label, color, d in results:
    ax1.plot(d["x"], d["y"], label=label, color=color, linewidth=1.8)
ax1.set_title("Multi-Platform Trajectory Comparison (Model Data)")
ax1.set_xlabel("X Position (m)")
ax1.set_ylabel("Y Position (m)")
ax1.set_aspect("equal", adjustable="box")
ax1.grid(True, linestyle="--", alpha=0.6)
ax1.legend(loc="best")
fig1.tight_layout()
fig1.savefig(os.path.join(OUT_DIR, "All_Vehicles_XY.png"))

# 4. Plot 2: Forward Velocity
fig2, ax2 = plt.subplots(figsize=(10, 5.5), dpi=150)
for label, color, d in results:
    ax2.plot(d["time"], d["vel"], label=label, color=color, linewidth=1.8)
ax2.set_title("Multi-Platform Forward Velocity Comparison (Model Data)")
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("Forward Velocity (m/s)")
ax2.grid(True, linestyle="--", alpha=0.6)
ax2.legend(loc="best")
fig2.tight_layout()
fig2.savefig(os.path.join(OUT_DIR, "All_Vehicles_ForwardVelocity.png"))

# 5. Plot 3: Unwrapped Heading
fig3, ax3 = plt.subplots(figsize=(10, 5.5), dpi=150)
for label, color, d in results:
    ax3.plot(d["time"], d["hdg"], label=label, color=color, linewidth=1.8)
ax3.set_title("Multi-Platform Heading Comparison (Model Data)")
ax3.set_xlabel("Time (s)")
ax3.set_ylabel("Heading (deg)")
ax3.grid(True, linestyle="--", alpha=0.6)
ax3.legend(loc="best")
fig3.tight_layout()
fig3.savefig(os.path.join(OUT_DIR, "All_Vehicles_Heading.png"))

plt.show()
print(f"\nDone! All 5 CSVs and 3 plots saved in '{OUT_DIR}/'.")