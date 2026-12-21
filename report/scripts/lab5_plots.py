"""Lab 5 IK benchmark + figure generator.
Run from anywhere:
  python report/scripts/lab5_plots.py [out_dir]   (needs numpy, scipy, matplotlib)
Generates:
  - lab5_ik_analysis.png : Top-view workspace vs. radar sector + cold vs. warm IK latency.
"""
import sys, os, time
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Wedge, Circle

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
LAB5_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "..", "lab5"))
LAB5_PKG = os.path.join(LAB5_ROOT, "myarm_follow_ws", "src", "lidar_follow_pkg")
sys.path.insert(0, LAB5_PKG)
from lidar_follow_pkg.myarm_utils.solve_inv_kine import solve_ik

OUT = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.abspath(os.path.join(SCRIPT_DIR, "..", "figures"))
os.makedirs(OUT, exist_ok=True)

t_bl = np.array([0.0, -0.13, 0.04])
z_hover = t_bl[2] + 0.03  # 0.07 m (from myarm_node.py: posz_w + 0.03)
fallback_seed = np.array([-1.557, 1.177, -0.532, -1.209, 0.612, -0.940, -2.180])

# Analytical max horizontal wrist reach at z_hover=0.07 m
# shoulder z=0.1695, elbow-shoulder=0.1155, wrist-elbow=0.1278, EE-wrist=0.066
r_reach = np.sqrt((0.1155 + 0.1278) ** 2 - (0.1695 - (z_hover + 0.066)) ** 2)

def make_T_lidar(dist, ang_deg):
    a = np.deg2rad(ang_deg)
    p_l = np.array([dist * np.cos(a), dist * np.sin(a), 0.0])
    p_b = p_l + t_bl
    T = np.eye(4)
    T[:3, :3] = np.diag([-1.0, 1.0, -1.0])
    T[:3, 3] = [p_b[0], p_b[1], z_hover]
    return T, p_b

# 15 waypoints strictly inside BOTH the radar sector (±20°, 0.40 m) and arm workspace (r <= 0.22 m)
path_pts = [
    (0.14,  18), (0.14,  10), (0.14,   2), (0.14,  -6), (0.14, -14),
    (0.17, -10), (0.17,  -2), (0.17,   6), (0.17,  14), (0.17,  18),
    (0.11,  15), (0.11,   5), (0.11,  -5), (0.11, -15), (0.15,   0),
]

np.random.seed(42)
cold_ms, cold_ok = [], []
for dist, ang in path_pts:
    T, _ = make_T_lidar(dist, ang)
    t0 = time.perf_counter()
    _, ok = solve_ik(T, "space", None, 1e-5)
    cold_ms.append((time.perf_counter() - t0) * 1000.0)
    cold_ok.append(ok)

# Sequential tracking exactly as myarm_node.py operates:
# Step 1: q0_list = None (cold start from upright pose -> Sobol search)
# Steps 2..N: q0_list = [last_q_rad, fallback_seed] (warm start)
q0_list = None
seq_ms, seq_ok, seq_xy = [], [], []
for i, (dist, ang) in enumerate(path_pts, 1):
    T, p_b = make_T_lidar(dist, ang)
    t0 = time.perf_counter()
    q, ok = solve_ik(T, "space", q0_list, 1e-5)
    dt_ms = (time.perf_counter() - t0) * 1000.0
    seq_ms.append(dt_ms)
    seq_ok.append(ok)
    seq_xy.append(p_b[:2])
    if ok:
        q0_list = [np.copy(q), fallback_seed]
    print(f"step {i:2d} (d={dist:.2f}, ang={ang:+3d}, r={np.hypot(*p_b[:2]):.3f}): "
          f"cold={cold_ms[i-1]:6.1f} ms ({cold_ok[i-1]}), seq={dt_ms:5.1f} ms ({ok})")

seq_xy = np.array(seq_xy)
warm_ms = seq_ms[1:]
warm_ok = seq_ok[1:]

# Unreachable obstacle still inside the 0.40 m radar trigger zone
T_far, _ = make_T_lidar(0.30, 0)
t0 = time.perf_counter()
_, ok_far = solve_ik(T_far, "space", None, 1e-5)
far_ms = (time.perf_counter() - t0) * 1000.0

print("-" * 60)
print(f"Reachable horizontal radius at z={z_hover:.2f} m: {r_reach*100:.1f} cm")
print(f"Cold-start (Sobol): ok={sum(cold_ok)}/{len(cold_ok)}, "
      f"median={np.median(cold_ms):.1f} ms, mean={np.mean(cold_ms):.1f} ms, max={np.max(cold_ms):.1f} ms")
print(f"Warm-start (seq):   ok={sum(warm_ok)}/{len(warm_ok)}, "
      f"median={np.median(warm_ms):.1f} ms, mean={np.mean(warm_ms):.1f} ms, max={np.max(warm_ms):.1f} ms")
print(f"Unreachable cold failure (d=0.30 m): ok={ok_far}, {far_ms:.1f} ms")

# --- Figure: Workspace geometry + IK solve latency ---
fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.3))

# Left: top view in myarm_base_frame
ax[0].add_patch(Circle((0, 0), r_reach, facecolor="#d9edf7", edgecolor="#2b7bba", lw=1.4,
                       label=f"Arm workspace (R ≈ {r_reach*100:.0f} cm)"))
ax[0].add_patch(Wedge((t_bl[0], t_bl[1]), 0.40, -20, 20, facecolor="#fde2c4", edgecolor="#e67e22",
                      lw=1.3, alpha=0.65, label="LiDAR sector (±20°, 0.40 m)"))
ax[0].plot(0, 0, "ks", ms=7, label="myArm base (0, 0)")
ax[0].plot(t_bl[0], t_bl[1], "^", color="#c0392b", ms=8, label="RPLIDAR (0, −0.13 m)")
ax[0].plot(seq_xy[:, 0], seq_xy[:, 1], "o-", color="#1b7837", ms=4, lw=1.1, label="Tested obstacle path")
ax[0].set_aspect("equal")
ax[0].set_xlim(-0.26, 0.44)
ax[0].set_ylim(-0.30, 0.28)
ax[0].set_xlabel("x [m] (myarm_base_frame)")
ax[0].set_ylabel("y [m] (myarm_base_frame)")
ax[0].set_title("Top-view geometry: arm workspace vs. radar sector")
ax[0].legend(fontsize=7.5, loc="upper right")
ax[0].grid(alpha=0.3)

# Right: IK solve time (cold vs warm)
steps = np.arange(1, len(path_pts) + 1)
ax[1].plot(steps, cold_ms, "o--", color="#d95f02", lw=1.3, ms=5, label="Cold start (Sobol search + NR)")
ax[1].plot(steps, seq_ms, "s-", color="#1b7837", lw=1.6, ms=5, label="Warm-started tracking (myarm_node)")
ax[1].axhline(far_ms, color="#c0392b", ls=":", lw=1.3, label=f"Unreachable cold failure ({far_ms:.0f} ms)")
ax[1].set_yscale("log")
ax[1].set_ylim(1.5, 6000)
ax[1].set_xlabel("Obstacle waypoint index")
ax[1].set_ylabel("IK solve time [ms] (desktop CPU)")
ax[1].set_title("PoE Newton-Raphson IK latency: cold vs. warm start")
ax[1].set_xticks(steps)
ax[1].legend(fontsize=7.5, loc="upper right")
ax[1].grid(alpha=0.3, which="both")

fig.tight_layout()
fig.savefig(os.path.join(OUT, "lab5_ik_analysis.png"), dpi=200)
print("saved lab5_ik_analysis.png")
