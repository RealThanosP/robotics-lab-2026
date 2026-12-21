"""Headless runs of the two lab4 controllers -> report figures + numbers.
Run from anywhere:  python report/scripts/lab4_plots.py [out_dir]   (needs mujoco, numpy, matplotlib)
"""
import os, sys, importlib, numpy as np, mujoco, mujoco.viewer
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
LAB4_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "..", "lab4"))
OUT = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.abspath(os.path.join(SCRIPT_DIR, "..", "figures"))
os.makedirs(OUT, exist_ok=True)
T_SIM = 120.0
os.chdir(LAB4_DIR)
sys.path.insert(0, LAB4_DIR)

def run(mod_name):
    mod = importlib.import_module(mod_name)
    rec = {"t": [], "x": [], "q": []}
    class Cam: lookat = np.zeros(3)
    class V:
        def __init__(s, m, d):
            s.m, s.d, s.i, s.cam = m, d, 0, Cam()
            s.sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "attachment_site")
            s.N = int(T_SIM / m.opt.timestep)
            rec["model"] = m
        def __enter__(s): return s
        def __exit__(s, *a): pass
        def is_running(s): return s.i < s.N
        def sync(s):
            s.i += 1
            if s.i % 10 == 0:
                rec["t"].append(s.i * s.m.opt.timestep)
                rec["x"].append(s.d.site_xpos[s.sid].copy())
                rec["q"].append(s.d.qpos.copy())
    mujoco.viewer.launch_passive = lambda m, d: V(m, d)
    mod.main()
    for k in ("t", "x", "q"): rec[k] = np.array(rec[k])
    return mod, rec

# --- velocity controller: desired = circle_traj(t), r=0.4, w=0.15
vmod, vel = run("kuka_vel_ctrl")
c = np.array([0, 0, 0.8])
vel["xd"] = np.array([vmod.circle_traj(t, c, 0.4, 0.15, np.eye(3))[0] for t in vel["t"]])

# --- force controller: desired = ramped circle_traj, w=0.1, x0 = initial ee pos
fmod, frc = run("kuka_force_ctrl")
m = frc["model"]; d = mujoco.MjData(m); mujoco.mj_forward(m, d)
x0 = d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "attachment_site")].copy()
frc["xd"] = np.array([fmod.circle_traj(t, c, 0.4, 0.1, 0.8, x0, 0.0, 3.0)[0] for t in frc["t"]])

lim = m.jnt_range.copy()
for name, r in (("VEL", vel), ("FORCE", frc)):
    e = np.linalg.norm(r["xd"] - r["x"], axis=1)
    ss = r["t"] > 20
    viol = (r["q"] < lim[:, 0]) | (r["q"] > lim[:, 1])
    print(f"{name}: steady-state |e| mean={e[ss].mean()*1000:.1f} mm  max={e[ss].max()*1000:.1f} mm")
    print(f"   q1 range [{np.degrees(r['q'][:,0].min()):.0f}, {np.degrees(r['q'][:,0].max()):.0f}] deg, "
          f"q7 range [{np.degrees(r['q'][:,6].min()):.0f}, {np.degrees(r['q'][:,6].max()):.0f}] deg")
    print(f"   samples with any joint outside limits: {viol.any(1).mean()*100:.1f} %, "
          f"first at t={r['t'][viol.any(1)][0] if viol.any() else None}")
print("limits deg:", np.degrees(lim[:, 1]).round(0))

# --- Figure 1: tracking
fig, ax = plt.subplots(1, 2, figsize=(10, 4))
th = np.linspace(0, 2*np.pi, 400)
ax[0].plot(0.4*np.cos(th), 0.4*np.sin(th), "k--", lw=1, label="Desired circle")
ax[0].plot(vel["x"][:, 0], vel["x"][:, 1], lw=1, label="Task-space velocity control")
ax[0].plot(frc["x"][:, 0], frc["x"][:, 1], lw=1, label="Task-space force control")
ax[0].set_aspect("equal"); ax[0].set_xlabel("x [m]"); ax[0].set_ylabel("y [m]")
ax[0].set_title("End-effector path (top view)"); ax[0].legend(fontsize=8, loc="lower left"); ax[0].grid(alpha=.3)
for lab, r in (("Task-space velocity control", vel), ("Task-space force control", frc)):
    ax[1].plot(r["t"], 1000*np.linalg.norm(r["xd"] - r["x"], axis=1), lw=1, label=lab)
ax[1].set_yscale("log"); ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("Position error ‖x_d − x‖ [mm]")
ax[1].set_title("End-effector position tracking error"); ax[1].legend(fontsize=8); ax[1].grid(alpha=.3, which="both")
fig.tight_layout(); fig.savefig(f"{OUT}/lab4_tracking.png", dpi=200)

# --- Figure 2: joint limits
fig, ax = plt.subplots(1, 2, figsize=(10, 3.6), sharey=True)
for a, (lab, r) in zip(ax, (("Task-space velocity control", vel), ("Task-space force control", frc))):
    a.plot(r["t"], np.degrees(r["q"][:, 0]), label="Joint 1 (base)")
    a.plot(r["t"], np.degrees(r["q"][:, 6]), label="Joint 7 (wrist)")
    a.axhspan(np.degrees(lim[0, 1]), 1e4, color="r", alpha=.12)
    a.axhspan(-1e4, np.degrees(lim[0, 0]), color="r", alpha=.12)
    a.axhline(np.degrees(lim[0, 1]), color="r", ls="--", lw=.8)
    a.axhline(np.degrees(lim[0, 0]), color="r", ls="--", lw=.8, label="Joint 1 limit (±170°)")
    a.set_title(lab); a.set_xlabel("t [s]"); a.grid(alpha=.3)

lo = min(np.degrees(vel["q"][:, [0, 6]]).min(), -200) - 50
hi = max(np.degrees(vel["q"][:, [0, 6]]).max(), 200) + 50
ax[0].set_ylim(lo, hi); ax[0].set_ylabel("Joint angle [°]"); ax[1].legend(fontsize=8, loc="upper left")
fig.tight_layout(); fig.savefig(f"{OUT}/lab4_joint_limits.png", dpi=200)
print("saved")
