"""
=============================================================================
Geometric Path Tracking Controllers for Autonomous Vehicles
A Comparative Study of Pure Pursuit and Stanley Methods

Course:      Autonomous Vehicles - Semester Project
Institution: Szechenyi Istvan University, Gyor
Programme:   BSc Whole Vehicle Engineering

This script implements and compares two geometric path tracking controllers
(Pure Pursuit and Stanley) on a kinematic bicycle vehicle model in 2D.
It produces:
  - Console statistics for both controllers
  - Static comparison plots
  - Live animated visualisation
  - Animated GIF saved to disk
  - Parameter sweep with sensitivity analysis (5 parameters x 2 controllers)
  - CSV exports of all experimental data
  - 5 publication-quality PNG figures


=============================================================================
"""

import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


# =============================================================================
# 0. OUTPUT FOLDERS
# =============================================================================
os.makedirs('results', exist_ok=True)
os.makedirs('results/plots', exist_ok=True)
os.makedirs('results/data', exist_ok=True)
os.makedirs('results/animation', exist_ok=True)


# =============================================================================
# 1. PARAMETERS
# =============================================================================
dt        = 0.1     # time step [s]
L         = 2.5     # wheelbase [m]
velocity  = 5.0     # constant longitudinal velocity [m/s]
lookahead = 3.5     # Pure Pursuit lookahead distance [m]
k_stanley = 0.5     # Stanley proportional gain


# =============================================================================
# 2. PATHS
# =============================================================================
def create_sine():
    """Sinusoidal reference path: 50 m long, 5 m amplitude."""
    x = np.linspace(0, 50, 500)
    y = 5 * np.sin(x / 5.0)
    return x, y

def create_circle():
    """Circular reference path of radius 20 m."""
    theta = np.linspace(0, 2 * np.pi, 500)
    r = 20
    return r * np.cos(theta), r * np.sin(theta)


x_path, y_path = create_sine()
# x_path, y_path = create_circle()


# Pre-compute the path heading at every point (used for the unified CTE metric)
def compute_path_yaws(xp, yp):
    return np.arctan2(np.gradient(yp), np.gradient(xp))

path_yaws = compute_path_yaws(x_path, y_path)


# =============================================================================
# 3. HELPERS
# =============================================================================
def normalize_angle(angle):
    """Wrap angle to the interval (-pi, pi]."""
    return (angle + np.pi) % (2 * np.pi) - np.pi

def closest_index(x, y):
    """Index of the path point closest to (x, y)."""
    return int(np.argmin(np.hypot(x_path - x, y_path - y)))

def cross_track_error(x, y):
    """
    Signed perpendicular distance from (x, y) to the path.
    Positive = vehicle is to the LEFT of the path direction.
    This is the unified metric used to compare both controllers fairly.
    """
    idx = closest_index(x, y)
    dx, dy = x - x_path[idx], y - y_path[idx]
    perp = np.array([-np.sin(path_yaws[idx]), np.cos(path_yaws[idx])])
    return np.dot([dx, dy], perp), idx

def lookahead_index(x, y):
    """Index of the lookahead target for Pure Pursuit."""
    idx = closest_index(x, y)
    while idx < len(x_path) - 1:
        if np.hypot(x_path[idx] - x, y_path[idx] - y) > lookahead:
            break
        idx += 1
    return idx



# 4. CONTROLLERS

def pure_pursuit(x, y, yaw):
    """Pure Pursuit steering law."""
    idx = lookahead_index(x, y)
    tx, ty = x_path[idx], y_path[idx]
    alpha = normalize_angle(np.arctan2(ty - y, tx - x) - yaw)
    delta = np.arctan2(2 * L * np.sin(alpha), lookahead)
    return delta

def stanley(x, y, yaw):
    """Stanley steering law (front-axle reference)."""
    fx = x + L * np.cos(yaw)
    fy = y + L * np.sin(yaw)
    distances = np.hypot(x_path - fx, y_path - fy)
    idx = int(np.argmin(distances))

    # Path heading (with safe handling at the endpoint)
    j = idx - 1 if idx == len(x_path) - 1 else idx
    path_yaw = np.arctan2(y_path[j+1] - y_path[j], x_path[j+1] - x_path[j])

    # Heading error
    heading_error = normalize_angle(path_yaw - yaw)

    # Signed cross-track error at the front axle
    perp = np.array([-np.sin(path_yaw), np.cos(path_yaw)])
    cte = np.dot([fx - x_path[idx], fy - y_path[idx]], perp)

    # Stanley control law
    delta = heading_error + np.arctan2(-k_stanley * cte, velocity)
    return normalize_angle(delta)



# 5. SIMULATION

def simulate(controller_name):
    """
    Run a closed-loop simulation with the chosen controller.
    Returns trajectory arrays and per-step error logs.
    """
    x, y, yaw = 0.0, 0.0, 0.0
    traj_x, traj_y, ctes, headings = [], [], [], []
    goal_x, goal_y = x_path[-1], y_path[-1]

    for _ in range(2000):
        if controller_name == "pure":
            delta = pure_pursuit(x, y, yaw)
        else:
            delta = stanley(x, y, yaw)

        # Kinematic bicycle update
        x   += velocity * np.cos(yaw) * dt
        y   += velocity * np.sin(yaw) * dt
        yaw += velocity / L * np.tan(delta) * dt

        # Log unified metrics
        cte, idx = cross_track_error(x, y)
        ctes.append(abs(cte))
        headings.append(abs(normalize_angle(path_yaws[idx] - yaw)))
        traj_x.append(x)
        traj_y.append(y)

        # Stop when goal is reached
        if np.hypot(x - goal_x, y - goal_y) < 1.0:
            break

    return (np.array(traj_x), np.array(traj_y),
            np.array(ctes),   np.array(headings))



# 6. RUN BOTH CONTROLLERS WITH DEFAULT PARAMETERS

print("=" * 60)
print("RUNNING DEFAULT COMPARISON")
print("=" * 60)

pp_x, pp_y, pp_cte, pp_head = simulate("pure")
st_x, st_y, st_cte, st_head = simulate("stanley")

def print_stats(name, cte, head):
    print(f"\n--- {name} ---")
    print(f"  CTE         mean={cte.mean():.3f} m   "
          f"max={cte.max():.3f} m   "
          f"RMS={np.sqrt((cte**2).mean()):.3f} m")
    print(f"  Heading err mean={np.degrees(head.mean()):.2f} deg   "
          f"max={np.degrees(head.max()):.2f} deg")
    print(f"  Steps to goal: {len(cte)}")

print_stats("Pure Pursuit", pp_cte, pp_head)
print_stats("Stanley",      st_cte, st_head)


# 7. STATIC COMPARISON PLOTS
plt.figure(figsize=(10, 5))
plt.plot(x_path, y_path, 'k--', label="Reference path", linewidth=1.5)
plt.plot(pp_x, pp_y, 'b-',           label="Pure Pursuit", linewidth=2)
plt.plot(st_x, st_y, color='orange', label="Stanley",      linewidth=2)
plt.axis("equal")
plt.legend()
plt.title("Trajectory comparison (default parameters)")
plt.xlabel("x [m]"); plt.ylabel("y [m]")
plt.grid(True, alpha=0.3)
plt.tight_layout()
plt.savefig('results/plots/00_trajectory_comparison.png', dpi=150, bbox_inches='tight')
print("\nSaved: results/plots/00_trajectory_comparison.png")

plt.figure(figsize=(10, 4))
plt.plot(pp_cte, 'b-',           label="Pure Pursuit")
plt.plot(st_cte, color='orange', label="Stanley")
plt.legend()
plt.title("Cross-track error |CTE| over time")
plt.xlabel("Simulation step"); plt.ylabel("|CTE| [m]")
plt.grid(True, alpha=0.3)
plt.tight_layout()
plt.savefig('results/plots/00_cte_comparison.png', dpi=150, bbox_inches='tight')
print("Saved: results/plots/00_cte_comparison.png")



# 8. ANIMATION (saved to disk)

fig, ax = plt.subplots(figsize=(10, 6))
ax.plot(x_path, y_path, 'k--', label="Reference path", linewidth=1.5)
pp_line, = ax.plot([], [], 'b-',           label="Pure Pursuit", linewidth=2)
st_line, = ax.plot([], [], color='orange', label="Stanley",      linewidth=2)
pp_dot,  = ax.plot([], [], 'bo', markersize=10)
st_dot,  = ax.plot([], [], 'o', color='orange', markersize=10)

ax.legend(loc='upper right')
ax.set_aspect("equal")
ax.set_xlim(min(x_path) - 5, max(x_path) + 5)
ax.set_ylim(min(y_path) - 5, max(y_path) + 5)
ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
ax.set_title("Pure Pursuit vs Stanley - live tracking")
ax.grid(True, alpha=0.3)

n_frames = max(len(pp_x), len(st_x))

def init():
    pp_line.set_data([], [])
    st_line.set_data([], [])
    pp_dot.set_data([], [])
    st_dot.set_data([], [])
    return pp_line, st_line, pp_dot, st_dot

def update(frame):
    pp_f = min(frame, len(pp_x) - 1)
    st_f = min(frame, len(st_x) - 1)
    pp_line.set_data(pp_x[:pp_f+1], pp_y[:pp_f+1])
    st_line.set_data(st_x[:st_f+1], st_y[:st_f+1])
    pp_dot.set_data([pp_x[pp_f]],  [pp_y[pp_f]])
    st_dot.set_data([st_x[st_f]],  [st_y[st_f]])
    return pp_line, st_line, pp_dot, st_dot

ani = FuncAnimation(fig, update, frames=n_frames,
                    init_func=init, interval=50,
                    blit=False, repeat=False)

print("\nSaving animation (this takes 30-60 seconds)...")
ani.save('results/animation/comparison.gif', writer='pillow', fps=20)
print("Saved: results/animation/comparison.gif")



# 9. PARAMETER SWEEP

print("\n" + "=" * 60)
print("PARAMETER SWEEP")
print("=" * 60)

def run_sweep(controller, param_name, param_values, global_setter):
    """Run simulate() multiple times, varying one parameter."""
    results = []
    print(f"\n>>> Sweeping {controller} over {param_name}")
    for val in param_values:
        global_setter(val)
        tx, ty, cte, head = simulate(controller)
        row = {
            'controller':    controller,
            param_name:      val,
            'mean_cte':      cte.mean(),
            'max_cte':       cte.max(),
            'rms_cte':       np.sqrt((cte**2).mean()),
            'mean_head_deg': np.degrees(head.mean()),
            'max_head_deg':  np.degrees(head.max()),
            'steps':         len(cte),
            'traj_x':        tx,
            'traj_y':        ty,
            'cte_series':    cte,
        }
        results.append(row)
        print(f"   {param_name}={val:<5}  mean_CTE={row['mean_cte']:.3f}  "
              f"max_CTE={row['max_cte']:.3f}  RMS={row['rms_cte']:.3f}  "
              f"steps={row['steps']}")
    return results


def set_lookahead(val):
    global lookahead
    lookahead = val

def set_k_stanley(val):
    global k_stanley
    k_stanley = val


lookahead_values = [1.5, 2.5, 3.5, 5.0, 7.0]
k_stanley_values = [0.1, 0.5, 1.0, 2.0, 3.0]

pp_results = run_sweep('pure',    'lookahead', lookahead_values, set_lookahead)
st_results = run_sweep('stanley', 'k_stanley', k_stanley_values, set_k_stanley)


# Save CSV files (without the heavy trajectory arrays)
def to_dataframe(results):
    return pd.DataFrame([
        {k: v for k, v in r.items() if k not in ('traj_x', 'traj_y', 'cte_series')}
        for r in results
    ])

pp_df = to_dataframe(pp_results)
st_df = to_dataframe(st_results)

pp_df.to_csv('results/data/pure_pursuit_sweep.csv', index=False)
st_df.to_csv('results/data/stanley_sweep.csv',      index=False)
print("\nSaved: results/data/pure_pursuit_sweep.csv")
print("Saved: results/data/stanley_sweep.csv")

print("\n=== Pure Pursuit Sweep ===")
print(pp_df.to_string(index=False))
print("\n=== Stanley Sweep ===")
print(st_df.to_string(index=False))



# 10. SENSITIVITY PLOTS


# Plot 1 - sensitivity curves
fig, axes = plt.subplots(1, 2, figsize=(14, 5))
ax = axes[0]
ax.plot(pp_df['lookahead'], pp_df['mean_cte'], 'o-', label='Mean CTE', linewidth=2)
ax.plot(pp_df['lookahead'], pp_df['rms_cte'],  's-', label='RMS CTE',  linewidth=2)
ax.plot(pp_df['lookahead'], pp_df['max_cte'],  '^-', label='Max CTE',  linewidth=2)
ax.set_xlabel('Lookahead distance [m]')
ax.set_ylabel('Cross-track error [m]')
ax.set_title('Pure Pursuit - sensitivity to lookahead distance')
ax.legend(); ax.grid(True, alpha=0.3)

ax = axes[1]
ax.plot(st_df['k_stanley'], st_df['mean_cte'], 'o-', color='C1', label='Mean CTE', linewidth=2)
ax.plot(st_df['k_stanley'], st_df['rms_cte'],  's-', color='C2', label='RMS CTE',  linewidth=2)
ax.plot(st_df['k_stanley'], st_df['max_cte'],  '^-', color='C3', label='Max CTE',  linewidth=2)
ax.set_xlabel('Stanley gain k')
ax.set_ylabel('Cross-track error [m]')
ax.set_title('Stanley - sensitivity to gain k')
ax.legend(); ax.grid(True, alpha=0.3)

plt.tight_layout()
plt.savefig('results/plots/01_sensitivity.png', dpi=150, bbox_inches='tight')
print("\nSaved: results/plots/01_sensitivity.png")


# Plot 2 - Pure Pursuit trajectories
fig, ax = plt.subplots(figsize=(12, 5))
ax.plot(x_path, y_path, 'k--', label='Reference path', linewidth=1.5)
colors = plt.cm.viridis(np.linspace(0.2, 0.9, len(pp_results)))
for r, c in zip(pp_results, colors):
    ax.plot(r['traj_x'], r['traj_y'], color=c,
            label=f"L_d = {r['lookahead']} m", linewidth=1.8)
ax.set_aspect('equal')
ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
ax.set_title('Pure Pursuit - trajectory comparison across lookahead values')
ax.legend(loc='upper right')
ax.grid(True, alpha=0.3)
plt.tight_layout()
plt.savefig('results/plots/02_pp_trajectories.png', dpi=150, bbox_inches='tight')
print("Saved: results/plots/02_pp_trajectories.png")


# Plot 3 - Stanley trajectories
fig, ax = plt.subplots(figsize=(12, 5))
ax.plot(x_path, y_path, 'k--', label='Reference path', linewidth=1.5)
colors = plt.cm.plasma(np.linspace(0.2, 0.9, len(st_results)))
for r, c in zip(st_results, colors):
    ax.plot(r['traj_x'], r['traj_y'], color=c,
            label=f"k = {r['k_stanley']}", linewidth=1.8)
ax.set_aspect('equal')
ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
ax.set_title('Stanley - trajectory comparison across gain values')
ax.legend(loc='upper right')
ax.grid(True, alpha=0.3)
plt.tight_layout()
plt.savefig('results/plots/03_stanley_trajectories.png', dpi=150, bbox_inches='tight')
print("Saved: results/plots/03_stanley_trajectories.png")


# Plot 4 - CTE over time
fig, axes = plt.subplots(1, 2, figsize=(14, 5))
ax = axes[0]
colors = plt.cm.viridis(np.linspace(0.2, 0.9, len(pp_results)))
for r, c in zip(pp_results, colors):
    ax.plot(r['cte_series'], color=c, label=f"L_d = {r['lookahead']} m", linewidth=1.5)
ax.set_xlabel('Simulation step'); ax.set_ylabel('|CTE| [m]')
ax.set_title('Pure Pursuit - CTE over time')
ax.legend(); ax.grid(True, alpha=0.3)

ax = axes[1]
colors = plt.cm.plasma(np.linspace(0.2, 0.9, len(st_results)))
for r, c in zip(st_results, colors):
    ax.plot(r['cte_series'], color=c, label=f"k = {r['k_stanley']}", linewidth=1.5)
ax.set_xlabel('Simulation step'); ax.set_ylabel('|CTE| [m]')
ax.set_title('Stanley - CTE over time')
ax.legend(); ax.grid(True, alpha=0.3)

plt.tight_layout()
plt.savefig('results/plots/04_cte_over_time.png', dpi=150, bbox_inches='tight')
print("Saved: results/plots/04_cte_over_time.png")


# Plot 5 - CTE distribution box plots
fig, axes = plt.subplots(1, 2, figsize=(14, 5))
ax = axes[0]
ax.boxplot([r['cte_series'] for r in pp_results],
           labels=[f"{r['lookahead']}" for r in pp_results])
ax.set_xlabel('Lookahead [m]'); ax.set_ylabel('|CTE| [m]')
ax.set_title('Pure Pursuit - CTE distribution')
ax.grid(True, alpha=0.3)

ax = axes[1]
ax.boxplot([r['cte_series'] for r in st_results],
           labels=[f"{r['k_stanley']}" for r in st_results])
ax.set_xlabel('Stanley gain k'); ax.set_ylabel('|CTE| [m]')
ax.set_title('Stanley - CTE distribution')
ax.grid(True, alpha=0.3)

plt.tight_layout()
plt.savefig('results/plots/05_boxplots.png', dpi=150, bbox_inches='tight')
print("Saved: results/plots/05_boxplots.png")



# 11. BEST CONFIGURATIONS

print("\n" + "=" * 60)
print("BEST CONFIGURATIONS (lowest mean CTE)")
print("=" * 60)
best_pp = pp_df.loc[pp_df['mean_cte'].idxmin()]
best_st = st_df.loc[st_df['mean_cte'].idxmin()]
print(f"\nPure Pursuit best: L_d = {best_pp['lookahead']} m  ->  mean CTE = {best_pp['mean_cte']:.3f} m")
print(f"Stanley best:      k   = {best_st['k_stanley']}     ->  mean CTE = {best_st['mean_cte']:.3f} m")

print("\n" + "=" * 60)
print("ALL OUTPUTS SAVED TO: ./results/")
print("=" * 60)
print("  results/plots/      - 7 PNG figures")
print("  results/data/       - 2 CSV files")
print("  results/animation/  - comparison.gif")

plt.show()
