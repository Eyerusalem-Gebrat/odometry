#!/usr/bin/env bash
# Evaluate RKO-LIO trajectories against ground truth (parking_tum.txt) using evo.
# Non-overwriting: creates a new timestamped folder results/eval_<YYYYMMDD_HHMMSS>/ each run.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
VENV="${HOME}/odom-venv"
GT_FILE="$REPO_DIR/gt/parking_tum.txt"
RESULTS_DIR="$REPO_DIR/results"
STAMP="$(date +%Y%m%d_%H%M%S)"
EVAL_DIR="$RESULTS_DIR/eval_${STAMP}"

mkdir -p "$EVAL_DIR"

if [ ! -f "$GT_FILE" ]; then
  echo "ERROR: Ground truth not found at $GT_FILE" >&2
  exit 1
fi

if [ ! -x "$VENV/bin/evo_ape" ]; then
  echo "ERROR: evo_ape not found in $VENV/bin" >&2
  exit 1
fi

# Collect one latest run directory per voxel size (or explicit arg if passed)
"$VENV/bin/python3" - "$REPO_DIR" "$EVAL_DIR" "$GT_FILE" "$@" << 'PYEOF'
import json
import os
import re
import subprocess
import sys
import zipfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

repo_dir = Path(sys.argv[1])
eval_dir = Path(sys.argv[2])
gt_file = Path(sys.argv[3])
explicit_dirs = [Path(p) for p in sys.argv[4:]]

results_dir = repo_dir / "results"
evo_ape = Path.home() / "odom-venv/bin/evo_ape"
evo_rpe = Path.home() / "odom-venv/bin/evo_rpe"

def find_tum(run_dir: Path):
    cands = sorted(run_dir.glob("*tum*.txt")) + sorted(run_dir.glob("*traj*.txt")) + sorted(run_dir.glob("*.txt"))
    for c in cands:
        if c.name == "runtime_seconds.txt":
            continue
        # Verify at least 1 line has 8 numeric columns
        try:
            with c.open() as f:
                for line in f:
                    line = line.strip()
                    if not line or line.startswith("#"):
                        continue
                    parts = line.split()
                    if len(parts) == 8:
                        [float(x) for x in parts]
                        return c
                    break
        except Exception:
            continue
    return None

def load_tum(path: Path):
    rows = []
    with path.open() as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) == 8:
                rows.append([float(x) for x in parts])
    return np.array(rows, dtype=np.float64)

def kitti_rpe_pct(gt_aligned, est_aligned, segments=(1, 2, 5, 10, 20, 50, 100)):
    """KITTI-style average translational RPE (%) over segment lengths (matches RKO-LIO paper Sec. IV-A)."""
    # Cumulative arc length along GT
    pos_gt = gt_aligned[:, :3, 3]
    diffs = np.linalg.norm(np.diff(pos_gt, axis=0), axis=1)
    dist = np.concatenate([[0.0], np.cumsum(diffs)])
    errors_pct = []
    per_seg = {}
    for L in segments:
        seg_errs = []
        j = 0
        for i in range(len(dist)):
            target = dist[i] + L
            while j < len(dist) and dist[j] < target:
                j += 1
            if j >= len(dist):
                break
            d_gt = np.linalg.inv(gt_aligned[i]) @ gt_aligned[j]
            d_est = np.linalg.inv(est_aligned[i]) @ est_aligned[j]
            d_err = np.linalg.inv(d_gt) @ d_est
            t_err = np.linalg.norm(d_err[:3, 3])
            seg_errs.append(100.0 * t_err / L)
        if seg_errs:
            m = float(np.mean(seg_errs))
            per_seg[str(L)] = m
            errors_pct.append(m)
    return float(np.mean(errors_pct)) if errors_pct else float("nan"), per_seg

def quat_to_mat(qx, qy, qz, qw, tx, ty, tz):
    n = np.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    qx, qy, qz, qw = qx/n, qy/n, qz/n, qw/n
    R = np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [tx, ty, tz]
    return T

def umeyama_se3(src, dst):
    """Rigid SE(3) alignment (no scale): dst ~ R @ src + t."""
    ms = src.mean(axis=0)
    md = dst.mean(axis=0)
    S = (src - ms).T @ (dst - md) / len(src)
    U, _, Vt = np.linalg.svd(S)
    d = np.sign(np.linalg.det(U @ Vt))
    D = np.diag([1.0, 1.0, d])
    R = Vt.T @ D @ U.T
    t = md - R @ ms
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T

if explicit_dirs:
    selected = []
    for d in explicit_dirs:
        m = re.search(r"voxel_([0-9.]+)", d.name)
        v = m.group(1) if m else d.name
        selected.append((v, d))
else:
    by_voxel = {}
    for d in sorted(results_dir.iterdir()):
        if not d.is_dir():
            continue
        m = re.match(r"park_voxel_([0-9.]+)_", d.name)
        if not m:
            continue
        if find_tum(d) is None:
            continue
        by_voxel[m.group(1)] = d
    selected = sorted(by_voxel.items(), key=lambda x: float(x[0]))

if not selected:
    print("ERROR: No completed RKO-LIO run folders found in", results_dir, file=sys.stderr)
    sys.exit(1)

gt_arr = load_tum(gt_file)
print(f"Loaded GT: {gt_file} ({len(gt_arr)} poses, t=[{gt_arr[0,0]:.3f}, {gt_arr[-1,0]:.3f}])")

summary = []
for voxel, run_dir in selected:
    tum_file = find_tum(run_dir)
    est_arr = load_tum(tum_file)
    rt_file = run_dir / "runtime_seconds.txt"
    runtime_s = float(rt_file.read_text().strip()) if rt_file.exists() else None

    print(f"\n=== voxel_size={voxel} | dir={run_dir.name} | traj={tum_file.name} ({len(est_arr)} poses) ===")
    print(f"  EST t=[{est_arr[0,0]:.3f}, {est_arr[-1,0]:.3f}]")
    ov_start = max(gt_arr[0,0], est_arr[0,0])
    ov_end = min(gt_arr[-1,0], est_arr[-1,0])
    print(f"  Overlap t=[{ov_start:.3f}, {ov_end:.3f}] ({ov_end - ov_start:.3f} s)")

    tag = f"voxel_{voxel}"
    ape_zip = eval_dir / f"ape_{tag}.zip"
    rpe_zip = eval_dir / f"rpe_10m_{tag}.zip"
    ape_plot = eval_dir / f"ape_{tag}.png"
    rpe_plot = eval_dir / f"rpe_10m_{tag}.png"

    # ATE: SE(3) alignment (-a), NO scale correction (no -s)
    ape_cmd = [
        str(evo_ape), "tum", str(gt_file), str(tum_file),
        "-a", "--t_max_diff", "0.1",
        "--save_results", str(ape_zip),
        "--save_plot", str(ape_plot),
    ]
    ape_out = subprocess.run(ape_cmd, capture_output=True, text=True, check=True).stdout
    (eval_dir / f"ape_{tag}.txt").write_text(ape_out)
    print(ape_out.strip())

    # RPE over fixed distance delta=10 m (SE(3) aligned, no scale)
    rpe_cmd = [
        str(evo_rpe), "tum", str(gt_file), str(tum_file),
        "-a", "--t_max_diff", "0.1",
        "--delta", "10", "--delta_unit", "m",
        "--pose_relation", "trans_part",
        "--save_results", str(rpe_zip),
        "--save_plot", str(rpe_plot),
    ]
    rpe_out = subprocess.run(rpe_cmd, capture_output=True, text=True, check=True).stdout
    (eval_dir / f"rpe_10m_{tag}.txt").write_text(rpe_out)
    print(rpe_out.strip())

    with zipfile.ZipFile(ape_zip) as zf:
        ape_stats = json.loads(zf.read("stats.json"))
    with zipfile.ZipFile(rpe_zip) as zf:
        rpe_stats = json.loads(zf.read("stats.json"))

    # Also compute KITTI-style multi-segment RPE (%) [1, 2, 5, 10, 20, 50, 100] m
    # Associate nearest GT pose within 0.1 s
    gt_t = gt_arr[:, 0]
    gt_poses, est_poses = [], []
    for row in est_arr:
        idx = int(np.searchsorted(gt_t, row[0]))
        best_i, best_dt = None, 0.1
        for k in (idx - 1, idx):
            if 0 <= k < len(gt_t):
                dt = abs(gt_t[k] - row[0])
                if dt < best_dt:
                    best_dt = dt
                    best_i = k
        if best_i is not None:
            g = gt_arr[best_i]
            gt_poses.append(quat_to_mat(g[4], g[5], g[6], g[7], g[1], g[2], g[3]))
            est_poses.append(quat_to_mat(row[4], row[5], row[6], row[7], row[1], row[2], row[3]))
    gt_poses = np.array(gt_poses)
    est_poses = np.array(est_poses)
    T_align = umeyama_se3(est_poses[:, :3, 3], gt_poses[:, :3, 3])
    est_aligned = np.einsum("ij,njk->nik", T_align, est_poses)
    kitti_pct, kitti_per_seg = kitti_rpe_pct(gt_poses, est_aligned)

    # Save clean XY trajectory overlay plot
    fig, ax = plt.subplots(figsize=(8, 7))
    ax.plot(gt_poses[:, 0, 3], gt_poses[:, 1, 3], "k--", linewidth=1.8, label="Ground Truth (parking_tum.txt)")
    ax.plot(est_aligned[:, 0, 3], est_aligned[:, 1, 3], "tab:blue", linewidth=1.5, alpha=0.9, label=f"RKO-LIO (voxel_size={voxel} m)")
    ax.scatter([gt_poses[0, 0, 3]], [gt_poses[0, 1, 3]], c="green", s=60, zorder=5, label="Start")
    ax.scatter([gt_poses[-1, 0, 3]], [gt_poses[-1, 1, 3]], c="red", s=60, zorder=5, label="End")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_title(f"Park Sequence: RKO-LIO (voxel={voxel} m) vs Ground Truth\nATE RMSE={ape_stats['rmse']:.3f} m | RPE(10m) RMSE={rpe_stats['rmse']:.3f} m | KITTI RPE={kitti_pct:.2f}%")
    ax.axis("equal")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    traj_plot = eval_dir / f"trajectory_xy_{tag}.png"
    fig.savefig(traj_plot, dpi=150)
    plt.close(fig)

    summary.append({
        "voxel_size": float(voxel),
        "run_dir": run_dir.name,
        "tum_file": tum_file.name,
        "poses_est": int(len(est_arr)),
        "poses_matched": int(len(est_poses)),
        "runtime_s": runtime_s,
        "ate_rmse_m": ape_stats["rmse"],
        "ate_mean_m": ape_stats["mean"],
        "ate_median_m": ape_stats["median"],
        "ate_max_m": ape_stats["max"],
        "rpe_10m_rmse_m": rpe_stats["rmse"],
        "rpe_10m_mean_m": rpe_stats["mean"],
        "rpe_10m_pct": 100.0 * rpe_stats["rmse"] / 10.0,
        "kitti_rpe_pct": kitti_pct,
        "kitti_rpe_per_seg_pct": kitti_per_seg,
    })

(eval_dir / "summary.json").write_text(json.dumps(summary, indent=2))

# Write markdown table
lines = [
    "# Evaluation Summary",
    "",
    "| voxel_size (m) | Matched Poses | ATE RMSE (m) | ATE Mean (m) | ATE Max (m) | RPE 10 m RMSE (m) | RPE 10 m (%) | KITTI RPE 1-100 m (%) | Runtime (s) |",
    "|---|---|---|---|---|---|---|---|---|",
]
for s in summary:
    rt = f"{s['runtime_s']:.2f}" if s["runtime_s"] is not None else "n/a"
    lines.append(
        f"| {s['voxel_size']:.1f} | {s['poses_matched']} | {s['ate_rmse_m']:.4f} | {s['ate_mean_m']:.4f} | {s['ate_max_m']:.4f} | {s['rpe_10m_rmse_m']:.4f} | {s['rpe_10m_pct']:.2f}% | {s['kitti_rpe_pct']:.2f}% | {rt} |"
    )
lines.append("")
lines.append("Reference from RKO-LIO paper (arXiv:2509.06593v2, Table III, p. 6): ATE `0.23 m`, RPE `1.80 %` (KITTI average over 1, 2, 5, 10, 20, 50, 100 m).")
(eval_dir / "summary_table.md").write_text("\n".join(lines) + "\n")
print("\n" + "\n".join(lines))

# Comparison bar chart if multiple voxel sizes
if len(summary) > 1:
    vs = [str(s["voxel_size"]) for s in summary]
    fig, axes = plt.subplots(1, 3, figsize=(12, 4))
    axes[0].bar(vs, [s["ate_rmse_m"] for s in summary], color="tab:blue")
    axes[0].axhline(0.23, color="r", linestyle="--", label="Paper (0.23 m)")
    axes[0].set_title("ATE RMSE [m]")
    axes[0].set_xlabel("voxel_size [m]")
    axes[0].legend()
    axes[0].grid(axis="y", alpha=0.3)

    axes[1].bar(vs, [s["kitti_rpe_pct"] for s in summary], color="tab:orange")
    axes[1].axhline(1.80, color="r", linestyle="--", label="Paper (1.80%)")
    axes[1].set_title("KITTI RPE [%]")
    axes[1].set_xlabel("voxel_size [m]")
    axes[1].legend()
    axes[1].grid(axis="y", alpha=0.3)

    rts = [s["runtime_s"] if s["runtime_s"] is not None else 0 for s in summary]
    axes[2].bar(vs, rts, color="tab:green")
    axes[2].set_title("Runtime [s]")
    axes[2].set_xlabel("voxel_size [m]")
    axes[2].grid(axis="y", alpha=0.3)

    fig.tight_layout()
    comp_plot = eval_dir / "voxel_comparison.png"
    fig.savefig(comp_plot, dpi=150)
    plt.close(fig)
    print(f"Saved comparison plot: {comp_plot}")
PYEOF
echo "Evaluation saved to $EVAL_DIR"
