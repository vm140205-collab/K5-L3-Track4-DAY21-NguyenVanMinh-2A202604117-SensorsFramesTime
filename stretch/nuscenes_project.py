"""ST1: python -m stretch.nuscenes_project /path/to/extracted/nuScenes."""
import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from starter.camera import project
from starter.frames import inv_T, make_T, transform


def pose(record):
    """nuScenes quaternions are [w, x, y, z]."""
    q = np.asarray(record["rotation"], float)
    w, x, y, z = q / np.linalg.norm(q)
    R = [[1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
         [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
         [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)]]
    return make_T(R, record["translation"])


def compare(points, K, T_E_L, T_E_C, T_W_EL, T_W_EC, width, height):
    T_C_E = inv_T(T_E_C)
    # Baseline treats the camera as if mounted on the ego pose at LiDAR time.
    a, oka = project(K, transform(T_C_E @ T_E_L, points))
    b, okb = project(K, transform(T_C_E @ inv_T(T_W_EC) @ T_W_EL @ T_E_L, points))
    limit = np.array([width, height])
    common = oka & okb & ((a >= 0) & (a < limit) & (b >= 0) & (b < limit)).all(axis=1)
    return np.linalg.norm(a[common] - b[common], axis=1)


def run(root):
    database = root / "v1.0-mini"

    def table(name):
        return json.loads((database / f"{name}.json").read_text())

    scene = sorted(table("scene"), key=lambda row: row["name"])
    by_scene = {s["token"]: [] for s in scene}
    samples = {row["token"]: row for row in table("sample")}
    for row in samples.values():
        by_scene[row["scene_token"]].append(row)
    records = {name: {r["token"]: r for r in table(name)}
               for name in ("sensor", "calibrated_sensor", "ego_pose")}
    keyframes = {}
    sweeps = {}
    for row in table("sample_data"):
        cal = records["calibrated_sensor"][row["calibrated_sensor_token"]]
        channel = records["sensor"][cal["sensor_token"]]["channel"]
        sample_token = row["sample_token"]
        if channel == "LIDAR_TOP":
            sweeps.setdefault(samples[sample_token]["scene_token"], []).append(row)
        if row["is_key_frame"] and channel in {"LIDAR_TOP", "CAM_FRONT"}:
            keyframes[sample_token, channel] = row

    rows = []
    all_shifts = []
    # Five evenly spaced keyframes on each of the first two scenes by name.
    for s in scene[:2]:
        sequence = sorted(by_scene[s["token"]], key=lambda row: row["timestamp"])
        lidar_sweeps = sorted(sweeps[s["token"]], key=lambda row: row["timestamp"])
        t_sweeps = np.array([r["timestamp"] for r in lidar_sweeps]) / 1e6
        positions = np.array([records["ego_pose"][r["ego_pose_token"]]["translation"] for r in lidar_sweeps])
        for idx in np.linspace(0, len(sequence) - 1, 5).round().astype(int):
            token = sequence[idx]["token"]
            L, C = (keyframes[token, ch] for ch in ("LIDAR_TOP", "CAM_FRONT"))
            CL, CC = (records["calibrated_sensor"][r["calibrated_sensor_token"]] for r in (L, C))
            WL, WC = (records["ego_pose"][r["ego_pose_token"]] for r in (L, C))
            points = np.fromfile(root / L["filename"], dtype="<f4").reshape(-1, 5)[:, :3]
            if not (root / C["filename"]).is_file():
                raise FileNotFoundError(root / C["filename"])
            shifts = compare(points, np.asarray(CC["camera_intrinsic"]), pose(CL), pose(CC),
                             pose(WL), pose(WC), C["width"], C["height"])
            if not shifts.size:
                raise ValueError(f"No common in-image points for {token}")
            t = L["timestamp"] / 1e6
            a, b = np.clip([t - 0.25, t + 0.25], t_sweeps[0], t_sweeps[-1])
            xy = np.array([np.interp([a, b], t_sweeps, axis) for axis in positions[:, :2].T])
            speed = np.linalg.norm(xy[:, 1] - xy[:, 0]) / (b - a)
            rows.append({"scene": s["name"], "sample_token": token, "speed_m_s": float(speed),
                         "camera_minus_lidar_ms": (C["timestamp"] - L["timestamp"]) / 1000,
                         "common_points": len(shifts), "median_shift_px": float(np.median(shifts))})
            all_shifts.append(shifts)
    if len(rows) != 10 or len({row["sample_token"] for row in rows}) != 10:
        raise ValueError("Expected ten distinct sample tokens")
    return {"dataset": "nuScenes v1.0-mini", "samples": rows,
            "median_of_sample_medians_px": float(np.median([r["median_shift_px"] for r in rows])),
            "pooled_median_shift_px": float(np.median(np.concatenate(all_shifts)))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataroot", type=Path)
    parser.add_argument("--out", type=Path, default=Path("results"))
    args = parser.parse_args()
    result = run(args.dataroot)
    args.out.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(layout="constrained")
    for scene in sorted({r["scene"] for r in result["samples"]}):
        rows = [r for r in result["samples"] if r["scene"] == scene]
        ax.scatter([r["speed_m_s"] for r in rows], [r["median_shift_px"] for r in rows], label=scene)
    ax.set(xlabel="Ego speed (m/s)", ylabel="Median projection difference (px)")
    ax.legend()
    fig.savefig(args.out / "stretch_ST1_speed.png", dpi=160)
    (args.out / "stretch_ST1.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(f"10 nuScenes samples; median of per-sample medians: {result['median_of_sample_medians_px']:.3f} px")


if __name__ == "__main__":
    main()
