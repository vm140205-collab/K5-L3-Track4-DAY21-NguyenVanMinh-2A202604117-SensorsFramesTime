"""ST2: python -m stretch.xcorr_offset (no camera in either fit)."""
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from lib.io import load_log
from lib.poles import scan_centers


def angular_intervals(log, method):
    lidar = log.lidar
    stamps = lidar["scan_stamp"]
    start, end = log.segment("S3")
    rows = []
    if method == "poles":
        centers = scan_centers(lidar, log.calib["pole_radius"])
        ids, scans = centers["pole_id"], centers["scan_id"]
        xy = centers["c_L"][:, :2]
        times = stamps[scans] + centers["t_rel"]
        angles = np.arctan2(xy[:, 1], xy[:, 0])
        for pole in np.unique(ids):
            idx = np.flatnonzero(ids == pole)
            rows.extend((times[i], times[j], -change)
                        for i, j, change in zip(idx[:-1], idx[1:], np.diff(np.unwrap(angles[idx])))
                        if scans[j] == scans[i] + 1)
    elif method == "wall":
        observations = []
        points = lidar["points"]
        wall = lidar["label"] == 0
        for s in np.flatnonzero((stamps >= start - 0.8) & (stamps <= end + 0.8)):
            p = points[wall & (lidar["scan_id"] == s)]
            if len(p) < 20:
                continue
            xy = p[:, :2] - p[:, :2].mean(axis=0)
            direction = np.linalg.svd(xy, full_matrices=False)[2][0]
            observations.append((s, stamps[s] + p[:, 3].mean(), np.arctan2(direction[1], direction[0])))
        # Undirected lines are periodic in pi, not in 2*pi.
        angles = np.unwrap(2 * np.asarray([r[2] for r in observations])) / 2
        rows.extend((a[1], b[1], -change)
                    for a, b, change in zip(observations[:-1], observations[1:], np.diff(angles))
                    if b[0] == a[0] + 1)
    else:
        raise ValueError(method)
    lo, hi, change = np.asarray(rows).reshape(-1, 3).T
    midpoint = (lo + hi) / 2
    # Include the ramps around S3; a constant yaw rate has no time-delay signature.
    min_odom, max_odom = log.odom["t"][[0, -1]]
    use = (midpoint >= start - 0.7) & (midpoint <= end + 0.7) & (hi > lo)
    use &= (lo - 0.250 >= min_odom) & (hi + 0.050 <= max_odom)
    return lo[use], hi[use], change[use] / (hi[use] - lo[use])


def correlate(log, method):
    lo, hi, measured = angular_intervals(log, method)
    if len(lo) < 4 or np.std(measured) < 1e-3:
        raise ValueError(f"{method}: too little rotational variation to estimate a lag")
    grid_ms = np.arange(-50.0, 250.01, 0.5)
    lag = grid_ms[:, None] / 1000
    t, yaw = log.odom["t"], np.unwrap(log.odom["yaw"])
    expected = (np.interp(hi - lag, t, yaw) - np.interp(lo - lag, t, yaw)) / (hi - lo)
    ref = expected - expected.mean(axis=1, keepdims=True)
    y = measured - measured.mean()
    denom = np.linalg.norm(ref, axis=1) * np.linalg.norm(y)
    scores = np.divide(ref @ y, denom, out=np.full(len(lag), -1.0), where=denom > 0)
    idx = int(np.argmax(scores))
    return {"lag_ms": float(grid_ms[idx]), "peak_correlation": float(scores[idx]),
            "interval_count": len(lo), "rate_rmse_rad_s": float(np.sqrt(np.mean((measured - expected[idx])**2))),
            "grid_ms": grid_ms.tolist(), "correlation": scores.tolist()}


def main():
    log = load_log()
    methods = {name: correlate(log, name) for name in ("poles", "wall")}
    selected = max(methods, key=lambda name: methods[name]["peak_correlation"])
    out = Path("results")
    # Read the camera-based result only after selecting the LiDAR-only estimator.
    reference = json.loads((out / "cp5_time.json").read_text())["tau_ms"]
    tau = methods[selected]["lag_ms"]
    result = {"selected_method": selected, "tau_ms": tau, "camera_reference_ms": reference,
              "difference_ms": tau - reference, "methods": methods}
    (out / "stretch_ST2.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    fig, ax = plt.subplots(layout="constrained")
    for name, row in methods.items():
        ax.plot(row["grid_ms"], row["correlation"], label=name)
    ax.axvline(reference, color="0.4", linestyle="--", label="camera reference (not fitted)")
    ax.set(xlabel="LiDAR lag (ms)", ylabel="Normalized yaw-rate correlation")
    ax.legend()
    fig.savefig(out / "stretch_ST2_xcorr.png", dpi=160)
    print(f"{selected}: {tau:.1f} ms; camera reference: {reference:.1f} ms")


if __name__ == "__main__":
    main()
