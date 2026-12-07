"""ST3: python -m stretch.calib_coverage; needs opencv-python-headless."""
import json
from pathlib import Path

import cv2
import matplotlib.pyplot as plt
import numpy as np


SIZE = (1280, 720)
K = np.array([[820., 0., 640.], [0., 800., 360.], [0., 0., 1.]])
DIST = np.array([-0.28, 0.16, 0., 0., 0.])
NOISE_PX = 0.4
TRIALS = 24


def board():
    xy = np.indices((9, 6)).reshape(2, -1).T.astype(np.float32)
    xy = (xy - xy.mean(axis=0)) * 0.028
    return np.column_stack((xy, np.zeros(len(xy), dtype=np.float32)))


def pixels(points, rotations, translations, K, D):
    return np.stack([cv2.projectPoints(points, r, t, K, D)[0][:, 0]
                     for r, t in zip(rotations, translations)])


def simulate(seed):
    rng = np.random.default_rng(seed)
    points = board()
    centers = np.array([(x, y) for y in (-0.26, 0., 0.26) for x in (-0.54, -0.18, 0.18, 0.54)])
    rotations = rng.uniform([-0.42, -0.42, -0.12], [0.42, 0.42, 0.12], (len(centers), 3))
    depths = rng.uniform(0.83, 1.01, len(centers))
    central = rng.uniform(-0.04, 0.04, centers.shape)
    noise = rng.normal(0, NOISE_PX, (len(centers), len(points), 2))
    flags = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3

    held_centers = np.array([(x, y) for y in (-0.24, 0.24) for x in (-0.51, 0., 0.51)])
    held_depths = np.full(len(held_centers), 0.9)
    held_t = np.column_stack((held_centers * held_depths[:, None], held_depths))
    held_r = np.tile([0.13, -0.19, 0.07], (len(held_centers), 1))
    held_truth = pixels(points, held_r, held_t, K, DIST)
    results, training = {}, {}
    for name, xy in (("center", central), ("wide", centers)):
        translations = np.column_stack((xy * depths[:, None], depths))
        ideal = pixels(points, rotations, translations, K, DIST)
        observed = (ideal + noise).astype(np.float32)
        if not ((observed >= 0) & (observed < SIZE)).all():
            raise ValueError(f"A training corner left the image: {name}, seed {seed}")
        train_rms, K_fit, d_fit, _, _ = cv2.calibrateCamera([points] * len(observed), list(observed), SIZE,
                                                           None, None, flags=flags)
        fitted = pixels(points, held_r, held_t, K_fit, d_fit)
        delta = K_fit.diagonal()[:2] - K.diagonal()[:2]
        hull = cv2.convexHull(observed.reshape(-1, 2))
        results[name] = {"rms_train_px": float(train_rms), "fx_px": float(K_fit[0, 0]), "fy_px": float(K_fit[1, 1]),
                         "focal_mean_absolute_error_px": float(np.mean(abs(delta))),
                         "rms_holdout_known_pose_px": float(np.sqrt(np.mean(np.sum((fitted - held_truth)**2, axis=-1)))),
                         "corner_hull_fraction": float(cv2.contourArea(hull) / np.prod(SIZE))}
        training[name] = observed
    return results, training


def main():
    runs = []
    for seed in range(TRIALS):
        result, training = simulate(seed)
        if seed == 0:
            example = training
        runs.append({"seed": seed, **result})
    metrics = ("rms_train_px", "focal_mean_absolute_error_px", "rms_holdout_known_pose_px", "corner_hull_fraction")
    summary = {name: {key: float(np.median([row[name][key] for row in runs])) for key in metrics}
               for name in ("center", "wide")}
    wins = {key: sum(row["wide"][key] < row["center"][key] for row in runs) for key in metrics[1:3]}
    out = Path("results")
    payload = {"trials": TRIALS, "views_per_calibration": 12, "true_fx_px": K[0, 0], "true_fy_px": K[1, 1],
               "noise_sigma_px": NOISE_PX, "wide_wins": wins, "median": summary, "runs": runs,
               "opencv_version": cv2.__version__}
    (out / "stretch_ST3.json").write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")
    fig, axes = plt.subplot_mosaic([['a', 'a', 'a', 'b', 'b', 'b'], ['c', 'c', 'd', 'd', 'e', 'e']],
                                   layout="constrained", figsize=(9, 6))
    names = ("center", "wide")
    for panel, name in zip("ab", names):
        corners = example[name].reshape(-1, 2)
        axes[panel].scatter(*corners.T, s=3)
        axes[panel].set(xlim=(0, SIZE[0]), ylim=(SIZE[1], 0), aspect="equal", title=f"{name}: example corner coverage")
    labels = ("Training RMS (px)", "Focal length MAE (px)", "Held-out RMS (px)")
    for panel, key, label in zip("cde", metrics[:3], labels):
        ax = axes[panel]
        ax.boxplot([[row[name][key] for row in runs] for name in names])
        ax.set(xticks=[1, 2], xticklabels=names, ylabel=label)
    fig.savefig(out / "stretch_ST3_coverage.png", dpi=160)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
