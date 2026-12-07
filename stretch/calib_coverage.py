"""Stretch ST3: RMS tái chiếu thấp chưa chắc calibration đúng (độ phủ bàn cờ).

Xem docs/STRETCH.md. Chạy từ gốc repo:
    .venv/bin/python -m stretch.calib_coverage
"""
from __future__ import annotations

import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from lib.io import LAB, write_json


def _rodrigues_batch(rvecs: np.ndarray) -> np.ndarray:
    """Biến đổi (V, 3) vector xoay Rodrigues thành (V, 3, 3) ma trận xoay."""
    theta = np.linalg.norm(rvecs, axis=1, keepdims=True)
    safe = np.where(theta > 1e-12, theta, 1.0)
    k = np.where(theta > 1e-12, rvecs / safe, 0.0)
    kx, ky, kz = k[:, 0], k[:, 1], k[:, 2]
    z = np.zeros_like(kx)
    K = np.stack([
        np.stack([z, -kz, ky], axis=1),
        np.stack([kz, z, -kx], axis=1),
        np.stack([-ky, kx, z], axis=1),
    ], axis=1)
    th = theta[:, :, None]
    eye = np.eye(3)[None, :, :]
    return eye + np.sin(th) * K + (1.0 - np.cos(th)) * (K @ K)


def _project_views(intr: np.ndarray, rvecs: np.ndarray, tvecs: np.ndarray,
                   obj_pts: np.ndarray) -> np.ndarray:
    """Chiếu bàn cờ (M, 3) qua V góc chụp, trả (V*M, 2)."""
    fx, fy, cx, cy, k1 = intr
    R = _rodrigues_batch(rvecs)  # (V, 3, 3)
    # P[v, m] = R[v] @ obj_pts[m] + tvecs[v]
    P = np.einsum("vij,mj->vmi", R, obj_pts) + tvecs[:, None, :]
    x = P[:, :, 0] / P[:, :, 2]
    y = P[:, :, 1] / P[:, :, 2]
    d = 1.0 + k1 * (x * x + y * y)
    u = fx * x * d + cx
    v = fy * y * d + cy
    return np.stack([u, v], axis=-1).reshape(-1, 2)


def _fit_calib(obs: np.ndarray, r_init: np.ndarray, t_init: np.ndarray,
               obj_pts: np.ndarray, intr_init: np.ndarray) -> tuple[np.ndarray, float]:
    """Tối ưu Levenberg-Marquardt đồng thời (fx, fy, cx, cy, k1) và pose V góc chụp."""
    V = r_init.shape[0]
    theta = np.concatenate([intr_init, r_init.ravel(), t_init.ravel()])

    def resid(p: np.ndarray) -> np.ndarray:
        intr = p[:5]
        rvecs = p[5:5 + 3 * V].reshape(V, 3)
        tvecs = p[5 + 3 * V:].reshape(V, 3)
        return (_project_views(intr, rvecs, tvecs, obj_pts) - obs).ravel()

    lam = 1e-3
    r0 = resid(theta)
    eps = 1e-6
    for _ in range(30):
        J = np.empty((r0.size, theta.size), dtype=float)
        for j in range(theta.size):
            tp = theta.copy()
            tp[j] += eps
            J[:, j] = (resid(tp) - r0) / eps
        H = J.T @ J + lam * np.eye(theta.size)
        step = np.linalg.solve(H, -J.T @ r0)
        r_new = resid(theta + step)
        if np.sum(r_new ** 2) < np.sum(r0 ** 2):
            theta, r0 = theta + step, r_new
            lam = max(lam * 0.3, 1e-9)
            if np.linalg.norm(step) < 1e-6:
                break
        else:
            lam *= 5.0
    rms = float(np.sqrt(np.mean(np.sum(r0.reshape(-1, 2) ** 2, axis=1))))
    return theta[:5], rms


def _generate_poses(rng: np.random.Generator, mode: str, n_views: int = 12) -> tuple[np.ndarray, np.ndarray]:
    """Sinh V góc chụp bàn cờ cho hai chiến lược: 'center' (vùng giữa) và 'full' (phủ đều)."""
    rvecs, tvecs = [], []
    for i in range(n_views):
        if mode == "center":
            r = rng.uniform([-0.08, -0.08, -0.15], [0.08, 0.08, 0.15])
            t = np.array([rng.uniform(-0.12, 0.12), rng.uniform(-0.08, 0.08), rng.uniform(2.2, 2.7)])
        else:
            ang = 2.0 * np.pi * i / n_views
            rad = 0.0 if i < 2 else rng.uniform(0.55, 0.85)
            r = rng.uniform([-0.5, -0.5, -0.4], [0.5, 0.5, 0.4])
            t = np.array([rad * np.cos(ang), 0.55 * rad * np.sin(ang), rng.uniform(1.3, 2.2)])
        rvecs.append(r)
        tvecs.append(t)
    return np.asarray(rvecs, dtype=float), np.asarray(tvecs, dtype=float)


def main() -> None:
    gx, gy = np.meshgrid(np.arange(8) - 3.5, np.arange(6) - 2.5)
    obj_pts = np.column_stack([gx.ravel() * 0.08, gy.ravel() * 0.08, np.zeros(48)])
    intr_true = np.array([800.0, 800.0, 640.0, 360.0, -0.15])
    noise_px = 0.25
    n_trials = 15
    n_views = 12
    rng = np.random.default_rng(0)

    summary = {}
    sample_uv = {}
    trial_data = {}
    for mode in ("center", "full"):
        rmss, fx_errs, fy_errs, k1_errs = [], [], [], []
        for t_idx in range(n_trials):
            r_true, t_true = _generate_poses(rng, mode, n_views)
            uv_clean = _project_views(intr_true, r_true, t_true, obj_pts)
            uv_noisy = uv_clean + rng.normal(0.0, noise_px, uv_clean.shape)
            intr_est, rms = _fit_calib(uv_noisy, r_true, t_true, obj_pts, intr_true.copy())
            rmss.append(rms)
            fx_errs.append(float(abs(intr_est[0] - intr_true[0])))
            fy_errs.append(float(abs(intr_est[1] - intr_true[1])))
            k1_errs.append(float(abs(intr_est[4] - intr_true[4])))
            if t_idx == 0:
                sample_uv[mode] = uv_clean
        trial_data[mode] = {"rms": rmss, "fx_err": fx_errs, "k1_err": k1_errs}
        summary[mode] = {
            "n_trials": n_trials,
            "n_views_per_trial": n_views,
            "noise_std_px": noise_px,
            "reproj_rms_mean_px": float(np.mean(rmss)),
            "fx_err_rmse_px": float(np.sqrt(np.mean(np.square(fx_errs)))),
            "fx_err_max_px": float(np.max(fx_errs)),
            "fy_err_rmse_px": float(np.sqrt(np.mean(np.square(fy_errs)))),
            "k1_err_rmse": float(np.sqrt(np.mean(np.square(k1_errs)))),
        }

    out = {
        "true_intrinsics": {"fx": 800.0, "fy": 800.0, "cx": 640.0, "cy": 360.0, "k1": -0.15},
        "strategies": summary,
    }
    write_json(LAB / "results" / "stretch_ST3.json", out)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 4.4))
    for mode, label, color in (("full", "Phủ đều ảnh", "tab:blue"), ("center", "Chỉ vùng giữa", "tab:orange")):
        uv = sample_uv[mode]
        ax1.scatter(uv[:, 0], uv[:, 1], s=6, alpha=0.55, label=label, color=color)
    ax1.set_xlim(0, 1280)
    ax1.set_ylim(720, 0)
    ax1.set_xlabel("u (px)")
    ax1.set_ylabel("v (px)")
    ax1.set_title("Độ phủ góc bàn cờ (1 lượt mẫu)")
    ax1.grid(True, alpha=0.3)
    ax1.legend()

    for mode, label, color in (("full", "Phủ đều ảnh", "tab:blue"), ("center", "Chỉ vùng giữa", "tab:orange")):
        ax2.scatter(trial_data[mode]["rms"], trial_data[mode]["fx_err"], s=40, alpha=0.85, label=label, color=color)
    ax2.set_xlabel("RMS tái chiếu (px)")
    ax2.set_ylabel("|f̂x − fx_true| (px)")
    ax2.set_title("ST3 · RMS tái chiếu thấp không đảm bảo tiêu cự f đúng")
    ax2.grid(True, alpha=0.3)
    ax2.legend()

    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_st3.png", dpi=150)
    plt.close(fig)
    print(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
