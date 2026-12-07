"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR (không dùng camera).

Xem docs/STRETCH.md. Chạy từ gốc repo:
    .venv/bin/python -m stretch.xcorr_offset
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from lib.io import LAB, load_calib, load_log, write_json
from lib.poles import scan_centers
from starter import timing


def lidar_yaw_rate_poles(log, t_start: float) -> tuple[np.ndarray, np.ndarray]:
    """Ước lượng tốc độ quay LiDAR (rad/s) từ góc phương vị từng cọc giữa hai vòng quét liên tiếp."""
    L = log.lidar
    cen = scan_centers(L, log.calib["pole_radius"])
    t_list, w_list = [], []
    for pid in np.unique(cen["pole_id"]):
        m = cen["pole_id"] == pid
        ts = L["scan_stamp"][cen["scan_id"][m]] + cen["t_rel"][m]
        order = np.argsort(ts)
        ts = ts[order]
        c_L = cen["c_L"][m][order]
        phi = np.unwrap(-np.arctan2(c_L[:, 1], c_L[:, 0]))
        dt = np.diff(ts)
        good = (dt > 0.05) & (ts[:-1] >= t_start)
        t_list.append(0.5 * (ts[:-1][good] + ts[1:][good]))
        w_list.append(np.diff(phi)[good] / dt[good])
    t_all = np.concatenate(t_list)
    w_all = np.concatenate(w_list)
    order = np.argsort(t_all)
    return t_all[order], w_all[order]


def lidar_yaw_rate_wall(log, t_start: float) -> tuple[np.ndarray, np.ndarray]:
    """Ước lượng tốc độ quay LiDAR (rad/s) từ pháp tuyến hướng ra ngoài của tường giữa hai vòng quét."""
    L = log.lidar
    sids = np.flatnonzero(L["scan_stamp"] >= t_start)
    t_wall, phi_wall = [], []
    for sid in sids:
        m = (L["scan_id"] == sid) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        pts = L["points"][m]
        xy = pts[:, :2]
        mean_xy = xy.mean(axis=0)
        _, _, vh = np.linalg.svd(xy - mean_xy, full_matrices=False)
        n = vh[-1]
        if np.dot(n, mean_xy) < 0:
            n = -n
        phi_wall.append(-np.arctan2(n[1], n[0]))
        t_wall.append(L["scan_stamp"][sid] + pts[:, 3].mean())
    t_arr = np.asarray(t_wall, dtype=float)
    phi_arr = np.unwrap(np.asarray(phi_wall, dtype=float))
    return 0.5 * (t_arr[:-1] + t_arr[1:]), np.diff(phi_arr) / np.diff(t_arr)


def xcorr_tau(t_lidar: np.ndarray, w_lidar: np.ndarray, odom: dict,
              grid_ms: np.ndarray) -> dict:
    """Quét τ trên grid_ms, tính hệ số tương quan Pearson và RMSE giữa w_lidar(t) và w_odom(t − τ)."""
    t_o = np.asarray(odom["t"], dtype=float)
    w_o = np.gradient(np.unwrap(np.asarray(odom["yaw"], dtype=float)), t_o)
    corrs, rmses = [], []
    for tau_ms in grid_ms:
        w_interp = np.interp(t_lidar - tau_ms / 1000.0, t_o, w_o)
        r = float(np.corrcoef(w_lidar, w_interp)[0, 1])
        rmse = float(np.sqrt(np.mean((w_lidar - w_interp) ** 2)))
        corrs.append(r)
        rmses.append(rmse)
    corrs_arr = np.asarray(corrs, dtype=float)
    rmses_arr = np.asarray(rmses, dtype=float)
    idx_corr = int(np.argmax(corrs_arr))
    idx_rmse = int(np.argmin(rmses_arr))
    return {
        "tau_xcorr_ms": float(grid_ms[idx_corr]),
        "max_corr": float(corrs_arr[idx_corr]),
        "tau_rmse_ms": float(grid_ms[idx_rmse]),
        "min_rmse_rad_s": float(rmses_arr[idx_rmse]),
        "corrs": corrs,
        "rmses": rmses,
    }


def main() -> None:
    log = load_log(LAB / "data" / "my_log")
    t_start = float(log.segment("S2")[1]) + 0.1
    grid_ms = np.arange(-50.0, 250.0 + 1e-9, 0.25)

    t_pole, w_pole = lidar_yaw_rate_poles(log, t_start)
    t_wall, w_wall = lidar_yaw_rate_wall(log, t_start)
    res_pole = xcorr_tau(t_pole, w_pole, log.odom, grid_ms)
    res_wall = xcorr_tau(t_wall, w_wall, log.odom, grid_ms)

    cp5_path = LAB / "results" / "cp5_time.json"
    if cp5_path.exists():
        tau_cam_ms = float(json.loads(cp5_path.read_text(encoding="utf-8"))["tau_ms"])
    else:
        cal_path = LAB / "results" / "calib_corrected.json"
        cal = load_calib(cal_path) if cal_path.exists() else log.calib
        tau_cam_ms = float(timing.estimate_tau(log, cal)[0] * 1000.0)

    out = {
        "mshv": log.meta.get("mshv"),
        "window_start_s": t_start,
        "tau_estimate_camera_ms": tau_cam_ms,
        "poles": {
            "n_samples": int(t_pole.size),
            "tau_xcorr_ms": res_pole["tau_xcorr_ms"],
            "max_corr": res_pole["max_corr"],
            "tau_rmse_ms": res_pole["tau_rmse_ms"],
            "min_rmse_rad_s": res_pole["min_rmse_rad_s"],
            "diff_vs_camera_ms": float(res_pole["tau_xcorr_ms"] - tau_cam_ms),
        },
        "wall": {
            "n_samples": int(t_wall.size),
            "tau_xcorr_ms": res_wall["tau_xcorr_ms"],
            "max_corr": res_wall["max_corr"],
            "tau_rmse_ms": res_wall["tau_rmse_ms"],
            "min_rmse_rad_s": res_wall["min_rmse_rad_s"],
            "diff_vs_camera_ms": float(res_wall["tau_xcorr_ms"] - tau_cam_ms),
        },
    }
    write_json(LAB / "results" / "stretch_ST2.json", out)

    t_o = np.asarray(log.odom["t"], dtype=float)
    w_o = np.gradient(np.unwrap(np.asarray(log.odom["yaw"], dtype=float)), t_o)
    m_o = t_o >= t_start - 0.1
    tau_best_s = res_pole["tau_xcorr_ms"] / 1000.0

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6.2))
    ax1.plot(grid_ms, res_pole["corrs"], label=f"Cọc (đỉnh {res_pole['tau_xcorr_ms']:.2f} ms)")
    ax1.plot(grid_ms, res_wall["corrs"], label=f"Tường (đỉnh {res_wall['tau_xcorr_ms']:.2f} ms)", alpha=0.85)
    ax1.axvline(tau_cam_ms, color="k", linestyle="--", label=f"estimate_tau (camera): {tau_cam_ms:.2f} ms")
    ax1.set_xlabel("Độ dịch thời gian τ (ms)")
    ax1.set_ylabel("Hệ số tương quan Pearson r")
    ax1.set_title("ST2 · Tương quan chéo tốc độ quay odometry ↔ LiDAR (không dùng camera)")
    ax1.grid(True, alpha=0.3)
    ax1.legend()

    ax2.plot(t_o[m_o], w_o[m_o], label="Odometry yaw rate", alpha=0.8)
    ax2.plot(t_pole, w_pole, ".", markersize=3, alpha=0.4, label="LiDAR (timestamp thô)")
    ax2.plot(t_pole - tau_best_s, w_pole, ".", markersize=3.5,
             label=f"LiDAR sau dịch −{res_pole['tau_xcorr_ms']:.2f} ms")
    ax2.set_xlabel("Thời gian (s)")
    ax2.set_ylabel("Tốc độ quay ω (rad/s)")
    ax2.grid(True, alpha=0.3)
    ax2.legend()

    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_st2.png", dpi=150)
    plt.close(fig)
    print(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
