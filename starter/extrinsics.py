"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def _shifted_T_B_L(T_B_L_old: np.ndarray, theta_deg: float, d_m: float) -> np.ndarray:
    """Tạo T_B_L mới theo quy ước lab: xoay quanh z một góc theta_deg rồi tịnh tiến theo +y_B."""
    R_new = frames.rot_z(np.radians(theta_deg)) @ T_B_L_old[:3, :3]
    t_new = T_B_L_old[:3, 3] + np.array([0.0, d_m, 0.0], dtype=float)
    return frames.make_T(R_new, t_new)


def _eval_rms(c_L: np.ndarray, uv_cam: np.ndarray, K: np.ndarray,
              T_B_L: np.ndarray, T_B_C: np.ndarray) -> float:
    """Tính RMS sai số tái chiếu pixel (px) của tâm cọc với bộ extrinsics cho trước."""
    T_C_L = frames.lidar_to_camera_T(T_B_L, T_B_C)
    c_C = frames.transform(T_C_L, c_L)
    uv_hat, _ = camera.project(K, c_C)
    return camera.reprojection_rmse(uv_cam, uv_hat)


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    centers = scan_centers(log.lidar, calib["pole_radius"])
    t_scan = log.lidar["scan_stamp"][centers["scan_id"]]
    l_mask = (t_scan >= t0) & (t_scan <= t1)
    l_pids = centers["pole_id"][l_mask]
    l_coords = centers["c_L"][l_mask]

    cam = log.camera
    c_mask = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    c_pids = cam["pole_id"][c_mask]
    c_uv = np.column_stack([cam["u"][c_mask], cam["v"][c_mask]])

    common = sorted(set(l_pids.tolist()) & set(c_pids.tolist()))
    if not common:
        return {
            "pole_id": np.empty(0, dtype=int),
            "Z": np.empty(0, dtype=float),
            "du": np.empty(0, dtype=float),
            "dv": np.empty(0, dtype=float),
            "c_L": np.empty((0, 3), dtype=float),
            "uv_cam": np.empty((0, 2), dtype=float),
        }

    c_L = np.array([l_coords[l_pids == pid].mean(axis=0) for pid in common], dtype=float)
    uv_cam = np.array([c_uv[c_pids == pid].mean(axis=0) for pid in common], dtype=float)

    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    c_C = frames.transform(T_C_L, c_L)
    uv_lidar, _ = camera.project(calib["K"], c_C)
    diff = uv_lidar - uv_cam
    return {
        "pole_id": np.asarray(common, dtype=int),
        "Z": c_C[:, 2],
        "du": diff[:, 0],
        "dv": diff[:, 1],
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z_arr = np.asarray(Z, dtype=float)
    du_arr = np.asarray(du, dtype=float)
    if Z_arr.ndim != 1 or Z_arr.shape != du_arr.shape or np.unique(np.round(Z_arr, 9)).size < 2:
        raise ValueError("Cần ít nhất 2 khoảng cách Z khác nhau")
    A = np.column_stack([np.ones_like(Z_arr), 1.0 / Z_arr])
    (a_px, b_px_m), *_ = np.linalg.lstsq(A, du_arr, rcond=None)
    a_val = float(a_px)
    b_val = float(b_px_m)
    theta_deg = float(np.degrees(np.arctan(a_val / float(f))))
    d_m = float(b_val / float(f))
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a_val) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {
        "a_px": a_val,
        "b_px_m": b_val,
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    res = pole_residuals(log, calib, "S0")
    K, T_B_L_old, T_B_C = calib["K"], calib["T_B_L"], calib["T_B_C"]
    if init is None:
        init = classify_offset(res["Z"], res["du"], float(K[0, 0]))

    c_L, uv_cam = res["c_L"], res["uv_cam"]
    rms_before = _eval_rms(c_L, uv_cam, K, T_B_L_old, T_B_C)

    def _search_grid(thetas: np.ndarray, ds: np.ndarray) -> tuple[float, float, float]:
        best_rms = float("inf")
        best_pair = (float(thetas[0]), float(ds[0]))
        for th in thetas:
            for d in ds:
                rms = _eval_rms(c_L, uv_cam, K, _shifted_T_B_L(T_B_L_old, float(th), float(d)), T_B_C)
                if rms < best_rms:
                    best_rms = rms
                    best_pair = (float(th), float(d))
        return best_pair[0], best_pair[1], best_rms

    n_grid = 31
    th0, d0 = float(init["theta_deg"]), float(init["d_m"])
    th_c, d_c, _ = _search_grid(
        np.linspace(th0 - span_deg, th0 + span_deg, n_grid),
        np.linspace(d0 - span_m, d0 + span_m, n_grid),
    )
    step_th = (2.0 * span_deg) / (n_grid - 1)
    step_d = (2.0 * span_m) / (n_grid - 1)
    th_best, d_best, rms_after = _search_grid(
        np.linspace(th_c - 1.5 * step_th, th_c + 1.5 * step_th, n_grid),
        np.linspace(d_c - 1.5 * step_d, d_c + 1.5 * step_d, n_grid),
    )

    new_calib = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in calib.items()}
    new_calib["T_B_L"] = _shifted_T_B_L(T_B_L_old, th_best, d_best)
    info = {
        "theta_deg": th_best,
        "d_m": d_best,
        "rms_before_px": rms_before,
        "rms_after_px": rms_after,
    }
    return new_calib, info
