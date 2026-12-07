"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def _lidar_to_world(points_L, t_point, calib: dict, odom: dict) -> np.ndarray:
    """Đưa các điểm từ {L} tại thời điểm t_point sang {W} bằng pose nội suy."""
    pts = np.atleast_2d(np.asarray(points_L, dtype=float))
    if pts.shape[0] == 0:
        return np.empty((0, 3), dtype=float)
    pts_B = frames.transform(calib["T_B_L"], pts)
    x, y, yaw = interp_pose(np.asarray(t_point, dtype=float), odom)
    R = lib_rot_z_batch(yaw)
    return np.einsum("nij,nj->ni", R, pts_B) + np.column_stack([x, y, np.zeros_like(x)])


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    t = np.asarray(odom["t"], dtype=float)
    tq = np.asarray(t_query, dtype=float)
    if t.size == 0 or not np.all((tq >= t[0]) & (tq <= t[-1])):
        raise ExtrapolationError("t_query nằm ngoài khoảng thời gian odometry")
    x = np.asarray(np.interp(tq, t, odom["x"]), dtype=float)
    y = np.asarray(np.interp(tq, t, odom["y"]), dtype=float)
    yaw_unwrapped = np.unwrap(np.asarray(odom["yaw"], dtype=float))
    yaw = np.asarray(np.interp(tq, t, yaw_unwrapped), dtype=float)
    return x, y, yaw


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    pts = np.atleast_2d(np.asarray(c_L, dtype=float))
    if pts.shape[0] == 0:
        return np.empty((0, 2), dtype=float)
    c_W = _lidar_to_world(pts, t_point, calib, odom)
    xc, yc, yawc = interp_pose(np.asarray(t_cam, dtype=float), odom)
    diff = c_W - np.column_stack([xc, yc, np.zeros_like(xc)])
    c_B = np.einsum("nji,nj->ni", lib_rot_z_batch(yawc), diff)
    c_C = frames.transform(frames.inv_T(calib["T_B_C"]), c_B)
    uv, _ = camera.project(calib["K"], c_C)
    return uv


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    grid = np.arange(-50.0, 250.0 + 1e-9, 2.0) if grid_ms is None else np.asarray(grid_ms, dtype=float)
    curves: dict[str, list[float]] = {"grid_ms": [float(g) for g in grid]}
    for seg in segments:
        curves[seg] = []
    curves["total"] = []

    def _eval_tau(tau_ms: float) -> tuple[dict[str, float], float]:
        seg_rms: dict[str, float] = {}
        sse, n_tot = 0.0, 0
        for seg in segments:
            rms, n = tau_cost(log, calib, tau_ms / 1000.0, seg)
            seg_rms[seg] = float(rms)
            if n > 0 and np.isfinite(rms):
                sse += (rms ** 2) * n
                n_tot += n
        total_rms = float(np.sqrt(sse / n_tot)) if n_tot > 0 else float("nan")
        return seg_rms, total_rms

    best_ms = float(grid[0])
    best_total = float("inf")
    for tau_ms in grid:
        seg_rms, total_rms = _eval_tau(float(tau_ms))
        for seg in segments:
            curves[seg].append(seg_rms[seg])
        curves["total"].append(total_rms)
        if np.isfinite(total_rms) and total_rms < best_total:
            best_total = total_rms
            best_ms = float(tau_ms)

    fine_grid = np.arange(best_ms - 3.0, best_ms + 3.0 + 1e-9, 0.25)
    best_fine_ms = best_ms
    best_fine_total = best_total
    for tau_ms in fine_grid:
        _, total_rms = _eval_tau(float(tau_ms))
        if np.isfinite(total_rms) and total_rms < best_fine_total:
            best_fine_total = total_rms
            best_fine_ms = float(tau_ms)

    return float(best_fine_ms / 1000.0), curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_point = log.lidar["scan_stamp"][cen["scan_id"]] - float(tau) + cen["t_rel"]

    def _mean_x_by_pole(segment: str) -> dict[int, float]:
        t0, t1 = log.segment(segment)
        m = (t_point >= t0) & (t_point <= t1)
        pids = cen["pole_id"][m]
        c_W = _lidar_to_world(cen["c_L"][m], t_point[m], calib, log.odom)
        return {int(pid): float(c_W[pids == pid, 0].mean()) for pid in np.unique(pids)}

    def _avg_speed(segment: str) -> float:
        t0, t1 = log.segment(segment)
        x0, y0, _ = interp_pose(t0, log.odom)
        x1, y1, _ = interp_pose(t1, log.odom)
        return float(np.hypot(x1 - x0, y1 - y0) / (t1 - t0))

    x_s0 = _mean_x_by_pole("S0")
    x_s1 = _mean_x_by_pole("S1")
    x_s2 = _mean_x_by_pole("S2")

    common_1 = sorted(set(x_s0) & set(x_s1))
    common_2 = sorted(set(x_s0) & set(x_s2))
    dx_s1 = float(np.mean([x_s1[p] - x_s0[p] for p in common_1])) if common_1 else float("nan")
    dx_s2 = float(np.mean([x_s2[p] - x_s0[p] for p in common_2])) if common_2 else float("nan")
    v_s1 = _avg_speed("S1")
    v_s2 = _avg_speed("S2")
    return {
        "dx_S1_m": dx_s1,
        "dx_S2_m": dx_s2,
        "v_S1": v_s1,
        "v_S2": v_s2,
        "ratio": float(dx_s1 / dx_s2) if dx_s2 != 0 else float("nan"),
        "tau_S1_ms": float((tau + dx_s1 / v_s1) * 1000.0),
        "tau_S2_ms": float((tau + dx_s2 / v_s2) * 1000.0),
    }


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    pts = np.atleast_2d(np.asarray(points_L, dtype=float))
    if pts.shape[0] == 0:
        return np.empty((0, 3), dtype=float)
    t_pts = float(t0) + np.asarray(t_rel, dtype=float)
    pts_W = _lidar_to_world(pts, t_pts, calib, odom)
    x0, y0, yaw0 = interp_pose(float(t0), odom)
    return (pts_W - np.array([float(x0), float(y0), 0.0], dtype=float)) @ frames.rot_z(float(yaw0))


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
