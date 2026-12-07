"""CP1 · Cảm biến: tần số lấy mẫu, độ cũ của mẫu, trôi của IMU (slide 7–14).

Mọi thời gian tính bằng giây, mọi mảng là numpy.
"""
from __future__ import annotations

import numpy as np


def _cumtrapz(t, y, y0: float = 0.0) -> np.ndarray:
    """Tích phân tích lũy bằng quy tắc hình thang với giá trị đầu y0."""
    t_arr = np.asarray(t, dtype=float)
    y_arr = np.asarray(y, dtype=float)
    if t_arr.shape != y_arr.shape or t_arr.ndim != 1:
        raise ValueError("t và y phải là mảng 1 chiều cùng kích thước")
    out = np.empty_like(t_arr, dtype=float)
    if t_arr.size == 0:
        return out
    out[0] = float(y0)
    if t_arr.size > 1:
        increments = 0.5 * (y_arr[:-1] + y_arr[1:]) * np.diff(t_arr)
        out[1:] = float(y0) + np.cumsum(increments)
    return out


def stream_stats(t) -> dict:
    """Thống kê một luồng số đo từ mảng timestamp tăng dần.

    Trả dict:
      n               số mẫu
      rate_hz         1 / chu kỳ trung vị
      period_ms_median
      jitter_ms_p95   phân vị 95 của |dt - chu kỳ trung vị|, ms
      gaps            danh sách [t_bắt_đầu, độ_dài_s], mỗi phần tử là một khoảng mất mẫu: chỗ có
                      dt (khoảng cách giữa hai mẫu liên tiếp) > 1,5 lần chu kỳ trung vị
    Trường hợp biên: có ít hơn 2 mẫu thì ném ValueError.
    Ví dụ: t = [0, 0.1, 0.2, 0.5, 0.6] → rate_hz = 10, gaps = [[0.2, 0.3]].
    """
    t_arr = np.asarray(t, dtype=float)
    if t_arr.ndim != 1 or t_arr.size < 2:
        raise ValueError("Cần ít nhất 2 mẫu để tính thống kê luồng")
    dt = np.diff(t_arr)
    period_s = float(np.median(dt))
    if period_s <= 0:
        raise ValueError("Chu kỳ trung vị phải dương")
    gap_idx = np.flatnonzero(dt > 1.5 * period_s)
    return {
        "n": int(t_arr.size),
        "rate_hz": float(1.0 / period_s),
        "period_ms_median": float(period_s * 1000.0),
        "jitter_ms_p95": float(np.percentile(np.abs(dt - period_s), 95) * 1000.0),
        "gaps": [[float(t_arr[i]), float(dt[i])] for i in gap_idx],
    }


def sample_age(t_stream, t_query) -> np.ndarray:
    """Độ cũ (s) của mẫu mới nhất có timestamp ≤ t_query, tính cho từng t_query.

    Trả NaN nếu trước t_query chưa có mẫu nào. Mẫu có timestamp đúng bằng t_query có độ cũ 0.
    Ví dụ: t_stream = [0, 0.1, 0.2], t_query = [-0.05, 0.1, 0.27] → [nan, 0, 0.07].
    """
    stream = np.asarray(t_stream, dtype=float)
    query = np.asarray(t_query, dtype=float)
    if stream.size == 0:
        return np.full(query.shape, np.nan, dtype=float)
    idx = np.searchsorted(stream, query, side="right") - 1
    safe_idx = np.clip(idx, 0, stream.size - 1)
    return np.where(idx >= 0, query - stream[safe_idx], np.nan)


def integrate_gyro(t, w) -> np.ndarray:
    """Góc yaw ψ(t) (rad) tích phân từ tốc độ góc w (rad/s) bằng quy tắc hình thang, ψ(t[0]) = 0.

    Ví dụ: w = 0,01 rad/s không đổi trong 60 s → ψ cuối = 0,6 rad (slide 12).
    """
    return _cumtrapz(t, w, 0.0)


def dead_reckon(t, a, v0: float = 0.0, p0: float = 0.0) -> np.ndarray:
    """Vị trí (m) dọc một trục từ gia tốc a (m/s²): tích phân hình thang hai lần, v(t[0]) = v0, p(t[0]) = p0.

    Ví dụ: a = 0,05 m/s² không đổi, v0 = 0, sau 30 s → p = 22,5 m (slide 13).
    """
    v = _cumtrapz(t, a, v0)
    return _cumtrapz(t, v, p0)


# ---------------------------------------------------------------- cho sẵn
def outage_report(outage: dict) -> dict:
    """Sai số vị trí cuối (m) của từng nguồn sau 30 s mất GNSS."""
    true_final = float(outage["true_final"])
    imu = dead_reckon(outage["t_imu"], outage["acc_x"], v0=float(outage["v0"]), p0=float(outage["p0"]))[-1]
    enc = float(outage["p0"]) + float(outage["enc_dist"][-1])
    hold = float(outage["gnss_last"])
    return {
        "duration_s": float(outage["t_imu"][-1] - outage["t_imu"][0]),
        "true_distance_m": true_final,
        "err_imu_m": abs(imu - true_final),
        "err_encoder_m": abs(enc - true_final),
        "err_gnss_hold_m": abs(hold - true_final),
        "err_mean_imu_encoder_m": abs(0.5 * (imu + enc) - true_final),
    }


def drift_report(imu: dict, t0: float, t1: float) -> dict:
    """Trôi yaw khi robot đứng yên trong [t0, t1]: mọi góc tích phân được đều là sai số."""
    m = (imu["t"] >= t0) & (imu["t"] <= t1)
    t, w = imu["t"][m], imu["gyro_z"][m]
    psi = integrate_gyro(t, w)
    bias = float(np.mean(w))
    return {"window_s": [float(t[0]), float(t[-1])], "gyro_bias_est_rad_s": bias,
            "yaw_drift_rad": float(psi[-1]),
            "yaw_drift_60s_extrapolated_deg": float(np.degrees(bias * 60.0))}
