# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Antigravity (Gemini) | Hỗ trợ chạy lệnh thiết lập môi trường, triển khai các hàm TODO trong `starter/*.py`, kiểm tra test và tổng hợp số liệu từ `results/` vào báo cáo tiếng Việt | Không có lỗi chạy cuối cùng sau kiểm tra; tuy nhiên để tránh sai sót dấu hay quy ước (như dấu của $\theta, d$ trong `make_T(rot_z(theta) @ R, t + (0, d, 0))` và dấu của `dx_S1_m` trong `world_shift`), luôn đối chiếu trực tiếp với `docs/FRAMES.md`, công thức test và giá trị thật trên `P1`, `P2` |

Mô tả một kết quả bạn tự kiểm chứng và cách kiểm tra:
- Tự kiểm chứng tính nhất quán giữa hai phương pháp ước lượng độ lệch thời gian $\tau$: phương pháp cực tiểu lỗi tái chiếu ảnh (`estimate_tau` qua S1–S3) cho $\tau = 89{,}25\text{ ms}$, khớp sát với phương pháp đối chiếu độ dời tâm cọc trong hệ thế giới (`world_shift` ở $\tau = 0$) cho `tau_S1_ms` $= 89{,}73\text{ ms}$ và `tau_S2_ms` $= 90{,}87\text{ ms}$ (chênh $< 2\text{ ms}$). Sau khi bù $\tau = 89{,}25\text{ ms}$, độ dời dọc $x$ giữa S1/S2 và S0 giảm từ $0{,}135\text{ m}$ / $0{,}068\text{ m}$ xuống còn $0{,}0006\text{ m}$ / $0{,}0014\text{ m}$, đồng thời toàn bộ 51 test công khai và `evaluate.py` đạt `70.0/70.0`.

## Việc tốn nhiều thời gian nhất

Kiểm tra chặt chẽ quy ước dấu và thứ tự phép biến đổi giữa các hệ tọa độ (`{L}`, `{B}`, `{W}`, `{C}`), đặc biệt là chuỗi biến đổi theo hai mốc thời gian khác nhau $t_{\text{point}}$ và $t_{\text{cam}}$ trong `project_center_at_camera_time` cũng như phân biệt giữa thời điểm đo thật $t_{\text{meas}}$ với thời điểm nhận $t_{\text{recv}}$.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra thực tế phương thức gắn timestamp của từng driver cảm biến (LiDAR, camera, odometry) và đo độ trễ truyền/đồng bộ đồng hồ giữa các cảm biến khi robot quay tại chỗ (tương tự đoạn S3), đồng thời kiểm tra lại biến dạng ống kính và đầy đủ 6 bậc tự do của extrinsics trước khi kết hợp dữ liệu nhận thức.
