# Báo cáo Phần Stretch (ST2 & ST3)

## ST2 · Ước lượng τ bằng cross-correlation không dùng camera (+5)

- **Mã nguồn:** `stretch/xcorr_offset.py`
- **Kết quả JSON & hình:** `results/stretch_ST2.json`, `results/fig_stretch_st2.png`

### Phương pháp
Trên đoạn chuyển động quay (`t ≥ 16,5 s`, bao gồm pha tăng tốc vào S3, quay $90^\circ/\text{s}$ và giảm tốc ở cuối S3) của log MSHV `2A202603974`:
1. Tính tốc độ quay của odometry $\omega_{\text{odom}}(t) = \frac{d}{dt}\text{unwrap}(\psi_{\text{odom}})$.
2. Tính tốc độ quay của LiDAR **không dùng camera** theo hai cách:
   - **Theo phương vị từng cọc (`poles`):** theo dõi góc phương vị $-\operatorname{atan2}(y, x)$ của từng cọc tại đúng thời điểm đo $t = \text{scan\_stamp} + t_{\text{rel}}$ giữa hai vòng quét liên tiếp (loại bỏ các bước nhảy qua $-180^\circ$).
   - **Theo pháp tuyến tường (`wall`):** fit đường thẳng tường bằng SVD trên các điểm `label == 0` của mỗi vòng quét, lấy pháp tuyến hướng ra ngoài và tính tốc độ quay giữa hai vòng quét.
3. Quét $\tau \in [-50, 250]\text{ ms}$ (bước $0{,}25\text{ ms}$) để tìm đỉnh hệ số tương quan Pearson $r(\tau)$ và cực tiểu RMSE giữa $\omega_{\text{lidar}}(t)$ và $\omega_{\text{odom}}(t - \tau)$.

### Số đo và so sánh với `estimate_tau`
| Phương pháp | Số mẫu | $\tau_{\text{xcorr}}$ (ms) | Tương quan $r_{\max}$ | $\tau_{\text{RMSE}}$ (ms) | Chênh với `estimate_tau` (`89,25 ms`) |
|---|---|---|---|---|---|
| Cọc (`poles`) | 264 | **86,00** | 0,9986 | 85,75 | **−3,25 ms** |
| Tường (`wall`) | 44 | **100,00** | 0,9910 | 100,00 | **+10,75 ms** |

- Phương pháp theo từng cọc khớp rất sát với `estimate_tau` dùng camera (`86,00 ms` so với `89,25 ms`, lệch chỉ `3,25 ms`). Cách dùng pháp tuyến tường lệch hơn (`+10,75 ms`) vì một vòng quét kéo dài $100\text{ ms}$ khiến tường bị méo góc (skew) trong nội bộ vòng quét và trọng tâm thời gian $t_{\text{rel}}$ trung bình của tường dịch chuyển khi robot quay.
- **Vì sao cách này chỉ dùng được khi robot quay:** Khi robot đứng yên (S0) hoặc chạy thẳng (S1, S2), tốc độ quay $\omega(t) \approx 0$ (chỉ có nhiễu đo nhỏ), nên dịch thời gian $\omega_{\text{odom}}(t - \tau)$ không tạo ra biến thiên tín hiệu để tương quan chéo định vị đỉnh. Chỉ khi $\omega(t)$ thay đổi rõ theo thời gian (đặc biệt là sườn tăng tốc $0 \to 90^\circ/\text{s}$ và giảm tốc ở S3) thì hàm tương quan chéo mới có đỉnh nhọn tại đúng $\tau$.

---

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng (+3)

- **Mã nguồn:** `stretch/calib_coverage.py`
- **Kết quả JSON & hình:** `results/stretch_ST3.json`, `results/fig_stretch_st3.png`

### Thiết kế mô phỏng
Mô phỏng hiệu chuẩn camera có tiêu cự thật $f_x = f_y = 800{,}0\text{ px}$, tâm ảnh $(640, 360)$, biến dạng xuyên tâm $k_1 = -0{,}15$, dùng bàn cờ $8 \times 6$ ô ($0{,}08\text{ m}$), 12 góc chụp/lượt, nhiễu phát hiện góc $\sigma = 0{,}25\text{ px}$ (15 lượt Monte Carlo cho mỗi chiến lược) và tối ưu đồng thời nội tham số + pose bằng Levenberg–Marquardt:
1. **Chỉ vùng giữa ảnh (`center`):** bàn cờ nằm gần tâm ảnh và ít nghiêng.
2. **Phủ đều cả ảnh (`full`):** bàn cờ phân bố khắp vùng giữa và 4 góc ảnh với góc nghiêng lớn hơn.

### Kết quả so sánh
| Chiến lược | RMS tái chiếu TB (px) | RMSE sai số $f_x$ (px) | Sai số $f_x$ tối đa (px) | RMSE sai số $f_y$ (px) | RMSE sai số $k_1$ |
|---|---|---|---|---|---|
| Chỉ vùng giữa (`center`) | **0,339** | **59,38** | 111,15 | 59,47 | 0,0408 |
| Phủ đều cả ảnh (`full`) | **0,342** | **3,19** | 6,16 | 3,26 | 0,0011 |

### Kết luận
- **RMS tái chiếu gần như bằng nhau** ($\approx 0{,}34\text{ px}$, sát mức nhiễu $\sigma$) ở cả hai chiến lược, nhưng khi chỉ chụp ở vùng giữa ảnh thì sai số tiêu cự $f_x$ lớn gấp **~18,6 lần** (`59,38 px` so với `3,19 px`, tối đa tới `111,15 px`) và sai số $k_1$ lớn gấp **~35,7 lần** (`0,0408` so với `0,0011`).
- Nguyên nhân vật lý: quanh tâm ảnh và góc nghiêng nhỏ, tăng tiêu cự $f$ đi một tỉ lệ đồng thời đẩy khoảng cách bàn cờ $Z$ ra xa cùng tỉ lệ tạo ra ảnh chiếu gần như giống hệt nhau (nhập nhằng $f \leftrightarrow Z$), đồng thời hệ số biến dạng $k_1 r^2$ quá nhỏ ở vùng tâm nên không tách được $k_1$ khỏi $f$. Vì vậy **RMS tái chiếu thấp chỉ cho thấy mô hình fit tốt các điểm đã chụp, chứ không đảm bảo bộ tham số nội suy đúng vật lý nếu thiếu độ phủ góc ảnh và độ nghiêng bàn cờ**.
