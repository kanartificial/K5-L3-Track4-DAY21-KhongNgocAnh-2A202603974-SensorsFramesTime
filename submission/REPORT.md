# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai lệch tham số ngoại (extrinsics) giữa LiDAR và camera (lệch góc xoay và/hoặc vị trí lắp đặt thực tế so với cấu hình). Khi robot đứng yên, độ lệch thời gian không gây sai khác vị trí của vật tĩnh. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do độ lệch thời gian (timestamp offset $\tau$) giữa thời điểm ghi nhận của LiDAR với thời điểm đo thật và chưa đồng bộ/nội suy pose của robot sang thời điểm chụp camera; trong khoảng trễ $\tau$, robot đã đi được đoạn $v \cdot \tau$. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến (như lệch ngang $d$ hoặc độ dịch chuyển $v \cdot \tau$ khi chạy thẳng) làm sai số pixel $\Delta u \approx f_x \cdot d / Z$, tỉ lệ nghịch với khoảng cách $Z$ (vật càng xa thì lệch pixel càng nhỏ). Còn lệch góc xoay $\theta$ làm $\Delta u \approx f_x \cdot \theta$, gần như không đổi theo $Z$. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do sai số thời gian $\tau$ thay đổi tỉ lệ thuận theo vận tốc (chạy thẳng $v$ càng nhanh thì độ dịch $\Delta x \approx v \cdot \tau$ càng lớn; quay $\omega$ càng nhanh thì góc lệch $\omega \cdot \tau$ càng lớn). Lệch extrinsics tĩnh không phụ thuộc vận tốc. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Đoạn S3 (quay 90°/s) đo rõ nhất vì chuyển động quay gây lệch góc $\omega \cdot \tau$, kéo điểm ảnh dịch đều theo phương ngang $\Delta u \approx f_x \cdot \omega \cdot \tau$ bất kể khoảng cách $Z$, nhạy hơn nhiều so với chạy thẳng (S1, S2 vốn giảm theo $1/Z$), còn S0 đứng yên không đo được $\tau$. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (odometry bánh xe) đáng tin nhất trong 30 s mất GNSS, vì giữ mẫu GNSS cuối bỏ qua hoàn toàn quãng đường đã đi, còn tích phân hai lần gia tốc IMU chứa bias sẽ làm sai số vị trí trôi nhanh theo $t^2$. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,01 | 2 khoảng: t = 2,007 s (0,067 s); t = 4,674 s (0,067 s) | — |
| LiDAR | 10,00 | Không có | 71,45 |
| odom | 100,00 | Không có | 9,83 |
| GNSS | 10,00 | 1 khoảng: t = 11,950 s (3,100 s) | 2051,92 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 18,67 m, encoder 0,43 m, giữ mẫu GNSS cuối 45,00 m.

Vì sao sai số vị trí của IMU tăng theo t²: Gia tốc kế luôn có sai số thiên lệch (bias) $b_a$. Khi tích phân một lần ra vận tốc, sai số vận tốc tăng tuyến tính $\Delta v(t) = b_a t$; tích phân lần thứ hai ra vị trí thì sai số vị trí tăng theo $\Delta p(t) = \frac{1}{2} b_a t^2$. Do đó thời gian mất GNSS tăng gấp đôi thì sai số vị trí tăng gấp bốn (theo hàm bậc hai của $t$).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 8,83 px (từ −7,31 đến −9,63 px) | Sai lệch ngoại tham số lắp đặt tĩnh (extrinsics) giữa LiDAR và camera: cả lệch góc xoay $\theta$ quanh trục z và lệch tịnh tiến ngang $d$ theo trục y của `{B}` | Vẽ và hồi quy $\Delta u = a + b/Z$ ở đoạn đứng yên S0 (`results/fig_cp4_du_vs_Z.png`). Phần lệch không đổi theo $Z$ ($a = -10{,}08\text{ px}$) là lệch xoay $\theta$; phần biến thiên theo $1/Z$ ($b = 16{,}04\text{ px}\cdot\text{m}$) làm $\Delta u$ đổi từ $-7{,}31\text{ px}$ ở cọc gần ($Z = 5{,}71\text{ m}$) tới $-9{,}63\text{ px}$ ở cọc xa ($Z = 29{,}73\text{ m}$) là lệch tịnh tiến $d$ | θ = −0,722°, d = 2,58 cm; RMS tái chiếu trước/sau khi sửa: 8,83 px / 0,075 px | Cập nhật ma trận ngoại tham số $^\mathrm{B}T_\mathrm{L}$ theo quy ước $^\mathrm{B}T_{\mathrm{L},\text{mới}} = \text{make\_T}(\text{rot\_z}(\theta) R_{\text{cũ}}, t_{\text{cũ}} + (0, d, 0))$ | Tệp hiệu chuẩn ngoại tham số (`results/calib_corrected.json` / cấu hình `T_B_L` của robot), không phải code thời gian |
| Khi chạy: lệch tới 0,135 m ở S1 (RMS 8,93 px) và 147,23 px ở S3 | Độ trễ gắn timestamp $\tau$ của driver LiDAR (`scan_stamp` gắn lúc nhận dữ liệu, trễ hơn đầu vòng quét thật một khoảng $\tau$) và chưa nội suy pose về thời điểm đo thật $t_{\text{point}} = \text{scan\_stamp} - \tau + t_{\text{rel}}$ và đưa về mốc ảnh $t_{\text{meas}}$ | 1) Kiểm tra độ dời tâm cọc trong `{W}` ở $\tau = 0$: độ dời tỉ lệ thuận với vận tốc ($0{,}135\text{ m}$ ở $1{,}50\text{ m/s}$ so với $0{,}068\text{ m}$ ở $0{,}75\text{ m/s}$, tỉ lệ $1{,}97 \approx 2$). 2) So sánh đường cost theo $\tau$ (`results/fig_cp5_cost.png`): S0 đứng yên phẳng ($\sim 0{,}96\text{–}1{,}00\text{ px}$), còn S3 quay $90^\circ/\text{s}$ có đáy nhọn sâu (giảm từ $147{,}23\text{ px}$ ở $\tau = 0$ xuống $1{,}62\text{ px}$ ở $90\text{ ms}$) | τ = 89,25 ms; độ dịch ở S1/S2 tại τ = 0: 0,135 m / 0,068 m (tỉ lệ 1,97); sau sửa τ còn 0,0006 m / 0,0014 m; RMS ở S1/S2/S3 giảm từ 8,93/1,26/147,23 px xuống 0,96/1,07/1,25 px | Trừ độ trễ $\tau$ vào `scan_stamp`, dùng timestamp đo $t_{\text{meas}}$ cho camera, và nội suy pose odometry đưa điểm từ $t_{\text{point}}$ sang $t_{\text{cam}}$ (cùng deskew từng vòng quét) | Sửa bước gắn timestamp ở driver LiDAR (hoặc cấu hình bù độ trễ $\tau$) và bước đồng bộ/nội suy pose trong pipeline (`starter/timing.py`); kiểm tra lại nếu va chạm vật lý vì chỉ va chạm mới làm đổi calib tĩnh |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Dữ liệu chỉ quan sát trực tiếp tọa độ điểm của cọc trong hệ LiDAR `{L}` và hình chiếu tương ứng trong hệ camera `{C}`, nên phương trình khớp chỉ phụ thuộc vào phép biến đổi tương đối giữa hai cảm biến là $^\mathrm{C}T_\mathrm{L} = (^\mathrm{B}T_\mathrm{C})^{-1} \cdot {^\mathrm{B}T_\mathrm{L}}$. Nếu cùng nhân một phép biến đổi $A$ vào bên trái cả $^\mathrm{B}T_\mathrm{C}$ và $^\mathrm{B}T_\mathrm{L}$ thì $(A \cdot {^\mathrm{B}T_\mathrm{C}})^{-1} (A \cdot {^\mathrm{B}T_\mathrm{L}}) = {^\mathrm{C}T_\mathrm{L}}$ vẫn giữ nguyên không đổi, nên không có thông tin ngoại tại để tách lỗi thuộc cảm biến nào khi chỉ đối chiếu LiDAR–camera.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Trong `results/cp5_time.json` và `results/fig_cp5_cost.png`:
   - `curves.S0` gần như phẳng trong $[0{,}88; 1{,}00]\text{ px}$ ($0{,}96\text{ px}$ tại $\tau = 0\text{ ms}$, $1{,}00\text{ px}$ tại $90\text{ ms}$, $0{,}98\text{ px}$ tại $250\text{ ms}$) vì robot đứng yên ($\mathbf{v} = 0, \omega = 0$), pose tại $t_{\text{point}}$ và $t_{\text{cam}}$ trùng nhau nên sai số không phụ thuộc $\tau$.
   - `curves.S2` (chạy thẳng chậm $0{,}75\text{ m/s}$) có đáy rất thoải, chỉ thay đổi từ $1{,}53\text{ px}$ ($\tau = -50\text{ ms}$) và $1{,}26\text{ px}$ ($\tau = 0\text{ ms}$) xuống đáy $1{,}04\text{ px}$ quanh $100\text{ ms}$ rồi lên $1{,}68\text{ px}$ ($250\text{ ms}$). Lý do là chuyển động tịnh tiến dọc trục $x$ trùng gần với hướng tia nhìn của các cọc phía trước nên độ lệch ngang trong ảnh nhỏ (chỉ tỉ lệ với độ lệch ngang $y$ và giảm theo $1/Z$).
   - `curves.S1` (chạy thẳng $1{,}50\text{ m/s}$) dốc hơn S2 ($8{,}93\text{ px}$ tại $0\text{ ms}$ xuống đáy $0{,}96\text{ px}$ tại $90\text{ ms}$).
   - `curves.S3` (quay tại chỗ $90^\circ/\text{s}$) có đáy cực kỳ nhọn: cost vọt lên $232{,}57\text{ px}$ ở $-50\text{ ms}$ và $147{,}23\text{ px}$ ở $0\text{ ms}$, rơi xuống $1{,}62\text{ px}$ tại $90\text{ ms}$ rồi tăng lên $279{,}97\text{ px}$ ở $250\text{ ms}$. Vì khi quay với $\omega = 90^\circ/\text{s}$, sai số thời gian $\Delta\tau$ trực tiếp tạo ra sai số góc $\omega \cdot \Delta\tau$, kéo điểm ảnh lệch ngang $\Delta u \approx f_x \cdot \omega \cdot \Delta\tau$ đều trên mọi cọc ở mọi khoảng cách $Z$, cho độ nhạy rất cao.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Chỉ có log đứng yên thì tìm được phần lệch hình học tĩnh tương đối $^\mathrm{C}T_\mathrm{L}$ (cụ thể là $\theta, d$ nếu giả sử $^\mathrm{B}T_\mathrm{C}$ cố định), nhưng hoàn toàn không quan sát và không ước lượng được độ lệch thời gian $\tau$, cũng không phát hiện được sai lệch giữa khung thân robot `{B}` và hai cảm biến cùng lúc. Muốn hiệu chuẩn lại sau va chạm, log cần có: (a) một đoạn đứng yên có các vật mốc tĩnh ở nhiều khoảng cách gần–xa để tách $\theta$ và $d$ trong $^\mathrm{C}T_\mathrm{L}$ mà không bị nhiễu bởi $\tau$; (b) một đoạn quay tại chỗ (hoặc vào cua tốc độ góc lớn) để khóa chính xác $\tau$ nhờ độ nhạy cao; và (c) một đoạn chạy thẳng (hoặc chuyển động đa dạng có odom/vật mốc) để kiểm chéo `world_shift`, sự nhất quán giữa odom và cảm biến và độ thẳng sau deskew.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 95,00 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 5,75 ms. Giải thích kết quả: Sai số góc lắp đặt tĩnh $\theta = -0{,}722^\circ$ khi chưa sửa đã gây thêm một độ lệch góc cố định trong đoạn quay S3. Để triệt tiêu phần lệch góc tĩnh đó trong quá trình tối ưu 1 chiều theo $\tau$, thuật toán đã tự động dịch $\tau$ thêm $\Delta\tau \approx -\theta / \omega = 0{,}722^\circ / 90^\circ/\text{s} \approx 8\text{ ms}$ (kết hợp cả $d$ và các đoạn S1, S2 nên chênh lệch thực đo là $+5{,}75\text{ ms}$), khiến $\tau$ bị ước lượng sai từ $89{,}25\text{ ms}$ thành $95{,}00\text{ ms}$. Điều này chứng tỏ phải hiệu chuẩn extrinsics đúng trên đoạn đứng yên trước khi ước lượng $\tau$.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` fail trên ảnh $1280\times 720$ (thông báo: `normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K`), kéo theo `backproject` và `ray` sai | Đổi nhầm vị trí `cx` (`K[0, 2]`) và `cy` (`K[1, 2]`): `x` lại trừ `K[1, 2]` còn `y` lại trừ `K[0, 2]` (lỗi này bị che khuất trên ảnh vuông vì $c_x = c_y$) | Sửa thành `x = (uv[:, 0] - K[0, 2]) / K[0, 0]` và `y = (uv[:, 1] - K[1, 2]) / K[1, 1]` |
| B2 `frames.chain` | `test_chain_order_b2` fail (`chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước`), làm `lidar_to_camera_T` sai khi nhân chuỗi | Trong vòng lặp tích lũy lại viết `out = T @ out`, khiến chuỗi biến đổi bị nhân ngược thứ tự (`C @ B @ A` thay vì `A @ B @ C`) | Đổi thành `out = out @ np.asarray(T, float)` để giữ đúng thứ tự `chain(A, B, C) = A @ B @ C` |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: kết quả biến đổi trục y sai dấu và định thức bằng −1 thay vì +1 | Hàng thứ hai của ma trận đổi trục ghi `[1.0, 0.0, 0.0]` (`y_B = +x_C`) thay vì `[-1.0, 0.0, 0.0]` (`y_B = -x_C`), tạo thành phép phản xạ | Sửa hàng 2 thành `[-1.0, 0.0, 0.0]` để đúng quy ước $y_B = -x_C$ và $\det(R) = +1$ |
| B4 `timing.camera_time` | `test_camera_time_b4` fail (`ghép theo thời điểm đo, không theo lúc nhận`): `tau` ước lượng bị lệch thêm đúng độ trễ truyền ảnh (~30 ms) | Hàm trả về `cam["t_recv"]` (lúc driver nhận ảnh, trễ 30 ms) thay vì `cam["t_meas"]` (giữa thời gian phơi sáng) | Sửa trả về `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo).
1. **Dự đoán 1 (Đúng):** Khi đứng yên (S0), độ lệch hoàn toàn do sai lệch extrinsics tĩnh giữa LiDAR và camera: đo được $\theta = -0{,}722^\circ$, $d = 2{,}58\text{ cm}$, RMS tái chiếu giảm từ $8{,}83\text{ px}$ xuống $0{,}075\text{ px}$ sau khi sửa $^\mathrm{B}T_\mathrm{L}$.
2. **Dự đoán 2 (Đúng):** Khi robot chạy, điểm lệch thêm do `scan_stamp` có độ trễ $\tau = 89{,}25\text{ ms}$ so với thời điểm đo thật và chưa bù chuyển động pose từ $t_{\text{point}}$ sang $t_{\text{meas}}$: ở $\tau = 0$, tâm cọc trong `{W}` bị dịch $0{,}135\text{ m}$ (S1) và RMS lên tới $8{,}93\text{ px}$ (S1), $147{,}23\text{ px}$ (S3).
3. **Dự đoán 3 (Đúng):** Trên log S0 (`results/cp4_extrinsics.json`), phần lệch xoay $\theta = -0{,}722^\circ$ tạo $a = -10{,}08\text{ px}$ không đổi theo khoảng cách, còn phần lệch tịnh tiến $d = 2{,}58\text{ cm}$ thay đổi theo $1/Z$, làm $\Delta u$ biến thiên từ $-7{,}31\text{ px}$ ở cọc gần ($Z = 5{,}71\text{ m}$) tới $-9{,}63\text{ px}$ ở cọc xa ($Z = 29{,}73\text{ m}$).
4. **Dự đoán 4 (Đúng):** Ở $\tau = 0$, độ dịch thế giới của cọc ở S1 ($v = 1{,}50\text{ m/s}$) là $0{,}135\text{ m}$, gấp gần đúng 2 lần ở S2 ($v = 0{,}75\text{ m/s}$, độ dịch $0{,}068\text{ m}$), tỉ lệ $1{,}97$, khớp với $\Delta x = v \cdot \tau$.
5. **Dự đoán 5 (Đúng):** Đoạn S3 (quay $90^\circ/\text{s}$) có đường cost nhọn và nhạy nhất ($147{,}23\text{ px}$ tại $0\text{ ms}$ xuống $1{,}62\text{ px}$ tại $90\text{ ms}$), rõ hơn nhiều so với S1 ($8{,}93\text{ px}$) và S2 ($1{,}26\text{ px}$), trong khi S0 gần như phẳng ($\sim 1\text{ px}$).
6. **Dự đoán 6 (Đúng):** Trong 30 s mất GNSS (quãng đường thật $45{,}0\text{ m}$), encoder cho sai số nhỏ nhất ($0{,}43\text{ m}$), còn IMU trôi $18{,}67\text{ m}$ theo $t^2$ và giữ mẫu GNSS cuối sai toàn bộ $45{,}00\text{ m}$.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,140 / 0,017 m (`results/cp5_deskew.json`, cụ thể `0,1405 m` / `0,0166 m` trên 32 vòng quét của đoạn S3).

Deskew sửa được gì, không sửa được gì: Deskew đưa từng điểm đo tại $t_0 + t_{\text{rel}}[i]$ về cùng hệ thân `{B}` tại thời điểm đầu vòng quét $t_0$, nhờ đó **sửa được** sự biến dạng hình học (tường bị cong/xoắn thành đường thẳng hơn, giảm RMS xuống $1{,}7\text{ cm}$) gây ra bởi chuyển động của robot trong nội bộ 100 ms của một vòng quét. Deskew **không sửa được** sai lệch extrinsics tĩnh ($\theta, d$) nếu $^\mathrm{B}T_\mathrm{L}$ sai, không tự tìm hay sửa được độ lệch đồng hồ toàn cục $\tau$ (nếu truyền $t_0 = \text{scan\_stamp} - \tau$ sai thì cả đám mây điểm sau khi deskew vẫn bị dịch/xoay nguyên khối so với vị trí thật tại thời điểm quy chiếu), và không khắc phục được sai số tích lũy dài hạn hoặc nhiễu của bản thân odometry.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?
1. **Bố trí hình học đơn giản hoá:** Các cọc hình trụ đứng bán kính cố định đặt trên mặt đất phẳng tuyệt đối, điểm LiDAR đã được phân đoạn nhãn sẵn (`label`), và phát hiện camera $(u, v)$ cho sẵn không có nhận diện nhầm (false positive) hay che khuất phức tạp; trên robot thật nhiễu phân đoạn/khớp cọc sẽ làm ước lượng $(\theta, d, \tau)$ kém ổn định hơn và cần lọc outlier (như RANSAC/Huber).
2. **Mô hình sai số ngoại tham số 2 bậc tự do và camera lý tưởng:** Lab giả định $^\mathrm{B}T_\mathrm{C}$ chính xác, chỉ sửa góc yaw $\theta$ và dịch ngang $d$ trên mặt phẳng (bỏ qua lệch roll/pitch, lệch cao $z$, lệch dọc $x$ và biến dạng ống kính `dist = 0`), nên trên robot thật các thành phần ngoài mặt phẳng và biến dạng quang học sẽ gây sai số theo cả trục $v$ nếu không hiệu chuẩn đầy đủ 6-DoF và nội tham số.
3. **Odometry gần như chuẩn xác và đường đi đồng nhất:** Log coi odometry 100 Hz là ground-truth (nhiễu rất nhỏ) trên mặt phẳng không trượt bánh, và chia sẵn các đoạn vận tốc không đổi S0–S3; trên robot thật trượt bánh khi quay gắt hoặc chạy nhanh sẽ làm odometry trôi, ảnh hưởng trực tiếp đến phép chiếu liên thời gian và chất lượng deskew.
4. **Độ lệch thời gian $\tau$ cố định và cảm biến không trôi đồng hồ (clock drift):** Mô phỏng dùng $\tau$ hằng số không đổi và bỏ qua rolling shutter của camera hay jitter lớn của mạng truyền; trên robot thật cần đồng bộ đồng hồ phần cứng (PTP/NTP/PPS) vì độ trễ có thể dao động theo tải CPU/mạng.
