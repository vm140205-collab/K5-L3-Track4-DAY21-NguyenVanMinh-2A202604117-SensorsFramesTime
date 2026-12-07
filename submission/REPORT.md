# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số từ quá trình chiếu, nhiễu tự nhiên. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Mất đồng bộ thời gian, sai lệch nội suy tọa độ. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Sai số khoảng cách, thời gian, góc quay. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Độ trễ thời gian giữa các cảm biến, tăng khi robot chạy nhanh hơn. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 — quay tại chỗ 90°/s. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder bánh xe. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,002 | 4,907 s (66,194 ms); 9,241 s (66,542 ms) | — |
| LiDAR | 10,001 | Không phát hiện | 99,757 |
| odom | 100,000 | Không phát hiện | 9,826 |
| GNSS | 10,000 | 11,950 s (3,100 s giữa hai mẫu) | 2 051,948 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 18,813; encoder 0,438; giữ mẫu GNSS cuối 45,000. Encoder có sai số nhỏ nhất trong log này.

Vì sao sai số vị trí của IMU tăng theo t²: nếu gia tốc có độ chệch không đổi `b`, tích phân lần đầu tạo sai số vận tốc `b·t`. Tích phân lần nữa cho sai số vị trí `½·b·t²` (khi vận tốc và vị trí ban đầu đúng).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 11,281 px RMS | Sai góc yaw và vị trí ngang của LiDAR so với camera. | Trong S0, cọc gần (5,709 m) lệch ngang −13,498 px, cọc xa (29,729 m) lệch −10,079 px. Fit theo `1/Z` có cả số hạng không đổi (−9,252 px) và số hạng phụ thuộc độ sâu. | θ = −0,663°, d = −2,489 cm; RMS tái chiếu trước/sau: 11,281 / 0,025 px. | Giữ cố định `T_B_C`; xoay và dịch `T_B_L`. | Extrinsics LiDAR trong `results/calib_corrected.json`. |
| Khi chạy: lệch 0,0915 m ở S1 nếu chưa bù thời gian | Dùng mốc driver nhận vòng quét thay vì mốc bắt đầu đo thật. | Sau khi sửa calib, chưa bù τ thì S1/S2 dịch 0,0915 / 0,0458 m (tỉ số 1,997). S3 nhạy với τ hơn S0 (xem mục 4). | τ = 60,5 ms; sau bù, S1/S2 còn lệch 0,0008 / 0,0011 m. | Dùng `t_point = scan_stamp − τ + t_rel` và nội suy pose ở thời điểm đo LiDAR lẫn camera. | Sửa quy ước timestamp ở driver; áp bù và nội suy trong pipeline hợp nhất dữ liệu, không chỉnh extrinsics để bù trễ. |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Trong phép thử đứng yên, cặp số đo LiDAR–camera chỉ ràng buộc tích `T_C_L = inv(T_B_C) @ T_B_L`. Cùng nhân bên trái hai phép biến đổi bởi một biến đổi cứng bất kỳ thì tích này không đổi. Không có tham chiếu độc lập đến body trong phép thử này, nên lab chọn giữ `T_B_C` và quy sai lệch về `T_B_L`.
2. Dùng `curves.S0`–`curves.S3` trong `results/cp5_time.json` và `results/fig_cp5_cost.png`: S0 chỉ đổi khoảng 0,834–0,946 px trên toàn lưới vì pose gần như không đổi. Tại 60 và 80 ms, RMS của S1 là 0,994 → 2,403 px, S2 chỉ là 1,098 → 1,122 px, còn S3 là 1,496 → 32,179 px. Khi chạy chậm, sai timestamp chỉ đưa robot đi sai một quãng ngắn; khi quay 90°/s, sai 20 ms đã làm hướng lệch khoảng 1,8°.
3. Log đứng yên có các cọc ở nhiều độ sâu đủ để chẩn đoán và hiệu chỉnh extrinsics tương đối theo quy ước lab; không đủ để đo τ. Sau va chạm, ghi lại một đoạn đứng yên với cọc gần và xa, hai đoạn chạy thẳng ở tốc độ khác nhau để kiểm tra tỉ lệ dịch chuyển, và một đoạn quay để đo τ rõ hơn. Kiểm lại RMS tái chiếu và RMS tường sau deskew.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu là 70,0 ms; chênh lệch ban đầu trừ đã sửa là +9,5 ms (sau chỉnh: 60,5 ms). Trước khi sửa hình học, dịch mốc thời gian khi robot chuyển động có thể triệt bớt sai số pixel do lắp đặt, nên cực tiểu bị kéo lệch. Đo lại với calib đã sửa giúp tách hai hiệu ứng.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `normalize sai với ảnh 1280×720`: nhận `(0,45; −0,30)` thay vì `(0,10; 0,05)`. | Đảo `cx` và `cy`. Một test dùng ảnh vuông với tâm chính ở giữa ảnh có `cx = cy` nên không bắt được lỗi. | Trừ `K[0,2]` cho `u`, trừ `K[1,2]` cho `v`. |
| B2 `frames.chain` | `chain(A, B) phải bằng A @ B`: nhận phần dịch `(1; 2)` thay vì xấp xỉ `(−1; 0)`. | Mỗi ma trận mới được nhân bên trái, đảo thứ tự tích. | Tích lũy `out = out @ T`; với vector cột, phép bên phải áp trước. |
| B3 `frames.R_B_from_C` | Test đổi trục nhận `(10; +1; −0,5)` thay vì `(10; −1; −0,5)`. | Nhầm trục phải của camera với trục trái của body. | Đặt `y_B = −x_C`; kiểm tra định thức bằng `+1`. |
| B4 `timing.camera_time` | `ghép theo thời điểm đo, không theo lúc nhận`: nhận `[1,03; 2,03]` thay vì `[1,00; 2,00]` s. | Lấy timestamp lúc nhận ảnh (`t_recv`). | Trả `t_meas`, thời điểm giữa phơi sáng. |

## 6. Đối chiếu dự đoán

1. **Chưa xác định đúng nguyên nhân chính.** Lệch đứng yên có hệ thống; chỉ sửa extrinsics đã giảm RMS từ 11,281 xuống 0,025 px. Nhiễu vẫn có thể giải thích phần dư, không giải thích phần lệch chính.
2. **Đúng về mất đồng bộ.** Bù τ = 60,5 ms kéo độ dịch S1 từ 0,0915 m xuống 0,0008 m. Kết quả này không chỉ ra lỗi nội suy riêng biệt; nội suy dùng để lấy đúng pose ở từng timestamp.
3. **Chưa chỉ rõ xu hướng.** Phần tịnh tiến giảm theo `1/Z`, còn phần yaw tạo độ lệch gần như không đổi; `Δu` đo được đổi từ −13,498 px ở cọc gần sang −10,079 px ở cọc xa.
4. **Đúng về độ lệch quan sát được, cần phân biệt với độ trễ.** τ không tăng theo tốc độ trong mô hình. Với cùng τ, tăng tốc từ 0,75 lên 1,50 m/s làm độ dịch tăng từ 0,0458 lên 0,0915 m.
5. **Đúng.** Thay τ từ 60 sang 80 ms làm RMS của S3 tăng khoảng 31 px, lớn hơn nhiều so với ở S0, S1 hoặc S2.
6. **Đúng trên log này.** Sau 30 s, encoder sai 0,438 m; IMU sai 18,813 m; giữ GNSS cuối sai 45,000 m.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1397 / 0,0165 m, lấy trung vị trên 32 vòng quét (`results/cp5_deskew.json`, `results/fig_cp5_deskew.png`).

Deskew đưa từng điểm về cùng pose ở đầu vòng quét, giảm méo do robot chuyển động trong vòng quét. Nó không tự sửa extrinsics, không tự tìm τ và không làm thẳng một vật tự chuyển động độc lập với robot.

## 8. Giới hạn

Log có cọc tĩnh, gán nhãn sẵn cho điểm LiDAR, không mô phỏng méo ống kính và coi odometry là chuẩn. Robot thật có thể bị che khuất, ghép nhầm đối tượng, trượt bánh, rung và thay đổi độ trễ; những yếu tố đó có thể đẩy đường cost lệch hoặc làm RMS sau sửa cao hơn. Cách tách bài thử tĩnh và động vẫn hữu ích, nhưng phải kiểm tra lại trên nhiều lượt chạy và không coi các con số của log này là độ chính xác ngoài thực địa.
