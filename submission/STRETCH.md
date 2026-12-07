# Day 21 · Phần mở rộng

## ST1 · Chiếu LiDAR lên ảnh nuScenes-mini

Dùng 10 keyframe từ [nuScenes v1.0-mini](https://www.nuscenes.org/nuscenes) (Motional, CC BY-NC-SA 4.0): 5 mẫu cách đều theo chỉ số thời gian trong mỗi scene `scene-0061` và `scene-0103`. Lấy timestamp, ego-pose và extrinsics từ các bảng gốc; đọc điểm `LIDAR_TOP` từ tệp nhị phân. Không đưa ảnh hay đám mây điểm vào repo.

- **Không bù:** chiếu qua `T_C_E @ T_E_L`, tức coi camera ở ego-pose lúc LiDAR đo.
- **Có bù:** chiếu qua `T_C_E @ inv(T_W_E_camera) @ T_W_E_lidar @ T_E_L`. Chỉ so cùng một điểm nếu cả hai phép chiếu có độ sâu dương và nằm trong ảnh `CAM_FRONT`.

Trung vị của 10 trung vị theo mẫu là **9,003 px** (trung vị gộp trên toàn bộ điểm chung: **7,650 px**). Mẫu ở 2,31 m/s lệch 2,814 px, còn mẫu ở 9,10 m/s lệch 12,762 px. Quan hệ không đơn điệu: ở 4,30 m/s độ lệch đã là 11,729 px. Tốc độ không đủ để dự đoán số pixel; chiều chuyển động, chuyển động quay và độ sâu của các điểm cũng ảnh hưởng. Đây là **độ khác nhau giữa hai phép chiếu**, không phải sai số so với điểm ảnh chuẩn. Chọn bù ego-motion khi dữ liệu có hai pose ở hai thời điểm; không dùng cách này để thay thế deskew từng điểm hoặc xử lý vật tự chuyển động.

Kiểm tra hình học: nếu hai pose giống nhau thì độ dịch bằng 0. Với camera dịch ngang 1 m và `fx = 800 px`, hai điểm ở 10 và 20 m dịch lần lượt 80 và 40 px; mã cho đúng hai giá trị này.

Minh chứng: `results/stretch_ST1.json`, `results/stretch_ST1_speed.png`.

## ST2 · Ước lượng độ trễ bằng yaw-rate, không dùng camera

Thử hai nguồn hướng từ LiDAR: góc phương vị của cùng một cọc qua hai vòng quét liên tiếp, và góc đường thẳng khớp với điểm tường bằng SVD. Đổi dấu hiệu góc vì vật tĩnh quay ngược chiều robot trong hệ LiDAR. Dùng timestamp vòng quét cộng `t_rel` đại diện cho quan sát. Với mỗi τ, lấy tốc độ góc trung bình của odometry trên **chính khoảng thời gian** giữa hai quan sát, dịch lùi theo τ. Chọn τ làm tương quan Pearson lớn nhất trên lưới −50…250 ms, bước 0,5 ms. Chọn phương pháp trước khi đọc τ của CP5.

| Tín hiệu LiDAR | τ (ms) | Tương quan cực đại | RMS yaw-rate (rad/s) | Số khoảng |
|---|---:|---:|---:|---:|
| Cọc | 61,0 | 0,99957 | 0,0149 | 256 |
| Tường | 66,0 | 0,98963 | 0,0731 | 42 |

Chọn **cọc** trên log này: tương quan cao hơn và RMS thấp hơn. Tường được khớp từ cả vòng quét nên dễ bị méo khi quay. Kết quả cọc **61,0 ms**, cao hơn `estimate_tau` CP5 **0,5 ms**. Khi cộng thử 20 ms vào tất cả timestamp LiDAR trên bản sao trong bộ nhớ, ước lượng đổi từ 61,0 lên 80,5 ms (tăng 19,5 ms), đúng hướng và gần mức dịch đưa vào.

Dùng cả vùng tăng/giảm tốc độ quay quanh S3. Khi chỉ chạy thẳng hoặc đứng yên, yaw-rate gần 0; ngay cả một đoạn quay với yaw-rate hoàn toàn không đổi cũng không cho biết phải dịch chuỗi bao nhiêu.

Minh chứng: `results/stretch_ST2.json`, `results/stretch_ST2_xcorr.png`.

## ST3 · Độ phủ bàn cờ, sai số tiêu cự và RMS

Mỗi thử nghiệm dùng 12 pose bàn cờ 9×6, `fx = 820 px`, `fy = 800 px`, với méo xuyên tâm và nhiễu góc Gaussian σ = 0,4 px. Hai cách chụp giữ nguyên độ sâu, góc nghiêng, nhiễu và mô hình hiệu chuẩn OpenCV; chỉ thay vị trí bàn cờ. Lặp 24 seed. Kiểm tra ngoài tập hiệu chuẩn bằng 6 pose mới với vị trí đã biết để sai số pixel phản ánh intrinsics và tham số méo, không được bù bằng cách khớp lại pose.

| Cách chụp | Độ phủ bao lồi | RMS hiệu chuẩn (px) | Sai số tiêu cự tuyệt đối trung bình hai trục (px) | RMS trên pose mới (px) |
|---|---:|---:|---:|---:|
| Chỉ ở giữa | 4,84% | 0,54576 | 7,13 | 88,09 |
| Phủ rộng | 55,56% | 0,54572 | 11,07 | 10,62 |

Các số trong bảng là trung vị qua 24 lần chạy. RMS hiệu chuẩn gần như bằng nhau. Phủ rộng **không** cho tiêu cự tốt hơn trong cấu hình này (chỉ thắng 9/24 lần), nhưng cho dự đoán trên pose mới tốt hơn ở **23/24** lần. Vì vậy nên phủ rộng nếu mục tiêu là chiếu đúng trên vùng ảnh sử dụng, đồng thời kiểm tra riêng tiêu cự và dùng thêm nhiều góc nghiêng, khoảng cách để ràng buộc tham số. Không thể kết luận tiêu cự tốt hơn chỉ từ RMS tái chiếu thấp hoặc từ một seed.

Minh chứng: `results/stretch_ST3.json`, `results/stretch_ST3_coverage.png`.

## Chạy lại

Từ thư mục repo, trong môi trường đã cài dependency của lab:

```bash
python run.py all
python -m pip install opencv-python-headless==4.13.0.92
python -m stretch.nuscenes_project /path/to/extracted/nuScenes
python -m stretch.xcorr_offset
python -m stretch.calib_coverage
python -m pytest -q -o addopts='' tests/stretch
```

ST1 đọc định dạng gốc bằng NumPy/JSON, không cần cài nuScenes devkit. Đường dẫn dữ liệu phải chứa `v1.0-mini/` và `samples/`.
