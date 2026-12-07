# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| ChatGPT (Pi) | Đọc yêu cầu lab, thiết lập CP0, ghi lại dự đoán do học viên đưa ra, triển khai mã CP1–CP5 và ST1–ST3, chạy kiểm thử và soạn báo cáo từ log cá nhân, dữ liệu nuScenes-mini và thí nghiệm mô phỏng. | Bản nháp do AI ghi sai vài giá trị RMS ở 60 và 80 ms vì lấy số xấp xỉ không đúng điểm lưới. Tra trực tiếp hai chỉ số của `curves.grid_ms` rồi đọc giá trị tương ứng ở `curves.S1`–`curves.S3` để sửa. |

Phép kiểm có thể tự lặp lại: lấy hai độ dịch khi chưa bù τ trong `results/cp5_time.json` và tính `0,09154 / 0,04584 ≈ 1,997`. Tỉ số gần 2, phù hợp hai tốc độ 1,50 và 0,75 m/s. Đây là phép đối chiếu với mô hình `Δx ≈ v·τ`.

## Việc tốn nhiều thời gian nhất

CP5 có nhiều bước kiểm tra nhất: phân biệt lúc LiDAR bắt đầu quét, lúc từng điểm được đo và lúc camera chụp. Có thể kiểm tra dấu của τ và thứ tự đổi hệ bằng hai dấu hiệu: độ dịch của cọc ở S1/S2 và độ thẳng của tường sau deskew ở S3.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra timestamp của driver và đối chiếu cùng vật tĩnh khi robot đứng yên lẫn khi quay. Nếu chỉ quay mới xuất hiện lệch đáng kể, kiểm tra đồng bộ và nội suy trước khi chỉnh lại extrinsics.
