# Bài làm thêm (Stretch)

Đã làm **ST2** và **ST3**. Không làm **ST1** (nuScenes-mini).

Mã: `stretch/xcorr_offset.py` (ST2) và `stretch/calib_coverage.py` (ST3). Chạy từ thư mục gốc repo bằng `python stretch/<tên>.py`. Số đo ở `results/stretch_ST2.json` và `results/stretch_ST3.json`.

## ST2 · Ước lượng τ bằng cross-correlation (không dùng camera)

**Cách làm.** Khi robot quay tại chỗ (đoạn S3), góc của bức tường trong {L} đổi đúng bằng góc quay của robot, ngược dấu. Với mỗi vòng quét, tôi fit đường thẳng cho các điểm tường (PCA) để lấy góc, unwrap theo chu kỳ π, rồi lấy hiệu giữa hai vòng quét liên tiếp. Chuỗi này được so với hiệu yaw của odometry trong cùng khoảng thời gian, tại thời điểm `t − τ`. τ là độ dịch làm hệ số tương quan Pearson giữa hai chuỗi lớn nhất (lưới 1 ms từ −50 đến 250 ms, tinh chỉnh bằng parabol quanh đỉnh).

**Kết quả trên log của tôi (MSHV 2A202603504).**

| | τ (ms) | Tương quan đỉnh |
|---|---|---|
| Cross-correlation, đoạn S3 | **114,5** | 0,9996 |
| `estimate_tau` (CP5, dùng camera, calib đã sửa) | 118,5 | — |
| Chênh lệch | −4,0 | — |
| Cross-correlation, đoạn S1 (chạy thẳng), để so sánh | 203,2 (vô nghĩa) | 0,317 |

Hai cách khớp nhau trong 4 ms, dưới ngưỡng 10 ms của lab. Cách này cho kết quả hơi thấp có hệ thống: trên hai log công khai P1 (τ thật 100 ms) và P2 (80 ms) tôi cũng được 93,8 ms và 72,7 ms, tức thấp hơn 6–7 ms. Tôi không hiệu chỉnh bù sai số này vì chưa giải thích được hết nguồn gốc.

**Điểm mấu chốt về thời điểm đo.** Lần đầu tôi gán thời điểm của mỗi vòng quét là `scan_stamp` cộng trung bình `t_rel` của mọi điểm tường. Kết quả là τ = 131,2 ms (lệch +12,7 ms) và tương quan chỉ 0,957. Lý do: góc đường thẳng fit bằng PCA bị chi phối bởi các điểm xa tâm đường thẳng (đòn bẩy lớn), nên thời điểm hiệu dụng của góc không phải trung bình đều của `t_rel`. Khi dùng trung bình `t_rel` có trọng số bằng bình phương toạ độ dọc đường thẳng, tương quan tăng lên 0,9996 và τ về 114,5 ms. Đây là một giả thuyết tôi kiểm bằng cách thử ba cách chọn thời điểm (trung bình đều, có trọng số đòn bẩy, cố định 50 ms) và so tương quan.

**Vì sao chỉ dùng được khi robot quay.** Cách này đo τ qua độ đổi góc giữa các vòng quét. Khi chạy thẳng (S1), yaw gần như không đổi: RMS độ đổi góc tường chỉ 0,006° mỗi vòng quét so với 8,7° ở S3. Hiệu yaw của odom lúc đó chỉ còn nhiễu, nên tương quan đỉnh chỉ 0,317 và τ ra 203 ms, sai hẳn. Khi chạy thẳng, thời gian lệch làm cọc dịch dọc đường đi chứ không làm đổi góc, nên phép đo góc không thấy τ. Camera thì thấy được cả hai kiểu chuyển động, nên `estimate_tau` dùng được ở S1, S2, S3.

## ST3 · RMS tái chiếu thấp chưa chắc hiệu chuẩn đúng

**Cách làm.** Tôi mô phỏng hiệu chuẩn camera bằng bàn cờ 9×6 góc, ô 4 cm. Camera thật có f = 800 px, tâm ảnh (640, 360), méo xuyên tâm k1 = −0,25, nhiễu góc 0,5 px, ảnh 1280×720. Mỗi lần chụp 12 ảnh với góc nghiêng ngẫu nhiên 15–40°. Hai cách chụp:
- **Giữa:** mọi góc bàn cờ nằm trong vùng giữa ảnh (50 % chiều rộng và chiều cao).
- **Phủ đều:** các góc bàn cờ trải khắp ảnh, kể cả rìa.

Bộ ước lượng (f, cx, cy, k1 và pose từng ảnh) viết bằng numpy: khởi tạo pose bằng homography, rồi bình phương tối thiểu phi tuyến Levenberg–Marquardt với Jacobian sai phân hữu hạn (không dùng OpenCV). Mỗi cách chụp lặp 60 lần với seed khác nhau.

**Kết quả (60 lần chụp mỗi cách, độ lớn sai số).**

| | Giữa | Phủ đều |
|---|---|---|
| RMS tái chiếu, trung vị (px) | 0,685 | 0,687 |
| Sai số f, trung vị (%) | **0,70** | 0,31 |
| Sai số f, p95 (%) | 1,77 | 1,13 |
| Sai số f, trung vị (px) | 5,6 | 2,5 |
| Sai số tâm ảnh, trung vị (px) | **10,6** | 1,6 |
| Sai số k1, trung vị | 0,0041 | 0,0016 |

**Kết luận.** RMS tái chiếu của hai cách gần như giống hệt nhau (0,685 so với 0,687 px, và đều xấp xỉ mức nhiễu 0,5·√2 ≈ 0,71 px), nên RMS không phân biệt được hiệu chuẩn tốt với hiệu chuẩn kém. Nhưng sai số của f ở cách chụp "giữa" lớn gấp khoảng 2,2 lần, và sai số tâm ảnh lớn gấp khoảng 6,7 lần. Lý do: khi mọi điểm nằm gần tâm, méo xuyên tâm ảnh hưởng rất ít, nên mô hình có thể dùng các tham số f, cx, cy, k1 bù cho nhau mà vẫn khớp dữ liệu; chỉ các điểm ở rìa ảnh mới ràng buộc được chúng. Vì vậy RMS thấp chỉ cho biết mô hình khớp các điểm đã chụp, không đảm bảo các tham số đúng.

**Giới hạn.** Đây là mô phỏng với mô hình méo một hệ số và nhiễu Gaussian. Mức chênh lệch cụ thể (2,2 lần) phụ thuộc vào số ảnh, góc nghiêng và k1 chọn trong mô phỏng. Chưa kiểm trên ảnh bàn cờ thật. Chạy cả hai cách mất khoảng 5 phút do Jacobian tính bằng sai phân hữu hạn.
