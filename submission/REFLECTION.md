# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (Claude Sonnet 5.5) | Viết mã cho 21 hàm TODO ở `starter/sensors.py`, `camera.py`, `frames.py`, `extrinsics.py`, `timing.py`; tìm và sửa bốn lỗi cài sẵn B1–B4; soạn bản nháp sáu dự đoán ở mục 1, điền mục 2–8 của `REPORT.md` bằng số lấy từ `results/`, và viết mã cùng `submission/STRETCH.md` cho ST2, ST3. Tôi đọc lại mã và báo cáo trước khi nộp. | (1) Ở `refine_extrinsics`, AI tính nửa độ rộng lưới mịn là `span/20` trong khi đề yêu cầu bước mịn bằng 1/10 bước thô, tức `span/10`. Test vẫn qua nên không báo lỗi; AI tự phát hiện khi đối chiếu lại mô tả bước lưới với mã. (2) Ở `world_shift`, AI nội suy pose cho mọi vòng quét rồi mới lọc theo đoạn. `check CP5` và `evaluate.py` đều qua, nhưng `python run.py all` ném `ExtrapolationError` vì các vòng quét cuối log nằm ngoài khoảng odom khi τ = 0. Phát hiện nhờ chạy `run.py all` và sửa bằng cách lọc đoạn trước khi nội suy. (3) Ở ST2, lần đầu AI gán thời điểm hiệu dụng của mỗi vòng quét bằng trung bình đều của `t_rel`, cho τ = 131,2 ms (lệch +12,7 ms so với `estimate_tau`) và tương quan chỉ 0,957. Phát hiện nhờ so với `estimate_tau` và chạy thêm trên P1, P2; sửa bằng trọng số đòn bẩy, tương quan lên 0,9996 và τ = 114,5 ms, nhưng vẫn còn lệch hệ thống −4 đến −7 ms mà chưa giải thích hết. (4) Giải thích ở mục 4 câu 4 của báo cáo (τ lệch 14,75 ms vì θ = 0,9° ở S3 tương đương 10 ms) là suy luận chưa được tách riêng để kiểm. |

Kết quả tôi tự kiểm chứng: θ, d và τ không chỉ qua test mà còn khớp với đáp án thật của log. Cách kiểm: sau khi `python run.py all` cho θ = 0,899°, d = 5,46 cm, τ = 118,5 ms, tôi gọi `variant_from_seed` trong `data/generate.py` với MSHV của mình để xem tham số đã dùng để sinh log (θ = 0,898°, d = 5,45 cm, τ ≈ 118,7 ms), sai số lần lượt 0,001°, 0,02 cm và 0,2 ms. Việc xem đáp án chỉ để đối chiếu sau khi có kết quả, không đưa vào mã nào và không dùng để chỉnh tham số. Ngoài ra, tôi kiểm các hệ quả vật lý độc lập với đáp án: tỉ lệ độ dịch S1/S2 bằng 2,005 (đúng bằng tỉ lệ vận tốc), độ dịch cọc trong {W} về gần 0 khi dùng τ ước lượng, RMS tái chiếu giảm từ 16,33 px xuống 0,070 px, và tường S3 thẳng lại từ 14,0 cm xuống 1,6 cm sau deskew.

## Việc tốn nhiều thời gian nhất

CP5 (thời gian), vì chuỗi biến đổi dài và lỗi nhỏ không báo ngay. Hai điểm khó nhất: (a) phải nhớ rằng phép bên phải được áp dụng trước và dùng pose ở hai thời điểm khác nhau (lúc LiDAR đo và lúc camera chụp), nếu nhầm thứ tự thì chỉ thấy cost tăng chứ không có thông báo lỗi; (b) lỗi `ExtrapolationError` ở `world_shift` mà test công khai không bắt được, chỉ lộ khi chạy trên log đầy đủ bằng `run.py all`. Bài học: test qua chưa đủ, phải chạy cả luồng thật.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Tôi sẽ kiểm τ của driver LiDAR trước tiên, bằng cách cho robot quay tại chỗ (như S3) rồi chạy cross-correlation giữa tốc độ quay từ odometry và từ LiDAR, vì quay tại chỗ là đoạn đo τ nhọn nhất. Đồng thời tôi sẽ đo trực tiếp vị trí lắp LiDAR và camera bằng thước và so với `T_B_L`, vì từ dữ liệu cảm biến chỉ xác định được ᶜT_L, không tách được lỗi ở ᴮT_L với ᴮT_C. Cuối cùng tôi sẽ kiểm tra odometry có trôi không, vì cả hai phép đo đều giả định odom là pose chuẩn.
