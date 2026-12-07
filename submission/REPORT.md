# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số lắp đặt (extrinsics) của LiDAR so với camera: LiDAR bị xoay lệch một góc yaw θ và/hoặc dịch ngang d so với giá trị khai báo trong calib. Robot đứng yên nên thời gian không ảnh hưởng. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp LiDAR trễ một khoảng τ so với thời điểm đo thật. Khi chạy, trong τ robot đã đi thêm v·τ nên điểm LiDAR bị đặt sai vị trí dọc hướng chạy. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d: Δu ≈ f·d/Z giảm theo 1/Z, vật càng gần càng lệch nhiều. Lệch xoay θ gần như không đổi theo khoảng cách (Δu ≈ f·tanθ). |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian τ: độ dịch ≈ v·τ tỉ lệ thuận với vận tốc, nên ở 0,75 m/s chỉ bằng khoảng một nửa so với 1,5 m/s. Lệch lắp đặt không phụ thuộc vận tốc. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay 90°/s): quay làm điểm dịch lớn trong ảnh kể cả ở gần tâm, nên đường cost theo τ có đáy nhọn. S0 không đo được τ, S1 và S2 đo được nhưng đáy thoải hơn. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder đáng tin nhất: sai số chỉ do hệ số tỉ lệ bánh xe (~1 %) và tăng tuyến tính. IMU trôi theo t² vì bias gia tốc bị tích phân hai lần, còn giữ mẫu GNSS cuối thì sai cả quãng đường đã đi. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,01 | 2 khoảng: (3,91 s; 0,067 s) và (12,91 s; 0,067 s), mỗi khoảng mất 1 khung ảnh | — |
| LiDAR | 10,00 | không có | 75,5 |
| odom | 100,00 | không có | 9,8 |
| GNSS | 10,00 | 1 khoảng: (11,95 s; 3,10 s), robot đi dưới mái che | 2052 |

Sai số vị trí sau 30 s mất GNSS (m), robot thật sự đi 45,0 m: IMU 30,32, encoder 0,30, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²: gia tốc kế có bias không đổi b. Tích phân lần một cho sai số vận tốc b·t, tích phân lần hai cho sai số vị trí ½·b·t². Vì vậy thời gian gấp đôi thì sai số gấp bốn: với b ≈ 0,05 m/s², sau 30 s sai số khoảng 22,5 m (số đo 30,3 m, vì bias của log này lớn hơn 0,05). Encoder chỉ sai theo hệ số tỉ lệ của bánh xe (~1 %), nên sai số tăng tuyến tính theo quãng đường (0,30 m trên 45 m). Giữ mẫu GNSS cuối thì sai đúng bằng quãng đường robot đã đi sau khi mất tín hiệu.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 13,9–21,3 px (cọc xa nhất → cọc gần nhất), RMS 16,3 px | Sai số lắp đặt ᴮT_L: lệch xoay θ (phần không đổi theo khoảng cách) cộng lệch tịnh tiến d (phần ∝ 1/Z) | Ở S0 robot đứng yên nên τ không ảnh hưởng. Vẽ Δu theo 1/Z (`fig_cp4_du_vs_Z.png`) rồi khớp Δu = a + b/Z: a = 12,52 px không đổi theo khoảng cách (lệch xoay), b = 49,93 px·m làm Δu tăng từ 13,9 px ở Z = 34,7 m lên 21,3 px ở Z = 5,7 m (lệch tịnh tiến). Δv đều dưới 0,12 px nên không phải lệch theo phương đứng | θ = 0,899°, d = 5,46 cm; RMS tái chiếu trước/sau khi sửa: 16,33 / 0,070 px | Dựng lại ᴮT_L = make_T(rot_z(θ)·R_cũ, t_cũ + (0, d, 0)) với θ, d ở cột bên, giữ nguyên ᴮT_C | File calib (T_B_L trong `calib.json`; bản đã sửa ở `results/calib_corrected.json`) |
| Khi chạy: lệch 0,178 m dọc hướng chạy ở 1,5 m/s (khi coi τ = 0) | Timestamp LiDAR trễ τ so với thời điểm đo thật: điểm bị gán pose muộn hơn nên bị đẩy theo hướng chạy một đoạn v·τ | So độ dịch cọc trong {W} ở hai tốc độ: 17,8 cm ở 1,5 m/s so với 8,9 cm ở 0,75 m/s, tỉ lệ 2,005 (lệch lắp đặt thì không phụ thuộc vận tốc). So đường cost: S0 phẳng (0,82–0,90 px), S3 nhọn (1,65 px tại đáy, 196 px khi τ = 0) | τ = 118,5 ms; độ dịch ở S1/S2 = 17,8 cm / 8,9 cm khi τ = 0, còn −0,003 cm / 0,005 cm khi dùng τ ước lượng | Trừ τ khỏi timestamp LiDAR: t_point = scan_stamp − τ + t_rel, rồi nội suy pose tại t_point | Driver LiDAR gắn timestamp (sửa tận gốc, không để trễ 118,5 ms). Nếu chưa sửa được driver thì bù ở bước nội suy pose trong pipeline |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

Lưu ý: chú thích trong `fig_cp4_du_vs_Z.png` ghi θ = 0,90°, d = 6,2 cm là kết quả ước nhanh của `classify_offset` (khớp Δu = a + b/Z). Ước nhanh này bỏ qua khoảng 0,3 m theo trục x giữa camera và LiDAR nên d lệch khoảng 0,8 cm. Giá trị cuối cùng trong bảng (θ = 0,899°, d = 5,46 cm) là của `refine_extrinsics`, quét lưới quanh ước nhanh đó và cực tiểu RMS pixel.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Điểm LiDAR đi tới pixel qua ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L, nên camera và LiDAR chỉ cho biết quan hệ giữa hai cảm biến. Nếu cùng xoay hoặc cùng dịch cả hai cảm biến so với đế robot thì tích này không đổi, và mọi pixel đo được vẫn y nguyên. Vì vậy lab quy ước coi ᴮT_C là đúng và đổ toàn bộ sai số lên ᴮT_L. Muốn biết sai số thật nằm ở đâu cần một nguồn thứ ba gắn với đế robot (ví dụ đo trực tiếp vị trí lắp bằng thước).
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Ở S0 robot đứng yên nên pose lúc LiDAR đo và pose lúc camera chụp giống nhau, τ không làm đổi gì: `curves.S0` chỉ dao động 0,82–0,90 px trên cả dải −50…250 ms. Ở S2 (0,75 m/s) τ sai Δ chỉ làm cọc dịch v·Δ dọc hướng chạy, mà hướng này gần trùng trục quang nên ít đổi pixel: cost ở τ = 0 chỉ 1,32 px so với 0,95 px ở đáy, đáy thoải (±10 ms đổi 0,95 → 1,03). S1 (1,5 m/s) dịch gấp đôi nên đáy rõ hơn: 1,00 px ở đáy, 11,7 px ở τ = 0, ±10 ms cho 1,43 px. Cost ở τ = 0 của S1 lớn gấp khoảng 9 lần S2 dù độ dịch chỉ gấp 2, vì độ lệch pixel do dịch dọc trục quang tỉ lệ với ΔZ/Z²: ở S1 robot còn ở gần cọc 1 và 2 (khoảng 6–10 m), còn ở S2 robot đã vượt qua chúng và chỉ thấy các cọc xa 20–35 m. Ý này tôi suy từ hình học, chưa tách riêng để đo. Ở S3 robot quay 90°/s: sai 10 ms là 0,9° tức khoảng 12,6 px, và mọi cọc đều bị đẩy ngang trong ảnh, nên đáy rất nhọn: 1,65 px ở 118 ms nhưng 17,5 và 15,5 px ở ±10 ms, 196 px ở τ = 0 (`fig_cp5_cost.png`).
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Log đứng yên cho tìm được θ và d (CP4), miễn là có ít nhất hai cọc ở khoảng cách khác nhau để tách phần không đổi với phần ∝ 1/Z. Không tìm được τ vì đường cost S0 phẳng. Sau va chạm cần ghi lại: một đoạn đứng yên (cho θ, d), một đoạn quay tại chỗ như S3 (đo τ nhọn nhất), và nên thêm một đoạn chạy thẳng như S1 hoặc S2 để kiểm lại τ ở tốc độ khác nhau. Chạy thẳng một mình đo được τ nhưng kém chính xác.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 103,75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −14,75 ms (τ đã sửa = 118,5 ms). Giải thích kết quả: khi chưa sửa extrinsics, bước ước lượng τ tự kéo τ lệch để bù sai số lắp đặt. Tôi kiểm bằng cách chạy `estimate_tau` với calib sửa từng phần: không sửa gì 103,75 ms; chỉ sửa θ 113,0 ms; chỉ sửa d 108,25 ms; sửa cả hai 118,5 ms. Vậy θ chưa sửa làm τ lệch khoảng 10 ms, khớp với phép tính ở đoạn quay S3: 0,9° / 90°/s = 10 ms; còn d chưa sửa làm lệch thêm khoảng 5 ms. Nếu chỉ dùng một đoạn chạy thẳng với calib chưa sửa thì τ còn sai nặng hơn: S1 cho 80,25 ms và S2 cho −53,0 ms (với calib đã sửa là 118,0 và 116,25 ms), vì ở đó lệch lắp đặt không đổi theo thời gian nên đường cost thoải bị kéo lệch dễ dàng. Vì vậy phải sửa CP4 trước khi đo τ ở CP5.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | 3 test fail: `test_normalize_b1` ("normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K"), `test_backproject_roundtrip` và `test_ray_slide21` (`np.cross(d, P)` khác 0) | Hàm đọc cx từ `K[1, 2]` và cy từ `K[0, 2]`, tức đổi chỗ chỉ số. Với ảnh vuông cx = cy nên không lộ, chỉ lộ ở ảnh 1280×720 | `x = (u − K[0,2]) / K[0,0]`, `y = (v − K[1,2]) / K[1,1]` |
| B2 `frames.chain` | `test_chain_order_b2` fail: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước"; kéo theo `test_lidar_to_camera_slide36` (ra (1; 1,2; 6,6) thay vì (1; 0,3; 5,7)) và `test_lidar_to_camera_random` | Vòng lặp làm `out = T @ out`, tức nhân dồn sang trái nên `chain(A, B)` ra B @ A | Đổi thành `out = out @ T` để chain(A, B, C) = A @ B @ C |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: (1; 0,5; 10) trong {C} phải là (10; −1; −0,5) trong {B}, nhưng hàm trả (10; +1; −0,5) | Hàng thứ hai của ma trận là `[1, 0, 0]`, tức y_B = +x_C; đúng phải là y_B = −x_C. Ma trận sai có định thức −1, là phép phản xạ chứ không phải phép xoay | Đổi hàng thứ hai thành `[−1, 0, 0]` |
| B4 `timing.camera_time` | `test_camera_time_b4` sẽ fail với thông báo "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)". Tôi sửa luôn trước khi chạy test nên không chụp lại được kết quả fail thật | Hàm trả `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay vì `t_meas` (giữa lúc phơi sáng), nên τ đo ra lệch thêm đúng 30 ms | Trả `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo).

1. **Đúng.** Lệch khi đứng yên do sai số lắp đặt LiDAR: θ = 0,899° và d = 5,46 cm. RMS tái chiếu giảm từ 16,33 px xuống 0,070 px sau khi sửa ᴮT_L, trong khi τ không tham gia ở S0.
2. **Đúng.** Lệch khi chạy do timestamp trễ τ = 118,5 ms. Ở 1,5 m/s đoạn lệch là v·τ = 1,5 × 0,1185 ≈ 0,178 m, đúng bằng `dx_S1_m` = 17,8 cm.
3. **Đúng.** Phần lệch tịnh tiến d giảm theo khoảng cách: Δu giảm từ 21,3 px (Z = 5,7 m) xuống 13,9 px (Z = 34,7 m). Phần lệch xoay θ gần như không đổi (a = 12,52 px). Tôi dự đoán đúng hướng nhưng chưa nói được rằng cả hai loại lệch cùng có mặt (kind = `both`).
4. **Đúng.** Độ dịch tỉ lệ với vận tốc: 17,8 cm ở 1,5 m/s so với 8,9 cm ở 0,75 m/s, tỉ lệ 2,005 (đúng bằng tỉ lệ vận tốc 1,5 / 0,75 = 2).
5. **Đúng.** S3 cho đáy nhọn nhất: tại ±10 ms quanh đáy cost là 17,5 và 15,5 px, so với 1,43 px ở S1 và 1,03/0,99 px ở S2, còn S0 phẳng (0,82–0,90 px).
6. **Đúng.** Encoder tốt nhất với sai số 0,30 m, IMU sai 30,32 m, giữ mẫu GNSS cuối sai 45,00 m (bằng cả quãng đường). Sai số encoder ≈ 0,7 % quãng đường, nhỏ hơn mức ~1 % tôi đoán.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1404 / 0,0163 m (`results/cp5_deskew.json`, trung vị trên 32 vòng quét ở S3).

Deskew sửa được gì, không sửa được gì: deskew sửa méo do robot chuyển động trong một vòng quét. Một vòng quét kéo dài 100 ms, mà ở S3 robot quay 90°/s nên cuối vòng robot đã quay 9°, làm bức tường thẳng bị uốn cong (RMS 14,0 cm). Đưa mọi điểm về pose tại t0 làm tường thẳng lại, còn 1,6 cm, gần mức nhiễu khoảng cách của LiDAR (2 cm). Deskew không sửa được: sai số lắp đặt θ, d; τ sai (mã dùng τ đã ước lượng nên nếu τ lệch thì t0 sai); sai số odom; vật chuyển động; và sai lệch giữa các vòng quét khác nhau, vì nó chỉ làm việc trong phạm vi một vòng quét.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn? (1) Odometry được coi là pose chuẩn (nhiễu chỉ 2 mm và 0,03°); robot thật có odom trôi, nên τ và θ ước lượng sẽ nhiễu hơn. (2) τ là hằng số và scan_stamp chỉ nhiễu 0,1 ms; trên robot thật độ trễ driver dao động theo tải CPU. (3) Camera pinhole lý tưởng, không méo ống kính (`dist` bằng 0), không rolling shutter, và K đã biết chính xác. (4) Cọc đứng yên và điểm LiDAR đã được phân đoạn sẵn, nên không có lỗi nhận dạng hay vật di chuyển. (5) Chuyển động chỉ trong mặt phẳng (yaw), mặt đất phẳng, không có roll/pitch khi tăng tốc. (6) Nhiễu Gaussian (camera 0,5 px, LiDAR 2 cm) nên mọi cực tiểu đều rõ; nhiễu thật có đuôi dài. Vì vậy sai số rất nhỏ ở đây (Δθ ≈ 0,001°) là cận dưới, không nên kỳ vọng đạt được như vậy trên robot thật. Kết luận định tính (S3 đo τ rõ nhất, d phụ thuộc 1/Z, θ không đổi theo khoảng cách) vẫn áp dụng được.
