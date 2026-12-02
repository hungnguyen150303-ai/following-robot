# Kế hoạch đo dữ liệu cho bốn nghiên cứu trên MiR100

Tài liệu thao tác này được lập theo Google Doc **“Kế hoạch bốn nghiên cứu bám người trên MiR100”**. Đây là kế hoạch thu dữ liệu mới cho bốn câu hỏi khác nhau; dữ liệu E1/C1, 15 bộ RGB-D và các lượt replay trước đây chỉ dùng để thử quy trình hoặc chọn tình huống, không thay cho kết quả chính của bốn nghiên cứu.

## 1. Thứ tự triển khai

1. **G0 — Kiểm tra ghi nhận trên thiết bị:** ứng dụng mở ở LIVE để dùng camera, ROS và `/odom` thật; khi giao diện đang ở G0, không publish bất kỳ lệnh `/cmd_vel` nào. Bag/CSV được mở lại và kiểm tra liên kết frame–lệnh. Ứng dụng tự xác nhận checksum, timestamp, `/odom` và dung lượng; người vận hành đăng ký khuôn mặt rồi giữ cử chỉ THEO DÕI 10 frame (khoảng 0,3–0,5 giây) để tự bắt đầu, sau đó làm theo prompt. Lượt cần tối thiểu 30 giây; nếu chưa đủ thao tác trong 120 giây, được lưu là chưa đạt. Giao diện đếm ngược giới hạn còn lại. Không cần camera điện thoại/video ngoài hoặc sync marker cho G0. Depth lỗi được ghi nếu tự xuất hiện, không bắt người vận hành tạo lỗi.
2. **G1 — Kiểm tra MiR ở khu vực đã được duyệt:** cùng ứng dụng LIVE, đổi giao diện sang D → D_BRAKE → G1; dùng MiR100-01, LAB01, sàn cố định, tải thêm 0 kg và tốc độ 0,05 m/s. Khi `/odom` xác nhận MiR đứng yên, giữ cử chỉ THEO DÕI 10 frame để tự bắt đầu ghi và mở bám tốc độ thấp; hạ tay khi giao diện hiện ĐANG G1, sau đó bước chậm ra xa camera 1–2 bước theo đường thẳng. Ô hướng dẫn nêu hành động; ô đếm ngược hiển thị thời gian còn lại và tiến độ 4 giây chuyển động, 30 frame, 40 mẫu `/odom`. Đủ cả ba thì tự dừng, chờ `/odom` xác nhận đứng yên rồi đóng lượt. Giới hạn cứng là 20 giây; thiếu điều kiện thì lượt lưu chưa đạt. Một lượt G1 hợp lệ là đủ cho cổng; cử chỉ phải về trạng thái nghỉ trước khi chủ động thử lại để tránh tự mở nhiều lượt. G1 chỉ ghi CSV, không ghi bag RGB-D và không tính là lượt D phanh. Cử chỉ DỪNG 3 ngón và nút dừng vật lý vẫn có hiệu lực.
3. **G2 — Pilot:** bắt đầu với B (che khuất/bắt lại đúng người) và D (hình học tĩnh, vài lần phanh). Chạy A trên bàn song song. Dữ liệu phanh và tuổi quan sát là đầu vào để chốt giới hạn cho C.
4. **G3 — Đánh giá:** chỉ mở sau khi đã khóa commit, model, ngưỡng, cấu hình, thứ tự chạy, tiêu chí chấm và cỡ mẫu dựa trên pilot. Dùng lượt/người/tuyến mới khi thiết kế yêu cầu; kiểm tra dữ liệu sau từng lượt.

Nếu chỉ có một buổi với MiR: kiểm tra timestamp và G0 tự động → G1 → D tĩnh và vài lượt phanh pilot với mục tiêu mô phỏng → pilot B. A live chỉ sau khi replay bench A0 được triển khai/đạt; C chỉ sau khi có dữ liệu phanh và tham chiếu độc lập.

## 2. Việc phải chuẩn bị trước khi đo

### Thiết bị và cấu hình

- [ ] Ghi commit thực tế và mọi thay đổi chưa commit. Checkout hiện tại **không có thư mục `.git`**, nên chưa thể xác nhận commit; trước khi thu phải tạo bản snapshot/version có thể khôi phục.
- [ ] Ghi một lần cấu hình LAB01/MiR100-01, sàn lab cố định và tải thêm 0 kg. Ứng dụng tự lưu serial/firmware/intrinsics của D435; firmware/pin MiR lấy từ telemetry nếu có, nếu không ghi `unknown`.
- [ ] Ghi CPU/GPU, RAM, Ubuntu/Docker, phiên bản và checksum weights, tracker, trạng thái nhiệt và log level.
- [ ] Chốt bộ P nền đang dùng: gain 0,75 s⁻¹; setpoint axial 1,40 m; deadband ±0,03 m; tối đa 5 mẫu hợp lệ; trần tiến/lùi 0,35/0,25 m/s; ramp tăng/giảm 0,35/0,65 m/s². Mọi giới hạn thấp hơn trong pilot phải được ghi lại.
- [ ] Xác nhận đúng namespace và nguồn phát `/cmd_vel`; ghi cả lệnh yêu cầu, lệnh sau giới hạn, cờ publish và `/odom`. Không coi lệnh phần mềm là vận tốc thực.

### Đồng bộ và tham chiếu

- [ ] Dùng đồng hồ UTC và `monotonic` của host cho mọi stage; giữ thêm timestamp sensor D435, ROS, timestamp host nhận và ghi miền đồng hồ. Chỉ đo offset/drift với nguồn video ngoài ở các nghiên cứu thực sự dùng nguồn tham chiếu đó; G0 không cần sync video ngoài.
- [ ] Định lượng overhead của logger/stage timing trong G0 (FPS và p95 stage khi log bật/tắt); giữ cùng cách ghi log cho mọi profile A/B/C.
- [ ] Chuẩn bị camera ngoài thấy người, vật che, mép trước MiR và vạch sàn; ưu tiên 60 FPS khi cần đo thời điểm nhanh. Mỗi lượt có mốc sync nhìn/nghe được và event tương ứng trong log.
- [ ] Chuẩn bị thước laser đã kiểm tra hoặc phép đo ngoài đã hiệu chuẩn, datum mép trước MiR và mục tiêu phẳng cho C/D. Ghi độ phân giải và sai số dụng cụ.
- [ ] A/B cần nhãn sự kiện độc lập (cue, mất dấu, thấy lại, đúng/sai người, robot bắt đầu chuyển động), không cần chuỗi khoảng cách liên tục. C/D cần chuỗi gap độc lập nếu báo sai số khoảng hở, gap thấp nhất hoặc quãng dừng.
- [ ] Không dùng D435 làm ground truth của chính nó. Không điền 0 cho mẫu tham chiếu thiếu; ghi đoạn mất tham chiếu và độ phủ.

### Nhân sự, an toàn và dữ liệu

- [ ] Phân vai người điều khiển, người giám sát dừng và người ghi mốc/video. B và kịch bản crossing cần người mục tiêu cùng người hỗ trợ.
- [ ] Chốt khu vực/tuyến được lab duyệt, vùng an toàn và quy trình đồng thuận/quyền sử dụng hình ảnh trước khi thu người tham gia. Giữ nguyên các bảo vệ của MiR; không thử ranh giới va chạm với người.
- [ ] Đo dung lượng một đoạn bag ngắn, mở lại được bag, kiểm tra topic thật rồi ước lượng dung lượng cả buổi. Kiểm tra dung lượng trước mỗi block.
- [x] Ngày 2026-11-30, theo yêu cầu người dùng, đã dọn dữ liệu cũ trong `experiments/logs`: 39 mục (220 tệp, khoảng 8,10 GB / 7,54 GiB). Giữ `.gitkeep`, các bảng paper trong `experiments/exports` và kết quả replay trong `experiments/replay_results`. Sau khi dọn, ổ `/` còn khoảng **22 GiB**; thư mục `/media/hung1/New Volume` hiện không phải filesystem USB đã mount. Đo lại dung lượng và bag mẫu trước buổi thu.

## 3. Thiết kế từng nghiên cứu

### A — Advanced Robotics: lịch xử lý cử chỉ STOP dưới tải

**Câu hỏi:** lịch xử lý S1/S2 có giảm đuôi trễ và thời gian dừng so với S0 khi tải perception tăng không?

**Bench A0:** S0 tuần tự, S1 latest-frame, S2 ưu tiên STOP đã xác nhận. Dùng 3 clip nguồn cho mỗi cảnh (một người, crossing, nhiều detection), 2 mức tải (idle và tải đo được), 3 lịch: **9 × 2 × 3 = 54 lượt replay pilot**. Ghép cặp theo clip; lưu warm-up, thứ tự replay, tài nguyên và frame drop. S1/S2 phải được triển khai và xác nhận log trước khi đưa vào so sánh hoặc chạy live.

**Nhãn cue:** chấm frame đầu pose đủ điều kiện và frame cuối còn thấy; gồm STOP của owner, cử chỉ tay thường và cue từ người nhiễu. Hai người chấm một phần clip để đo chênh lệch mốc.

**A2 live:** sau pilot bench, chọn S0 và lịch cải tiến tốt nhất; giữ nguyên weights YOLO/ReID/MediaPipe, tracker, luật nhận cử chỉ và P. Chạy cử chỉ STOP và bám lại ở tốc độ thấp; đổi thứ tự theo block. Video ngoài, stage timing, lệnh 0 do STOP, `/odom` đến rest, nguồn STOP và can thiệp là bắt buộc. Ghi riêng trường hợp dừng do mất dấu/depth lỗi trước cue.

**Chỉ tiêu:** cue-to-command median/p95 theo clip, miss trong cửa sổ đã chốt, false stop theo phút và số cue decoy; phân rã host receive→inference→accept→publish; FPS thực, tuổi ảnh, frame drop; command-to-rest theo video và `/odom`. Đơn vị phân tích là clip/lượt ghép, không phải frame.

**Đang thiếu:** S1/S2 và bộ stage timing phải được triển khai/xác nhận; cần clip đã gán nhãn, tải nền đo được và người chấm độc lập.

### B — Intelligent Service Robotics: xác nhận đúng danh tính trước khi chạy lại

**Câu hỏi:** sau che khuất, R0/R1/R2 cho phép robot chạy lại đúng owner khi nào và tránh chạy theo decoy ra sao?

- **R0:** logic hiện có, 10 frame hợp lệ liên tiếp sau latch mất dấu.
- **R1:** yêu cầu cùng candidate có đủ thời lượng quan sát hợp lệ trong giới hạn gap; ngưỡng chọn từ pilot và khóa trước evaluation.
- **R2:** giữ R1 và thêm bằng chứng identity/ReID đúng owner; phải định nghĩa trước xử lý khi mặt không thấy hoặc quay lưng.

**Pilot:** partial occlusion, full occlusion rồi owner xuất hiện lại, decoy xuất hiện trước; thêm lượt không che. Pilot ban đầu: 3 block theo ba kịch bản che, mỗi block chạy R0/R1/R2 theo thứ tự đổi, tổng 9 episode chính và lượt không che. Đổi chiều crossing, người/tuyến và thứ tự policy. Nếu một điều kiện không làm latch, vẫn giữ và gắn nhãn đúng outcome.

**Mỗi lượt:** xác nhận owner và bám ổn định → tạo che → ghi thời điểm owner/decoy thấy lại → theo dõi xác nhận danh tính, nhả khóa, lệnh follow và chuyển động. Nếu robot chạy theo decoy, giám sát kết thúc lượt theo quy trình lab; giữ log.

**Chỉ tiêu:** `t_owner_visible`, `t_decoy_visible`, `t_loss_latch`, `t_identity`, `t_release`, lệnh resume đầu tiên, chuyển động đầu tiên, acted-on ID, chạy nhầm trước chạy đúng, displacement, timeout/hold/intervention. Báo số lượt bắt đầu và mẫu số thành công/thất bại; đơn vị là episode theo block/người/tuyến.

**Đang thiếu:** R1/R2 chưa được xác nhận là có trong code; cần event labeling độc lập và chính sách xử lý khi không thấy mặt. Không tính các log E1 cũ là so sánh R0/R1/R2.

### C — Robotics and Autonomous Systems: giới hạn tốc độ theo tuổi ảnh và phanh

**Câu hỏi:** có thể chọn tốc độ còn giữ được gap an toàn khi ảnh cũ, jitter/rớt frame và năng lực phanh thay đổi không?

**Trước controller mới:** đo tuổi frame tại quyết định; command-to-brake-start; tốc độ trước dừng; profile giảm tốc tới rest; gap độc lập và tốc độ đóng. Ghi sàn/tải/tốc độ. Ước lượng ngân sách trễ và giới hạn phanh bảo thủ từ pilot, rồi dành phiên xác nhận riêng.

**Đối chứng cần triển khai:** B0 P hiện tại; B1 thêm timeout; B2 dự báo phép đo trễ; B3 giới hạn theo tuổi + phanh. Replay cùng trajectory với nhịp đều/jitter/drop và FPS trung bình gần nhau; mô phỏng cùng quỹ đạo/seed; sau đó live pilot hai mức timing × hai mức tốc độ mục tiêu. Chạy B0 để kiểm tra chức năng trước so sánh ghép cặp. Chỉ dùng lượt mới/phiên hoặc tuyến giữ riêng cho evaluation.

**Chỉ tiêu:** tuổi mẫu p95, gap thấp nhất độc lập, thời gian dưới ngưỡng, thời lượng tụt, đứng yên, hoàn thành, timeout/can thiệp và độ phủ ground truth. Phân tách hiệu chỉnh tuổi ảnh khỏi dự phòng phanh; không dùng người để dò ngưỡng va chạm.

**Đang thiếu:** dữ liệu phanh D, tham chiếu gap liên tục, các profile B1–B3 và định nghĩa ngưỡng gap/tụt. Chưa thu live C trước khi các mục này được khóa.

### D — Facta Universitatis: hình học camera, khoảng hở mép trước và quãng dừng

**D0 gá camera:** đo pitch thật, cao độ tâm quang học, offset dọc tới datum mép trước; chụp gá và sơ đồ trục. Cấu hình danh định hiện ghi trong code/tài liệu là cao 1,80 m, pitch xuống 30°, thân MiR dài danh định 0,89 m; phải đo lại thực tế trước khi dùng.

**D1–D3 tĩnh:** mục tiêu phẳng, MiR đứng yên, cùng datum mép trước và cùng điểm/mặt phẳng đo. Pilot **4 khoảng cách × 3 pitch × 3 lần đặt độc lập = 36 điểm**. Đề xuất giữ placement 1–2 cho calibration và placement 3 làm held-out test (24/12 điểm), để tránh rò rỉ giữa tập. So sánh axial z, chuyển đổi danh định và chuyển đổi hiệu chỉnh; ghi `z`, `y`, pitch, offset `L`, `g_ref`, `g_est`, thiếu depth, bias, MAE/median AE, P95 AE và coverage. Kiểm tra dấu bằng một phép đo tay độc lập; dùng `g = z cosθ − y sinθ − L` khi quy ước trục phù hợp.

**D4–D7 động:** dùng một MiR, một khu vực và một điều kiện sàn cố định, không tải bổ sung (0 kg); **2 tốc độ thấp × 3 lần = 6 lượt pilot**. Giao diện đặt sẵn hai trần tốc độ 0,05 và 0,10 m/s, xáo thứ tự trong từng block. Đạt tốc độ ổn định → phát cùng loại lệnh dừng → ghi đến rest. Bộ ghi hiện đánh dấu `brake_start` khi tốc độ /odom giảm ít nhất `max(0,02 m/s, 5% tốc độ trước dừng)` sau lệnh dừng; `robot_rest` khi tốc độ tịnh tiến <0,02 m/s và tốc độ quay <0,02 rad/s liên tục 0,5 s. Đây là ngưỡng khởi tạo, phải so với nhiễu trong G0 rồi khóa trước G3. Tính trễ `t_brake−t_cmd0`, thời gian dừng `t_rest−t_cmd0`, quãng dừng từ `/odom`, và ghi tốc độ thực cùng can thiệp. Tải và sàn được lấy từ cấu hình cố định; pin/firmware tự lấy từ telemetry nếu có, nếu không ghi `unknown`.

**Đang thiếu:** dụng cụ tham chiếu đã hiệu chuẩn, inclinometer hoặc cách đo pitch có sai số, datum vật lý và video/đo vị trí đồng bộ. Tốc độ 0,05/0,10 m/s là pilot bảo thủ, không đại diện cho các dải tải hoặc nhiều loại sàn. Cần kiểm tra parser/collector cho mặt phẳng; detector người hiện tại không thay thế đo mặt phẳng mục tiêu.

Các điểm D tĩnh được ghi trong `study_measurements.csv` (pixel, số frame, pitch, offset, `g_ref`, tập calibration/test). Sau khi đóng bag, có thể trích tọa độ depth/3D tương ứng bằng:

```bash
docker exec -it mir_follower_app python3 /app/experiments/scripts/process_static_geometry_bag.py \
  --bag /app/experiments/logs/four_studies/_sessions/<bag>.bag \
  --measurements /app/experiments/logs/four_studies/<run_id>/study_measurements.csv \
  --run-id <run_id>
```

Script ghi `static_geometry_processed.csv` và summary theo calibration/test; dữ liệu gốc không bị sửa.

## 4. Gói dữ liệu cho mỗi lượt

```text
logs/<study>_<phase>_<block>_<condition>_<rep>_<run_id>/
  run_metadata.json       # manifest, code/model/config, thiết bị, điều kiện, lý do dừng
  frames.csv              # frame/source/decision IDs, depth/gap, target/gate, lệnh bóng
  commands.csv            # lệnh yêu cầu, giới hạn, publish/source
  odometry.csv            # ROS stamp + host receive + vận tốc/vị trí
  stage_timing.csv        # các stage theo monotonic clock và ID frame/quyết định
  events.csv + events.jsonl # cue, che, thấy lại, identity, release, sync, dừng/rest
  gap_reference.csv       # tham chiếu độc lập; thiếu mẫu để trống, có quality/datum/method
  operator_notes.md       # bố trí, lệch protocol, lỗi thu, can thiệp
  ros_topics.bag          # chỉ khi cần topic ROS; ghi ngắn, xác nhận reopen
  RGB-D bag/video         # chỉ trong lượt cần replay/annotation, không ghi nền giữa lượt
```

Sau mỗi block, mở một bag/video, kiểm tra timestamp, mốc sync, topic thật, độ phủ tham chiếu và ghép frame–command trước khi tháo bố trí. Giữ cả lượt có lỗi hệ thống và kết quả xấu; lượt lặp nhận `run_id` mới, liên kết lượt gốc và ghi lý do.

Với gap động được annotation từ video ngoài, tạo hai CSV: `sync_anchors.csv` có `video_time_s,host_monotonic_ns` (ít nhất hai mốc ở đầu/cuối) và `gap_annotations.csv` có `video_time_s,g_ref_m` cùng datum/phương pháp/độ bất định. Công cụ ánh xạ sẽ ghi `gap_reference_annotated.csv` riêng, giữ nguyên file gốc và báo residual sync. Nếu residual vượt ngưỡng, không ghép chuỗi tham chiếu đó với log.

## 4.1 Bộ thu tự động trong giao diện

Giao diện lập **lịch phiên**, tự gán điều kiện/block/lượt, lưu trạng thái sau mỗi thao tác, kiểm tra các tệp khi kết thúc lượt và nạp hướng dẫn lượt kế tiếp. Hộp xanh luôn nêu hành động kế tiếp và thời gian giữ cử chỉ; ô vàng riêng hiển thị đồng hồ đếm ngược, tiêu chí tự dừng và trạng thái chờ robot đứng yên. G0 dùng LIVE nhưng không publish `/cmd_vel`; chọn G1 trên cùng cửa sổ sẽ mở điều khiển sau cử chỉ bắt đầu, không khởi động lại app. Mã người, mã vận hành, môi trường, MiR, sàn và tải được điền từ cấu hình cố định. Bag RGB-D chỉ bắt đầu cùng lượt đã tự bắt đầu từ cử chỉ G0, không ghi nền lúc chờ. G1 tự mở bám tốc độ thấp sau khi đủ điều kiện; sau một G1 đạt, giao diện khóa ghi thêm để tránh tạo lượt thừa. Các lượt live khác vẫn theo khóa và quy trình an toàn riêng. Luôn giữ nút dừng vật lý trong tầm với.

- **D tĩnh:** 9 lần đặt độc lập/góc camera, mỗi lượt có 4 điểm theo thứ tự khoảng cách ngẫu nhiên; tổng 36 điểm. Placement 1–2 được ghi `calibration`, placement 3 `held_out_test`. Trước khi lập phiên phải nhập bốn khoảng cách, ba pitch và số đo thực của chiều cao tâm camera/offset tới datum mép trước.
- **D phanh:** 6 lượt theo ma trận 2 trần tốc độ (0,05/0,10 m/s) × tải cố định 0 kg × 3 lần; cùng MiR và cùng sàn, thứ tự tốc độ được xáo trộn trong mỗi block. Tải, sàn, người tham gia và người vận hành được điền sẵn; pin/firmware ghi từ telemetry nếu có, nếu không để `unknown`. Đây là pilot, không tự quyết định ngưỡng an toàn cho C.
- **B pilot R0:** 12 episode: ba block gồm che một phần, che kín, decoy xuất hiện trước và đối chứng không che. Đây chỉ là baseline R0, chưa phải phép so sánh R0/R1/R2. Cần người tham gia, người hỗ trợ/decoy, video ngoài và xác nhận live/safety/consent.
- **A0, C live và so sánh R0/R1/R2:** không cho lập lịch vì các thuật toán/công cụ hoặc tham chiếu cần thiết chưa được triển khai theo kế hoạch.

File tiến độ phiên dạng JSON được lưu tại `experiments/logs/four_studies/_sessions/`; sau khi đóng mỗi lượt, log riêng nằm trong `experiments/logs/four_studies/<run_id>/` và bag RGB-D của lượt nằm cạnh file phiên. Khi khởi động lại, phiên chưa xong được khôi phục; lượt đang ghi được đánh dấu gián đoạn để người vận hành thử lại hoặc bỏ qua có lý do. Lượt lỗi được giữ nguyên, không ghi đè. Lượt chỉ tự chuyển tiếp khi bộ kiểm tra cấu trúc/dữ liệu đạt.

Trước khi lập bất kỳ phiên pilot nào, giao diện đòi G0 và G1 đạt với cùng hash code/model. G0 dùng thiết bị thật để ghi nhận nhưng không publish `/cmd_vel`; G1 mở chuyển động tốc độ thấp trong cùng phiên LIVE. Checklist code, timestamp, bag, ghép frame–lệnh–/odom và dung lượng được tự đối chiếu; GUI tự điền cấu hình LAB01/MIR100-01, sàn cố định và 0 kg tải thêm. Pin/firmware không có telemetry sẽ được ghi `unknown`, không yêu cầu nhập tay. Đây là cổng vận hành; nó không chứng minh rằng phép đo ngoài đã hiệu chuẩn. G0/G1 và pilot vẫn phải được thực hiện trên thiết bị theo hướng dẫn trên giao diện.

## 5. Đánh giá trạng thái code sau khi chuẩn bị collector

| Phần | Hiện có | Cần làm trước khi dùng làm dữ liệu chính |
|---|---|---|
| RGB-D, frame, lệnh, `/odom`, sự kiện | Logger có UTC/monotonic receive time, frame/decision IDs, stage timing, CSV sự kiện, gap reference và study measurements; G1/pilot gate đọc log G0/G1 cùng hash code/model; bag chỉ ghi trong lượt được bắt đầu | G0 tự xác nhận checksum, timestamp, bag và liên kết frame–lệnh–/odom; G1 tự ghi cử chỉ DỪNG và mốc odometry. Cấu hình lab/MiR/sàn/tải được điền sẵn; nút mở khóa chuyển động mỗi lượt vẫn là thao tác riêng |
| A scheduler | S0 tuần tự hiện hữu; stage timing cơ bản đã được ghi | Chưa có replay runner, S1/S2, queue/drop/resource telemetry và công cụ nhãn cue; GUI khóa A pilot cho tới khi đủ các phần này |
| B reacquisition | R0 hiện hữu gồm latch/10 frame; đã thêm event ReID/identity/resume cơ bản | R1/R2 chưa có; cần xác nhận owner/decoy labels, first motion và quy trình xử lý khi không thấy mặt bằng pilot |
| C age/braking | P hiện tại | Chưa có giới hạn từ tuổi ảnh/phanh; cần D pilot + ground truth rồi mới cài B1–B3 |
| D geometry/braking | Đã có form điểm ảnh/g_ref tĩnh, link tới frame bag và script deproject ROI; D_BRAKE là baseline P với event thủ công; metadata ghi tốc độ mục tiêu/tải/sàn/pin | Script hiện tính chuyển đổi danh định cho một điểm; chưa so axial/danh định/hiệu chỉnh, chưa fit mô hình giữ riêng, chưa có detector mặt phẳng; D brake cần kiểm tra tốc độ/tải và sync ngoài |
| Quy trình app | Tab hướng dẫn A–D; lịch tự động D tĩnh/D phanh/B-R0 có lưu/khôi phục, kiểm tra log, retry/skip có lý do; G0/G1 hiển thị thao tác và đếm ngược; G0 tối thiểu 30 giây/tối đa 120 giây; G1 chỉ cần một lượt hợp lệ, dừng sau ≥4 giây chuyển động + 30 frame + 40 mẫu `/odom`, giới hạn 20 giây; phải thả cử chỉ trước khi thử lại; timeout lưu chưa đạt | Cần QA G0/G1 trên thiết bị; video ngoài chỉ cần cho phép đo tham chiếu độc lập ở các nghiên cứu yêu cầu, không phải cho G0 |

Do đó **chưa được xem là sẵn sàng thu kết quả chính**. Luồng G0 tự động cần được QA trên thiết bị: làm theo prompt, xác nhận bag/timestamp/overhead, đồng thời xác nhận không có bản ghi `/cmd_vel` được publish, rồi mới qua G1. Video ngoài không còn là điều kiện cho G0; vẫn cần nguồn tham chiếu độc lập trong các phép đo A/B/C/D mà kế hoạch yêu cầu. A cần replay/S1/S2; C cần D brake pilot, gap tham chiếu và B1–B3 trước khi mở đo live. Không dùng checkbox trong giao diện thay cho kiểm tra kỹ thuật hoặc quy trình lab.
