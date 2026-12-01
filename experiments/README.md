# Thu dữ liệu cho bốn nghiên cứu MiR100

## Xem thử giao diện không cần thiết bị

Để xem giao diện thu thập dữ liệu trước khi kết nối camera/robot, chạy cửa sổ mô phỏng riêng trên máy có PyQt5:

```bash
cd /home/hung1/robot_mir
python3 src/collector_demo.py
```

Cửa sổ hiển thị trạng thái camera, ROS và MiR giả lập cùng hướng dẫn từng lượt theo lịch G0 → G1 → D tĩnh → D phanh → B-R0. Chọn một lộ trình, bấm **Giả lập bắt đầu thu đoạn này**, đợi thanh tiến độ hoàn tất rồi bấm **Tiếp theo — sang đoạn kế**. Có thể đặt lại hoặc chọn chiến dịch riêng để xem từng phần.

Chế độ này chạy độc lập với `run_mir.sh`/Docker, không mở camera, không kết nối ROS/MiR, không phát lệnh và không tạo bag, log hay phiên thực nghiệm. Số liệu và trạng thái trên màn hình chỉ là minh họa trong bộ nhớ; không dùng cho paper.

Kế hoạch thao tác hiện hành là [`paper/four_studies_data_collection_plan.md`](paper/four_studies_data_collection_plan.md). Quy trình gồm G0 kiểm tra ghi nhận, G1 kiểm tra robot ở tốc độ thấp, G2 pilot và G3 đánh giá chính. Tab E1/C1 và các tệp replay cũ chỉ phục vụ tham khảo; không dùng làm kết quả cho kế hoạch A–D.

## Thư mục dữ liệu mới

Mỗi lượt chỉ tạo thư mục khi người vận hành bắt đầu ghi:

```text
experiments/logs/four_studies/<run_id>/
├── run_metadata.json       # phiên bản, model, thiết bị, cấu hình, trạng thái lượt
├── manifest.json           # bản sao manifest
├── frames.csv              # frame, depth/gap, quyết định và lệnh
├── commands.csv            # lệnh được tạo, giới hạn và publish
├── odometry.csv            # /odom và thời gian host nhận
├── events.csv              # sự kiện có liên kết frame/decision
├── events.jsonl            # nội dung sự kiện đầy đủ
├── stage_timing.csv        # thời gian các stage
├── gap_reference.csv       # mẫu tham chiếu ngoài
├── study_measurements.csv  # điểm hình học và phép đo nhập tay
├── ground_truth.csv        # mẫu ground truth rời rạc
└── operator_notes.md       # điều kiện và sai lệch quy trình
```

Bag RealSense chỉ ghi trong lượt được yêu cầu, tại `experiments/logs/four_studies/_sessions/`. Không ghi bag nền khi chờ. `EXPERIMENT_LOGGING=1` là bắt buộc; app sẽ không bắt đầu lượt nếu không tạo được logger. Dữ liệu cũ đã được dọn khỏi `experiments/logs`; các bảng xuất và kết quả replay trong `experiments/exports` và `experiments/replay_results` được giữ lại.

## Trình tự thao tác

### G0 — kiểm tra ghi nhận

1. Chạy ở `dry_run`, giữ khóa chuyển động.
2. Trong lượt G0 ít nhất 30 giây, thử STOP, THEO DÕI, làm mất dấu mục tiêu và kiểm tra depth không hợp lệ; đánh dấu từng mốc trên giao diện.
3. Đánh dấu ít nhất hai sync marker theo video ngoài, rồi kết thúc để ứng dụng mở đọc lại bag RGB-D.
4. Chỉ qua G0 khi CSV, frame–lệnh, `/odom`, stage timing, bag và các lệnh không publish chuyển động đều đạt kiểm tra.

```bash
cd /home/hung1/robot_mir
export ROBOT_IP=192.168.12.20
export MIR_CONTROL_MODE=dry_run
export EXPERIMENT_LOGGING=1
export EXPERIMENT_RECORD_RGBD=1
./run_mir.sh
```

Bag G0 là bắt buộc để xác nhận recorder và khả năng đọc lại, nhưng chỉ ghi trong lượt G0 đã bắt đầu. Với G1, khởi động lại ứng dụng ở `live`; không cần RGB-D bag.

### G1 — kiểm tra MiR tốc độ thấp

Chỉ sau G0, trong khu vực được duyệt và có người giám sát dừng. Khởi động lại ở `live`, chọn D → D_BRAKE → G1. Giới hạn tốc độ G1 không quá 0,10 m/s; nhập tải, sàn, firmware và pin. Bag RGB-D không cần bật cho G1. Mở khóa chuyển động chỉ trong lượt, kiểm tra `/cmd_vel` với `/odom`, phát lệnh dừng rồi kết thúc lượt.

### G2 — pilot

- **B/R0:** pilot hiện có; cần RGB-D, video ngoài, đồng thuận và người hỗ trợ/decoy theo kịch bản.
- **D_STATIC:** ghi 36 điểm theo ma trận trong kế hoạch; cần RGB-D, dụng cụ đo độc lập và bề mặt mục tiêu phẳng.
- **D_BRAKE:** baseline P; cần nhập đủ điều kiện và đối chiếu mốc /odom với video ngoài.
- **A:** đang khóa đến khi có replay runner, S1/S2 và telemetry tải.
- **C:** đang khóa đến khi có dữ liệu phanh, gap tham chiếu và B1–B3.

G1 chỉ mở sau khi có log G0 hoàn tất cùng checksum code/model, có frame, stage timing và ít nhất hai sync marker. Pilot chỉ mở sau log G1 D_BRAKE có odometry chuyển động, lệnh dừng và mốc robot-rest. Các điều kiện này được đọc từ log; checkbox vẫn là xác nhận của người vận hành, không tự kiểm định chất lượng phép đo. G3 hiện khóa cho tới khi cỡ mẫu, tiêu chí và các profile được chốt.

## Kiểm tra lượt sau khi ghi

Trên máy chủ hoặc trong container, chạy validator cho từng thư mục lượt:

```bash
python3 experiments/scripts/validate_research_run.py \
  experiments/logs/four_studies/<run_id> --write-report
```

Với D tĩnh, sau khi đóng bag, chạy trong container để dùng đúng RealSense SDK:

```bash
docker exec -it mir_follower_app python3 /app/experiments/scripts/process_static_geometry_bag.py \
  --bag /app/experiments/logs/four_studies/_sessions/<bag>.bag \
  --measurements /app/experiments/logs/four_studies/<run_id>/study_measurements.csv \
  --run-id <run_id>
```

Tham chiếu liên tục từ video ngoài được ánh xạ bằng `scripts/import_gap_reference_annotations.py`; cần ít nhất hai mốc sync và phải xem residual trước khi dùng. Giữ nguyên dữ liệu gốc. Không chạy `analyze_run.py` kiểu E1 trên lượt A–D để tạo bảng kết quả paper; phần phân tích A–D còn phải hoàn thiện theo kế hoạch.
