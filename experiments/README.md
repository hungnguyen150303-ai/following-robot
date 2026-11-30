# Thu dữ liệu cho bốn nghiên cứu MiR100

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
2. Kiểm tra thông tin phiên bản, timestamp, sync marker, frame, stage timing, `/odom`, lệnh 0 và khả năng mở lại CSV/bag.
3. Chỉ bật bag test nếu cần kiểm tra recorder và dung lượng.
4. Dùng ít nhất hai mốc sync trong video ngoài để xem offset/drift.

```bash
cd /home/hung1/robot_mir
export ROBOT_IP=192.168.12.20
export MIR_CONTROL_MODE=dry_run
export EXPERIMENT_LOGGING=1
export EXPERIMENT_RECORD_RGBD=0
./run_mir.sh
```

### G1 — kiểm tra MiR tốc độ thấp

Chỉ sau G0, trong khu vực được duyệt và có người giám sát dừng. Khởi động lại ở `live`, chọn D → D_BRAKE → G1. Nhập tốc độ, tải, sàn và pin. Bag RGB-D không cần bật cho G1. Mở khóa chuyển động chỉ trong lượt, kiểm tra `/cmd_vel` với `/odom`, phát lệnh dừng rồi kết thúc lượt.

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
