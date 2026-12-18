# Commissioning RC – IRB 1200-5/0.9 (17/12/2026)

## 18/12 — Nhật ký demo Pick & Place RC (75 mm/s, 3°/s)

- Phiên bản mã nguồn đã commit: `28210dc` (sửa RWS); trước đó `ed11f39` (workspace mới, DO3 chưa gửi được).
- `RC_20261218_112430`: thao tác Pick & Place không xoay, 57,01 s active, RMSE 6,652 mm, P95 13,19 mm, max 14,20 mm, actual Vmax 73,25 mm/s, DO3 readback 8/8, không mất sequence/fault.
- `RC_20261218_112714`: thao tác Pick & Place có xoay Tool X/Y, 149,57 s active, RMSE 5,833 mm, P95 13,17 mm, max 13,94 mm; RMSE góc 0,232°, 8 dừng xoay trung tính (median 0,73°, settle 217 ms), actual Vmax 72,93 mm/s, DO3 readback 18/18, không mất sequence/fault.
- Bằng chứng: `logs/<tên phiên>_direct_met.csv`, `_direct_vision.csv`, `_camera_timing.csv`, `_direct_summary.txt/json`, `_session.json`; figure PNG tương ứng trong `figs/direct_egm`. Người dùng xác nhận cả hai là Pick & Place thực tế, trải nghiệm tốc độ ổn. Số POST/readback không đồng nghĩa số chu kỳ Pick & Place hoàn thành; chưa ghi số chu kỳ hoặc tỷ lệ thành công nhiệm vụ.
- Cùng commit `28210dc`: `RC_20261218_113600` (78,72 s active, RMSE bám 6,218 mm, P95 13,19 mm, max 13,88 mm, 6 dừng xoay trung tính, DO3 13/13), `RC_20261218_114317` (69,95 s active, RMSE bám 7,629 mm, P95 13,36 mm, max 14,23 mm, 3 dừng xoay trung tính, DO3 8/8). Cả hai không mất sequence/fault và có FEEDBACK_SETTLED; reference ở trong vùng cho phép. Người dùng báo lượt cuối quay màn hình; chưa xác nhận số vật thành công.
- `RC_20261218_114125_direct_fault.json`: RX_DELAY_GROWTH=101,812 ms vượt ngưỡng 100 ms lúc actual ~49 mm/s; không mất sequence, processing P95=12,86 ms (SPACE active), sender kết thúc trước khi xác nhận dừng vật lý. Không dùng phiên này làm bằng chứng hoàn thành nhiệm vụ. Không tăng tốc/nới watchdog; xác nhận trạng thái RC sau fault.

- Hai phiên bổ sung cùng commit `28210dc`: `RC_20261218_115348` (129,897 s, active 113,325 s, RMSE bám 6,082 mm, DO3 16/16) và `RC_20261218_115937` (247,720 s, active 176,881 s, RMSE bám 7,191 mm, DO3 18/19; một yêu cầu hết hạn/chưa armed). Cả hai FEEDBACK_SETTLED, không mất sequence/fault. Người dùng báo có lượt pick hai vật, chưa đối chiếu video.
- Tổng kiểm kê RC ngày 18/12: 8 phiên có metrics, 7 kết thúc bình thường, trong đó 6 phiên demo sau sửa RWS; một phiên trước sửa RWS và một phiên fault RX_DELAY_GROWTH. Không có phiên dưới 2 s; hai khoảng DO3=1 dưới 2 s là `112714` (74,97–76,48 s, 1,515 s, biên độ Z 0,223 mm) và `113600` (86,12–87,60 s, 1,484 s, biên độ Z 32,726 mm), ứng viên kiểm tra lần hút lỗi. Thời gian tính từ mẫu EGM đầu tiên theo monotonic; DO3 readback không xác nhận vật được giữ. Chưa loại bất kỳ phiên nào hoặc chốt số vật thành công nếu thiếu xác nhận quan sát/video; giữ toàn bộ log gốc.

**RWS 18/12, phiên RC_20261218_111714:** 10 yêu cầu DO3, 0 POST; 9/10 có tuổi frame lúc bắt đầu xử lý >200 ms (131–572 ms toàn bộ). Sửa giao tiếp nội bộ thành (giá trị, mốc bắt đầu đợt cử chỉ) + timestamp frame mới nhất khớp cử chỉ đã xác nhận. Một lần thử POST mỗi đợt; kiểm lại frame mới cùng đợt sau HTTP preflight, vẫn giới hạn 200 ms, SPACE/armed/AUTO/motoron; đợt trước reconnect hoặc clutch mới không được thực thi. Offline PASS (mock RWS và IPC); cần kiểm chứng DO3 vật lý, chưa đổi V/A/J hoặc guard.

## 18/12 — Thực nghiệm chuyên đề RC 75 mm/s, 3°/s (HEAD f394613)

- `RC_20261218_131432` tay giữ yên: 16,24 s active, 317 frame tay có giá trị active. RMS Euclid quanh tâm mẫu = sqrt(mean(||p_i−mean(p)||²)): raw 2,413 mm, filtered 1,029 mm (giảm 57,4%); khoảng dao động actual XYZ 2,743/2,582/1,668 mm; max khoảng cách actual từ mẫu active đầu tiên 2,889 mm, RMSE bám ref 0,245 mm. Đây là tay người giữ yên, không phải phép thử nhiễu cảm biến với mục tiêu cố định.
- `RC_20261218_131613` nhả SPACE tịnh tiến: 22 lần chuyển động (actual trước dừng 47,92–62,48 mm/s, median 60,86). Trong 500 ms, tiến thêm theo hướng trước dừng median 14,677 mm, max 15,110; tổng đường đi median 14,689 mm, max 15,235. 10 lần đủ cửa sổ settle 1 s: khoảng cách Euclid lớn nhất từ TCP tại nhả SPACE trong 1 s median 14,999 mm, max 15,527; settle median 532 ms, max 540 ms. Không suy cận dừng ở 75/150 mm/s từ đây.
- `RC_20261218_131749` nhả SPACE xoay: có cả X/Y/Z hai chiều; 16 lần đủ 500 ms (X=8, Y=5, Z=3). Actual speed mẫu ngay trước nhả median 3,002°/s (2,688–3,110); góc tiến thêm median 0,725°, max 0,728°; tổng đường góc median 0,729°, max 0,740°. Settle median 210 ms (7 lần đủ 1 s). RMSE bám góc 0,547°. Ref max 3°/s, actual angular speed P95 khi có lệnh xoay 3,154°/s, max 5,295°/s; không coi giới hạn ref là giới hạn vật lý. Pick & Place `115937` cũng có xoay Z hai chiều.
- `RC_20261218_132846` mất dấu tay: 3 lần INHIBITED, armed=0 trong khi SPACE vẫn giữ 2,959/4,137/3,355 s đến khi nhả, MCI vẫn running; chỉ re-arm khi nhả và nhấn lại. Tính từ mẫu nhận diện mất dấu, tốc độ actual ngay trước 22,41/21,05/19,13 mm/s; max khoảng cách Euclid trong 1 s 6,531/2,435/6,192 mm, tổng đường đi 6,631/2,546/6,275 mm, settle 444/298/435 ms. Không phải latency từ thời điểm tay thật rời ảnh hoặc cận an toàn ở mọi tốc độ. Settle tịnh tiến: trong 0,25 mm so với pose cuối 1 s, liên tục >=80 ms; góc dùng 0,2°. Thời gian ABB feedback.
- Cả bốn không có file fault, sequence gap hay dropped row; `131613`, `131749` có FEEDBACK_SETTLED; `131432`, `132846` kết thúc log ở WAIT_FEEDBACK (không có bằng chứng settle cuối phiên, dù các lần dừng riêng đo được). Giữ log; xác nhận robot đã đứng yên sau khi thoát. Không tăng tốc hoặc nới guard.
- Log sẵn `RC_20261218_130547` (chưa được người dùng đặt tên bài test): 667 mẫu GUARD: RC COMMISSIONING WORKSPACE, 3606 NEAR WORKSPACE BOUNDARY, 580 NEAR CONVEYOR BOUNDARY, ref Zmax 334,4399 mm, actual Zmax 334,5064 mm; actual/ref trong các box tương ứng và không có mẫu vi phạm điều kiện điểm TCP băng chuyền (min max(z−z_c,y−y_c(x))−m = 24,966/0,0055 mm). FEEDBACK_SETTLED, không fault/gap. Bằng chứng guard thực thi trên mẫu đã đi qua, không chứng minh envelope toàn robot hoặc tất cả các biên. Chưa gán loại bài test hay chủ ý điều khiển nếu chưa xác nhận.
- Nguồn: logs/<phiên>_direct_met.csv, _direct_vision.csv, _direct_summary.json/txt, _session.json; PNG tracking/error/stop_response đã có trong figs/direct_egm. Với Pick & Place, người dùng xác nhận lần gắp lại vì hút đúng nhưng nắp hộp bật mở khi nâng (đầu hút vẫn giữ), không phải lỗi DO3; chưa xác định phiên cụ thể. Không loại log.

### Kiểm kê lại phiên RC 18/12 và số lượt chuyển vật

- `111714`: XYZ, không xoay, trước sửa RWS; `114125`: chủ yếu +Y, ngắt do trễ EGM. Không tính demo hoàn chỉnh.
- `112430`: XYZ, không xoay, 1 lượt chuyển vật; `112714`: XYZ, Tool X/Y, 1; `113600`: XYZ, Tool X/Y, 1; `114317`: XYZ, Tool X/Y (chỉ Y−), 1; `115348`: XYZ, Tool X/Y, 1; `115937`: XYZ, Tool X/Z, 2; `130547`: XYZ, Tool X/Y/Z, 2. Các trục xoay ghi từ rot_cmd khác 0, không giả định mọi lệnh đều được guard cho qua. Tổng 7 phiên demo kết thúc EGM bình thường, 9 lượt chuyển vật suy từ log (chưa phải đếm vật thành công bằng video).
- Tiêu chí lượt chuyển vật: DO3 readback 0→1→0 (gộp lệnh lặp trạng thái), TCP đi từ vùng pick Y dương sang vùng place Y âm, có nâng vật; khoảng cách ngang giữa pick/place trong 9 lượt 365,6–427,7 mm. `115937`: 19,3–30,1 s bật hút nhưng kết thúc Y vẫn dương (+91,6 mm), nâng Z đến 227,7 mm; phù hợp sự cố nắp hộp theo lời người dùng, chưa xác minh video. Hai lượt chuyển sau 98,2–150,9 s và 190,4–233,8 s. `130547`: 40,1–89,7 s và 146,2–195,3 s, đều kết thúc phía place. Các lần hút/nhả ngắn hoặc cùng phía không tính lượt chuyển. Timestamps tính từ mẫu EGM đầu tiên, ghép theo monotonic readback gần nhất.
- `131432`: giữ tay đứng yên; `131613`: dừng SPACE tịnh tiến XYZ hai chiều; `131749`: dừng SPACE xoay X/Y/Z hai chiều, có tịnh tiến phụ; `132846`: mất dấu tay chủ yếu X/Z. `133418` (chưa đặt tên bài test): tịnh tiến chủ yếu X/Z, không xoay, 3 lần mất dấu, không tự re-arm khi giữ SPACE, FEEDBACK_SETTLED, không fault/gap/dropped rows. Tốc độ actual ngay trước mất dấu 64,13/16,73/9,40 mm/s; trong 1 s max khoảng cách 15,10/4,24/4,40 mm, tổng đường đi 15,15/4,36/4,71 mm; settle 540/395/411 ms theo cùng công thức trên. Dữ liệu này bổ sung mất dấu khi gần vận tốc thao tác thực cao nhất, không phải chứng minh cận an toàn.
- Người dùng báo thường chạm Zmax khi demo. Ref Zmax hiện 334,44 mm, hard actual Zmax 359,44 mm; `115348` và `130547` ở trong 1 mm dưới ref Zmax lần lượt khoảng 17,8 và 9,7 s active (đếm mẫu × 8 ms); actual peak 334,51 mm. `115937` thêm 0,46 s. Chưa sửa Zmax; đề xuất khảo sát thêm khoảng hở nếu cần, giữ 25 mm ngoài ref và mọi mặt/guard còn lại. Không dùng khoảng dự phòng đã xác nhận làm vùng thao tác.

### RC 134928 — Pick & Place sau khi người dùng nâng Zmax

- Commit `5042f1a` (người dùng sửa src/motion_guard.py và ghi `about_log.txt`: 2 objects). Session xác nhận ref Zmax=390 mm, actual hard Zmax=415 mm (+55,56 mm so với cấu hình cũ), giữ 25 mm margin, Zmin/XY/băng chuyền/V/A/J như cũ. Không thay BT1–BT3.
- `RC_20261218_134928`: 162,617 s, active 140,41 s, 20.167 mẫu, tịnh tiến XYZ và xoay Tool XYZ hai chiều. Hai lượt chuyển pick→place: 24,7–61,4 s, 103,7–148,2 s; một hút/nhả ngắn 94,3–95,2 s cùng vùng pick không tính lượt chuyển. DO3 17/18 xác nhận; một yêu cầu expired/not armed. Tổng demo hôm nay 8 phiên, 11 lượt chuyển vật suy từ chuỗi log; riêng phiên mới được người dùng ghi 2 objects.
- Ref peak Z=344,423 mm, actual=343,789 mm, thời gian active trên ref Zmax cũ 334,44 mm xấp xỉ 3,37/3,16 s (đếm mẫu × 8 ms). Không có NEAR WORKSPACE BOUNDARY, còn 454 NEAR CONVEYOR BOUNDARY và 107 GUARD: RC COMMISSIONING WORKSPACE. Không có mẫu actual/ref vượt box tương ứng hoặc điều kiện điểm TCP băng chuyền; min margin điểm TCP băng chuyền (actual/ref) 25,001/0,00057 mm. Chỉ chứng minh thao tác sử dụng phần Z mới đến độ cao đã đi qua; không xác nhận khoảng hở toàn thân/tool tới 415 mm, không khẳng định toàn miền mới đã được kiểm chứng.
- RMSE bám ref 6,894 mm, P95 13,17 mm, max 13,82 mm; RMSE góc 0,321°, actual Vmax 73,27 mm/s. RMSE raw→actual 25,297 mm, max 130,90 mm (khác sai số bám reference, gồm target–ref gap). 7 lần dừng xoay trung tính: median tiến thêm 0,72°, settle 209 ms; không có nhả SPACE khi actual >=20 mm/s. Không gap/clock fault/dropped rows/file fault; RX delay max 25,53 ms. Cuối log WAIT_FEEDBACK (actual 0,53 mm/s, 0,073°/s ở mẫu cuối), không có FEEDBACK_SETTLED; cần xác nhận robot đã đứng yên khi kết thúc. Không tăng tốc/nới guard thêm.
- Nguồn: logs/RC_20261218_134928_direct_met.csv, _direct_summary.json/txt, _session.json; figs/direct_egm/RC_20261218_134928_direct_*.png. Không xuất thêm figure/CSV.

## Cập nhật 18/12 — Hình học RC theo khảo sát băng chuyền

- Mốc A=[732,942;272,591;334,440] mm, C1=[245,042;−104,736;234,687], C2=[732,945;−266,342;234,677], C3=[732,913;−68,2954;234,722]. Giữ X/Y max theo P1, Zmin theo P2. Miền demo RC: X=[245,042;744,541], Y=[−266,342;286,499], Z=[16,5072;334,440]. Giữ file thiết kế BT1 và VC nguyên vẹn.
- Người dùng xác nhận khoảng hở vật lý thêm 25 mm bên ngoài năm mặt trừ Zmin; actual box dùng khoảng này, reference giữ biên demo năm mặt. Riêng Zmin vẫn có inset reference 25 mm cho đến khi đánh giá stop thực tế. Chưa coi 25 mm là cận sai số hoặc khoảng cách dừng an toàn.
- Biên băng chuyền: lấy z_c=max(Z_C1,Z_C2,Z_C3); y_c(x)=y_C1+(max(x,x_C1)−x_C1)(y_C3−y_C1)/(x_C3−x_C1). Với hộp quét dừng [low,high], yêu cầu low_z≥z_c+m hoặc low_y≥y_c(high_x)+m, m=0 khi kiểm feedback và 25 mm khi kiểm reference. Đây là kiểm tra bảo thủ TCP; C1–C3 là mốc khảo sát có khoảng hở, không phải mô hình chính xác bề mặt hoặc toàn thân/tool/payload. Không dùng để xác nhận tiếp xúc pick/place sát mặt bàn/băng chuyền.
- Giữ V=75 mm/s, W=3°/s, A/J, SVD, IK và góc như cũ; không cập nhật đường nhiệm vụ BT1–BT3. Chỉ lệnh RC trong nội miền đã xác nhận; chưa tiếp cận Zmin hoặc băng chuyền. Log session lưu các mốc hình học và margin; đánh giá dữ liệu tracking/stop trước khi duyệt bước tiếp.

## Cập nhật 15:32 — RC 8 ms (cần xác minh HOLD lại)

RC 153237: hai gap đơn cách 48 ms; chênh elapsed PC–ABB tăng 616,6 ms, P95 xử lý 5,91 ms. Chuyển riêng RC sang `RC_SAMPLE_MS=8`; sửa `\\SampleRate:=8` trong `EGMActPose` của `DirectPoseReal` trên RC, giữ profile, LP10, MSD40, CommTimeout=2 s. Không thay VC. Python xác nhận 7–9 ms; gap đơn 15–17 ms cho tối đa 3/1 s, cách ≥32 ms, không bù bước (motion dt=8 ms). Thêm kiểm tra tăng trễ tương đối RX (ngưỡng ứng dụng tạm 100 ms; không phải latency tuyệt đối/safety-rated). `main.py` RC_HOLD; chỉ chuyển RC khi HOLD đạt và khoảng hở được xác nhận. Miền actual ±100 mm/15°, reference ±90 mm/13°, không yêu cầu Home nếu pose đứng yên thỏa guard; V=20 mm/s, W=2°/s. Giữ nguyên guard và không cố test sát biên (max lỗi bám phiên 153237 15,03 mm, dự phòng 10 mm chưa được xác nhận). Các mục lịch sử dưới đây có thông số 4 ms hoặc ±20 mm là cấu hình cũ.

## Cập nhật: candidate RC đã được người dùng duyệt và test offline

**RC_HOLD 145604 (ESC):** 3.720 mẫu / 14,994 s, max actual drift 0,00214 mm / 0,000294°, ref drift 0, không mất sequence/clock fault/dropped rows; P95 xử lý 3,415 ms. ESC ghi 24 WAIT_FEEDBACK và 1 FEEDBACK_SETTLED, mẫu cuối actual linear/angular/joint speed = 0. Sau sender đóng, người dùng báo ABB `No data from the UdpUc device` (phản ứng timeout dự kiến). Log chỉ tới lúc sender đóng, chưa xác nhận trạng thái vật lý/controller sau timeout; cần xác nhận RAPID stopped và robot vẫn đứng yên. Lỗi summary RMSE None lặp lại, log gốc còn nguyên. Không thử mất UDP lúc đang di chuyển. Chọn timeout commissioning và kiểm tra hold ở timeout đó trước khi RC motion.

**RC_HOLD 145009:** PASS giữ pose trên RC tại Home, 4.948 mẫu/19,945 s (3 MCI_STOPPED handshake, 4.945 MCI_RUNNING), motor ON/RAPID_RUNNING, reference cố định; actual drift max 0,00344 mm/0,000369°, không mất sequence, clock fault hoặc dropped rows. P95 xử lý 3,277 ms, P95 nhận gói 4,489 ms. Người dùng bấm Stop trên FlexPendant; worker chặn gửi tiếp khi trạng thái controller thay đổi (`RC controller state not confirmed/running; no automatic restart`) đúng cơ chế fail-closed, không phải lỗi bám TCP. PP tại EGMRunPose sau Stop; chọn lại routine khi Manual, không tự khởi chạy từ dòng giữa. CommTimeout=2 s trong lần HOLD theo thử nghiệm; chưa chứng minh nguyên nhân lần đầu không có feedback. Hậu xử lý summary bị lỗi TypeError vì không có mẫu SPACE-active/Angular RMSE=None; CSV gốc vẫn có dữ liệu. Không xác nhận timing khi motion/UDP loss sau guidance active. Giữ nguyên Do Not Restart after Motors Off=Yes. Tiếp theo: xác minh mất liên lạc/stop khi đang HOLD đứng yên, chọn timeout ngắn có căn cứ trước motion commissioning; không giảm hoặc bypass bảo vệ.

Profile thực tế được tạo tên `EGM_Teleop`: Filtering / Yes / No / 0.5 / 5 / 20. Người dùng xác nhận khu vực an toàn và duyệt giới hạn commissioning 20 mm/s, 2°/s, ±20 mm từng trục XYZ và góc xoay tối đa 5° quanh Home. Phải giữ biện pháp bảo vệ độc lập hoạt động đầy đủ; các giới hạn bên dưới chỉ là lớp ứng dụng.

- `main.py`: mặc định VC; có thể chọn `RC_HOLD` (bước kiểm chứng đầu tiên) hoặc `RC` (chỉ sau khi review kết quả HOLD). Endpoint RC duy nhất 192.168.125.5 ← 192.168.125.1:6510. RC yêu cầu PB=None, RWS disabled; không thay toggle VC.
- `RC_HOLD` cố định pose reference đầu tiên, bỏ qua lệnh SPACE/cử chỉ; yêu cầu initial pose khớp Home trong 2 mm/1° và joint trong 1°; dừng gửi nếu drift actual >2 mm/1°. `RC` dùng cùng kiểm tra initial Home, vùng Home ±20 mm, orientation geodesic 5°; kiểm tra candidate và toàn envelope phanh tịnh tiến, bound bảo thủ cho displacement góc. Trần ref và mỗi bước gửi 20 mm/s, 2°/s; A/J BT2/3 giữ nguyên. Không tự động re-anchor về actual sau clutch, không chọn nhánh IK khác. Mất UDP >100 ms, sai sequence/timestamp, model mismatch, peer thay đổi, controller mất trạng thái running sau khi đã running, vượt region hoặc bước ref: sender kết thúc không tự reconnect. Controller mới là nơi thực hiện dừng khi mất liên lạc; chưa xác minh thực nghiệm hành vi này trên RC.
- OFFLINE PASS: `test_rc_commissioning_offline.py` (mock UDP localhost, HOLD bất chấp input, RC tốc độ/vùng, không reply khi sequence gap), `test_motion_guard_offline.py`, `test_egm_guard_loopback.py`, `test_polynomial_stop_offline.py`, `test_velocity_region.py`, `test_ipc_standalone.py`, `test_split_ipc_offline.py`, `test_rc_feedback_offline.py`. Không chạy controller thật từ công cụ. Timing EGM thực tế lúc motion chưa được xác nhận; RC có thể ngắt khi gặp trạng thái/sequence không đáp ứng, không coi đây là safety-rated stop.

### RAPID candidate thêm riêng vào module EGM_Teleop, không có main hoặc lệnh Move

```rapid
PROC DirectPoseReal()
    VAR egmident egmID;
    EGMGetId egmID;
    EGMSetupUC ROB_1, egmID, "EGM_Teleop", "UCdevice"
        \Pose \CommTimeout:=0.5;
    EGMActPose egmID
        \Tool:=teleVaccum
        \WObj:=wobj0,
        corrFrame, EGM_FRAME_WOBJ,
        sensorFrame, EGM_FRAME_WOBJ
        \x:=linRange \y:=linRange \z:=linRange
        \rx:=rotRange \ry:=rotRange \rz:=rotRange
        \LpFilter:=10 \SampleRate:=4 \MaxSpeedDeviation:=40;
    TPWrite "EGM RC commissioning - supervised";
    EGMRunPose egmID, EGM_STOP_HOLD
        \x \y \z \rx \ry \rz
        \CondTime:=60 \RampInTime:=0.10;
    EGMReset egmID;
    TPWrite "EGM RC guidance finished";
ENDPROC
```

`CommTimeout` tính bằng giây, chọn 0,5 s là ứng viên giao tiếp giảm từ 60 s VC, không phải thời gian dừng an toàn; kiểm tra RAPID compile trên phiên bản RW thực tế. `CondTime` là thời gian tiêu chí hội tụ phải được thỏa mãn, không phải timeout chạy. Không có ERROR handler RETRY hoặc tự khởi động lại. [ABB 3HAC073319 §5.1.14 và §5.1.9](https://library.e.abb.com/public/259850157a114d5fa9144fa0788c7700/3HAC073319%20AM%20Externally%20Guided%20Motion%20RW6-en.pdf).

### Thử nghiệm tiếp: chỉ RC_HOLD

Sau khi xác nhận RAPID hợp lệ, người phụ trách đảm bảo robot thực tế ở Home đã được tới bằng fine point RAPID (không tự chạy GoHome/GoInit trong guidance), vùng trống, bảo vệ và E-stop hoạt động, không có người trong vùng nguy hiểm. Đóng receiver-only, đặt `ROBOT_MODE="RC_HOLD"`, `PB=None`, `ENABLE_RWS=False`, chạy `main.py`; thực hiện `DirectPoseReal` theo quy trình Auto được phép, không nhấn SPACE. Quan sát TCP/joints/robot vài giây; dùng thao tác stop controller được duyệt khi kết thúc, sau đó đóng Python. Nếu có bất kỳ drift, lỗi, timeout hoặc bất thường thì dừng bằng controller, không thử lại tự động. Gửi tên log RC_HOLD và Event Log, xác nhận stop controller. Chưa chọn `RC` cho đến khi đánh giá HOLD; chỉ kiểm tra hành vi mất UDP khi đang đứng yên, dưới giám sát người vận hành. Không cố ý thử mất gói lúc robot đang di chuyển.

## Trạng thái trước commissioning

VC 132438: 7 lần SVD guard, min reference sigma 0,078004, thoát được, không Motors Off. VC 135450: 1 lần linear lead guard/45,53 s active, không angular lead guard, ESC FEEDBACK_SETTLED. P95 xử lý EGM active 5,34 ms vẫn cao hơn chu kỳ 4 ms. Các kết quả VC chỉ xác nhận logic, không chứng minh khả năng bám động học/động lực học hoặc an toàn trên RC.

`main.py` và `src/worker_direct_egm.py` vẫn khóa RC. Cấu hình dự kiến PC 192.168.125.5, controller 192.168.125.1, UDP 6510; cần xác nhận trên mạng thực. `PB=None`, RWS toggle giữ nguyên; chưa điều khiển vacuum trong commissioning đầu tiên. Trần demo VC 150 mm/s, 10°/s không phải trần commissioning RC. Workspace phần mềm, SVD/SPACE/ESC không phải chức năng an toàn của controller.

## Giai đoạn 0 – kiểm tra chỉ nhận feedback (không chạy EGMRunPose)

1. Xác nhận người phụ trách khu vực robot cho phép kiểm tra, hệ thống dừng an toàn và vùng làm việc đã được xác nhận; không có người trong vùng hoạt động khi điều khiển từ bên ngoài. Không thay đổi safety configuration, không bỏ qua interlock, không sử dụng SPACE/ESC làm dừng an toàn.
2. File `RobotStudio/EGM_Teleop.mod` và `RobotStudio/robot_config.py` lưu tool cũ telePointer. Trên RC, kiểm tra tooldata teleVaccum: TCP [18,2853; 2,10624; 330] mm, quaternion [1,0,0,0], wobj0. Kiểm tra Load Identify/mô-men quán tính với người phụ trách (dữ liệu cũ chưa xác minh đầy đủ). Không ghi đè module đang dùng hoặc RAPID main của các anh.
3. Với module RC thực tế, nếu chỉ có `StreamPointer`, thêm riêng routine **stream-only** tương đương (đổi tên và tool sang teleVaccum) sau khi người vận hành xem lại. Không gọi GoHome tự động, không dùng EGMRunPose. ABB phân biệt Position Stream và Position Guidance: [3HAC073319-001](https://library.e.abb.com/public/216538c14b5b45e0885234256451c9d0/3HAC073319%20AM%20Externally%20Guided%20Motion%20RW6-en.pdf), mục 2.2. Dùng cấu hình stream hiện có, SampleRate 16 ms; nếu khác, truyền `--expected-ms` đúng cấu hình.
4. Đóng main.py và các UDP listener khác, xác nhận PC/controller IP, khởi chạy terminal ở thư mục gốc repo (chỉ nhận, không gửi packet):

```powershell
.venv/Scripts/python.exe -m RobotStudio.test_egm_feedback --bind 192.168.125.5 --peer 192.168.125.1 --samples 200 --expected-ms 16 --timeout 30
```

5. Người vận hành chạy routine stream-only đã kiểm tra ở RC khi robot đứng yên. Gửi lại kết quả terminal và ảnh/giá trị joints + TCP trên FlexPendant (teleVaccum, wobj0). Script kiểm tra FK mô hình teleVaccum sai khác ≤2 mm/1°, toàn bộ 200 mẫu có sequence liên tiếp, median chu kỳ đúng yêu cầu và từng chu kỳ trong ±1 ms (header timestamp số nguyên ms; in histogram). Đây là tiêu chí nhất quán mô hình sơ bộ, không cấp phép chuyển động. Nếu FAIL: kiểm tra frame, tool, joint calibration, IP hoặc timing trước khi làm tiếp. Test synthetic localhost kiểm tra cơ chế decode/mismatch và không truyền packet. Kết quả RC lần đầu: joints [1,0117;5,51049;24,73744;1,56772;58,83594;-0,8223], TCP [441,8692;19,5522;242,04401] mm, max chênh FK hiển thị 0,0000 mm/0,0000°, median 16 ms, không mất sequence. FAIL ở điều kiện cũ yêu cầu mọi interval chính xác 16 ms; cần histogram thực tế trước khi kết luận timing.

## Gate trước khi chạy Pose Guidance

- Người dùng cung cấp cấu hình RC hiện có: `default Filtering No No 0.5 5 20`, `egm_rnd Raw Yes No 0.1 5 20`; chưa có profile `teleop`; `UCdevice` UDPUC 192.168.125.5:6510, đúng kết quả stream. Không sửa profile của các anh. Đề xuất tạo profile riêng teleop dựa trên default: Filtering, Do Not Restart after Motors Off=Yes, Return to Program Position when Stopped=No, Default Ramp Time=0.5 s, PPG=5 (khởi đầu RC, ứng viên VC=8), Default LP=20 Hz (RAPID guidance dự kiến chỉ định riêng LP10). Cần xác nhận tên cột/giá trị và đánh giá dừng trên controller trước guidance; không coi các tham số này là safety-rated. ABB EGM 3HAC073319-001 Rev L §4.1.3–4.1.8. Auto có thể phù hợp cho thao tác từ bên ngoài vùng robot, nhưng chỉ sau khi người có trách nhiệm xác nhận bảo vệ độc lập, interlock, E-stop và không có người trong vùng nguy hiểm; không bypass enabling device/interlock. ABB IRC5 3HAC047136-001 §1.4.2, §1.5. RC lock giữ nguyên cho đến khi xác nhận các điều kiện motion commissioning.

- RC Position Stream teleVaccum, lần 2 ngày 17/12/2026: PASS model/timing; joints [1,01186;5,51086;24,73978;1,56758;58,83537;-0,82208], TCP [441,84766;19,5522;242,02473] mm, quaternion WXYZ [0,0079558;-0,009017;0,9998584;0,0117744]. Max chênh FK hiển thị 0,0000 mm/0,0000°, 199 khoảng thời gian gồm 173 × 16 ms và 26 × 17 ms, không mất sequence; median 16 ms. Xác nhận kết nối/model tại Home, không phải xác nhận motion.
- RC Position Stream teleVaccum 4 ms, 800 mẫu: PASS model/timing. Joint [1,01186;5,51104;24,7407;1,56758;58,83514;-0,82208] deg; TCP [441,83908;19,55203;242,01683] mm; WXYZ [0,0079482;-0,0090169;0,9998584;0,0117743]. FK max 0,0001 mm/0,0000°, histogram 3:12; 4:750; 5:37, không mất sequence, median 4 ms. Kết nối và nhận feedback 4 ms tại Home đạt; chưa đo timing khi chạy motion worker đầy đủ trên RC. Không cần lặp lại bài test stream. Còn gate profile teleop/UCdevice, stop và an toàn độc lập.

- Cần xác nhận lại module RC đang nạp (mới nhất, không chỉ stream), RobotWare/options, profile `teleop` và UCdevice (Motion + Communication), tool/load, task/PP và trình tự fine point, stop/reset/communication timeout. Không sao chép nguyên routine VC có CommTimeout 60 s sang RC; phải xác minh hành vi mất UDP/stopping của controller với người phụ trách.
- Cần xác nhận giới hạn vật lý an toàn tại ô robot (kể cả swept body/tool, khoảng cách bàn/vật cản, dừng trên controller, phương thức vận hành được duyệt), kèm giới hạn tốc độ/không gian commissioning độc lập với Python. ABB *Product manual IRC5*, 3HAC047136, chương Safety: [tài liệu](https://library.e.abb.com/public/531d8ac9d3624b6a84c3250ac48bfbcf/3HAC047136%20PM%20IRC5-en.pdf).
- Chỉ sau khi các gate được xác nhận mới chuẩn bị routine guidance RC riêng (không thay main chung), profile giới hạn commissioning tốc độ thấp và sửa unlock RC tương ứng. Kiểm tra hold pose trước, thử từng bậc tự do trong vùng nhỏ ở xa kỳ dị/va chạm, stop/feedback loss theo quy trình được duyệt; không cố tình tiến tới kỳ dị trên RC. Không tự chạy RAPID, bật Motors On hoặc gửi chuyển động từ phiên ChatGPT này.

## Dữ liệu còn thiếu

1. IP đã xác nhận và kết quả feedback teleVaccum từ RC (lệnh trên).
2. Module `EGM_Teleop.mod` thực tế hiện tại và cấu hình `teleop`/UCdevice, thông tin stop khi mất kết nối.
3. Xác nhận của người phụ trách về vùng bảo vệ, giới hạn commissioning và dừng controller (kể cả tool/load).

Chưa mở RC. Khi có dữ liệu, xác định phạm vi patch tiếp và kiểm thử offline trước khi chuyển sang bước motion commissioning.
