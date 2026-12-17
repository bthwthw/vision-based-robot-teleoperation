# Cập nhật 17/12/2026 – chuyển sang chuẩn bị commissioning RC

- VC 132438 xác nhận tránh kỳ dị (7 lần guard, min sigma_ref 0,078004; thoát được, không Motors Off). VC 135450: 1 linear lead guard/45,53 s active, angular lead 0, P95 ref-follow 18,56 mm, ESC FEEDBACK_SETTLED, 0 seq gap/clock fault. P95 xử lý active 5,34 ms vẫn vượt chu kỳ 4 ms. Chốt cấu hình VC, không cần lặp lại kỳ dị chỉ để xác nhận chức năng.
- RC chưa mở: module RAPID trong repo có telePointer, module RC người dùng gửi lần trước có teleVaccum nhưng chỉ StreamPointer; chưa xác nhận bản mới nhất, cấu hình UCdevice/teleop và stop controller. Đã cập nhật `RobotStudio/test_egm_feedback.py` thành receiver-only có CLI, model/clock check bằng teleVaccum của BT1; `tests/test_rc_feedback_offline.py` PASS synthetic localhost, phát hiện lệch TCP và không truyền EGM. Chỉ chạy stream-only đứng yên, chưa chạy motion. Checklist và lệnh cụ thể: [docs/commissioning_RC.md](docs/commissioning_RC.md). Cần người dùng xác nhận kết quả feedback, module/profile RC và biện pháp an toàn trước khi patch RC motion.

---

# Cập nhật 17/12/2026 – giới hạn thao tác tịnh tiến 150 mm/s

- Phiên 133701: angular soft lead hoạt động, P95 sai số góc khi xoay giảm 4,42° → 2,57°, không còn ANGULAR STOP LEAD. 17 lần LINEAR FOLLOW ERROR làm phanh cả hai kênh (16 lần đang yêu cầu xoay). Trước cạnh chặn, median lead 24,83 mm, ref speed 153,04 mm/s, actual speed 27,12 mm/s. Đã xem 19 thử nghiệm trong EGM_test và about_log.txt: LP10/MSD40 đã chọn, PPG8/SR4 lag ~140 ms khi stress 20 mm/0,5 s, overshoot tối đa 0,58 mm; không đổi EGM tuning lúc này.
- Người dùng duyệt trần thao tác 150 mm/s, giới hạn mềm thành phần tốc độ hướng làm tăng lead giảm tuyến tính từ 150 mm/s tại 10 mm đến 20 mm/s tại 20 mm, giữ 20 mm/s khi lead cao hơn. Đây là trần thích ứng, không phải lệnh chạy tối thiểu; target đứng yên, phanh và guard vẫn có thể đưa v về 0. Không giảm chiều thoát/tangential. BT1 262,21 mm/s và BT2/3 A/J/stop giữ nguyên. Active cap không phải trần tuyệt đối của profile phanh (liên tục a). Guard cứng 25 mm, angular 2°–4°/5°, SVD và RC lock giữ nguyên.
- Kiểm thử offline giả lập first-order lag, tốc độ hand 180 mm/s, tau 0,10/0,15/0,20/0,25/0,35/0,45 s: peak lead tương ứng 12,77/15,32/17,23/18,78/21,08/22,82 mm, dưới guard 25 mm. Không phải mô hình servo ABB. Test cap từng mốc, không ép chuyển động lúc target dừng, hướng thoát và synthetic EGM loopback. Chưa xác nhận VC; cần test phối hợp tịnh tiến + xoay như 133701, quan sát số lần LINEAR FOLLOW ERROR và timing.

---

# Cập nhật 17/12/2026 – giảm angular lead mềm

- Phiên 132438: max reference 10°/s, 21 lần ANGULAR STOP LEAD (lead tại cạnh chặn ~4,59°), P95 lead khi có lệnh xoay 4,42° so với 1,78° phiên 124538. P95 xử lý EGM 5,80 ms so với 4,12 ms; chưa chứng minh quan hệ nhân quả. ESC cuối log `FEEDBACK_SETTLED`.
- Người dùng duyệt giảm tốc mềm xoay. `orientation_control.py`: giữ giới hạn 10°/s, giảm tuyến tính **thành phần vận tốc góc mong muốn làm tăng lead** từ 2° (cao hơn P95 cũ) đến 0 tại 4° (dự trữ 1° trước guard 5°); hướng ngược/tiếp tuyến không giảm. Khi đảo chiều, bỏ target tích lũy nhưng không reset reference/omega/alpha. Giữ A/J, BT3 và guard 5° cho cả profile dừng. Ngưỡng 2°/4° là tuning VC, không phải giới hạn robot.
- PASS polynomial (feedback trễ/frozen, hai chiều, kiểm tra 5 điểm stop và đảo chiều), synthetic EGM loopback (frozen rotation giảm mềm, không hard block, reverse giữ SPACE), motion guard. Chưa test lại RobotStudio, RC vẫn khóa. Không thay log gốc.

---

# Cập nhật 17/12/2026 – Jacobian–SVD và xác nhận feedback dừng ESC

- Người dùng xác nhận lỗi 50456 phiên 124816. Đã bổ sung guard Jacobian chuẩn hóa L=0,9 m, SVD với ngưỡng chặn VC 0,078/cảnh báo 0,091 từ min 470 mẫu nhiệm vụ 0,09070 và actual trước lỗi 0,06487; hồi kiểm dự báo dừng phát hiện khoảng 0,708 s trước lỗi. Duy trì các guard hình học, cùng nhánh IK, hướng thoát và BT1–3; thêm kiểm tra vận tốc khớp từ Jacobian nghịch. Không dùng ngưỡng này như thông số ABB hoặc an toàn RC.
- ESC chờ feedback TCP/góc/khớp dưới ngưỡng trong 100 ms liên tiếp, deadline 2 s, ghi trạng thái xác nhận/timeout. PASS 6 test offline liên quan, gồm preview SVD và feedback giả lập trễ. Chưa chạy lại RobotStudio; p95 guard riêng 4,53 ms vượt chu kỳ 4 ms, cần kiểm chứng timing. RC vẫn khóa.
- Công thức, nguồn Mr Hảo/ABB, lựa chọn ngưỡng, dữ liệu, giới hạn kết luận và test tiếp theo: [docs/bao_ve_ky_di_jacobian_svd.md](docs/bao_ve_ky_di_jacobian_svd.md). Giữ log gốc, không xuất CSV phụ.

---

# Cập nhật 17/12/2026 – kiểm thử VC cuối trước RC, còn 2 blocker

- 124245 (STT1,4): 22 lần SPACE stop moving, actual excursion median 21,53 mm, max 24,24 mm. Hai lần missing/stale hand khi SPACE active đều armed=0, latch chờ release; kết thúc actual speed 0. 124538 (STT2,6): 12 lần SPACE stop moving, median 21,93 mm, max 25,55 mm; angular SPACE moving và gesture thường ~2°, max 2,43°. Không dropped rows/clock fault. 125045 (STT5,6): người dùng xác nhận focus/re-arm OK; CSV chỉ log effective clutch nên không độc lập xác nhận physical focus. Không có ABB buộc dừng trong ba phiên này.
- **Blocker STT3** 124816: ABB motors off, MCI/RAPID stopped tại t=27,228 s, trước đó rot_cmd=0/HOLD ORIENTATION, không phải ngay khi đang xoay. Pose cuối actual J3=−64,866°, φ=q3+β=19,81°, margin tâm cổ tay đến tầm duỗi 13,43 mm; reference φ=14,50°, margin 7,20 mm, TCP [731,61;117,74;249,76] mm vẫn trong box. Phiên 112839 trước cũng actual margin khoảng 13,38 mm lúc dừng. Guard elbow 5° hiện tương đương chỉ 0,86 mm radial reserve nên bỏ sót vùng ABB từ chối. Cần Event Log ABB xác nhận mã lỗi. Đề xuất thử VC elbow margin riêng 25° (21,36 mm radial reserve, P1–P13 đo được thấp nhất 53,3°); hồi kiểm 124816 trên log reference và polynomial stop, giữ ori tĩnh, margin 25° sẽ phát hiện khoảng 0,742 s trước ABB stop. Đây là đề xuất hiệu chỉnh guard VC từ dữ liệu kiểm tra, không phải giới hạn ABB hoặc bằng chứng RC.
- **Blocker STT6**: 124538 cuối CSV reference HOLD STOP POSE, ref velocity 0, nhưng actual_speed=82,27 mm/s và ref-follow=4,796 mm; 125045 cuối CSV actual_speed=6,375 mm/s, ref-follow=0,612 mm. Shutdown hiện xét ref settled + pose gap, không xét actual speed/settling dwell; chưa chứng minh actual dừng trước khi đóng EGM sender. Cần bổ sung xác nhận tốc độ actual thấp liên tục và báo timeout rõ, kiểm tra controller stop riêng. Không thay code trong lượt đánh giá; chờ duyệt hiệu chỉnh và Event Log.

---

# Cập nhật 17/12/2026 - giảm lead tịnh tiến mềm, gộp endpoint

- RT_20261217_122141: xoay 10°/s max, không có angular stop lead block; gesture stop median 2,02° (n=4). Linear stop lead 34 lần, tại cạnh block mean lead 16,90 mm, ref speed 150,20 mm/s; 6,628 s ở trạng thái guard. Người dùng duyệt tách lead tracking khỏi dự báo braking trong vùng bình thường.
- `motion_profile.py`: chỉ giảm thành phần vận tốc mong muốn hướng làm tăng sai số bám khi norm lead >10 mm, hệ số giảm tuyến tính đến 0 tại 25 mm. Hướng ngược/tiếp tuyến không bị scale; vẫn tích phân có giới hạn V/A/J. `worker_direct_egm.py` truyền TCP actual vào tracker. `motion_guard.py` kiểm tra 25 mm trên reference hiện tại, **không cộng quãng braking tịnh tiến vào ngân sách toàn workspace**. Giữ preview swept box, IK/các guard khớp, speed viability, angular budget 5°, stop BT3 và latch lỗi. 10/25 mm là ngưỡng tuning VC, không bảo đảm actual stop 25 mm. RC khóa.
- Gộp mapping VC/RC và khóa RC vào `main.py`, bỏ file `src/egm_endpoint.py`; kiểm tra loopback trong worker vẫn nguyên, PB/RWS toggle nguyên. Không đổi giới hạn BT1-3 và angular active 10°/s.
- PASS all relevant offline tests (motion guard, polynomial, IPC, velocity region, synthetic worker loopback). Mô hình bám bậc 1 giả lập với lệnh 180 mm/s, tau 0,15 s: lead đỉnh 27,25 -> 18,50 mm; tau 0,1–0,25 s đều giảm và dưới 25 mm trong kịch bản mô phỏng. Worker loopback với lag 0,15 s cho thấy `TRACKING (LEAD LIMITED)` không block linear follow error trong đoạn test, giữ các test biên/retreat/UDP/ESC. Chưa test lại RobotStudio. Cần đánh giá actual dừng vì không còn ngân sách tổng linear stop lead 25 mm.

---

# Cập nhật 17/12/2026 – giảm tốc xoay thao tác VC

- RT_20261217_121255: người dùng xác nhận dừng biên workspace và điều khiển ngược khi giữ SPACE hoạt động. Max angular reference 23,1827°/s dù CMD_SPEED cũ 20°/s; 12 lần ANGULAR STOP LEAD, tại cạnh block mean lead 3,482° và speed 23,053°/s; 5920 mẫu chờ nhả cử chỉ (toàn phiên, không chỉ angular guard), RTF 1,000x. Giữ log gốc.
- Theo yêu cầu, CMD_SPEED=10°/s đồng thời chặn integrator xoay chủ động ở min(CMD_SPEED, MAX_REF_SPEED); BT1 MAX_REF_SPEED=23,86°/s và BT2/BT3 A/J giữ nguyên. Stop profile có thể có peak khác 10°/s do liên tục gia tốc; trần thiết kế và ngân sách reference+stop 5° không đổi. Không khẳng định speed actual hoặc stop distance actual đã được kiểm chứng.
- Sửa recovery guard: sau braking chờ actual bám ref (5 mm và 0,8°), cho phép lệnh tiếp theo qua cùng guard khi vẫn giữ SPACE, không khóa nhả gesture hoặc snap ref. Mất tracking/focus/feedback vẫn require physical release. PASS polynomial (cap 10°/s hai chiều), motion guard, synthetic loopback ép angular lead bằng feedback xoay đóng băng, catch-up rồi đảo chiều không nhả SPACE, watchdog và ESC. Chưa test VC thực sau thay đổi; RC khóa.

---

# Cập nhật 17/12/2026 - hoàn thiện guard commissioning VC

- Đã nối `src/motion_guard.py` vào luồng EGM: preview bước tịnh tiến + xoay và profile dừng trước khi gửi; từ chối bước không khả thi, quay về state cuối đã chấp nhận và braking cả hai kênh. Sau dừng, re-anchor tại reference cuối và cho phép cử chỉ ngược mà không bắt buộc nhả SPACE khi chỉ vướng geometry guard; riêng mất tracking/focus/feedback vẫn latch nhả SPACE vật lý.
- Miền demo VC lấy hộp TCP P1-P13 từ `tools/velocity_task_config.json`. Guard kiểm tra IK cùng nhánh, giới hạn khớp, kỳ dị vai/khuỷu/cổ tay, vận tốc khớp danh định pha 1, model TCP vs feedback, độ lệch reference+braking và peak speed của stop. Không thay V/W/A/J BT1-3. Cảnh báo trước biên, giữ thông báo block 1 s; `guard_status` trong metrics mới. ESC yêu cầu stop mềm, tối đa chờ 1 s khi còn feedback; nếu mất feedback hoặc hết hạn cần controller stop, không bảo đảm actual đã dừng.
- Ngưỡng VC tạm: 25 mm/5 deg cho ngân sách reference + braking tính từ actual hiện tại (không phải quãng dừng actual); 5 deg margin khớp và elbow/wrist, 10 mm shoulder radius. Cần kiểm chứng VC. Không phải hệ thống safety-rated; IK và angular sweep 5 mẫu, không chứng minh liên tục hoặc tránh va chạm, không xác nhận khả năng của RC. RC khóa, RAPID không sửa; RWS toggle và PB giữ nguyên.
- PASS: 200 IK branch kiểm tra FK ngẫu nhiên, 100 profile stop-box, inward/outward, wrist escape, lead, elbow, speed viability, model mismatch; synthetic EGM loopback qua worker thật trên cổng tạm (không dùng 6510), thử workspace, đi ngược khi giữ SPACE, tracking/focus/UDP latch (gói không hợp lệ không gia hạn watchdog), bước reference không nhảy, ESC. IPC split/standalone, polynomial, velocity region PASS. Test PyBullet gripper cũ không khả dụng như trước. Chưa chạy RobotStudio/RC sau khi sửa. Chi phí guard riêng đo khoảng median 1,33 ms, p95 2,23 ms trên PC trước tối ưu nhỏ cuối; không phải đo EGM end-to-end.
- Phiên RT_20261217_112839 cũ: ở 21,145 s reference còn 0,25 mm tới biên duỗi, actual còn 13,60 mm; 21,158 s MCI/RAPID stopped, motors off. Guard trước đây chỉ kiểm tra J5 và joint limits ở kênh xoay. Event Log ABB chưa có, không khẳng định mã lỗi.

---

# Cập nhật 17/12/2026 - draft commissioning đã hợp nhất vào workspace chính

- Sau 3 phiên RT_20261217_111213/111442/111644 (VC ~1x), giữ nguyên giới hạn BT3. Ca đi thêm 58,06 mm có khoảng 48 mm lead trước dừng và 9,9 mm reference braking; ưu tiên kiểm soát reference lead.
- Theo yêu cầu người dùng, đã chuyển phần draft đã làm vào repo chính: `main.py`, `src/egm_endpoint.py`, `src/egm_process_bridge.py`, `src/worker_direct_egm.py`, `src/worker_perception.py`, `src/motion_guard.py`, `tests/test_motion_guard_offline.py`. Giữ `PB=None`, `ENABLE_RWS=False`, `ROBOT_MODE="VC"` và khóa RC. Không đổi motion profile/limits hay RAPID.
- Đã tích hợp: phân biệt SPACE vật lý và focus/heartbeat GUI, chặn frame cũ theo thời điểm nhận, publish pose invalid, watchdog UDP theo feedback hợp lệ, polynomial stop khi mất tracking/jump và yêu cầu nhả SPACE để re-arm. Chưa chạy thử end-to-end với VC sau khi hợp nhất.
- PASS offline: IPC standalone (sửa import test cũ để dùng factory thực trong main; thêm test freshness/invalid/RC lock), split IPC, stop envelope, polynomial stop. Test gripper PyBullet cũ không chạy do `src.worker_pybullet` không còn tồn tại; ngoài pipeline EGM hiện tại. `motion_guard.py` chỉ là helper offline, chưa có bounds xác nhận và chưa nối runtime. Còn lead/joint/viability, ESC shutdown và RC commissioning; không sử dụng cho RC.

---

# Cập nhật 17/12/2026 — commissioning đang chuẩn bị

- Người dùng duyệt mục 1–6. Giữ RWS toggle, PB, nhận dạng/filter, kiến trúc. Không dùng RAPID main chung của RC; chỉ chuẩn bị routine riêng trong EGM_Teleop.
- Source Windows đã sửa trực tiếp **mục 6 VC-only**: stop 3,00/102,17 m/s²,m/s³; 4,60/155,15 rad/s²,rad/s³. Polynomial giải T theo bao norm chính xác; test offline 212+ profile và IPC pass. Tại V/W cực đại cùng gia tốc dương, peak vượt trần; trạng thái này không khả thi nếu giữ liên tục a. Chỉ cảnh báo, chưa xử lý viability. Localhost vẫn khóa. Kết quả và nguồn đã cập nhật đầu docs/bai_toan_3_thiet_ke_dung.md. Người dùng có thể test VC với main.py gốc đang chạy; không thay đổi source khác trong lúc test.
- Draft riêng tại C:/workspace/teleop_commissioning_candidate_20261217: cấu hình mode có khóa RC, physical SPACE/GUI freshness, reject frame age, publish invalid pose, UDP valid feedback watchdog, dừng polynomial khi mất tracking và latch re-arm; smoke test offline pass, chưa test worker EGM end-to-end. Helper motion_guard.py kiểm tra chính xác swept box Cartesian của polynomial, test 100 vector + hướng vào/ra pass; chưa tích hợp trong worker. Chưa làm xong joint/lead/viability và ESC shutdown. Không copy draft đè lên source đang test.
- RAPID RC người dùng gửi chỉ StreamPointer (telePointer, 16 ms, WaitTime 5, không EGMRunPose) và các routine đo/jog; teleVaccum đã khai báo đúng TCP/mass như trước, inertia vẫn cần xác nhận. Tham chiếu tài liệu EGM 3HAC073319: stream không phải guidance, guidance cần fine point. Không sửa module RC cho đến khi xác nhận UCdevice, profile teleop/default, timeout/controller stop và biện pháp an toàn. Không đổi RAPID main của các anh.

---

## Trạng thái
- 2026-12-16 14:49 UTC+7. ABB IRB 1200-5/0.9 teleop đã chạy VC, bài toán 1 có cặp V–W ứng viên trên tập mẫu, bài toán 2 cần chốt miền A–jerk theo yêu cầu thiết kế.

## Đã xong
- Chuỗi công việc là (1) V–W, (2) gia tốc và jerk, (3) profile dừng. Hiện chỉ tiếp tục bài toán 2. Thiết kế chọn A, một bộ trần cố định cho miền nhiệm vụ. Giám sát giới hạn khớp và kỳ dị là chức năng riêng.
- Kiến trúc EGM cho motion, RWS cho đầu hút, cảm biến tay điều khiển tịnh tiến Base và xoay một trục Tool X/Y/Z bằng 4/5/6. Cho phép vừa tịnh tiến vừa xoay. IRC5/RW6 đã thử feedback và IO thật, chưa commissioning EGM motion. Nguồn 1 pha, J6 danh định ±400°, guard runtime ±360°. [README](README.md), [worker EGM](src/worker_direct_egm.py).
- Demo trên bàn, vật gắp là hộp giấy rỗng, chưa có kệ. Có thể nghiêng ở mọi vị trí làm việc, chủ yếu để hút hoặc nhả. Dải ±40° X/Y và ±180° Z là dải khảo sát ban đầu. P1–P13 đã ghép XYZ, quaternion WXYZ, góc khớp trong [JSON](tools/velocity_task_config.json). TCP teleVaccum đã hiệu chuẩn, wobj0. [Script](tools/design_velocity_region.py).
- Bài toán 1 tối thiểu hóa mức dùng vận tốc khớp lớn nhất với thời gian lý tưởng đã chọn. Mốc 3 s cho đường đại diện P10→P13 trên 470 mẫu cho V = 262,21 mm/s, W = 23,86°/s, U = 73,12%. J3 tại P1 nghiêng thêm Tool Y +10° chi phối. [Bảng đánh đổi JSON](velocity_design_results/probe/design_report.json), [hình](velocity_design_results/probe/velocity_region.png).
- Lệnh tái lập từ gốc dự án là `.venv/Scripts/python.exe tools/design_velocity_region.py --config tools/velocity_task_config.json --task --probe`. Đọc `time_tradeoff`. CSV chỉ xuất thêm nếu dùng `--csv`.
- Người dùng đã gửi dòng xuất gốc teleVaccum (EGM_Teleop, robhold TRUE): TCP [18,2853, 2,10624, 330] mm, hướng Euler 0, mass 1,4 kg, CoG [4,9, 0, 10,7] mm, AOM Euler 0, mô-men [0,044, 0,008, 0,025] kg·m². Không cần xin lại dòng này; vẫn cần kiểm tra lại quán tính vì Ix−Iy−Iz=0,011 > 0. Người dùng cho phép bỏ qua hộp giấy trong phép tính sơ bộ (chưa xác nhận tải thực). [Ghi chú bài toán 2](docs/bai_toan_2_gia_toc_jerk.md).
- Đã tính lại miền A–jerk độc lập với cấu hình VC bằng S-curve trên P10→P13, XYZ thẳng và SLERP cùng tiến độ, nghỉ ở các mốc. Mốc 4,5 s chỉ minh họa. Ví dụ biên (A, jerk) SI là (0,50, 30,383), (0,60, 6,183), (0,80, 4,045). Các cặp này mới thỏa mô hình thời gian, chưa đối chiếu giới hạn gia tốc/jerk góc, khớp và tải. [Công thức và lệnh tái lập](docs/bai_toan_2_gia_toc_jerk.md#đính-chính-phương-pháp-thiết-kế).
- Đã giải biên Pareto liên tục và knee theo hướng người dùng đồng ý. Khoảng so sánh minh họa 3,5–6 s, nhánh cân bằng và chuẩn hóa A/J bằng trọng số ngang nhau cho ứng viên T=4,145160 s, A=0,845560 m/s², J=8,827314 m/s³, Aω=1,753103 rad/s², Jω=18,301706 rad/s³. Nhu cầu khớp lớn nhất 103,653 °/s² và 1098,608 °/s³ ở J3; tốc độ trên đường đại diện dưới bảng ABB. Knee phụ thuộc khoảng so sánh, chưa phải thông số chốt; vẫn cần xác minh tải và động lực học. [Phép tính, bảng khớp, độ nhạy](docs/bai_toan_2_gia_toc_jerk.md#11-biên-pareto-liên-tục-và-lựa-chọn-ứng-viên-knee), [hình Pareto](velocity_design_results/acceleration_jerk_pareto.png).
- Tại knee, đã tính phần mô-men của tool từ khối lượng và gia tốc CoG, giả thiết Base thẳng đứng: max trị tuyệt đối τ_m J1..J6=[0,639;10,796;6,153;0,543;0,306;0,033] Nm; lực đỉnh 14,918 N. Không bao gồm quán tính quay tool (dữ liệu gốc bất hợp lý), động lực học khâu và truyền động robot. Chưa đủ dữ liệu xác nhận khả năng RC. [Công thức và bảng tại mục 4](docs/bai_toan_2_gia_toc_jerk.md#4-cập-nhật-tooldata-thực-và-phần-mô-men-từ-khối-lượngcog).
- Phiên VC 14:27 dùng V = 0,26221 m/s, A = 0,5144 m/s², jerk = 17,15 m/s³. Reference chạm trần A ở 347 mẫu, jerk ở 1.132 mẫu, tốc độ tịnh tiến đỉnh 161,93 mm/s, RMSE bám vị trí 6,71 mm, RTF 0,812×. Chỉ dùng để đối chiếu thực nghiệm. [Log tổng hợp](logs/RT_20261216_142718_direct_summary.txt), [metrics](logs/RT_20261216_142718_direct_met.csv).

## Bước tiếp theo
- Đọc phần đính chính đầu ghi chú bài toán 2 trước. Từ d, góc, V–W và ngân sách thời gian thực, tính lại biên A–jerk bằng S-curve. Tính kèm cận gia tốc/jerk góc theo tiến độ và nhu cầu vận tốc, gia tốc, jerk từng khớp bằng IK liên tục và quy tắc dây chuyền.
- Đối chiếu giới hạn khớp/tải có căn cứ với tài liệu trong `C:/Users/BTHW/OneDrive/Documents/HCMUT/Năm 4/DA2/Ref`. Nếu dữ liệu chưa đủ, nêu rõ miền lý thuyết và nhu cầu khớp, đưa tiêu chí chọn ứng viên và chỉ ra phép kiểm chứng tối thiểu cần bổ sung.
- Sau mỗi lượt ghi rõ kết luận, căn cứ, phạm vi hiệu lực và việc tiếp theo kèm cách làm. Lưu phép tính cuối có thể tái lập và kết quả thực sự dùng. Hạn chế file thừa, giữ log gốc. Xin duyệt phạm vi trước khi sửa code.

## Chờ tôi quyết định
- Ngân sách thời gian thực cho ba đoạn sau khi tính ramp. 3 s đã chốt cho bài toán 1 là thời gian lý tưởng. 4,5 s hiện chỉ là kịch bản minh họa cho bài toán 2.
- Tiêu chí chọn cặp trong miền A–jerk sau khi thấy bảng đánh đổi và mức yêu cầu theo khớp. Nếu bắt buộc đạt 3 s thực tế, xem lại V–W hoặc giả thiết dừng tại các mốc.
- Phạm vi orientation khả thi theo XYZ nếu cần chốt trần chung cho toàn miền teleop. Cân hộp và xác minh dữ liệu Load Identify/RAPID khi cần tính động lực học.

## Bẫy đã gặp
- Thiết kế như hệ thống chưa từng chạy. Không dùng giá trị VC 0,600/20 hoặc 0,5144/17,15, tỷ số A/jerk 30 ms, CSV thực nghiệm hay hệ số dự phòng tự đặt làm căn cứ chọn nghiệm. Phương pháp giữ 30 ms đã bị bác. Log dùng đối chiếu sau thiết kế.
- 470 mẫu và đường nội suy không chứng minh miền liên tục. Hộp XYZ × góc ban đầu có 243/1.215 pose bị loại, còn P13 có lân cận kỳ dị trong dải góc đề xuất. Không ép người điều khiển đi qua waypoint, không tự cấm nghiêng gần bàn, không bỏ mẫu lỗi để lấy giao. [Báo cáo hộp](velocity_design_results/box/design_report.json), [hình kỳ dị](velocity_design_results/khao_sat_VW.png).
- 3 s là cận không có ramp của đường đại diện tại cặp V–W hiện tại. Với ramp hữu hạn và giả thiết nghỉ ở mốc, không đạt đúng 3 s. Không đánh đồng kết quả trên mẫu với giới hạn RC.
- Manual ABB 3HAC046982 Rev V tr.41 ghi 79 m/s² cho controlled motion và 94 m/s² cho E-stop tại CoG tải danh định, có tính trọng lực. Không suy ra đó là cận TCP/khớp hay jerk. Load Identify có Ix > Iy + Iz nếu đọc đúng ba thành phần quanh cùng gốc. Kiểm tra dữ liệu RAPID gốc, không tự sửa.
- W nằm trong [orientation_control.py](src/orientation_control.py) qua `MAX_REF_SPEED` (23,86°/s hiện tại) và `CMD_SPEED` (20°/s). `worker_direct_egm.py` chứa trần tịnh tiến. Comment cũ cạnh V/A đã lệch giá trị thực. Không chuyển sang bài toán 3 hoặc đổi tham số chạy thật khi bài toán 2 chưa chốt.
