# Thiết kế tránh kỳ dị bằng Jacobian–SVD (17/12/2026)

## 1. Vấn đề và mục tiêu

Trong phiên `RT_20261217_124816`, ABB báo lỗi **50456 – Close to singularity while External Motion Interface active**, dừng chương trình và Motors Off tại thời điểm log 27,228 s. TCP vẫn nằm trong hộp workspace nhiệm vụ. Điều này cho thấy giới hạn tọa độ TCP không đủ để loại trừ kỳ dị của tay máy.

Guard cũ kiểm tra khoảng cách hình học đến kỳ dị vai, khuỷu, cổ tay và giới hạn khớp. Ví dụ, với khuỷu, đặt $\beta=\operatorname{atan2}(d_4,a_3)$, $l=\sqrt{a_3^2+d_4^2}$ và $\phi=q_3+\beta$. Khoảng cách tâm cổ tay đến tâm vai là $r=\sqrt{a_2^2+l^2+2a_2l\cos\phi}$. Kỳ dị duỗi thẳng xảy ra tại $\phi=0$; khoảng dự trữ tầm với là $a_2+l-r$. Ngưỡng hình học cũ $|\phi|=5°$ tương đương khoảng 0,86 mm đối với mô hình IRB 1200. Trước lỗi, actual còn khoảng 13,43 mm và reference còn 7,20 mm; vì vậy ngưỡng hình học cũ chưa tác động. Không suy ra ngưỡng nội bộ ABB từ các khoảng cách này.

Mục tiêu: phát hiện suy giảm khả năng chuyển động Cartesian theo tất cả sáu bậc tự do, dự báo cả phần quỹ đạo dừng, chặn lệnh tiến sâu hơn vào vùng kỳ dị và cho phép lệnh thoát ra. Giữ nguyên V/W, A/J của BT1–3 và tốc độ xoay thao tác 10°/s.

## 2. Cơ sở lý thuyết

Với $q\in\mathbb R^6$, từ động học thuận theo DH của BT1, gọi $o_{i-1}$ là gốc hệ trục trước khớp $i$, $z_{i-1}$ là vectơ đơn vị trục khớp quay (trong Base), $p$ là vị trí TCP teleVaccum. Jacobian hình học được lập theo từng cột:

$$J_i(q)=\begin{bmatrix}z_{i-1}\times(p-o_{i-1})\\z_{i-1}\end{bmatrix},\quad \xi=\begin{bmatrix}v\\\omega\end{bmatrix}=J(q)\dot q.$$

Kỳ dị động học xảy ra khi $\operatorname{rank}(J)<6$, tương đương $\det J=0$ đối với Jacobian vuông. Tuy nhiên, định thức không thể hiện trực tiếp mức khuếch đại vận tốc và phụ thuộc cách chọn đơn vị. Hai khối của Jacobian có đơn vị khác nhau; chuẩn hóa phần tịnh tiến với chiều dài đặc trưng $L=0,9$ m (tầm với danh nghĩa, cùng quy ước BT1):

$$D_L=\operatorname{diag}(1/L,1/L,1/L,1,1,1),\quad J_n=D_LJ,\quad \xi_n=D_L\xi.$$

Thực hiện phân rã giá trị kỳ dị (singular value decomposition):

$$J_n=U\operatorname{diag}(\sigma_1,\ldots,\sigma_6)V^T,\quad \sigma_1\ge\cdots\ge\sigma_6\ge 0.$$

Đặt $s(q)=\sigma_6=\sigma_{\min}(J_n)$. Khi $s=0$ tay máy mất hạng; khi $s$ nhỏ, khả năng tạo twist theo hướng khó nhất suy giảm. Trong miền không kỳ dị:

$$\dot q=J_n^{-1}\xi_n,\qquad \|J_n^{-1}\|_2=\frac{1}{s},\qquad \|\dot q\|_2\le\frac{\|\xi_n\|_2}{s}.$$

Số điều kiện $\kappa_2=\sigma_1/\sigma_6$ cũng được tính để đối chiếu. Guard dùng $s$ vì liên hệ trực tiếp với hệ số khuếch đại tuyệt đối của động học nghịch trong quy ước chuẩn hóa đã chọn. Đây không phải khoảng cách Euclid đến kỳ dị, và không được dùng cùng ngưỡng nếu đổi $L$ hoặc mô hình tool.

## 3. Xác định ngưỡng VC

Nguồn dữ liệu: `tools/velocity_task_config.json`, kết quả `velocity_design_results/probe/design_report.json`, log gốc `logs/RT_20261217_124816_direct_met.csv`. Mô hình TCP teleVaccum [18,2853; 2,10624; 330] mm, cấu hình Home branch, Base/wobj0.

| Tập dữ liệu / trạng thái | $\sigma_{\min}(J_n)$ | Ghi chú |
|---|---:|---|
| Home | 0,28957 | $\kappa_2\approx6,80$ |
| 13 điểm đo P1–P13, nhỏ nhất | 0,16136 | P1 |
| 301 mẫu đường nhiệm vụ, nhỏ nhất | 0,17599 | BT1 |
| 156 mẫu điểm đo + xoay Tool, nhỏ nhất | 0,09070 | P1, Tool Y +10° |
| Actual ngay trước lỗi 50456 | 0,06487 | $\kappa_2\approx29,60$ |
| Reference ngay trước lỗi 50456 | 0,04768 | $\kappa_2\approx40,20$ |

Tổng cộng 470 mẫu BT1. Giá trị nhỏ nhất của các mẫu hợp lệ là $s_T=0,0907039013$; actual trước lỗi có $s_F=0,0648728272$. Chọn ngưỡng thực nghiệm ở giữa hai mốc để cân bằng khoảng cách theo đại lượng $s$ đến hai tập dữ liệu đã quan sát:

$$s_{\mathrm{stop}}=\frac{s_T+s_F}{2}=0,0777883643\approx\boxed{0,078}.$$

Ngưỡng cảnh báo chọn xấp xỉ giá trị nhỏ nhất mẫu nhiệm vụ: $s_{\mathrm{warn}}=\boxed{0,091}$ (làm tròn đến 0,001). Cảnh báo không tự dừng; mẫu nhiệm vụ ở gần P1 Tool Y +10° có thể cảnh báo nhưng chưa bị chặn. So với mẫu actual trước lỗi, ngưỡng dừng cao hơn khoảng 0,0131; so với mẫu nhiệm vụ nhỏ nhất, thấp hơn khoảng 0,0127.

Đây là **hiệu chỉnh sơ bộ bằng miền nhiệm vụ và một sự kiện VC**, không phải nghiệm tối ưu toàn cục, thông số ABB công bố, hay giới hạn safety-rated. Khảo sát hộp workspace rộng trước đó có $s$ nhỏ nhất khoảng 0,00452 và 243/1215 pose bị loại, nên không thể coi cả hộp XYZ là miền khả thi.

Đối chiếu lại đoạn cuối `124816` bằng profile dừng BT3 (tịnh tiến, orientation cố định do rot_cmd=0): dự báo phần dừng tại 26,520 s cho $s_{\min}\approx0,07797<0,078$, tức khoảng 0,708 s trước thời điểm ABB dừng. Đây là hồi kiểm trên quỹ đạo đã ghi; chưa phải kết quả vận hành lại VC bằng guard mới. Tại thời điểm sát lỗi, nhu cầu tức thời theo hướng đang đi chỉ sử dụng khoảng 19,4% trần vận tốc khớp, nên chỉ kiểm tra tốc độ khớp không thay thế được kiểm tra $s$.

## 4. Thuật toán giám sát online

Tại mỗi bước lặp EGM, trước khi gửi pose ứng viên, giải IK theo nhánh của joint feedback, không chọn nhánh khác để né giới hạn. Gọi $q_b$ là nghiệm IK của reference đã chấp nhận trước đó. Với ứng viên và lộ trình phanh polynomial của BT3, giải IK tại 5 mốc cách đều trên khoảng dừng (gồm hai đầu). Đặt

$$R_s(q)=\max(0,s_{\mathrm{stop}}-s(q)).$$

Điều kiện chấp nhận cho từng mẫu $q_k$ là $R_s(q_k)\le R_s(q_b)$ (kèm sai số số học $10^{-8}$). Khi đang ngoài vùng cấm, mọi điểm dừng dự đoán phải nằm ngoài vùng cấm. Khi đã ở trong vùng cấm, chỉ cho đi theo quỹ đạo mà độ vi phạm tại các mẫu không tăng. Do đó không khóa cứng chiều thoát kỳ dị. Các điều kiện giới hạn workspace, khớp, hình học vai/khuỷu/cổ tay, lead và peak speed của profile vẫn được xét đồng thời.

Kiểm tra bổ sung vận tốc khớp tức thời từ twist kết hợp tịnh tiến–xoay:

$$\left|\left[J_n(q_{\mathrm{ref}})^{-1}\begin{bmatrix}v_{\mathrm{ref}}/L\\\omega_{\mathrm{ref}}\end{bmatrix}\right]_i\right|\le\dot q_{i,\max}.$$

Trần danh định ABB nguồn 1 pha của BT1: [288, 240, 297, 376, 399, 600] °/s cho J1–J6, đổi rad/s trong code. So sánh thêm sai phân giữa hai reference và các điểm của profile dừng; sai phân chỉ là vận tốc trung bình trên khoảng lấy mẫu, không chứng minh peak liên tục. Khi không đạt, hủy ứng viên chưa gửi, phát profile dừng từ trạng thái cuối được chấp nhận; sau dừng và bắt kịp reference, lệnh mới (kể cả hướng thoát) đi qua cùng guard.

## 5. Triển khai và kiểm thử

- `src/motion_guard.py`: Jacobian chuẩn hóa, SVD, ngưỡng cảnh báo/chặn, kiểm tra vận tốc từ động học vi phân, dự báo dừng, nguyên tắc không tăng độ vi phạm.
- `tools/design_velocity_region.py`: tối ưu triển khai FK/Jacobian dùng chung, không đổi quy ước DH hay tool. Có kiểm tra tương đương trên 100 cấu hình ngẫu nhiên và test BT1.
- `src/worker_direct_egm.py`: cảnh báo `NEAR SVD SINGULARITY`, chặn `SVD SINGULARITY`, giữ logic phanh và thoát guard. `src/direct_egm_metrics.py`: thêm `sigma_min_ref`, các vận tốc feedback góc/khớp và `shutdown_state`.
- Đồng thời sửa blocker ESC: không kết thúc sender chỉ vì reference dừng. Cần feedback liên tiếp hợp lệ trong ít nhất 100 ms với tốc độ TCP ≤1 mm/s, tốc độ xoay ≤0,2°/s và max tốc độ khớp ≤0,5°/s; cùng điều kiện reference settled và bám pose (5 mm/0,8°), hoặc controller không ready. Các ngưỡng là tiêu chí quan sát đứng yên VC, không phải tiêu chuẩn an toàn ABB. Deadline PC 2 s: nếu chưa xác nhận, ghi `TIMEOUT_UNCONFIRMED` và báo cần thao tác dừng controller. `FEEDBACK_SETTLED` ghi vào mẫu cuối khi đủ điều kiện.
- PASS offline: `test_motion_guard_offline.py`, `test_egm_guard_loopback.py` (UDP giả lập có feedback trễ, không phải ABB servo), `test_velocity_region.py`, `test_ipc_standalone.py`, `test_split_ipc_offline.py`, `test_polynomial_stop_offline.py`. Test PyBullet gripper cũ ngoài pipeline EGM không nằm trong kết quả này.
- Đo riêng `check_candidate` với 600 lần ở Home (v=0,1 m/s, omega=0,1 rad/s, cả hai cùng hoạt động), median 2,72 ms, p95 4,53 ms, max 5,82 ms trên PC hiện tại. p95 vượt chu kỳ EGM 4 ms; chưa xác nhận khả năng đáp ứng thời gian thực cuối-cuối. Đây là điểm cần kiểm tra bằng VC; không giảm số điểm guard để đổi lấy tốc độ một cách tùy tiện.

Lệnh tái lập trên workspace Windows (không xuất CSV mới):

```powershell
$env:PYTHONPATH='.'
.venv/Scripts/python.exe tests/test_motion_guard_offline.py
.venv/Scripts/python.exe tests/test_egm_guard_loopback.py
.venv/Scripts/python.exe tests/test_velocity_region.py
```

Tái lập số liệu 470 mẫu: đọc `groups.*.min_sigma` từ `velocity_design_results/probe/design_report.json` (BT1, `--task --probe`). Giá trị tại lỗi: `normalized_sigma_min(np.deg2rad([17.8673458,65.5320587,-64.86592865,-19.6468792,106.4593277,40.1311798]))` từ joint actual trong log gốc. Không tạo CSV phụ.

## 6. Phạm vi kết luận và kiểm chứng tiếp theo

Chỉ mới xác nhận tính toán động học và logic offline. Lấy mẫu 5 điểm không loại trừ vi phạm ở giữa hai mẫu; quỹ đạo orientation của profile có tính xấp xỉ khi trục thay đổi. Mô hình danh nghĩa không thay thế mô hình bộ điều khiển ABB, không xác nhận mô-men/khả năng bám thực, va chạm, độ dài dừng actual hay mức an toàn chức năng. Dừng do gesture/SPACE/ESC là dừng reference ứng dụng, không thay cho chức năng dừng an toàn của controller.

Chỉ thử RobotStudio VC: (1) lặp lại STT3 ở tư thế giống phiên 124816, tiếp cận từ từ, quan sát cảnh báo/chặn SVD trước lỗi ABB và thử điều khiển chiều ngược; (2) thử ESC khi đang chuyển động, kiểm tra dòng cuối `FEEDBACK_SETTLED` và trạng thái controller; (3) xem log thời gian vòng EGM, mất gói, clock fault, bám pose. Kiểm chứng sau các thử nghiệm mới; chưa cho phép RC (vẫn khóa `ROBOT_MODE=VC`, localhost). Không thay RAPID, RWS toggle hoặc các thông số V/A/J.

## 7. Nguồn tham khảo

1. Mr Hảo, bài giảng **Velocity Kinematics**, `xlec04.pdf`, Chương 4, slide 34–39 (kỳ dị, hạng Jacobian, phân tách arm/wrist), 40–43 (động học vi phân nghịch, SVD/pseudoinverse). Tệp đã đối chiếu trực tiếp tại `C:/Users/BTHW/OneDrive/Documents/HCMUT/Năm 4/Robot/Mr Hao/xlec04.pdf`. Công thức Jacobian và điều kiện mất hạng dựa trên bài giảng. Chọn chuẩn hóa L=0,9 m, ngưỡng 0,078/0,091 và luật dự báo dừng là thiết kế của đồ án, không phải công thức ngưỡng từ bài giảng.
2. ABB Robotics, *Application manual – Externally Guided Motion*, RobotWare 6, 3HAC073319-001, Rev. L, §1.1, tr. 11. [Tài liệu ABB](https://library.e.abb.com/public/259850157a114d5fa9144fa0788c7700/3HAC073319%20AM%20Externally%20Guided%20Motion%20RW6-en.pdf). ABB nêu robot có thể dừng và báo lỗi gần kỳ dị; mục này không nêu ngưỡng SVD định lượng.
3. ABB Robotics, *Troubleshooting manual – IRC5*, 3HAC020738-001, mục lỗi 50456; thông báo Event Log do người dùng cung cấp ngày 17/12/2026.
4. Dữ liệu nội bộ: [kết quả BT1](../velocity_design_results/probe/design_report.json), [cấu hình](../tools/velocity_task_config.json), [BT3](bai_toan_3_thiet_ke_dung.md), `RT_20261217_124816_direct_met.csv`.
