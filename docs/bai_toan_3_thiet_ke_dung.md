# Đính chính chính sách lead tịnh tiến VC (17/12/2026, sau RT_20261217_122141)

Người dùng ưu tiên bám tay mượt và duyệt thay ngưỡng tổng quãng reference+braking 25 mm bằng bộ điều tiết sai số bám. Gọi e=p_ref−p_actual, E=||e||, u=e/E khi E>10 mm. Với vận tốc yêu cầu v_d của tracker, thành phần đi xa thêm là v_+=max(0,uᵀv_d). Đặt g=clip[(25 mm−E)/(25 mm−10 mm),0,1], rồi v_d mới=v_d−(1−g)v_+u. Khi E≤10 mm không sửa v_d. Giảm vận tốc qua integrator giới hạn A/J cũ, không giật reference, không cấm hướng ngược. Đây là lịch giảm tỷ lệ tuyến tính thiết kế cho VC, ngưỡng có thể hiệu chỉnh, **không phải giới hạn an toàn do ABB chứng nhận**. 25 mm chỉ dùng như kiểm tra sai số reference hiện tại không tăng thêm ngoài ngưỡng, không ràng buộc tổng quãng dừng dự kiến trong nội miền. Các kiểm tra biên workspace và IK/khớp/kỳ dị vẫn dự báo profile braking; angular stop budget 5° giữ nguyên. BT3 dừng khi nhả SPACE/mất tracking không thay đổi. Actual có thể đi thêm vượt 25 mm và cần đo lại; RC vẫn khóa.

Kiểm tra offline giả lập servo bậc 1 (không phải mô hình ABB) với lệnh tay 180 mm/s và tau=0,15 s: lead đỉnh 27,25 mm nếu không điều tiết, 18,50 mm khi điều tiết; loopback worker giả lập cũng PASS đoạn trễ bám, không phát guard `LINEAR FOLLOW ERROR`. Căn cứ thực nghiệm: RT_20261217_122141 có 34 lần guard tổng linear stop lead cũ, lead tại cạnh block mean 16,90 mm, vận tốc ref mean 150,20 mm/s. Không thay đổi thông số V/A/J được thiết kế bằng BT1–BT3.

---

# Bổ sung cuối bài toán 3 – kiểm tra khả thi dừng (VC, 17/12/2026)

Các thông số thiết kế BT3 bên dưới **không đổi**. Thêm điều kiện chấp nhận bước reference, không tối ưu lại A/J từ log. Với trạng thái sau bước thử, dựng profile BT3 từ v,a và ω,α; preview đồng thời theo thời gian của profile dài hơn. Nếu bước thử hoặc profile vi phạm, bỏ bước chưa gửi và thực hiện stop từ state cuối đã chấp nhận. Không reset reference về feedback để né guard. Sau stop có thể retreat theo hướng không làm xấu thêm bất kỳ biên nào; mất tracking, focus hay feedback vẫn cần nhả SPACE để re-arm.

## Căn cứ toán học

- Hộp XYZ: min/max các pose nhiệm vụ P1–P13 trong `tools/velocity_task_config.json`, đơn vị mm: X=[340,567;744,541], Y=[−233,661;286,499], Z=[16,5072;422,629]. Đây là phạm vi khảo sát demo, không phải miền tránh va chạm hoặc giới hạn ABB. Biên swept XYZ của đa thức được tính chính xác: với s=t/T, v(s)=(1−s)²[v₀(1+2s)+a₀Ts], xét s=0,1 và s=−v₀/(2v₀+a₀T) nếu thuộc (0,1), từng tọa độ. Từ hộp swept lấy cận trên norm reference−actual bằng góc xa nhất của hộp.
- IK cùng nhánh: dùng mô hình DH đã kiểm tra FK ở BT1 (`tools/design_velocity_region.py`, nguồn ROS-Industrial `abb_irb1200_support/urdf/irb1200_5_90_macro.xacro`, revision ghi trong script). Tâm cổ tay p_w=p_TCP−R₆(r_tool+[0,0,d₆]ᵀ). ρ=√(x_w²+y_w²), h=z_w−d₁, L=√(a₃²+d₄²), cosφ=(ρ²+h²−a₂²−L²)/(2a₂L). β=atan2(d₄,a₃), φ=q₃+β. Kỳ dị vai ρ=0; khuỷu sinφ=0; cổ tay sin q₅=0. Chọn dấu shoulder/elbow/wrist và wrap gần joint feedback, không thay nhánh IK để vượt giới hạn; so sánh tốc độ khớp theo bước reference và các đoạn lấy mẫu trong stop với bảng pha 1 của BT1. Ngưỡng VC thử nghiệm: margin khớp/khuỷu/cổ tay 5°, vai 10 mm; cảnh báo ở 2 lần margin. Đây không phải margin ABB chứng nhận.
- Ngân sách reference+braking từ actual: 25 mm và 5°, ứng viên **VC thử nghiệm** theo yêu cầu không tăng đáng kể so với stop PB cũ (nhóm 100–150 mm/s có một mẫu 23,18 mm, góc thường khoảng 4–5°). Đây là ngưỡng kiểm chứng reference, không suy ra giới hạn dừng actual hay an toàn RC; có thể giảm V/W đạt được. Preview kiểm tra peak norm tốc độ của polynomial phù hợp trần BT1; gần V cùng a dương có thể bị chặn sớm, không tăng A/J cho phép.
- Tịnh tiến swept box và peak norm profile có kiểm tra giải tích; IK, góc và tốc độ khớp được lấy mẫu 5 điểm theo thời gian stop (không chứng minh liên tục). Không bao hàm collision, torque, trễ servo, khả năng ABB thực hay hệ thống safety-rated. Đối chiếu FK actual/TCP theo chu kỳ 100 ms, sai khác >2 mm hoặc >1° inhibit (ngưỡng VC thử nghiệm). RC vẫn bị khóa.

Kiểm thử: `.venv/Scripts/python.exe -B tests/test_motion_guard_offline.py` và `tests/test_egm_guard_loopback.py` với `PYTHONPATH` thư mục repo. Kết quả PASS mô hình nhánh, extrema, lead, tiến/thoát biên, kỳ dị cổ tay/khuỷu, stop-speed viability, vòng worker loopback giả lập, latch tracking/focus/UDP (gói lỗi không gia hạn watchdog), bước reference không nhảy và ESC. Không sử dụng RobotStudio hay RC trong các test này. Hai log cũ dùng đối chiếu, không thay đổi log gốc.

---

# Cập nhật 17/12/2026 — ứng viên BT3 để test VC ở V–W cực đại

**Phương án hiện hành cho VC:** dùng V=262,21 mm/s và W=23,86°/s của BT1, không dùng vận tốc danh định 100 mm/s và 20°/s để chọn bộ dừng. Ưu tiên quãng đi thêm nhỏ, không tối ưu độ êm; chưa chốt khả năng RC. Phần nội dung cũ bên dưới lưu lịch sử thiết kế.

Với đa thức vận tốc bậc ba giữ v,a liên tục, đặt s=t/T. Cận chiều dài cung D=VT/2+A0 T²/12; chọn T=2D/[V/2+sqrt((V/2)²+A0 D/3)]. Cận gia tốc A_stop=max_s(6V s(1−s)/T+A0|1−4s+3s²|); jerk J_stop=6V/T²+4A0/T. Hai bậc hai trên [0,1/3] và [1/3,1] được kiểm tra đầu mút và đỉnh. Đối với góc, dùng radian và trục cố định. A0 lấy từ BT2. Nguồn phương pháp: Lynch & Park, Modern Robotics Ch.9 §9.2.2.1; hệ số tự dẫn xuất ở mục 2, không lấy log làm dữ liệu thiết kế.

| Kịch bản VC ở V/W cực đại | T (s) | A_stop (SI) | J_stop (SI) |
|---|---:|---:|---:|
| 10 mm | 0,07338 | 5,57885 | 338,26953 |
| 20 mm | 0,14175 | 2,99924 | 102,16076 |
| 30 mm | 0,20601 | 2,13816 | 53,48722 |
| 2° | 0,15151 | 4,59713 | 155,14698 |
| 3° | 0,21806 | 3,34927 | 84,71145 |

Ứng viên VC mục tiêu 20 mm/2° reference: STOP_MAX_A_MPS2=3,00; STOP_MAX_JERK_MPS3=102,17; STOP_DECEL=4,60; STOP_ANG_JERK=155,15. Đây là kịch bản test đã duyệt, không phải giới hạn robot thật. Code đã cập nhật trực tiếp trên Windows 17/12/2026, giữ localhost. Dùng cực trị giải tích của bao norm và nghiệm liên tục tìm T ngắn nhất trong bao bảo thủ (min_time=0,08 s). Không clip vận tốc khi braking. Cảnh báo peak nếu trạng thái đầu không khả thi.

Kiểm thử `python tests/test_polynomial_stop_offline.py` với PYTHONPATH là thư mục gốc (212 profile + 2 đầu vào không khả thi); IPC smoke test PASS. Trường hợp V/W max, a0 cùng hướng: T=0,14174/0,15150 s; endpoint 19,9987 mm/1,9995°; peak 265,8491 mm/s/24,4567°/s. Vượt trần là vấn đề viability của tracking, chưa xử lý; chưa áp dụng RC. Quãng dừng actual và khoảng trống vật lý vẫn phải đo, không chỉ dùng reference.

Dùng lại mô hình IK của BT1 trên P10–P13, tiến độ XYZ–SLERP đồng bộ, 101/201 nút và 2001 mẫu đạo hàm; hội tụ rtol=0,001. Vận tốc max J1..J6=[24,286;18,923;27,090;23,706;30,953;14,264] °/s; A=[278,241;227,690;341,055;261,830;365,052;164,416] °/s²; jerk=[9484,809;7763,223;11656,813;8831,516;12450,448;5600,172] °/s³. Điều kiện giả thiết đường progress, không chứng minh đường braking độc lập hay tải động lực học. ABB 3HAC046982 Rev V tr.41 chỉ nêu gia tốc CoG tải danh định (có trọng lực), không suy ra trần jerk/khớp. Vẫn cần kiểm tra Load Identify.

---

# Bài toán 3 — Thiết kế ngược thông số Polynomial braking (phương án hiện hành)

Cập nhật 17/12/2026 sau khi người dùng xác nhận mục tiêu là **hợp lý hóa A/jerk dừng bằng phương pháp tính toán, giữ Polynomial**, không phải thay thuật toán. Các phương án S-curve và kết quả đối chiếu cũ được lưu bên dưới, không phải phương án chính. Không sửa runtime. Các số dưới đây là ứng viên VC, không phải mức vận hành robot thật đã được xác nhận.

## 1. Yêu cầu và đầu vào

- Vận tốc thiết kế BT1: V=262.2120636 mm/s, W=23.86419392°/s. BT2: A_t=0.845560 m/s², J_t=8.827314 m/s³; B_t=1.753103 rad/s², K_t=18.301706 rad/s³.
- Người dùng muốn mức đi thêm tương đương các phiên VC trước, không muốn tăng. Chưa có clearance, cận lead/latency hoặc số đích actual cực đại cần bảo đảm. Không thể chuyển mục tiêu actual thành reference một cách chắc chắn từ log. Vì vậy đặt **kịch bản thiết kế VC đề xuất** để đánh giá, không tuyên bố người dùng đã chốt con số: v_n=100 mm/s, ω_n=20°/s; khi chạy đều yêu cầu D_n≤6 mm, Θ_n≤1.3° (đích góc chặt hơn ví dụ 1.5° trước, nhằm tránh nới đi thêm); với gia tốc ban đầu bất kỳ trong norm A_t/B_t, xét bao D_r≤10 mm, Θ_r≤2° ở cùng cận vận tốc đầu. Đây là yêu cầu reference minh họa được chọn để kiểm chứng mức dừng ngắn, không phải giới hạn robot hoặc nội suy ngược từ các STOP_* cũ. 100 mm/s và 20°/s là điểm thiết kế danh định đề xuất, KHÔNG thay trần vận tốc BT1 trong code. Cần tách hiệu lực danh định và toàn miền.
- Quãng đi thêm thực nghiệm được dùng đánh giá sau khi giải; không dùng A/J cũ, đỉnh CSV, tỷ lệ ramp 30 ms để tính nghiệm. Nếu muốn yêu cầu toàn miền tại V/W hoặc khoảng actual chặt hơn thì phải chốt target khác/giảm tốc trước vùng vật/bàn hoặc kiểm chứng được khả năng phanh lớn hơn.

## 2. Dẫn xuất quỹ đạo và bài toán nghịch

Chọn đa thức vận tốc bậc ba theo thời gian chuẩn hóa s=t/T, thỏa v(0)=v0, a(0)=a0, v(T)=0, a(T)=0, p(0)=p0 và điểm dừng tự do. Giải hệ hệ số và tích phân:

```text
f(s)=1−3s²+2s³; g(s)=s−2s²+s³
v(s)=v0 f(s)+a0 T g(s)
a(s)=(-6s+6s²)v0/T+(1−4s+3s²)a0
j(s)=(-6+12s)v0/T²+(-4+6s)a0/T
p(s)−p0=v0 T(s−s³+s⁴/2)+a0 T²(s²/2−2s³/3+s⁴/4)
p(T)−p0=v0 T/2+a0 T²/12
```

Các hệ số f,g không âm trên [0,1]; tích phân norm(v) bị chặn bởi D_bound=norm(v0) T/2+norm(a0) T²/12. Góc tương tự khi trục cố định; nếu vector ω đổi hướng, muốn giữ cận vật lý phải tích phân Rdot=[ω]×R, không đồng nhất rotvec với đạo hàm ω. Jerk có thể nhảy tại hai đầu, v/a liên tục nếu trạng thái đầu khả thi và giữ profile.

### 2.1. Trường hợp chạy đều (a0=0)

A_req=3v/(2T), J_req=6v/T², D=vT/2. Đặt D* trước, chọn T=2D*/v lớn nhất thỏa khoảng dừng, từ đó yêu cầu hai trần nhỏ nhất trong họ đa thức:
```text
A_req=3v²/(4D*)
J_req=3v³/(2D*²)
```
Với góc v=ω và D* bằng radian. Không dùng thử sai hoặc scan bước.

### 2.2. Trường hợp đang tăng tốc/đổi hướng, norm(a0)≤a_t

Với norm(v0)≤v và norm(a0)≤a_t, bao dài cung và cực trị trên hộp độc lập:
```text
D_bound(T)=vT/2+a_t T²/12
A_req(T)=max_s [6v s(1−s)/T + a_t|1−4s+3s²|]
J_req(T)=6v/T²+4a_t/T
T_D=2D*/[v/2+sqrt((v/2)²+a_t D*/3)]
```
A_req tính đúng cực đại của hai bậc hai ở [0,1/3] và [1/3,1], kiểm tra đầu mút và đỉnh. J_req là cực đại norm của hàm affine theo s, đạt tại s=0 với vector cùng hướng. D_bound cũng là cận độ dài cung, không phụ thuộc việc đảo chiều. T_D là thời gian lớn nhất thỏa D_bound≤D*. Hai hàm yêu cầu A/J không tăng theo T nên dùng T_D giảm đồng thời nhu cầu A/J trong họ đa thức. Với hai yêu cầu (nominal và robust), lấy max các cận của từng yêu cầu. Đây là thiết kế nghịch theo quãng đường, không cần chuẩn hóa tỷ lệ A/J. Hộp độc lập bảo thủ và bao gồm trạng thái vi phạm viability tốc độ; kết quả là cận A/J và D của reference polynomial có điều kiện, không chứng minh mọi trạng thái tracking khả thi.

Vì mục tiêu min quãng đường, không được mặc định T_D là mọi lần dừng cần dài như nhau. Với cặp trần đã chọn, tìm T nhỏ nhất khả thi theo trạng thái (kiểm cực trị chính xác v, a, jerk, đường đi và điều kiện tốc độ/không đảo chiều). Nghiệm robust trong các bảng dùng T cố định nhỏ nhất thỏa hai cận đạo hàm trên hộp; profile thích ứng có thể ngắn hơn nếu kiểm tra đầy đủ.

## 3. Nghiệm thiết kế riêng cho Polynomial tại điều kiện danh định

| Kênh / điều kiện | Yêu cầu | T_D (s) | A_req (SI) | J_req (SI) |
|---|---:|---:|---:|---:|
| Tịnh tiến 100 mm/s, a0=0 | 6 mm | 0.120000 | 1.250000 | 41.666667 |
| Tịnh tiến ≤100 mm/s, norm(a0)≤A_t | 10 mm | 0.162696 | 1.162068 | 43.455688 |
| Xoay 20°/s, α0=0 | 1.3° | 0.130000 | 4.027683 | 123.928704 |
| Xoay ≤20°/s, norm(α0)≤B_t | 2° | 0.174509 | 3.483198 | 108.957346 |

Lấy max từng cột theo kênh, làm tròn hướng tăng ở độ chính xác lưu cấu hình:

| Thông số | Ứng viên thiết kế VC |
|---|---:|
| STOP_MAX_A_MPS2 | 1.25 |
| STOP_MAX_JERK_MPS3 | 43.46 |
| STOP_DECEL | 4.03 |
| STOP_ANG_JERK | 124.0 |

Không lấy số cũ làm đầu vào: A/J suy từ v_n/ω_n, D_n/Θ_n và bao gia tốc BT2. Điểm hạn chế: target ở mục 1 là quy ước đề xuất, người dùng chưa phê duyệt giá trị cụ thể; ứng viên chỉ dùng để so sánh thiết kế và thảo luận VC, chưa triển khai.

Kiểm tra ngược với ứng viên (T=min thỏa A/J; với a=0 T=max(1.5v/A_b,sqrt(6v/J_b)); robust giải liên tục A_req(T)≤A_b, J_req≤J_b):

| Trạng thái | T cruise | D cruise | T robust | D robust |
|---|---:|---:|---:|---:|
| 100 mm/s | 0.120000 s | 6.000 mm | 0.162686 s | 9.999 mm |
| 262.212 mm/s | 0.314654 s | 41.253 mm | 0.388863 s | 61.637 mm |
| 20°/s | 0.129963 s | 1.29963° | 0.161279 s | 1.83051° |
| 23.864°/s | 0.155028 s | 1.84981° | 0.175877 s | 2.35751° |

Giá trị robust là cận đủ cho hai đạo hàm và chiều dài cung, không phải lời bảo đảm về trần tốc độ/khớp/collision/actual. Tại Vmax, 6 mm không khả thi với các trần ứng viên này. Nếu cố áp yêu cầu 6 mm tại V=262.212, a0=0 cần A=8.5944 m/s² và J=751.185 m/s³; nếu bao cả a0 thì cần A=9.017 và J=863.385, chưa có căn cứ động lực học. Vì vậy không được mượn nghiệm danh định để tuyên bố dừng ở 6 mm tại mọi vận tốc.

## 4. Bảng target độc lập ở toàn miền tốc độ (bao hộp trạng thái)

| D* tại V=262.212 mm/s | T_D (s) | A_req (m/s²) | J_req (m/s³) |
|---:|---:|---:|---:|
| 20 mm | 0.141749 | 2.99924 | 102.16076 |
| 30 mm | 0.206012 | 2.13816 | 53.48722 |
| 40 mm | 0.266831 | 1.70662 | 34.77256 |
| 50 mm | 0.324705 | 1.44691 | 25.33829 |

| Θ* tại W=23.864°/s | T_D (s) | B_req (rad/s²) | K_req (rad/s³) |
|---:|---:|---:|---:|
| 2° | 0.151512 | 4.59713 | 155.14698 |
| 3° | 0.218065 | 3.34927 | 84.71145 |
| 4° | 0.280167 | 2.72243 | 56.86720 |
| 5° | 0.338607 | 2.34416 | 42.50596 |

Không phải thông số vận hành đề xuất; bảng cho thấy đánh đổi và vì sao phải định nghĩa vận tốc ứng với yêu cầu dừng. Có thể điều chỉnh giới hạn tốc độ tại vùng gần bàn thay vì tăng A/J cực lớn. Phải kiểm tra clearance thực chứ không dùng pose đại diện như khoảng trống.

## 5. Nhu cầu khớp trên đường demo

Với bộ ứng viên mục 3, dùng cùng IK/spline 201 nút mỗi đoạn / 2001 nút đạo hàm, cận chain-rule như bản lưu trữ. Giả sử giữ đường XYZ–SLERP đồng bộ và `|sdot|≤min(V/d,W/θ)` (phải xác minh riêng); lấy gia tốc/jerk tiến độ tương ứng trần dừng tịnh tiến/góc, rồi tổng trị tuyệt đối từng hạng.

| Khớp | Cận tốc độ (°/s) | Cận A (°/s²) | Cận jerk (°/s³) |
|---|---:|---:|---:|
| J1 | 24.286 | 116.670 | 4039.302 |
| J2 | 18.923 | 103.553 | 3509.662 |
| J3 | 27.090 | 160.255 | 5417.243 |
| J4 | 23.706 | 147.542 | 5129.218 |
| J5 | 30.953 | 158.473 | 5301.445 |
| J6 | 14.264 | 88.811 | 2995.976 |

Tốc độ thấp hơn cận ABB nguồn 1 pha trên đường này; gia tốc/jerk là nhu cầu bảo thủ có điều kiện, chưa có giới hạn tương ứng để xác minh động lực học. Không lấy 79/94 m/s² CoG ABB làm cận TCP. Kiểm tra Load Identify vì Ix>Iy+Iz; chưa xác minh mô hình tải. Không chứng minh toàn miền hoặc đường dừng tự do qua cuối đoạn.

## 6. Đối chiếu sau tính toán, không làm căn cứ chọn số

Bộ thực nghiệm VC cũ 1.2/40 và 4/120 SI. Với a0=0 tại 100 mm/s và 20°/s, profile Polynomial lý tưởng chọn T nhỏ nhất theo A/J cũ cho D=6.25 mm và Θ≈1.321°. Ứng viên tính độc lập cho 6.00 mm, 1.300°. Hai nhóm khá gần ở trạng thái đó. Với ứng viên cũ, bao robust tại danh định 10.673 mm và 1.872°; ứng viên mới 9.999 mm và 1.831°. Đây là đối chiếu cùng mô hình/điều kiện; không khẳng định actual sẽ tốt hơn, code cũ chọn T bằng estimate rồi nhân 1.1 nên không đồng nhất với nghiệm T nhỏ nhất. Chênh lệch trần ứng viên so với bộ cũ nhỏ; không được chọn chúng làm safety limit vì đã qua VC.

Đối chiếu bài toán 2:
- A=0.600, J=20 và đường đại diện: 4.29886 s (mô hình); ứng viên knee A=0.845560, J=8.827314: 4.145160 s, giảm thời gian 3.58%, jerk giảm 55.86%, A tăng 40.93%. So với kịch bản 4.5 s dùng 0.51441/17.14694 (14:27), mô hình knee giảm thời gian 7.89%. Ưu điểm là trade-off theo mô hình, chưa chứng minh độ bám/khả năng robot tốt hơn vì chưa A/B cùng chuỗi lệnh, cùng VC real-time factor.
- Log 16/12/2026: RT_111715 0.896x; RT_142718 0.812x; RT_153926 1.000x. PB_214913 0.999x; PB_232249 1.000x; PB_232444 0.998x; PB_232806/232942/233102/233226/233359 đều 1.000x (làm tròn theo summary). Tất cả tám PB gần x1, không phải x0.78. RTF là ABB elapsed/PC elapsed trên đoạn liên tục dài nhất; không phải độ trễ end-to-end hoặc bằng chứng physical servo. Nguồn logs/*_direct_summary.txt.

## 7. Ràng buộc phải kiểm trước khi áp dụng

Điều kiện v/a/j không đủ để bảo đảm v≤V trong mọi trạng thái. Ví dụ v=V và a dương cùng chiều thì không thể phanh liên tục mà không vượt V. Tracking phải đảm bảo miền khả thi trước lệnh dừng; Polynomial còn cần kiểm cực trị norm(v(s))², độ lệch hướng/đảo chiều, đường dừng/collision/giới hạn khớp. Không lấy cận D bao như distance-to-obstacle đảm bảo. Phải tách D_ref với actual gồm τ_max, reference lead/actual catch-up và sai số hình học; log PB cho thấy lead là phần lớn. Các branch fault/controller không được coi là có thể luôn gửi Polynomial, và SPACE không phải safety-rated stop. Xác minh controller/safety độc lập theo ABB manual, tải/clearance, phương thức thử do phòng lab phê duyệt. Không áp dụng trực tiếp cho robot thật.

**Phạm vi xin duyệt tiếp:** giữ Polynomial, chỉ sửa nếu cần bảo đảm trạng thái tracking khả thi và cực trị đúng của profile dừng; thử VC với ứng viên và cùng trạng thái để so sánh, chưa đổi runtime limits. Không mở rộng sang S-curve.

## 8. Tái lập thiết kế nghịch

Nguồn: *Modern Robotics*, Ch.9 §9.2.2.1 (polynomial boundary conditions), giáo trình Mr Hao và manual ABB như đối chiếu trong phần lưu trữ. Công thức D, A, J và T_D tự suy ra từ đa thức/đạo hàm và bất đẳng thức tam giác. Không có công thức chọn trực tiếp bốn STOP_* trong tài liệu ABB; không khẳng định tìm thấy nguyên văn trong PDF local (pdftotext báo lỗi ở lần trước).

```python
import math
from scipy.optimize import brentq
V=.26221206359277577; W=math.radians(23.864193922908775)
A=.845560; B=2.073304*A
def req(v,a,T):
    m=0.
    for sign,l,h in [(1,0,1/3),(-1,1/3,1)]:
        c=sign*a; b=6*v/T-4*sign*a; z=-6*v/T+3*sign*a
        ss=[l,h]+([-b/(2*z)] if z and l<-b/(2*z)<h else [])
        m=max(m,*[c+b*s+z*s*s for s in ss])
    return m,6*v/T**2+4*a/T
def td(v,a,d):
    return 2*d/(v/2+math.sqrt((v/2)**2+a*d/3))
def design(v,a,d0,d1):
    t0,t1=td(v,0,d0),td(v,a,d1)
    r0,r1=req(v,0,t0),req(v,a,t1)
    return t0,t1,tuple(max(x,y) for x,y in zip(r0,r1))
print(design(.1,A,.006,.01))
print(design(math.radians(20),B,math.radians(1.3),math.radians(2)))
def check(v,a,ab,jb):
    T0=max(1.5*v/ab,math.sqrt(6*v/jb))
    ta=brentq(lambda t:req(v,a,t)[0]-ab,1e-8,100)
    tj=(4*a+math.sqrt(16*a*a+24*jb*v))/(2*jb)
    T=max(ta,tj)
    ra,rj=req(v,a,T)
    assert ra<=ab+1e-8 and rj<=jb+1e-8
    return T0,v*T0/2,T,v*T/2+a*T*T/12
for args in [(.1,A,1.25,43.46),(V,A,1.25,43.46),
             (math.radians(20),B,4.03,124),(W,B,4.03,124)]:
    print(check(*args))
assert check(.1,A,1.25,43.46)[3]<=.01
assert check(math.radians(20),B,4.03,124)[3]<=math.radians(2)
for v,a,ds in [(V,A,[.02,.03,.04,.05]),(W,B,[math.radians(x) for x in (2,3,4,5)])]:
    for d in ds:
        t=td(v,a,d); print(d,t,req(v,a,t))
```

Tái lập bảng khớp bằng script bảng khớp ở phần lưu trữ: giữ cấu hình IK/spline, thay al,jl,aw,jw bằng 1.25,43.46,4.03,124; lấy peak theo ba đoạn. Không phát sinh file CSV hoặc thay source điều khiển.

---

# Lưu trữ các phương án S-curve và đối chiếu trước đó



# Bài toán 3 — Miền thiết kế gia tốc và jerk dừng riêng (ưu tiên quãng đường)

Cập nhật 17/12/2026, sau đối chiếu 11 phiên CSV. Người dùng chọn **chưa chốt yêu cầu quãng đường/góc dừng; tính bảng đánh đổi trước**. Phần này thay thế quy ước giữ A_stop/J_stop bằng A/J tracking ở bản trước. Giữ các chứng minh S-curve, kết quả log và phương án Polynomial bên dưới để đối chiếu. Chỉ thiết kế reference, không sửa runtime hoặc xác nhận an toàn robot thật.

## 1. Bài toán nghịch từ ngân sách quãng dừng

Đầu vào độc lập: V=0.2622120636 m/s, W=0.4165087573 rad/s (23.86419392°/s), A_t=0.845560 m/s², J_t=8.827314 m/s³, B_t=1.753103 rad/s², K_t=18.301706 rad/s³ theo BT1–2. A_t/J_t là trần tracking ứng viên, không phải trần phần cứng. Thiết kế riêng A_b,J_b với A_b≥A_t và J_b≥J_t. Tương tự cho xoay. Không lấy tham số dừng cũ, đỉnh log hay tỷ số 30 ms làm căn cứ.

Mục tiêu min độ dài cung đi thêm D_ref và Θ_ref. Vì tăng A_b/J_b không có cận robot được xác minh thì mục tiêu không có nghiệm hữu hạn duy nhất, chuyển thành bài toán đạt ngân sách D* (người dùng sẽ chọn) với mức yêu cầu A_b/J_b thấp nhất theo trade-off. D* là reference kể từ lúc bắt đầu braking, chưa cộng latency, lead/actual tracking, clearance/hình học; không phải khoảng cách an toàn.

### Bao dừng sử dụng

Với một chiều, trần tốc độ v, gia tốc ban đầu tối đa a_t và cận phanh a_b,j_b, tại a0=0:
```text
T0(v,a_b,j_b)=2 sqrt(v/j_b)       nếu v≤a_b²/j_b
             =v/a_b+a_b/j_b       nếu v>a_b²/j_b
D0=v*T0/2
```
Với a0>0 và tốc độ đầu hợp lệ v0+a0²/(2j_b)≤v, cực đại scalar (nếu a_t≤sqrt(2j_b v), thỏa trong các bảng) là:
```text
T_max=T0+a_t/j_b
D_scalar,max=D0+v a_t/j_b−a_t³/(6j_b²)
```
Chứng minh tương tự mục 4 bản trước nhưng dùng trần phanh riêng và trần gia tốc lúc nhận lệnh riêng. Với a0≤0, dừng tối ưu không cần xa hơn trường hợp a0=0 ở cùng v. Gia tốc đầu dương nhỏ hơn a_t không tạo cực đại lớn hơn vì đạo hàm của hạng cộng thêm là v/j_b−a0²/(2j_b²)≥0. Trạng thái đầu này là hộp admissible theo cận braking, có thể rộng hơn miền tracking thực, nên bảo thủ.

Để tính cho cả đổi hướng vector, dùng phương án hai pha ở mục 5 bản trước: xóa a theo jerk ngược hướng a0, rồi S-curve dọc v1. Điều kiện đủ norm(v0), norm(v1)≤v và không đảo chiều chiếu lên hướng ban đầu; không tự bỏ điều kiện này khi chọn trần lớn. v1=v0+a0 norm(a0)/(2j_b). Độ dài pha xóa gia tốc ≤v a_t/j_b. Chọn bao vector bảo thủ (không phải nghiệm tối ưu 3D):
```text
D_bound(v,a_t,a_b,j_b) = v T0(v,a_b,j_b)/2 + v a_t/j_b
T_bound = T0(v,a_b,j_b)+a_t/j_b
```
Tính cho từng kênh tịnh tiến/góc độc lập (xoay vector cần tích phân ω vật lý trên SO(3)). Đây là cận trên có điều kiện của thuật toán đề xuất, không khẳng định robot thật chạy được.

## 2. Miền Pareto liên tục và tiêu chí chọn ứng viên

Giữ v,a_t,j_t; đặt T_lim(j_b)=2(D*/v−a_t/j_b). Điều kiện đạt D* là T0≤T_lim. T0 nhỏ nhất khi không bị giới hạn a_b là 2 sqrt(v/j_b), do đó nghiệm jerk tối thiểu j_min là giao của j_b≥j_t với:
```text
v sqrt(v/j_b)+v a_t/j_b ≤ D*
```
Vế trái giảm liên tục; giải phương trình hoặc đặt z=1/sqrt(j_b), giải v a_t z² + v sqrt(v) z − D*=0. Với mỗi j_b≥j_min, gia tốc tối thiểu trên miền phanh là:
```text
a_req(j_b)=max(a_t, 2v/[T_lim+sqrt(T_lim²−4v/j_b)])
```
Đây là nghiệm nhỏ của a_b²/j_b−T_lim a_b+v=0, biểu diễn ổn định số; nếu a_req≥sqrt(v j_b) thì đã tới vùng triangular và tăng thêm a_b không làm giảm quãng dừng. Trường hợp D* quá lớn khiến j_t và a_t đã đủ, không tăng. Khi j_b→∞, a_req→max(a_t,v²/(2D*)). Hai cận riêng a_inf và j_min không mặc nhiên là một cặp đủ điều kiện.

Tiêu chí chọn một ứng viên minh họa trên mỗi hàng: min λ=max(a_b/a_t,j_b/j_t) với λ≥1. Vì D_bound giảm khi mỗi trần tăng, tại λ cho trước mức a_b=λ a_t, j_b=λ j_t là tốt nhất trong hộp ấy. Giải D_bound(v,a_t,λa_t,λj_t)=D* bằng Brent; sau đó bỏ phần gia tốc dư trên nhánh triangular (a_b=max(a_t,min(λa_t,sqrt(vj_b)))). Không chọn lưới bước nhảy, không dùng log để chọn λ. Chuẩn hóa theo BT2 là chính sách minh họa cân bằng so với tracking, không có nghĩa A và jerk vật lý có cùng chi phí hoặc là tỷ số bắt buộc. Khi có cận động lực học thay bằng cận thật hoặc tối ưu mức sử dụng khớp.

## 3. Bảng đánh đổi — reference tại V/W thiết kế

### Tịnh tiến (V=262.212 mm/s)

| D* (mm) | A_b (m/s²) | J_b (m/s³) | T_bound (s) | λ |
|---:|---:|---:|---:|---:|
| 80 | 0.84556 | 8.82731 | 0.50168 | 1.000 |
| 60 | 1.17230 | 12.23833 | 0.38855 | 1.386 |
| 50 | 1.48540 | 15.50699 | 0.32684 | 1.757 |
| 40 | 2.02670 | 21.15792 | 0.26513 | 2.397 |
| 30 | 2.94898 | 33.16578 | 0.20333 | 3.757 |
| 20 | 4.13991 | 65.36248 | 0.13961 | 7.405 |
| 10 | 7.63679 | 222.41738 | 0.07247 | 25.196 |

Hàng 80 mm không phải dừng đúng 80 mm: với các trần BT2, bao đã là 78.332 mm. Ở hàng 30/20/10 mm gia tốc được giảm từ λa_t xuống ngưỡng triangular, không dùng gia tốc thừa.

### Xoay (W=23.864°/s)

| Θ* (°) | B_b (rad/s²) | K_b (rad/s³) | T_bound (s) | λ |
|---:|---:|---:|---:|---:|
| 6.5 | 1.75310 | 18.30171 | 0.42916 | 1.000 |
| 5 | 2.32751 | 24.29829 | 0.34689 | 1.328 |
| 4 | 3.14217 | 32.80301 | 0.28179 | 1.792 |
| 3 | 4.58112 | 50.38702 | 0.21663 | 2.753 |
| 2 | 6.34333 | 96.60743 | 0.14947 | 5.279 |
| 1 | 11.46015 | 315.32366 | 0.07825 | 17.229 |

Hàng 6.5° dùng BT2 cho bao 6.26376°. Các target độc lập; có thể chọn kết hợp bất kỳ sau kiểm tra khớp/clearance. Không phải thông số khuyến nghị thực thi trên robot. Cột λ lớn là dấu hiệu phải xem lại tốc độ hoặc ngân sách, không phải mức sử dụng ABB.

### Ví dụ miền A–J cho cùng ngân sách 40 mm / 3°

| J_b (m/s³) | A_b tối thiểu (m/s²) | K_b (rad/s³) | B_b tối thiểu (rad/s²) |
|---:|---:|---:|---:|
| 20.88229 | 2.34000 | 50.38702 | 4.58112 |
| 26.10286 | 1.40652 | 62.98377 | 2.73394 |
| 31.32344 | 1.23957 | 75.58053 | 2.40453 |
| 41.76458 | 1.10056 | 100.77404 | 2.13062 |
| 62.64687 | 1.00029 | 151.16106 | 1.93331 |
| 104.41145 | 0.93671 | 251.93510 | 1.80833 |

Hai biên độc lập; các dòng được chọn để minh họa liên tục, không phải các nghiệm duy nhất. Cực hạn A_b→0.85944 khi J_b→∞ cho 40 mm; B_b→1.75310 khi jerk đủ lớn cho 3°. Không lấy cực hạn jerk vô hạn làm nghiệm vật lý.

## 4. Hướng khác: giảm vận tốc khi đến gần bàn/vật

Nếu giữ A/J braking bằng BT2, giải ngược D_bound(v',a_t,a_t,j_t)=D* theo v' bằng Brent; tính cả bao vector. Đây là trần reference có điều kiện, không phải cận tốc độ an toàn.

| D* (mm) | V' (mm/s) | Θ* (°) | W' (°/s) |
|---:|---:|---:|---:|
| 20 | 98.922 | 1 | 5.863 |
| 30 | 134.425 | 2 | 10.267 |
| 40 | 165.570 | 3 | 14.045 |
| 50 | 193.652 | 4 | 17.377 |
| 60 | 219.429 | 5 | 20.392 |

Giảm V/W theo vùng giảm yêu cầu phanh mà không cần chứng nhận trần A/J mới. Đặc biệt gần mặt bàn, không thể mặc định khoảng trống hàng chục mm. Phải đảm bảo điều kiện khả thi đầu vào trong tracking, đường đi/clearance và trạng thái bám trước khi dừng. Mục tiêu actual còn cần τ và lead bao trên, không lấy RMSE hay median log làm cận. Khi có khoảng trống hình học thực mới suy ra D*≤D_available−Vτ−E_track−E_geometry; nếu v thay đổi, tính lại các hạng phụ thuộc v. Không dùng guard phần mềm thay safety controller.

## 5. Nhu cầu từng khớp trên đường đại diện

Dùng IK 201 nút mỗi đoạn, spline và đánh giá 2001 nút, cận theo quy tắc dây chuyền phần trước. Trên đường XYZ–SLERP đồng bộ, u=min(V/d,W/θ), a_s=min(A_b/d,B_b/θ), j_s=min(J_b/d,K_b/θ); tính cận tổng trị tuyệt đối từng hạng. Các số này là nhu cầu bảo thủ có điều kiện trên mẫu, không phải gia tốc/jerk khớp ABB cho phép, không bảo đảm dừng 6D tùy ý hoặc không va chạm. Tốc độ không tăng, đỉnh 30.95°/s tại J5, vẫn dưới cận ABB cho đường này.

| D*/Θ* | Max A khớp (°/s²) | Max jerk (°/s³) |
|---|---:|---:|
| 60 mm / 5° | 152.23 (J3) | 1715.01 (J3) |
| 50 mm / 4° | 186.26 (J5) | 2164.16 (J3) |
| 40 mm / 3° | 252.64 (J3) | 2940.66 (J3) |
| 30 mm / 2° | 365.96 (J3) | 4509.53 (J3) |
| 20 mm / 1° | 512.29 (J3) | 8264.54 (J3) |

Chi tiết mẫu 40 mm / 3° (không phải target đã chốt):
| Khớp | Tốc độ (°/s) | Gia tốc (°/s²) | Jerk (°/s³) |
|---|---:|---:|---:|
| J1 | 24.29 | 188.27 | 1995.63 |
| J2 | 18.92 | 164.25 | 1835.02 |
| J3 | 27.09 | 252.64 | 2940.66 |
| J4 | 23.71 | 239.18 | 2499.57 |
| J5 | 30.95 | 250.16 | 2765.79 |
| J6 | 14.26 | 140.42 | 1580.85 |

Chưa có cận gia tốc/jerk khớp và dữ liệu quán tính tool hợp lệ, không được hợp thức hóa mức này bằng trần 79/94 m/s² tại CoG hay kết quả mô phỏng. So với BT2, mức tăng nhu cầu là đáng kể. Cần xác minh bằng dữ liệu ABB/RobotLoad/commissioning sau khi được phê duyệt; riêng lỗi EGM/mất truyền thông phải xử lý bằng controller/safety riêng.

## 6. Tái lập bảng (không tạo CSV)

Nguồn công thức S-curve và các tài liệu ABB/Mr Hao vẫn như phần trước; miền nghịch, công thức Pareto, phương pháp chuẩn hóa và bao vector là tự dẫn xuất ở trên. Dùng Python trong .venv từ gốc dự án.

```python
import math,json
import numpy as np
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation,Slerp
from scipy.interpolate import CubicSpline
from tools import design_velocity_region as r
cfg=json.load(open('tools/velocity_task_config.json'))
row=json.load(open('velocity_design_results/probe/design_report.json'))['time_tradeoff']['selected']
V,W=row['V_mm_s']/1000,np.deg2rad(row['W_deg_s'])
A,J=.845560,8.827314
B,K=2.073304*A,2.073304*J

def t0(v,a,j): return 2*math.sqrt(v/j) if v<=a*a/j else v/a+a/j
def env(v,a0,a,j): return v*(t0(v,a,j)/2+a0/j)
def balanced(v,a,j,d):
    l=1 if env(v,a,a,j)<=d else brentq(lambda k:env(v,a,k*a,k*j)-d,1,1e7)
    jb=l*j; ab=max(a,min(l*a,math.sqrt(v*jb)))
    assert env(v,a,ab,jb)<=d+1e-10
    return ab,jb,l,t0(v,ab,jb)+a/jb

for v,a,j,ds in [(V,A,J,np.array([80,60,50,40,30,20,10])/1000),
                  (W,B,K,np.deg2rad([6.5,5,4,3,2,1]))]:
    for d in ds: print(d,balanced(v,a,j,d))
    for d in ds:
        print('inverse V',d,brentq(lambda u:env(u,a,a,j)-d,1e-9,10))

for v,a,j,d in [(V,A,J,.04),(W,B,K,np.deg2rad(3))]:
    j0=max(j,brentq(lambda x:v*math.sqrt(v/x)+v*a/x-d,1e-6,1e9))
    for m in [1,1.25,1.5,2,3,5]:
        jb=j0*m; t=2*(d/v-a/jb)
        ab=max(a,2*v/(t+math.sqrt(max(0,t*t-4*v/jb))))
        assert env(v,a,ab,jb)<=d+1e-9
        print('pareto',ab,jb)

p,quat,q=zip(*(cfg['measured'][n] for n in cfg['paths'][0]))
rot=Rotation.from_quat(np.array(quat)[:,[1,2,3,0]])
lo,hi=r.validate(cfg); geom=[]
for i in range(len(p)-1):
    d=np.linalg.norm(np.array(p[i+1])-p[i])/1000
    th=(rot[i].inv()*rot[i+1]).magnitude()
    ss=np.linspace(0,1,201)
    qs=[]; last=np.deg2rad(q[i])
    for s,rr in zip(ss,Slerp([0,1],rot[i:i+2])(ss)):
        pos=(np.array(p[i])*(1-s)+np.array(p[i+1])*s)/1000
        sol,sing=r.ik(pos,rr.as_matrix(),lo,hi)
        assert not sing
        last=min((x for x in sol if r.branch_of(x)==r.branch_of(r.HOME)),key=lambda x:np.linalg.norm(x-last))
        qs.append(last)
    np.testing.assert_allclose(np.rad2deg(qs[-1]),q[i+1],atol=.001)
    fit=CubicSpline(ss,np.rad2deg(qs)); x=np.linspace(0,1,2001)
    geom.append((d,th,*[np.abs(fit(x,k)) for k in (1,2,3)]))
for dl,dw in [(60,5),(50,4),(40,3),(30,2),(20,1)]:
    al,jl,*_=balanced(V,A,J,dl/1000)
    aw,jw,*_=balanced(W,B,K,np.deg2rad(dw))
    peak=np.zeros((3,6))
    for d,th,c1,c2,c3 in geom:
        u=min(V/d,W/th); a=min(al/d,aw/th); j=min(jl/d,jw/th)
        peak=np.maximum(peak,np.array([c1*u,c2*u*u+c1*a,c3*u**3+3*c2*u*a+c1*j]).max(axis=1))
    assert np.all(peak[0]<=r.SPEED_DEG_S[1])
    print('joint',dl,dw,peak)
```

## 7. Quyết định còn thiếu

Chọn ngân sách D*/Θ* từ bảng hoặc dùng target khác; sau đó tính đúng nghiệm liên tục theo target, chưa cài bất cứ thông số nào. Nếu ưu tiên đưa hệ thống lên robot thật nhanh, phương án giảm tốc độ ở vùng cần độ chính xác thay vì nâng trần phanh vượt giá trị đã thiết kế có ít giả định động lực học hơn; cả hai vẫn cần phê duyệt commissioning. Giữ kết quả đối chiếu log dưới đây để đánh giá lead/lag và thiết kế A/B; không dùng log hồi suy ngược giới hạn phanh. Cần có yêu cầu khoảng đi thêm thực tế để trừ latency/lead và clearance thực, không chỉ chọn D reference đẹp. Không thay đổi code, không tạo CSV.

---

# Lưu trữ phương án trước — dừng S-curve với cận A/J tracking



# Bài toán 3 — Tối thiểu quãng đường đi thêm sau lệnh dừng

Cập nhật 17/12/2026 — theo ưu tiên người dùng đã duyệt. **Phương án chính: S-curve dừng tối thiểu độ dài chuyển động trong trường hợp hướng cố định, giới hạn A/J theo bài toán 2.** Phần Polynomial trước đây được giữ bên dưới để đối chiếu; không còn là tiêu chí chọn chính. Chỉ thiết kế offline, không sửa source runtime, không xác nhận giới hạn an toàn robot thật.

## 1. Đặc tả thiết kế mới

Mục tiêu chính là D_stop = ∫ norm(v(t)) dt và Θ_stop = ∫ norm(ω(t)) dt nhỏ nhất từ khi reference nhận lệnh dừng đến khi reference nghỉ. Với chuyển động một chiều không đảo hướng, D_stop bằng quãng đường tiến thêm. Với chuyển động nhiều hướng, độ dài cung chặn mọi displacement từ tư thế bắt đầu dừng. Không dùng dịch chuyển ròng để che khuất đảo chiều. Thời gian dừng là tiêu chí thứ hai. Không tối thiểu hóa A và jerk độc lập: chúng là ràng buộc, trong phạm vi đã thiết kế ở BT2 thì sử dụng khả năng phanh tối đa có thể giảm quãng đường.

- V = 0.2622120636 m/s, W = 23.86419392°/s = 0.4165087573 rad/s (BT1).
- A = 0.845560 m/s², J = 8.827314 m/s³; B = 1.753103 rad/s², K = 18.301706 rad/s³ (BT2, k=2.073304 rad/m). Đây là ứng viên reference chưa được xác minh động lực học, không phải giới hạn ABB.
- Không dùng các tham số braking cũ, log, tỷ số 30 ms hoặc quãng đường giữa pose làm đầu vào chọn thông số.
- Điều kiện biên: v(0)=v0, a(0)=a0, v(T)=a(T)=0. Vị trí cuối tự do. Tịnh tiến/xoay cùng lúc phải giữ cả hai kênh và kiểm tra khớp. Không đảo chiều ngoài ý muốn trong dừng bình thường. Jerk hữu hạn từng pha, có thể nhảy giữa các pha; không yêu cầu snap hữu hạn.
- Mục tiêu actual sau khi người dùng nhả SPACE/gesture là độ đi thêm nhỏ nhất, nhưng còn phụ thuộc độ trễ nhận lệnh, EGM và quán tính. Trước mắt chỉ giải reference; không tối ưu actual bằng các log cũ. Chưa có khoảng trống thực hoặc cận động lực học/độ trễ để chốt con số vận hành thật.

## 2. Dẫn xuất S-curve dừng tối ưu một chiều

Xét hướng vận tốc ban đầu cố định, lấy chiều dương theo chuyển động ban đầu. v0≥0, −A≤a0≤A; a0 có dấu. Điều kiện khả thi của dừng không đảo hướng và không vượt V:

```text
a0 ≥ 0: v0 + a0²/(2J) ≤ V
a0 < 0: v0 ≥ a0²/(2J), v0 ≤ V
```

Tích phân jerk có độ lớn tối đa J đến khi a=0 cho thay đổi tốc độ a0²/(2J). Nếu điều kiện không thỏa, không có cách giữ liên tục gia tốc mà vẫn đảm bảo đồng thời v∈[0,V] với giới hạn J trong mô hình một chiều. Phải tránh trạng thái đó từ tracking, không chờ dừng mới clip v hoặc reset a.

### 2.1. Hai dạng profile

Dùng jerk −J cho đến a=−b, giữ −b nếu cần, rồi jerk +J để đưa a về 0 và v về 0. Giả sử v0=a0=0 thì T=D=0. Tích phân hai pha ramp:

```text
b* = sqrt(J v0 + a0²/2)
b = min(A,b*)
t1 = (a0+b)/J
t3 = b/J
t2 = max(0, [v0+(a0²-2b²)/(2J)]/b)
T = t1+t2+t3
```

Nếu b*≤A: hai ramp, t2=0; nếu b*>A: có pha gia tốc hằng t2>0. Trường hợp a0<0 ở biên v0=a0²/(2J), t1=t2=0, chỉ còn ramp +J. Thời gian các pha không âm trên miền khả thi.

Tính D bằng tích phân chính xác từng pha có jerk hằng c và thời gian h, cập nhật từ trạng thái đầu pha (p,v,a):

```text
p_new = p+vh+ah²/2+ch³/6
v_new = v+ah+ch²/2
a_new = a+ch
```

Lặp cho ba pha (−J,0,+J), bắt đầu p=0. Với a0=0 rút gọn thành T=2√(v0/J) nếu v0≤A²/J, ngược lại T=v0/A+A/J; D=v0T/2.

### 2.2. Vì sao profile tối thiểu quãng đường trong mô hình

Với mọi profile khả thi, a(t)≥a0−Jt và a(t)≥−A. Đồng thời nếu a(t)<0, để đưa a về 0 mà không đảo hướng cần v(t)≥a(t)²/(2J), hay a(t)≥−√(2Jv(t)). Vì vậy:

```text
dv/dt ≥ max(a0−Jt, −A, −√(2Jv))
```

Profile trên đạt đúng cận dưới: ramp −J, plateau −A nếu cần, rồi ramp +J khi tới đường biên v=a²/(2J). Theo so sánh nghiệm vô hướng (trước khi v=0, v≥0, v không được đi xuống dưới nghiệm cận; kéo dài bằng v=0 sau dừng), vận tốc của nó nhỏ nhất theo từng thời điểm trong lớp này, nên tích phân vận tốc và thời gian đến nghỉ nhỏ nhất. Đây là dẫn xuất của bài toán điểm cuối tự do, hướng cố định và cấm đảo chiều; không tuyên bố tối ưu toàn cục 6D hoặc tối ưu torque.

## 3. So sánh công bằng với Polynomial có gia tốc đầu khác 0

Giữ cùng trạng thái đầu, cùng V/A/J, cùng yêu cầu v≥0. Polynomial bậc bốn ở phần lưu trữ phía dưới có vận tốc v(s)=(1−s)²[v0+(2v0+a0 T)s]. Điều kiện không đảo chiều: 3v0+a0T≥0. Tính cực trị v, a, jerk tại đầu mút và nghiệm đạo hàm trong [0,1], không chỉ 151 nút. Tìm T ngắn nhất khả thi trong họ Polynomial bằng nghiệm phương trình cực trị A/J; nếu a0>0, v_peak không giảm khi tăng T; nếu a0≤0 và không đảo hướng thì v≤v0. D_poly=v0T/2+a0T²/12 tăng theo T trong miền không đảo chiều. Do đó T nhỏ nhất cũng cho D nhỏ nhất trong họ Polynomial.

| Trạng thái đầu tịnh tiến | v0 (mm/s) | a0 (m/s²) | T Poly (s) | D Poly (mm) | T S-curve (s) | D S-curve (mm) |
|---|---:|---:|---:|---:|---:|---:|
| Chạy đều cực đại | 262.212 | 0 | 0.465157 | 60.985 | 0.405894 | 53.215 |
| Vừa tăng tốc, trên biên V khả thi | 221.714 | +0.845560 | Không khả thi | — | 0.501683 | 77.039 |
| Đang giảm tốc ở V | 262.212 | −0.845560 | 0.465157 | 45.739 | 0.357999 | 40.980 |
| Tăng tốc ở V/2 | 131.106 | +0.845560 | 0.546284 | 56.839 | 0.394525 | 40.777 |
| Biên v=a²/(2J), a âm | 40.498 | −0.845560 | 0.095789 | 1.293 | 0.095789 | 1.293 |

| Trạng thái đầu xoay cùng một trục | ω0 (rad/s) | α0 (rad/s²) | T Poly (s) | Θ Poly (rad) | T S-curve (s) | Θ S-curve (rad) |
|---|---:|---:|---:|---:|---:|---:|
| Chạy đều cực đại | 0.416509 | 0 | 0.369523 | 0.076955 | 0.333373 | 0.069426 |
| Tăng tốc, trên biên W khả thi | 0.332545 | +1.753103 | Không khả thi | — | 0.429162 | 0.106642 |
| Đang giảm tốc ở W | 0.416509 | −1.753103 | 0.356376 | 0.055663 | 0.285478 | 0.050148 |
| Tăng tốc ở W/2 | 0.208254 | +1.753103 | 0.515578 | 0.092520 | 0.358264 | 0.063660 |
| Biên ω=α²/(2K), α âm | 0.083964 | −1.753103 | 0.095789 | 0.002681 | 0.095789 | 0.002681 |

Tại biên tăng tốc v0=V−A²/(2J), để không vượt V bắt buộc jerk phải bằng −J suốt khi a>0. Jerk của một Polynomial bậc bốn là affine theo thời gian; nếu hằng −J trong cả khoảng đó thì sẽ không có pha +J để kết thúc v=a=0 ở trạng thái trên. Vì vậy không khả thi, không phải lỗi bước quét. S-curve đáp ứng được. Tại v0=V,a0=0, quãng đường tịnh tiến giảm 12.74%; góc dừng giảm 9.78%. Ở V/2 với a0=A, giảm lần lượt 28.26% và 31.19% trong hai kênh.

## 4. Cực đại quãng đường dừng trên miền trạng thái một chiều khả thi

Với a0≥0, pha đầu đưa a về 0 ở t_c=a0/J; v1=v0+a0²/(2J)≤V. Quãng đường pha đầu D_c=v0 a0/J+a0³/(3J²). Với mỗi a0, D_c và D_stop chuẩn tăng theo v0, nên lấy v0=V−a0²/(2J). Khi đó:

```text
D_max(a0)=D0(V)+V a0/J−a0³/(6J²)
T_max(a0)=T0(V)+a0/J
```

D_max tăng theo a0 trên miền a0²/(2J)≤V, vì đạo hàm V/J−a0²/(2J²)≥0. Với a0≤0, phanh tối ưu không cần quãng đường/thời gian lớn hơn trường hợp a0=0 cùng v0 (lập luận so sánh mục 2.2). Do đó cực đại đạt ở a_plus=min(A,√(2JV)); với dữ liệu BT2 cả hai kênh đều có a_plus bằng trần A/B.

| Đại lượng | Tịnh tiến | Xoay cùng trục |
|---|---:|---:|
| Trần A dừng | 0.845560 m/s² | 1.753103 rad/s² |
| Trần jerk dừng | 8.827314 m/s³ | 18.301706 rad/s³ |
| T0 khi chạy đều tại V/W | 0.405894 s | 0.333373 s |
| D0 khi chạy đều tại V/W | 53.215 mm | 3.97784° |
| T_max trên miền khả thi | **0.501683 s** | **0.429162 s** |
| D_max trên miền khả thi | **77.039 mm** | **6.11016°** |

Không so sánh trực tiếp 77.039 với bao Polynomial cũ 116.738 mm như tỷ lệ cải thiện chính xác: miền cũ bao gồm cả trạng thái v=V,a=A không khả thi khi ép giữ V. Bảng mục 3 mới là đối chiếu cùng trạng thái, cùng ràng buộc. Giá trị 77.039/6.11016 là cực đại reference trong mô hình scalar, không phải khoảng dừng thực của ABB.

Ví dụ trade-off tại v0=V,a0=0, chỉ giảm trần trong miền BT2, không lấy các cặp cũ từ VC:

| A_stop (m/s²) | J_stop (m/s³) | T (s) | D (mm) |
|---:|---:|---:|---:|
| 0.422780 | 8.827314 | 0.668104 | 87.592 |
| 0.845560 | 4.413657 | 0.501683 | 65.774 |
| 0.634170 | 6.620486 | 0.509262 | 66.767 |
| 0.845560 | 8.827314 | 0.405894 | 53.215 |

Chọn trần dừng bằng trần BT2 vì tăng A hoặc J trong miền cho phép làm mở rộng tập profile khả thi và không thể làm nghiệm tối ưu xấu đi. Nếu muốn D nhỏ hơn, phải hạ V/W theo clearance, hoặc xác minh khả năng A/J cao hơn; không tự nâng khi chưa có căn cứ động lực học.

## 5. Teleop 3D: phân biệt phương án tối ưu và phương án khả thi

Một trục Tool cố định hoặc chuyển động dọc đoạn thẳng có v0 và a0 cùng đường thẳng thì áp dụng scalar có dấu. Khi a0 không song song với v0 (tay đổi hướng, vừa thay đổi trục xoay), không chiếu bỏ thành phần gia tốc ngang để phanh, vì như vậy a nhảy và mất ràng buộc jerk.

Phương án đơn giản để khảo sát VC, chưa chọn làm thuật toán tối ưu 3D: hai pha (i) đưa vector a về 0 bằng jerk ngược a0 với norm J, trong t_c=norm(a0)/J, (ii) áp dụng scalar S-curve theo hướng v1. Pha (i) có nghiệm:

```text
v1 = v0 + a0 t_c/2
Δp_c = v0 t_c + a0 t_c²/3
```

V(t) là tổ hợp lồi của v0 và v1 trong pha (i); điều kiện đủ giữ trần tốc độ là norm(v0), norm(v1)≤V. Không đảo hướng chiếu lên v0 nếu v0·v1≥0; nếu v0=0 dùng hướng a0 khi a0≠0. Đây là điều kiện đủ của phương án, không phải mô tả đầy đủ miền khả thi vector; không loại bỏ guard hay ép reset khi không thỏa. Trong không gian xoay dùng ω thế giới và tích phân Rdot=[ω]×R; không gán rotvec tích phân khi hướng ω thay đổi. Với đầu vào bất kỳ thỏa các điều kiện trên, độ dài D_c≤V t_c, nên bao đủ cho hai pha:

```text
T ≤ A/J + T0(V)
D ≤ V A/J + D0(V)
```

Kết quả **bao tham chiếu vector có điều kiện**: tịnh tiến ≤0.501683 s, ≤78.332 mm; góc ≤0.429162 s, ≤6.26376°. Không phải cực đại chính xác hay tối ưu vector. Phải dự đoán điều kiện này trong tracking nếu chọn phương án, và kiểm tra toàn bộ đường về khớp/collision. Nếu không thỏa, cần profile vector khả thi khác hoặc thu hẹp miền tracking; không phát lệnh vượt giới hạn. Không lấy giá trị robust 3D này làm ngưỡng bảo vệ con người/đưa vào robot thật khi chưa kiểm chứng.

## 6. Đường demo, nhu cầu khớp và yêu cầu khoảng trống

Với đường P10→P11→P12→P13, tiến độ chung được giới hạn bởi u=min(V/d,W/θ), a_s=min(A/d,B/θ), j_s=min(J/d,K/θ). Dùng công thức mục 4 với các giá trị tiến độ, nhân lại d và θ:

| Đoạn | T_max (s) | D_ref,max (mm) | Θ_ref,max (°) |
|---|---:|---:|---:|
| P10→P11 | 0.501683 | 77.039 | 0.00102 |
| P11→P12 | 0.429162 | 51.436 | 6.11016 |
| P12→P13 | 0.501683 | 77.039 | 0.00506 |

Các đoạn chỉ để thiết kế/đối chiếu, không áp waypoint cho người điều khiển. Phải có đủ chiều dài còn lại theo hướng dừng; không tự kéo dài đường qua điểm cuối. Khi gần mặt bàn, vận tốc cho phép phải giảm nếu clearance không đủ. Các đường xoay độc lập, hướng bất kỳ và vùng gần kỳ dị cần kiểm tra riêng. Bảng nhu cầu khớp mục 5 phần lưu trữ vẫn là bao có điều kiện đối với đường demo vì V/A/J giữ nguyên và không phụ thuộc dạng braking, không phải kết quả cho toàn workspace. Không có giới hạn A/J từng khớp ABB để chứng minh thực thi.

Khoảng trống thực tế phải xét từ lúc phát lệnh dừng, không chỉ lúc reference bắt đầu giảm tốc:
```text
D_available ≥ V τ_max + D_ref + E_track + E_geometry
Θ_available ≥ W τ_max + Θ_ref + E_orientation
```
τ_max phải là độ trễ nhận yêu cầu dừng toàn chuỗi, E_track/E_orientation là cận actual đi thêm so với reference, không lấy RMSE làm cận; còn phải kiểm tra bao quét tool/robot. Mất liên lạc là nhánh controller/safety độc lập, không giả định PC vẫn gửi được S-curve. Không lấy các số ở bảng này cho E-stop, bảo vệ con người hoặc commissioning thật. Giữ quy định safety ABB. Dữ liệu inertia teleVaccum còn bất nhất Ix>Iy+Iz; chưa xác minh tải/dynamics. Nếu có D_available cụ thể, giải ngược giới hạn vận tốc theo công thức D_max và điều kiện đầu vào tương ứng, không tự giả định clearance.

## 7. Tái lập và kiểm tra số học

Đoạn sau chỉ in kết quả, không dùng runtime constants, không ghi log. Chạy với .venv từ thư mục gốc. Poly: jerk affine nên kiểm đầu mút; điểm cực trị a là nghiệm a'=0. Tối ưu T bằng nghiệm biên jerk và gia tốc, không lưới quét. Trong biến x=1/T, đặt b=6v0 x+3a0, a(s)=(1−s)(a0−bs); tại cực trị trong (0,1), a_ext=−(b−a0)²/(4b). Nghiệm biên a_ext=±A lấy từ phương trình bậc hai; nghiệm ngoài miền bị loại bằng kiểm cực trị chính xác. Với v0=0,a0≠0, có thể giải riêng; không cần Poly để dùng S-curve. Các trường hợp trong bảng dùng v0>0.

```python
import json, math
import numpy as np
from numpy.polynomial import Polynomial as P
from scipy.spatial.transform import Rotation

row=json.load(open('velocity_design_results/probe/design_report.json'))['time_tradeoff']['selected']
V,W=row['V_mm_s']/1000,np.deg2rad(row['W_deg_s'])
A,J=.845560,8.827314
k=2.073304; B,K=k*A,k*J

def sc(v,a,A,J,V):
    if v==a==0: return 0.,0.
    assert 0<=v<=V+1e-10 and abs(a)<=A+1e-10
    assert v+a*a/(2*J)<=V+1e-10 if a>=0 else v>=a*a/(2*J)-1e-10
    b=min(A,math.sqrt(J*v+a*a/2))
    t1,t3=(a+b)/J,b/J
    t2=max(0,(v+(a*a-2*b*b)/(2*J))/b)
    p,u,acc=0.,v,a
    for t,c in [(t1,-J),(t2,0),(t3,J)]:
        assert t>=-1e-10
        # exact speed extrema at endpoints and a=0, if within phase
        times=[0.,t]+([-acc/c] if c and 0<-acc/c<t else [])
        for h in times:
            vv=u+acc*h+c*h*h/2
            assert -1e-9<=vv<=V+1e-9
        assert max(abs(acc),abs(acc+c*t))<=A+1e-9
        p+=u*t+acc*t*t/2+c*t**3/6
        u+=acc*t+c*t*t/2; acc+=c*t
    assert abs(u)<1e-10 and abs(acc)<1e-10
    return t1+t2+t3,p

def poly(v,a,V,A,J):
    if v==a==0: return 0.,0.
    assert v>0
    roots=[]
    for c in [P([0,-4*a,-6*v]),P([0,2*a,6*v])]:
        for level in [-J,J]: roots.extend((c-level).roots())
    b=P([3*a,6*v])
    for sign in [-1,1]: roots.extend(((b-a)**2-sign*4*A*b).roots())
    for x in sorted([float(z.real) for z in roots if abs(z.imag)<1e-8 and z.real>0],reverse=True):
        T=1/x
        if 3*v+a*T < -1e-9: continue
        vs=P([v,a*T,-3*v-2*a*T,2*v+a*T])
        aa=vs.deriv()/T; jj=aa.deriv()/T
        def mx(p):
            ss=[0.,1.]+[z.real for z in p.deriv().roots() if abs(z.imag)<1e-8 and 0<z.real<1]
            return max(abs(p(s)) for s in ss)
        if mx(vs)<=V+1e-8 and mx(aa)<=A+1e-8 and mx(jj)<=J+1e-8:
            return T,v*T/2+a*T*T/12
    return None

def worst(V,A,J):
    a=min(A,math.sqrt(2*J*V))
    T0,D0=sc(V,0,A,J,V)
    T,D=sc(V-a*a/(2*J),a,A,J,V)
    np.testing.assert_allclose([T,D],[T0+a/J,D0+V*a/J-a**3/(6*J*J)],atol=1e-10)
    return T,D

for v,a,j in [(V,A,J),(W,B,K)]:
    delta=a*a/(2*j)
    for label,u,b in [('cruise',v,0),('accelerating boundary',v-delta,a),
                      ('decelerating',v,-a),('half accelerating',v/2,a),
                      ('low boundary',delta,-a)]:
        s=sc(u,b,a,j,v); p=poly(u,b,v,a,j)
        if p is not None: assert s[1]<=p[1]+1e-9
        print(label,u,b,s,p)
    T0,D0=sc(v,0,a,j,v)
    print('worst',worst(v,a,j),'vector bound',T0+a/j,D0+v*a/j)

cfg=json.load(open('tools/velocity_task_config.json'))
p,quat,_=zip(*(cfg['measured'][n] for n in cfg['paths'][0]))
r=Rotation.from_quat(np.array(quat)[:,[1,2,3,0]])
for i in range(len(p)-1):
    d=np.linalg.norm(np.array(p[i+1])-np.array(p[i]))/1000
    th=(r[i].inv()*r[i+1]).magnitude()
    u,a,j=np.minimum(np.array([V,A,J])/d,np.array([W,B,K])/th)
    T,D=worst(u,a,j)
    print('segment',i,T,D*d,np.rad2deg(D*th))
```

## 8. Nguồn và quyết định triển khai

- Lynch & Park, *Modern Robotics*, 2017, §9.2.2.3, Fig. 9.6, [S-curve time scaling](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-1-and-9-2-point-to-point-trajectories-part-2-of-2/). Ba pha cuối của S-curve là ramp jerk âm, gia tốc âm hằng, ramp jerk dương. Thông số với gia tốc ban đầu khác 0 và chứng minh min D ở đây tự dẫn xuất từ tích phân và điều kiện khả thi, không trích nguyên văn.
- Berscheid & Kröger, *Jerk-limited Real-time Trajectory Generation with Arbitrary Target States*, RSS 2021, [arXiv:2105.04830](https://arxiv.org/abs/2105.04830); [Ruckig input validation](https://docs.ruckig.com/tutorial.html) cho điều kiện khả thi tốc độ khi gia tốc dương. Tham khảo lý thuyết, không thêm dependency.
- Giáo trình Mr Hao và manual ABB, tài liệu nguồn pose/tải: xem mục nguồn ở bản lưu trữ bên dưới. Không khẳng định công thức mới có nguyên văn trong giáo trình; hạn chế lần đọc trực tiếp PDF đã được ghi ở bản trước.
- Log cũ giữ nguyên để đánh giá sau khi có thuật toán mới. Không dùng fit tham số.

**Khuyến nghị:** chọn S-curve cho trạng thái scalar khả thi, ưu tiên tối thiểu D/Θ; trường hợp vector dùng phương án hai pha có điều kiện ở mục 5 để kiểm chứng VC hoặc thiết kế thêm nếu cần. Chưa sửa code. Phạm vi code cần duyệt riêng: thay profile braking, bảo đảm tracking không sinh trạng thái bất khả thi (kể cả thay trục), tránh reset/clamp gây nhảy đạo hàm, kiểm tra reference lẫn đường đi actual/guard. Không refactor các module khác. Trước robot thật xác nhận clearance, tải, controller/safety, phê duyệt thử nghiệm và thực hiện các bước commissioning đã nêu ở bản lưu trữ. Thông số A/J của BT2 chưa chứng minh thực thi động lực học.

---

## 9. Đối chiếu thực nghiệm 16/12/2026 — cập nhật sau thiết kế (không làm đầu vào)

Đọc 8 log PB (214913, 232249, 232444, 232806, 232942, 233102, 233226, 233359) và 3 log RT (111715, 142718, 153926) trong `logs/*_direct_met.csv`. Dùng controller clock và cửa sổ 500 ms không bị lệnh mới ngắt, theo `tools/analyze_direct_egm_metrics.py`. Tịnh tiến chỉ lấy SPACE release có tốc độ actual trước dừng ≥20 mm/s (trung bình vector trong 120 ms); xoay lấy các sự kiện dừng gesture/SPACE có reference đang xoay Tool X/Y/Z, tốc độ reference ≥1°/s, trục quaternion trước dừng phù hợp, suy dấu gia tốc từ chênh độ lớn ω và kiểm tra nhất quán với norm(α) log. Loại các mẫu block/không đủ điều kiện. Dùng v0,a0 ở hàng trước dừng (diag_motion_v/a đối với tịnh tiến). Các profile tịnh tiến mới là phương án vector hai pha có điều kiện ở mục 5, góc là S-curve scalar; kiểm tra điều kiện entry. Cộng độ dài cung reference cũ từ hàng trước dừng đến hết cửa 500 ms, xác nhận đã HOLD ở cuối; actual lấy forward excursion từ hàng kích hoạt dừng. So sánh reference cũ (đo log) và reference mới (tính offline cùng trạng thái), không giả định actual mới.

| Tập | n ghép | Reference cũ median/max | Reference đề xuất median/max | Actual cũ median/max |
|---|---:|---:|---:|---:|
| PB 23h, tịnh tiến | 11 | 2.762/6.693 mm | 5.194/12.299 mm | 10.625/23.182 mm |
| PB 23h, xoay | 14 | 1.436/1.849° | 2.949/4.131° | 4.523/5.380° |
| Toàn bộ PB + RT, tịnh tiến | 12 | 2.693/6.693 mm | 4.957/12.299 mm | 10.052/23.182 mm |
| Toàn bộ PB + RT, xoay | 18 | 1.427/1.849° | 2.949/4.131° | 4.523/5.380° |

Tất cả 12/12 lần tịnh tiến và 18/18 lần xoay ghép có reference mới dài hơn reference cũ. PB 23h tịnh tiến: 11/11; xoay: 14/14. Các kết quả cho thấy giới hạn dừng mới bằng A/J BT2 **không cải thiện quãng đường reference so với cấu hình đã thử**, dù S-curve tối ưu hơn Polynomial khi cùng giới hạn và cùng trạng thái. Hai cấu hình không cùng A/J: log PB đỉnh ở pha dừng khoảng 1111.6 mm/s², 37911.9 mm/s³, 224.0°/s² (~3.91 rad/s²), 6599.1°/s³ (~115.18 rad/s³); đều cao hơn ứng viên BT2 tại ít nhất một số sự kiện. Giá trị derivative từ log là quan sát, không phải giới hạn phần cứng.

Ví dụ PB 232942 tại t_PC=35.073 s: tốc độ actual trước dừng 106.572 mm/s, reference trước dừng 100.776 mm/s, lead theo hướng actual 16.18 mm, reference cũ đi 6.693 mm (chiếu hướng actual 6.53 mm), actual đi thêm 23.182 mm, reference mới dự báo 12.299 mm. PB 232249 t_PC=25.342 s: reference góc ~20°/s, gia tốc gần 0; lead 2.968°, reference cũ 1.427°, actual 4.480°, reference mới 2.949°. Sai số bám/lead lúc dừng là phần đáng kể của actual excursion. Không cộng median giữa các tập để suy ra dự báo actual; chưa có A/B VC cùng lệnh và cấu hình mới.

**Quyết định sau đối chiếu:** chưa áp dụng bộ braking S-curve với A/J bằng tracking vào code nếu mục tiêu là giảm độ đi thêm. Giữ nguyên phiên bản đã test cho đến khi thiết kế được giới hạn dừng riêng có căn cứ và kiểm chứng A/B trên VC. Tách mục tiêu giảm reference lead/lag khỏi mục tiêu profile dừng. Cần yêu cầu clearance/quãng đi thêm chấp nhận được tại vùng test và khả năng A/J robot để chọn nghiệm riêng; không dùng đỉnh A/J đã đo VC, hay chính các thông số cũ, làm bằng chứng robot thật đáp ứng. Các cận 77.039 mm và 6.110° tương ứng trạng thái scalar bất lợi nhất ở vận tốc thiết kế, không là trung bình dụng cụ hoặc kết quả của các lần dừng trong log. Không thay đổi source hoặc log.


---

# Lưu trữ phương án 17/12/2026 — Polynomial tối thiểu T (không còn là phương án chính)

Các kết quả và tiêu chí trước đây giữ để tái lập/so sánh, không dùng làm nghiệm cuối. Ưu tiên mới ở phần trên là min quãng đường/góc đi thêm.


# Bài toán 3 — Thiết kế dừng có giới hạn gia tốc và jerk

Ngày 17/12/2026. Phạm vi: dừng vận hành của reference EGM trong VC; không phải protective stop/E-stop, không phải xác nhận an toàn robot thật. Không sửa mã runtime.

## 1. Đầu vào và tiêu chí thiết kế

Kế thừa kết quả thiết kế độc lập từ bài toán 1–2, không lấy STOP_* hiện hành, tỷ số ramp cũ hoặc log VC để chọn thông số.

- Robot ABB IRB 1200-5/0.9 IRC5, nguồn 1 pha; teleVaccum, wobj0.
- V = 0.2622120636 m/s; W = 23.86419392 deg/s = 0.4165087573 rad/s, từ `velocity_design_results/probe/design_report.json`, time_tradeoff.selected.
- A = 0.845560 m/s², J = 8.827314 m/s³; B = 1.753103 rad/s², K = 18.301706 rad/s³, từ ứng viên knee của [bài toán 2](bai_toan_2_gia_toc_jerk.md) mục 1.1. B = kA, K = kJ với k = 2.073304 rad/m. Đây là giới hạn reference đề xuất, chưa phải giới hạn động lực học ABB.
- Pose P10→P11→P12→P13 từ `tools/velocity_task_config.json`; các đoạn dài 266.015, 228.290, 222.647 mm, xoay 0.003514°, 27.118921°, 0.014635°.
- Tool TCP [18.2853, 2.10624, 330] mm; khối lượng 1.4 kg; CoG [4.9,0,10.7] mm; Ix=0.044 > Iy+Iz=0.033 kg·m² nên dữ liệu quán tính chưa hợp lệ. Hộp giấy bỏ qua trong tính sơ bộ theo yêu cầu người dùng.
- Chưa có ngân sách thời gian dừng, khoảng trống tới bàn/vật/chướng ngại, cận động lực học thực và độ trễ dừng thực. Không tự giả định các số này hoặc lấy khoảng cách giữa hai pose làm khoảng an toàn.

**Quy ước thiết kế đề xuất để có kết quả ngay:** không tăng mức gia tốc/jerk vượt ứng viên đã tính ở BT2; tìm thời gian dừng ngắn nhất bảo đảm hai cận này đối với toàn bộ hộp trạng thái đầu vào norm(v0)≤V, norm(a0)≤A (tương tự góc), trong họ đa thức bậc bốn đang dùng. Sau đó kiểm tra riêng ràng buộc vận tốc và khoảng trống. Quy ước không khẳng định nghiệm tối ưu toàn cục, không hợp thức hóa ứng viên BT2 thành cận phần cứng.

## 2. Xây dựng quỹ đạo từ điều kiện biên

Đặt s=t/T trong [0,1], p(0)=p0, v(0)=v0, a(0)=a0, v(T)=0, a(T)=0; điểm dừng p(T) tự do. Chọn đa thức vận tốc bậc ba tối thiểu thỏa bốn điều kiện biên (nội suy Hermite), giải hệ tuyến tính cho hệ số rồi tích phân:

```text
f(s) = 1 - 3s² + 2s³ = (1-s)²(1+2s)
g(s) = s - 2s² + s³ = s(1-s)²
v(t) = v0 f(s) + a0 T g(s)
a(t) = v0 (-6s+6s²)/T + a0 (1-4s+3s²)
j(t) = v0 (-6+12s)/T² + a0 (-4+6s)/T
p(t)-p0 = v0 T(s-s³+s⁴/2) + a0 T²(s²/2-2s³/3+s⁴/4)
p(T)-p0 = v0 T/2 + a0 T²/12
```

Vị trí, vận tốc và gia tốc liên tục khi chuyển sang dừng, tại cuối giữ v=a=0. Jerk hữu hạn bên trong mỗi pha nhưng có thể nhảy tại hai đầu; không khẳng định snap hữu hạn. Không lấy pose feedback làm điểm dừng đột ngột. Với a0 ngược chiều v0, có thể đảo chiều trong đa thức; phải theo dõi đường đi tích lũy/bao quét thay vì chỉ displacement cuối. Nếu yêu cầu cấm đảo chiều cần ràng buộc bổ sung hoặc dùng profile khác.

Đối với góc, công thức dùng được trực tiếp cho góc vô hướng khi trục xoay cố định. Tổng quát, chọn ω(t), α(t), χ(t) dưới dạng vector thế giới bằng công thức v,a,j; tích phân Rdot=[ω]×R. Không đồng nhất đạo hàm rotvec với ω vật lý khi ω0 và α0 không song song. Ở trường hợp đổi trục, tích phân SO(3) hoặc xác minh Jacobian SO(3) là điều kiện trước khi tận dụng cận này. Độ dài cung góc là tích phân norm(ω), không dùng hiệu Euler.

## 3. Miền A_stop–J_stop–T và chọn ứng viên

Ký hiệu v=V, a=A là hai cận trạng thái lúc kích hoạt dừng, không phải đỉnh đo từ log. Norm là Euclid. Do bất đẳng thức tam giác, cận chính xác trên hộp hai vector độc lập tại mỗi s là:

```text
A_req(T) = max_{0≤s≤1} [6v s(1-s)/T + a |1-4s+3s²|]
J_req(T) = 6v/T² + 4a/T
D_ref(T) ≤ vT/2 + aT²/12
```

Jerk affine theo s nên max norm ở một đầu; đầu s=0 có hai hệ số cùng dấu và cho cận lớn nhất. Cận D là cả độ dài đường đi vì f,g không âm và tích phân lần lượt 1/2, 1/12. Nó cũng chặn displacement tại mọi lúc trong pha dừng; không chỉ chặn điểm cuối. Các cận này đạt được với hướng thích hợp, dù trạng thái v=V,a=A cùng hướng không tương thích với trần tốc độ vật lý (xem mục 4).

Nếu T được yêu cầu trước, miền thông số là A_stop≥A_req(T), J_stop≥J_req(T). Nếu cho trước hai trần, chọn T bé nhất thỏa cả hai. Không quét bước nhảy để chọn nghiệm. Bảng dưới là yêu cầu tại cùng các mốc T minh họa, chưa phải đặc tả nhiệm vụ. A_req là cực đại của hai đa thức bậc hai theo khoảng s∈[0,1/3], [1/3,1], nên chỉ cần kiểm tra đầu mút và đỉnh trong khoảng.

| T (s) | A_stop cần (m/s²) | J_stop cần (m/s³) | D ref (mm) | α_stop cần (rad/s²) | χ_stop cần (rad/s³) | Góc ref (rad) |
|---:|---:|---:|---:|---:|---:|---:|
| 0.25 | 1.80491 | 38.70132 | 37.18 | 2.98769 | 68.03449 | 0.06119 |
| 0.30 | 1.54542 | 28.75494 | 45.67 | 2.57736 | 51.14196 | 0.07562 |
| 0.40 | 1.22231 | 18.28855 | 63.72 | 2.06696 | 33.15011 | 0.10668 |
| 0.50 | 1.02948 | 13.05757 | 83.17 | 1.76271 | 24.02103 | 0.14065 |
| 0.60 | 0.90157 | 10.00727 | 104.03 | 1.75310 | 18.62917 | 0.17755 |
| 0.65 | 0.85255 | 8.92717 | 114.99 | 1.75310 | 16.70324 | 0.19709 |
| 0.70 | 0.84556 | 8.04253 | 126.30 | 1.75310 | 15.11784 | 0.21736 |

Chọn A_stop=A, J_stop=J để không mở rộng miền reference BT2. Điều kiện A_req≤a suy ra T≥(v/a) max_s 6s(1-s)/(1-|1-4s+3s²|). Trên [0,1/3] tỷ số tối đa 1.5 (giới hạn s→0); trên [1/3,1] cực đại 3/√2 tại s=2−√2. Điều kiện jerk là phương trình bậc hai jT²−4aT−6v≥0. Vậy:

```text
T_A = (3/√2) v/a
T_J = (4a + √(16a²+24jv))/(2j)
T_robust = max(T_A,T_J)
```

Thay đầu vào đã thiết kế:

| Đại lượng | Tịnh tiến | Xoay |
|---|---:|---:|
| Trần gia tốc dừng đề xuất | 0.845560 m/s² | 1.753103 rad/s² |
| Trần jerk dừng đề xuất | 8.827314 m/s³ | 18.301706 rad/s³ |
| T_A | 0.657831 s | 0.503991 s |
| T_J | 0.655183 s | 0.607811 s |
| T_robust | **0.657831 s** | **0.607811 s** |
| Bao chiều dài reference trên hộp trạng thái | **116.738 mm** | **10.3448°** |
| T nếu khởi đầu v=V,a0=0 (nhỏ nhất trong họ đa thức) | 0.465157 s | 0.369523 s |
| Quãng đường nếu v=V,a0=0 | 60.985 mm | 4.4092° |

Thời gian cho trường hợp a0=0: T=max(1.5v/A_stop,√(6v/J_stop)). Với dừng hai kênh độc lập đồng thời, cả hai reference nghỉ sau tối đa 0.657831 s theo envelope, chưa tính phát hiện lệnh/feedback. Có thể chọn T theo trạng thái bằng nghiệm liên tục A_req,J_req đúng cho v0,a0 cụ thể, nhưng phải kiểm tra vận tốc, đường dừng và khả năng thực hiện; nghiệm robust là cận đủ cho hai đạo hàm, không là cận cho tất cả ràng buộc. Không làm tròn T xuống khi triển khai. Nếu T thiết kế ngắn hơn hoặc khoảng trống nhỏ hơn, phải giảm vận tốc đi vào vùng hoặc xác nhận được trần A/J lớn hơn từ động lực học; không tự tăng trần.

## 4. Ràng buộc vận tốc: điểm không được bỏ qua

Chỉ giới hạn A/J không đủ. Nếu đang tại v0=V và a0 cùng hướng dương, mọi profile liên tục gia tốc đều phải vượt V trong khoảng thời gian ngay sau t=0. Trạng thái này phải bị tránh từ pha tracking. Vô hướng, điều kiện khả thi cần với gia tốc đang hướng tăng tốc là v0+a0²/(2J)≤V (tích phân jerk −J đến a=0). Đây không phải điều kiện đủ cho đa thức cụ thể.

Dùng T_robust ở trên, cực đại tốc độ trên hộp đầy đủ là max_s [V f(s)+A T g(s)]. Kết quả: 307.201 mm/s và 0.509965 rad/s (29.219°/s), vượt V/W. Vì vậy KHÔNG được tuyên bố hộp trạng thái đầy đủ khả thi với trần tốc độ. Một điều kiện đủ chính xác theo norm cho mỗi T là kiểm tra max_s [norm(v0) f(s)+norm(a0) T g(s)]≤V; kiểm tra đúng hướng ít bảo thủ hơn bằng cực trị đa thức norm(v(s))² (nghiệm đạo hàm bậc ≤5 và hai đầu). Tương tự ω.

Ví dụ với a0 cùng hướng và norm(a0)=A, tại T_robust, cận vận tốc vào dừng v_entry=min_{s∈[0,1)} [(V−ATg(s))/f(s)] = 213.018 mm/s; góc = 0.312400 rad/s = 17.899°/s. Khi a0=0 có thể đạt V/W. Không chọn 213 mm/s hay 17.899°/s làm trần cố định cho mọi trường hợp; chúng chỉ minh họa miền tương thích tại gia tốc đầu cực đại. Điều kiện phải được đảm bảo trước khi dừng, không chờ nhả SPACE rồi mới ngắt v/a. Có thể giữ profile hiện hành sau khi bổ sung kiểm tra trạng thái khả thi hoặc chọn profile jerk-limited khác; chưa sửa code.

## 5. Đối chiếu hình học nhiệm vụ và từng khớp

Nếu thiết kế một pha dừng đồng bộ theo một đoạn thẳng/SLERP, đặt s là tiến độ đoạn (khác biến thời gian chuẩn hóa ở mục 2):

```text
u = min(V/d,W/θ)
a_s = min(A/d,B/θ)
j_s = min(J/d,K/θ)
T = max((3/√2)u/a_s, (4a_s+√(16a_s²+24j_s u))/(2j_s))
D_s = uT/2 + a_sT²/12
```

| Đoạn | T robust (s) | Bao dừng d·D_s (mm) | Bao góc θ·D_s (°) |
|---|---:|---:|---:|
| P10→P11 | 0.657831 | 116.738 | 0.00154 |
| P11→P12 | 0.607811 | 87.084 | 10.34479 |
| P12→P13 | 0.657831 | 116.738 | 0.00767 |

Áp dụng khi giữ đúng đường hình học, trước khi mỗi đoạn hết khoảng trống; không kéo dài tự do qua điểm cuối. Đường ngược lại khi hạ xuống mặt bàn cần rà khoảng cách toàn bộ tool và giảm tốc gần vật/bàn. Ví dụ không thể mặc định khoảng trống 116.7 mm ở pose pick P10 hoặc P1. Pose chỉ xác định TCP chứ không xác định chiều cao mặt bàn/biên vật. Với xoay độc lập, điểm mặt bích cách TCP xấp xỉ 330.51 mm, chỉ riêng góc 10.3448° có thể dịch điểm này tối đa khoảng 59.6 mm nếu trục phù hợp; cộng tịnh tiến cho bao dịch điểm mặt bích khoảng 176.3 mm, không bao quát toàn robot/hình học tool. Không dùng số này làm khoảng cách bảo vệ con người.

Với IK liên tục trên nhánh home, spline q(s) theo đoạn, quy tắc dây chuyền:
```text
qdot = q' sdot
qddot = q'' sdot² + q' sddot
qjerk = q''' sdot³ + 3q'' sdot sddot + q' sjerk
```
Dùng max theo s của tổng trị tuyệt đối từng hạng, với |sdot|≤u, |sddot|≤a_s, |sjerk|≤j_s. Đây là bao nhu cầu bảo thủ theo spline lấy mẫu, có điều kiện tốc độ ở mục 4 được giữ; không phải cực đại đo thực, không áp dụng cho hướng teleop tùy ý. 201 nút IK mỗi đoạn, 2001 nút kiểm tra đạo hàm; so với 101 nút, sai khác lớn nhất khoảng 0.062% (jerk J3). Kiểm tra IK cuối khớp pose đo trong 0.001°.

| Khớp | Cận nhu cầu tốc độ (°/s) | Cận nhu cầu A (°/s²) | Cận nhu cầu jerk (°/s³) | Tốc độ ABB 1 pha (°/s) |
|---|---:|---:|---:|---:|
| J1 | 24.29 | 79.61 | 837.32 | 288 |
| J2 | 18.92 | 72.21 | 767.85 | 240 |
| J3 | 27.09 | 118.47 | 1246.29 | 297 |
| J4 | 23.71 | 99.84 | 1043.20 | 376 |
| J5 | 30.95 | 110.73 | 1162.71 | 399 |
| J6 | 14.26 | 61.94 | 660.04 | 600 |

Tốc độ dưới bảng ABB trên đường này. Không có cận gia tốc/jerk khớp hoặc mô hình mô-men đầy đủ để chứng minh thực thi. 79 m/s² tại CoG tải danh định (gồm trọng lực) của ABB không phải cận A_stop ở TCP; 94 m/s² E-stop không dùng thiết kế. Cần xác minh Load Identify, RobotLoad và khả năng controller thực. Gần giới hạn khớp/kỳ dị phải kiểm tra toàn bộ pha dừng và quá trình bám, không chỉ pose đầu. Kết quả đường đại diện không thay cho miền liên tục.

## 6. Yêu cầu khoảng trống và độ trễ (chưa có số thiết kế thực)

Từ thời điểm người dùng yêu cầu dừng đến lúc reference bắt đầu phanh có độ trễ τ; nếu giữ trần V, quãng đường reference trước phanh ≤Vτ (tương tự Wτ). Nếu chưa bảo đảm giữ trần tốc độ, phải dùng bao vận tốc thực sự hoặc tích phân vận tốc có cận. Khoảng trống cần cho TCP trong hướng chuyển động phải ít nhất:
```text
D_available ≥ V τ_max + D_ref + E_track + E_geometry
Θ_available ≥ W τ_max + Θ_ref + E_orientation
```
E_track là bao sai số/đi thêm của actual so với reference đã đo và xác minh cho các trạng thái liên quan, E_geometry là phần sai số vị trí hình học/độ dự trữ được phê duyệt. D_ref và Θ_ref là envelope ở mục 3, hoặc envelope theo trạng thái chặt hơn. Quỹ đạo và bao quét tool/robot phải không va chạm; các bất đẳng thức vô hướng chỉ là điều kiện sơ bộ, không đủ để đảm bảo an toàn. Không dùng RMSE thay cận sai số, không lấy trễ EGM 4 ms làm τ_max. Không dùng log VC suy ra physical stopping distance. Mất mạng/mất feedback/EGM fault không thể giả định vẫn gửi được profile: cần cơ chế dừng controller, xác minh timeout và hệ thống an toàn độc lập theo manual ABB, do người phụ trách commissioning kiểm tra. SPACE là yêu cầu dừng vận hành, không phải safety-rated E-stop.

Để chốt mức vận hành thật cần đo/định nghĩa khoảng trống tại vùng test và bàn (tool, vật, đường thoát), độ trễ tối đa theo toàn chuỗi lệnh, tracking/stop actual tại điều kiện thử được phê duyệt, và khả năng động lực học. Nếu yêu cầu dừng ngắn hơn envelope trên: dùng bảng trade-off để nhận biết nhu cầu cao hơn, hoặc giảm V/W và tính lại, không tự đặt A/J mới vượt mức chưa xác nhận.

## 7. Đối chiếu hiện trạng sau thiết kế (không làm đầu vào)

- `PolynomialStop3D` trong `src/motion_profile.py` có cùng hệ số. Bộ chọn T hiện lấy estimate và nhân 1.1, dùng lưới 151 điểm; không chứng minh cực trị đúng, không kiểm tra tốc độ hoặc khoảng trống. Các giới hạn stop hiện đọc từ source (sau khi tính độc lập) khác ứng viên: tịnh tiến 1.2/40, góc 4/120, đơn vị SI. Không lấy chúng làm căn cứ và chưa thay.
- `OnlineTranslation.track` và `ToolRotation.update` clip vận tốc sau tích phân nhưng trạng thái gia tốc vẫn có thể hướng tăng tốc; do đó không đảm bảo tính khả thi tại chuyển tiếp. Xoay có nhánh reset v/a khi đến target; cần kiểm tra chuyển trạng thái. `_advance_soft_stop` dùng rotvec displacement, chỉ đồng nhất đạo hàm với ω khi trục cố định. Hard hold/cancel khi fault/guard là nhánh riêng, không coi là dừng polynomial hoặc dừng an toàn.
- Log VC cũ: 232806, 232942, 233102 lần lượt median tốc độ actual trước nhả SPACE 72.91 / 59.96 / 50.20 mm/s và forward excursion 14.09 / 10.62 / 8.93 mm (mỗi phiên n=3). 232249 Tool X median góc đi thêm 4.49° (n=6 SPACE release while rotating), 232444 Tool Y 4.59° (n=7, có block ở gần J5). Nguồn `logs/PB_20261216_*_direct_summary.txt`. Đây là cấu hình cũ, tốc độ tịnh tiến thấp hơn V; không xác minh envelope mới, không dùng fit tham số.

## 8. Nguồn công thức và tài liệu

1. Tài liệu môn Kỹ thuật Robot, thư mục `C:/Users/BTHW/OneDrive/Documents/HCMUT/Năm 4/Robot/Mr Hao`: `xlec05.pdf`, slide 28 (PDF tr.14), quy trình path → time law → đạo hàm → IK/động lực học; `xlec04.pdf` Jacobian; `xlec06.pdf` dynamics. Theo kết quả đối chiếu đã ghi ở [BT2 mục 3](bai_toan_2_gia_toc_jerk.md), giáo trình Book1 *Robot Modeling and Control* (Wiley 2020), §7.5, tr.256–257, jerk/LSPB; Book2 *Theory of Applied Robotics*, §13.7 tr.763 và Ch.10 tr.537. Đã xác nhận file tồn tại; lần này công cụ pdftotext trên máy báo cần hoàn tất cài MiKTeX nên chưa đọc lại trực tiếp nội dung PDF, dẫn trang theo kết quả đối chiếu trước đó. Không khẳng định công thức đa thức stop ở mục 2 xuất hiện nguyên văn trong slide.
2. Lynch & Park, *Modern Robotics*, Cambridge University Press 2017, Ch.9 §9.2.2.1, [Polynomial Time Scaling và các profile](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-1-and-9-2-point-to-point-trajectories-part-2-of-2/): lập đa thức từ điều kiện biên và đạo hàm theo thời gian. Đa thức stop, cực trị A/J và bao D ở trên tự suy ra bằng giải điều kiện biên, tích phân, bất đẳng thức tam giác và cực trị giải tích; không phải hệ số kinh nghiệm hay công thức trích nguyên văn.
3. Berscheid & Kröger, *Jerk-limited Real-time Trajectory Generation with Arbitrary Target States*, RSS 2021, [arXiv:2105.04830](https://arxiv.org/abs/2105.04830), [Ruckig input validation](https://docs.ruckig.com/tutorial.html): trạng thái tốc độ cực đại với gia tốc dương vi phạm tính khả thi của profile giới hạn jerk. Nguồn tham khảo lý thuyết, không cần thêm dependency Ruckig để giải bảng này.
4. `DA2/Ref/3HAC046982 PS IRB 1200 on IRC5-en.pdf`, Rev V tr.39–41,56–60, [ABB Product specification](https://library.e.abb.com/public/1d83d6154b384b0d9106e9cca48cbb5c/3HAC046982%20PS%20IRB%201200%20on%20IRC5-en.pdf), và `DA2/Ref/3HAC073319 AM Externally Guided Motion RW6-en.pdf`, [ABB EGM manual](https://library.e.abb.com/public/216538c14b5b45e0885234256451c9d0/3HAC073319%20AM%20Externally%20Guided%20Motion%20RW6-en.pdf): tải, giới hạn tốc độ khớp và cấu hình EGM. Xem thêm đối chiếu ABB tại BT2 mục 3. Không có nguồn xác nhận giá trị A/J ứng viên là giới hạn thực.
5. Pose, DH, IK, V/W, A/J: dữ liệu và phép tính của dự án cho BT1/BT2 (đường dẫn mục 1); không dùng số braking cũ làm đầu vào.

## 9. Tái lập phép tính (không ghi kết quả ra CSV)

Chạy bằng Python trong .venv, từ thư mục gốc dự án. Các cận robust và nghiệm tốc độ vào dừng có thể tái lập như sau; chỉ in kết quả, không thay cấu hình.

```python
import json
import numpy as np
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation, Slerp
from scipy.interpolate import CubicSpline
from tools import design_velocity_region as robot

cfg = json.load(open('tools/velocity_task_config.json'))
row = json.load(open('velocity_design_results/probe/design_report.json'))['time_tradeoff']['selected']
V, W = row['V_mm_s']/1000, np.deg2rad(row['W_deg_s'])
A, J = .845560, 8.827314  # ứng viên knee BT2, không đọc runtime
k = 2.073304
B, K = k*A, k*J

def robust(v,a,j):
    T = max(3/np.sqrt(2)*v/a, (4*a+np.sqrt(16*a*a+24*j*v))/(2*j))
    ss = np.linspace(0,1,10001)
    assert np.max(6*v*ss*(1-ss)/T + a*abs(1-4*ss+3*ss**2)) <= a*(1+1e-10)
    assert 6*v/T**2+4*a/T <= j*(1+1e-10)
    return T, v*T/2+a*T*T/12

for v,a,j in [(V,A,J),(W,B,K)]:
    T,D = robust(v,a,j)
    T0=max(1.5*v/a,np.sqrt(6*v/j))
    f=lambda s:(1-s)**2*(1+2*s)
    g=lambda s:s*(1-s)**2
    vpeak=-minimize_scalar(lambda s:-(v*f(s)+a*T*g(s)),bounds=(0,1),method='bounded').fun
    entry=minimize_scalar(lambda s:(v-a*T*g(s))/f(s),bounds=(0,1-1e-8),method='bounded').fun
    print(T,D,T0,v*T0/2,vpeak,entry)

p,quat,q=zip(*(cfg['measured'][n] for n in cfg['paths'][0]))
rot=Rotation.from_quat(np.array(quat)[:,[1,2,3,0]])
lo,hi=robot.validate(cfg)
def joint_bound(nodes):
    peak=np.zeros((3,6))
    for i in range(len(p)-1):
        d=np.linalg.norm(np.array(p[i+1])-p[i])/1000
        th=(rot[i].inv()*rot[i+1]).magnitude()
        u,a,j=np.minimum(np.array([V,A,J])/d,np.array([W,B,K])/th)
        T,D=robust(u,a,j)
        print(i,T,D*d,np.rad2deg(D*th))
        ss=np.linspace(0,1,nodes)
        rs=Slerp([0,1],rot[i:i+2])(ss)
        last=np.deg2rad(q[i]); qs=[]
        for s,R in zip(ss,rs):
            pos=(np.array(p[i])*(1-s)+np.array(p[i+1])*s)/1000
            sol,sing=robot.ik(pos,R.as_matrix(),lo,hi)
            assert not sing
            last=min((x for x in sol if robot.branch_of(x)==robot.branch_of(robot.HOME)),
                     key=lambda x:np.linalg.norm(x-last))
            qs.append(last)
        np.testing.assert_allclose(np.rad2deg(qs[-1]),q[i+1],atol=.001)
        fit=CubicSpline(ss,np.rad2deg(qs))
        x=np.linspace(0,1,2001)
        c1,c2,c3=[np.abs(fit(x,l)) for l in (1,2,3)]
        bound=np.array([c1*u,c2*u*u+c1*a,c3*u**3+3*c2*u*a+c1*j])
        peak=np.maximum(peak,bound.max(axis=1))
    return peak

coarse=joint_bound(101); fine=joint_bound(201)
np.testing.assert_allclose(coarse,fine,rtol=.001)
assert np.all(fine[0]<=robot.SPEED_DEG_S[1])
print(fine)
```

## 10. Kết luận và đường ngắn nhất tới thử nghiệm

Có bộ **ứng viên braking cho VC** theo nguyên tắc không vượt A/J thiết kế BT2 và đã có công thức miền đánh đổi, cận thời gian/quãng đường, kiểm tra hình học và nhu cầu từng khớp. Không gọi là thông số chốt robot thật. Cần xử lý tính khả thi vận tốc và kiểm tra góc đa trục, không tăng STOP_* chỉ để dừng nhanh.

Thứ tự đề xuất, chờ người dùng duyệt sửa code:
1. Chỉ sửa motion layer/transition cần thiết: xác minh tính liên tục v,a và giới hạn vận tốc, cực trị chính xác profile, kiểm tra đường dừng khả thi; phân biệt dừng vận hành với fault/guard. Không refactor perception/UI/EGM transport; giữ dữ liệu gốc.
2. VC: test các trạng thái v0=0, a0=0, v0 gần V, a0 cùng/ngược hướng, đang tăng tốc, đổi trục, dừng khi vừa đi vừa xoay, nhả SPACE và rearm; fault/mất tín hiệu trên VC. Đối chiếu v/a/j reference, đường đi tích lũy, actual, thời gian và guard. Không nới guard để test.
3. Trước robot thật: xác minh Load Identify, EGM controller config/timeout, safety độc lập, vùng làm việc/clearance và phê duyệt commissioning của phòng lab. Chọn mức test ban đầu được phê duyệt, không lấy ứng viên VC làm giới hạn đã được chứng nhận. Tăng mức chỉ sau kết quả thực nghiệm và kiểm chứng động lực học.
4. Kết quả chu kỳ gắp–đặt và dữ liệu thực tế dùng đánh giá sau, không dùng để hồi suy căn cứ thiết kế.

Chưa cần quyết định ngân sách 0.3/0.5 s để tính được ứng viên này. Nếu người dùng cần một thời gian dừng hoặc khoảng đi thêm bắt buộc của demo, cần cung cấp giá trị yêu cầu cùng hình học/clearance thực để xét miền và chốt lại.





