# Bài toán 2 — Gia tốc và jerk cho đường demo trên bàn

## Đính chính phương pháp thiết kế

Kết quả 0,5144 m/s² và 17,15 m/s³ dưới đây lưu để đối chiếu log VC. Cặp đó kế thừa tỷ số A/jerk = 30 ms của cấu hình VC, nên không dùng làm nghiệm thiết kế. Thiết kế dùng hình học đoạn đi, V–W, yêu cầu thời gian và giới hạn động lực học. Không lấy giới hạn gia tốc hoặc jerk góc của VC làm đầu vào thiết kế.

Cho mỗi đoạn tịnh tiến đồng bộ SLERP và dừng ở hai đầu, trần tốc độ dọc đoạn là u_cap = min(V, dW/θ). Với trần A và jerk J, tăng tốc từ nghỉ đến vận tốc u cần t_r(u) = 2√(u/J) nếu u ≤ A²/J. Nếu u lớn hơn thì t_r(u) = u/A + A/J. Quãng đường tăng và giảm tốc cộng lại là u t_r(u). Nếu u_cap t_r(u_cap) vượt d, giải u t_r(u) = d. Sau đó thời gian đoạn là d/u + t_r(u). Tổng ba đoạn xác định miền cặp A,J thỏa ngân sách thời gian. Cận gia tốc và jerk góc có thể bổ sung sau qua tỷ lệ θ/d trên mỗi đoạn. Cần kiểm tra khả năng đáp ứng khớp và tải trước khi chốt thông số.

Ví dụ minh họa ở T = 4,5 s cho các cặp biên (A,J) là (0,50,30,383), (0,60,6,183), (0,80,4,045) và (1,00,3,854) theo đơn vị SI. Khi bỏ riêng từng giới hạn, cận cần của A là 0,48354 m/s² và của J là 3,85385 m/s³. Hai cận được tính trong hai bài toán nới lỏng khác nhau. Có thể chọn tiêu chí ưu tiên A thấp, jerk thấp, hoặc cân bằng theo hai cận này khi có yêu cầu rõ ràng. Mốc 3 s của bài toán 1 là tổng d/u_cap, nên thời gian ramp dương loại trừ việc đạt chính xác nó trên đường này với cặp V–W hiện có.

### Tái lập miền A–jerk độc lập với cấu hình VC

```powershell
@'
import json
import numpy as np
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation

with open('tools/velocity_task_config.json') as f:
    cfg=json.load(f)
with open('velocity_design_results/probe/design_report.json') as f:
    row=json.load(f)['time_tradeoff']['selected']
p,q,_=zip(*(cfg['measured'][n] for n in cfg['paths'][0]))
r=Rotation.from_quat(np.asarray(q)[:,[1,2,3,0]])
d=np.linalg.norm(np.diff(p,axis=0),axis=1)/1000
theta=np.degrees((r[:-1].inv()*r[1:]).magnitude())
caps=d*np.minimum(row['V_mm_s']/1000/d,row['W_deg_s']/theta)

def motion_time(a,j):
    total=0.
    for distance,cap in zip(d,caps):
        def ramp(u):
            return max(u/a,np.sqrt(u/j))+min(a/j,np.sqrt(u/j))
        u=cap if cap*ramp(cap)<=distance else brentq(lambda v:v*ramp(v)-distance,0,cap,xtol=1e-13)
        total+=distance/u+ramp(u)
    return total

budget=4.5  # Kịch bản minh họa. Chưa là yêu cầu nhiệm vụ.
a0=brentq(lambda a:motion_time(a,np.inf)-budget,.001,100)
j0=brentq(lambda j:motion_time(np.inf,j)-budget,.001,10000)
print('Necessary lower bounds:',a0,j0)
for a in (.5,.6,.8,1.,2.):
    j=brentq(lambda j:motion_time(a,j)-budget,.0001,10000)
    print('Feasible frontier:',a,j,motion_time(a,j))
scale=brentq(lambda k:motion_time(k*a0,k*j0)-budget,1,100)
print('Balanced example:',scale*a0,scale*j0,scale)
'@ | .venv/Scripts/python.exe -B -
```

## Kết quả thiết kế độc lập — 16/12/2026 (tiếp nối đính chính)

**Chưa chốt thời gian hoặc thông số chạy robot.** Các kết quả sau chỉ dùng pose đo, cặp V–W của bài toán 1 và S-curve đối xứng, không dùng giới hạn VC hay log. Phần lịch sử VC bên dưới được giữ để đối chiếu, không dùng làm đầu vào.

### 1. Miền thời gian và nhu cầu góc

| Đoạn | d (m) | Góc (°) | u_cap (m/s) | Góc/d (°/m) |
|---|---:|---:|---:|---:|
| P10→P11 | 0,266015 | 0,003514 | 0,262212 | 0,013208 |
| P11→P12 | 0,228290 | 27,118921 | 0,200891 | 118,791570 |
| P12→P13 | 0,222647 | 0,014635 | 0,262212 | 0,065730 |

Giữ V = 0,2622120636 m/s và W = 23,86419392 °/s. Với trần A, J > 0, nếu u ≤ A²/J thì ramp tăng tốc có thời gian 2√(u/J); nếu không thì u/A + A/J. Từ tính đối xứng, quãng đường của hai ramp là u·t_r. Giải u·t_r=d nếu u_cap không đạt được. Thời gian từng đoạn là d/u+t_r. Điều kiện theo thời gian là ΣT_i(A,J) ≤ T_budget; T_budget phải lớn hơn 3 s. Jerk hằng từng pha (có bước nhảy jerk, không phải jerk liên tục).

Với tiến độ chung s (XYZ thẳng và SLERP trục cố định trên từng đoạn), v=d·s', a=d·s'', j=d·s''' và ω=θ·s', α=θ·s'', χ=θ·s'''. Do đó trần góc đủ để không làm tăng thời gian trên ba đoạn là A_ω=k·A và J_ω=k·J, k=max(θ_rad/d)=2,073304 rad/m (đoạn P11→P12, gần Tool X). Không áp dụng quan hệ này cho xoay tại chỗ, khi tỷ lệ góc/đường dài khác hoặc đổi trục xoay.

Đặt A₀(T) là cận riêng khi J→∞, J₀(T) là cận riêng khi A→∞. Hai cận này không phải một cặp đủ điều kiện. Cặp cân bằng minh họa tối thiểu hóa max(A/A₀, J/J₀) trên miền theo thời gian: giải T(λA₀,λJ₀)=T_budget. Đây là tiêu chí cân bằng hình học, không phải tối ưu động lực học; khi có giới hạn thật phải ưu tiên mức sử dụng của robot.

| T_budget (s) | A₀ (m/s²) | J₀ (m/s³) | A cân bằng (m/s²) | J cân bằng (m/s³) | α_max (rad/s²) | χ_max (rad/s³) | Max gia tốc khớp (°/s²) | Max jerk khớp (°/s³) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 3,5 | 1,450631 | 34,684652 | 1,936603 | 46,304271 | 4,015167 | 96,002830 | 237,71 | 5733,96 |
| 4,0 | 0,725315 | 8,671163 | 0,968302 | 11,576068 | 2,007583 | 24,000708 | 118,73 | 1439,70 |
| 4,5 | 0,483544 | 3,853850 | 0,645534 | 5,144919 | 1,338389 | 10,666981 | 79,08 | 640,76 |
| 5,0 | 0,362658 | 2,167791 | 0,484151 | 2,894017 | 1,003792 | 6,000177 | 59,25 | 360,05 |
| 6,0 | 0,240453 | 0,999353 | 0,321476 | 1,336094 | 0,666518 | 2,770129 | 39,28 | 167,10 |

#### Bảng trade-off A–J–T (quét độc lập)

Dùng cùng `motion_time` trong phần đính chính, giữ nguyên V–W và đường P10→P13. Quét lưới minh họa quanh miền của các kịch bản 3,5–6 s; ô là thời gian chuyển động lý tưởng (s) đã gồm ramp, chưa gồm IO hoặc sai lệch khi điều khiển. Các trục quét không phải giới hạn robot.

| A (m/s²) \ J (m/s³) | 2 | 4 | 6 | 12 | 25 | 50 |
|---:|---:|---:|---:|---:|---:|---:|
| 0,30 | 5,875 | 5,644 | 5,568 | 5,493 | 5,454 | 5,436 |
| 0,45 | 5,287 | 4,949 | 4,837 | 4,724 | 4,666 | 4,639 |
| 0,65 | 5,091 | 4,603 | 4,441 | 4,278 | 4,194 | 4,155 |
| 1,00 | 5,082 | 4,473 | 4,225 | 3,975 | 3,845 | 3,785 |
| 1,50 | 5,082 | 4,472 | 4,202 | 3,859 | 3,664 | 3,574 |
| 2,00 | 5,082 | 4,472 | 4,202 | 3,850 | 3,603 | 3,483 |

Ví dụ tại J=2, tăng A từ 1 lên 2 không rút ngắn thời gian do ramp bị chi phối bởi jerk. Với ngân sách minh họa 4,5 s, (0,65;6) và (1;4) đều đạt, nhưng cho hai hướng đánh đổi khác nhau. Sau khi chốt ngân sách, giải chính xác biên T(A,J)=T_budget thay vì chọn theo độ phân giải lưới. Kiểm tra tải và nhu cầu khớp trước khi chốt thông số.

Mọi dòng chỉ là kịch bản thời gian. Ví dụ biên tại 4,5 s cho thấy đổi tiêu chí thay đổi mạnh nhu cầu khớp:

| Tiêu chí minh họa | A (m/s²) | J (m/s³) | Max gia tốc khớp (°/s²) | Max jerk khớp (°/s³) |
|---|---:|---:|---:|---:|
| A gần cận dưới (1,05 A₀) | 0,507721 | 21,324274 | 62,38 | 2620,14 |
| Cân bằng | 0,645534 | 5,144919 | 79,08 | 640,76 |
| J gần cận dưới (2 A₀) | 0,967087 | 3,857979 | 110,43 | 548,52 |

Với cặp cân bằng 4,5 s, ba đoạn mất 1,546169 / 1,573057 / 1,380774 s. Các trần góc tương ứng đủ cho đường này. Đây không phải thời gian chu kỳ thực (không gồm IO, chậm bám, thao tác người và đường đi khác).

### 1.1. Biên Pareto liên tục và lựa chọn ứng viên knee

Không dùng bước nhảy A, J để chọn nghiệm. Với mỗi ngân sách T > 3 s, tính A₀(T)=lim khi J→∞, J₀(T)=lim khi A→∞ bằng giải phương trình thời gian như trên. Cho A>A₀, giải T(A,J)=T_budget để tìm jerk nhỏ nhất. Điểm cuối Pareto hữu hạn là (A_sat,J₀), trong đó A_sat=max_i √(u_i(∞,J₀)·J₀) là gia tốc đỉnh của profile chỉ giới hạn jerk. Tăng A vượt A_sat không rút ngắn thời gian tại J₀ và bị trội. Như vậy miền A thuộc (A₀,A_sat], phía A→A₀ cần jerk tăng không giới hạn. Nghiệm được giải liên tục bằng Brent; lưới chỉ dùng để vẽ đường cong.

| T (s) | A₀ (m/s²) | A_sat (m/s²) | J₀ (m/s³) | A cân bằng (m/s²) | J cân bằng (m/s³) |
|---:|---:|---:|---:|---:|---:|
| 3,5 | 1,450631 | 3,015748 | 34,684652 | 1,936603 | 46,304271 |
| 4,0 | 0,725315 | 1,507874 | 8,671163 | 0,968302 | 11,576068 |
| 4,145160 | 0,633375 | 1,316736 | 6,612183 | 0,845560 | 8,827314 |
| 4,5 | 0,483544 | 1,005249 | 3,853850 | 0,645534 | 5,144919 |
| 5,0 | 0,362658 | 0,753937 | 2,167791 | 0,484151 | 2,894017 |
| 6,0 | 0,240453 | 0,510236 | 0,999353 | 0,321476 | 1,336094 |

Chọn một nhánh so sánh từ các cặp cân bằng A_b(T)=λA₀, J_b(T)=λJ₀ đã định nghĩa. Giả sử khoảng so sánh [L,H]=[3,5;6] s (khoảng kịch bản đã khảo sát, không phải yêu cầu cứng), chuẩn hóa thời gian x=(T−L)/(H−L), gia tốc và jerk theo giá trị tại hai đầu khoảng:

C(T)=0,5·[(A_b(T)−A_b(H))/(A_b(L)−A_b(H))+(J_b(T)−J_b(H))/(J_b(L)−J_b(H))].

Chọn knee bằng cực đại khoảng cách vuông góc từ (x,C) đến dây cung nối (0,1) với (1,0): max (1−x−C)/√2. Trọng số chuẩn hóa bằng nhau là quy ước lựa chọn vì chưa có giới hạn động lực học để định trọng số. Đây là knee của nhánh cân bằng, không phải nghiệm tối ưu duy nhất của bài toán ba mục tiêu hoặc knee bất biến theo khoảng thời gian.

**Ứng viên chính trên khoảng [3,5;6] s:** T=4,145160 s, A=0,845560 m/s², J=8,827314 m/s³, A_ω=1,753103 rad/s² và J_ω=18,301706 rad/s³. Ba đoạn có thời gian 1,420398; 1,469758; 1,255003 s. So với cặp cân bằng 4,0 s, rút ngắn từ knee 0,145 s cần tăng A khoảng 14,5% và J khoảng 31,1%. Không làm tròn hoặc áp dụng vào code điều khiển lúc này.

Kiểm tra độ nhạy để tránh coi khoảng khảo sát là điều kiện vật lý:

| Khoảng so sánh (s) | Knee (s) | A (m/s²) | J (m/s³) |
|---|---:|---:|---:|
| 3,25–6 | 3,774 | 1,252 | 19,338 |
| 3,5–5 | 3,958 | 1,011 | 12,616 |
| 3,5–6 (chính) | 4,145 | 0,846 | 8,827 |
| 3,5–7 | 4,297 | 0,747 | 6,883 |
| 4–5,5 | 4,550 | 0,625 | 4,816 |
| 4–6 | 4,685 | 0,575 | 4,078 |

Knee thay đổi đáng kể khi đổi khoảng. Dùng 4,145 s làm ứng viên kiểm chứng của khoảng đang khảo sát, không kết luận là tối ưu toàn cục. Khi có yêu cầu thời gian hoặc cận robot, tính lại theo miền đó. Hình: [acceleration_jerk_pareto.png](../velocity_design_results/acceleration_jerk_pareto.png); panel (a) bỏ 2,5% gần tiệm cận A₀ để biểu diễn rõ, panel (b) chuẩn hóa riêng theo khoảng chính.

Nhu cầu khớp tại ứng viên knee, cùng quy trình IK/spline ở mục 2:

| Khớp | Tốc độ (°/s) | Gia tốc (°/s²) | Jerk (°/s³) | Cận tốc độ ABB (°/s) |
|---|---:|---:|---:|---:|
| J1 | 24,235 | 78,413 | 827,275 | 288 |
| J2 | 16,664 | 65,679 | 725,100 | 240 |
| J3 | 24,206 | 103,653 | 1098,608 | 297 |
| J4 | 23,706 | 99,801 | 1042,031 | 376 |
| J5 | 29,025 | 99,383 | 1075,577 | 399 |
| J6 | 13,999 | 55,794 | 624,135 | 600 |

Mức sử dụng tốc độ đại diện lớn nhất 8,415% (J1), không phải mức sử dụng của toàn tập pose. So lưới IK 101/201 nút và bước thời gian 0,5/0,25 ms cho sai khác cực trị lớn nhất 0,00564%; sai số đầu cuối IK <0,000087°. Nhu cầu gia tốc và jerk lớn nhất ở J3. Chưa có cận động lực học tương ứng; Load Identify chưa hợp lệ như mục 3 và chưa cân hộp. Cần xác minh các dữ liệu đó và kiểm chứng với đúng cấu hình EGM trước khi chốt bất kỳ bộ trần nào cho robot thật.

Tái lập bổ sung vào bản sao khối tính `motion_time` ở phần đính chính (không sửa source):

```python
from scipy.optimize import minimize_scalar
def balanced(T):
    a0 = brentq(lambda a: motion_time(a, np.inf)-T, 0.0001, 1e5)
    j0 = brentq(lambda j: motion_time(np.inf, j)-T, 0.0001, 1e9)
    k = brentq(lambda k: motion_time(k*a0, k*j0)-T, 1, 100)
    return k*np.array([a0, j0])
L, H = 3.5, 6.0
low, high = balanced(H), balanced(L)
def cost(T):
    return np.mean((balanced(T)-low)/(high-low))
T = minimize_scalar(lambda T: (T-L)/(H-L)+cost(T),
                    bounds=(L,H), method='bounded').x
A, J = balanced(T)
assert abs(motion_time(A,J)-T) < 1e-8
```

### 2. Nhu cầu khớp theo IK

Giữ nhánh IK home, khớp liên tục; nội suy spline q(s) và tính q̇=q_s·ṡ, q̈=q_ss·ṡ²+q_s·s̈, q⃛=q_sss·ṡ³+3q_ss·ṡ·s̈+q_s·s⃛. Cực trị lấy trên lưới 201 nút IK/đoạn và bước thời gian ≤0,25 ms, gồm hai phía tại điểm đổi jerk. Đối chiếu lưới 101 nút, bước ≤0,5 ms: sai khác cực trị tương đối lớn nhất qua các kịch bản <0,022%; sai số góc khớp tại điểm cuối <0,000087°. Đây là hội tụ số, không chứng minh cận liên tục.

| Khớp | Giới hạn tốc độ ABB nguồn 1 pha (°/s) | Nhu cầu tốc độ (°/s), T=4,5 s | Nhu cầu gia tốc (°/s²) | Nhu cầu jerk (°/s³) |
|---|---:|---:|---:|---:|
| J1 | 288 | 24,160 | 59,863 | 486,571 |
| J2 | 240 | 15,987 | 50,049 | 428,229 |
| J3 | 297 | 24,101 | 79,077 | 640,765 |
| J4 | 376 | 23,706 | 76,204 | 607,545 |
| J5 | 399 | 28,509 | 75,771 | 630,817 |
| J6 | 600 | 13,902 | 42,504 | 370,394 |

Mức sử dụng tốc độ lớn nhất khoảng 8,39% trên đường đại diện (khác 73,12% của bài toán 1 trên tập khảo sát rộng). Chưa có cận gia tốc và jerk từng khớp của controller. Miền thật là giao miền thời gian với các ràng buộc khớp, mô-men, tải và khả năng bám EGM; chưa xác định được giao này hoặc miền chung cho mọi pose/tay điều khiển.

### 3. Đối chiếu nguồn và tải

- Thư mục `HCMUT/Năm 4/Robot/Mr Hao`: `xlec05.pdf` slide 28 (PDF tr.14) xác lập quy trình đường hình học → hàm thời gian → v/a/jerk TCP → IK → động lực học. `Book1_Robot Modeling and Control-John Wiley & Sons Inc (2020).pdf`, §7.5 tr.256–257 (PDF 278–279) giải thích jerk và LSPB; `Book2_Theory of Applied Robotics Kinematics Dynamics and Control.pdf`, §13.7 tr.763 (PDF 775) xác nhận quy trình Cartesian/IK/torque, Ch.10 tr.537 (PDF 554) định nghĩa jerk góc. Không tìm thấy công thức ramp S-curve bảy pha trực tiếp trong tài liệu này. Nguồn bổ sung phù hợp: Lynch & Park, *Modern Robotics*, Cambridge University Press, 2017, [§9.2.2.3, Fig.9.6](https://modernrobotics.northwestern.edu/nu-gm-book-resource/9-1-and-9-2-point-to-point-trajectories-part-2-of-2/). Công thức trên suy ra bằng tích phân jerk hằng từng pha, không phải hệ số kinh nghiệm.
- ABB `3HAC046982 PS IRB 1200 on IRC5-en.pdf`, Rev V tr.32,35,39–41,60: tải danh định 5 kg, biểu đồ tải tổng quát; cận quán tính tải quanh J5 là 0,45 kg·m², J6 là 0,20 kg·m²; torque do payload J4/J5 8,9 Nm và J6 4,4 Nm chỉ tham chiếu; 79 m/s² tại CoG tải danh định trong controlled motion (gồm trọng lực) không phải cận gia tốc TCP hoặc khớp; 94 m/s² E-stop không dùng thiết kế chuyển động. Trang 60 đưa tốc độ khớp nguồn một pha. ABB khuyến nghị RobotLoad để kiểm tra tải và RobotStudio cho chu kỳ cụ thể.
- Kiểm tra số học **có điều kiện** của teleVaccum từ handoff, nếu CoG tính theo mặt bích và các trục quán tính đúng với công thức ABB: L=0,0049 m, Z=0,0107 m; J5=1,4·[(Z+0,082)²+L²]+max(Ix,Iy)=0,056064 kg·m²; J6=1,4·L²+Iz=0,025034 kg·m². Hai số dưới cận danh định nhưng **không xác nhận tải hợp lệ**: Ix=0,044 > Iy+Iz=0,033, vi phạm bất đẳng thức moment quán tính vật lý; chưa có hướng AOM, dữ liệu RAPID gốc và tải hộp (khối lượng/CoG/quán tính). Không tự sửa số nhận dạng. File `RobotStudio/EGM_Teleop.mod` hiện chứa tool telePointer cũ, không phải tooldata teleVaccum; không dùng nó thay dữ liệu Load Identify.
- ABB `3HAC073319 AM Externally Guided Motion RW6-en.pdf` tr.51: tải tổng của EGMActPose chịu ảnh hưởng của tooldata, GripLoad hoặc TLoad theo ModalPayLoadMode. Tr.11 lưu ý Motion Supervision trong EGM có thể khác chuyển động thông thường. Do đó không suy ra giới hạn theo EGM từ một thông số catalogue hoặc từ kiểm chứng MoveL.
- Tiếp theo: (1) chốt ngân sách thời gian **chỉ chuyển động** của ba đoạn; (2) xuất nguyên dòng `PERS tooldata teleVaccum` (mass, cog, aom, ix, iy, iz), payload/loaddata đang sử dụng và cân hộp, xác định vị trí hộp so với tool; (3) kiểm tra tải bằng RobotLoad; (4) với tải hợp lệ, dùng RobotStudio Signal Analyzer (Operating Manual, tr.285–290: Simulation → Signal Analyzer → Signal Setup) kiểm tra các tín hiệu trục/torque có sẵn trên đúng RW/controller, thời gian/bám và cảnh báo EGM khi có ứng viên. Nếu không có giới hạn/hệ số sử dụng động lực học, yêu cầu ABB xác nhận khả năng chu kỳ và tín hiệu phù hợp. Khả năng giữ hộp của đầu hút cũng cần kiểm tra độc lập. Không chuyển sang thiết kế dừng hoặc triển khai RC trước khi đánh giá rủi ro và xác nhận đủ điều kiện.

Tái lập: dùng block `motion_time` trong phần đính chính với budget thuộc bảng trên; giải A₀, J₀ và lambda bằng Brent như ví dụ cân bằng. Dùng `benchmark` ở phần tái lập lịch sử chỉ như khung IK/spline: thay A,J bằng nghiệm vừa tính và bỏ các giới hạn góc VC, dùng `limits=np.array([cap_v,acc,jerk])/length; limits[0]=min(limits[0],cap_w/angle)`; tính góc từ `samples*angle`. Chọn 101/201 nút và bước 0,5/0,25 ms tương ứng, đối chiếu pose cuối và các trạng thái rest-to-rest. Không chạy vòng scale theo VC ở cuối block lịch sử. Không tạo CSV hay sửa source điều khiển.

### 4. Cập nhật tooldata thực và phần mô-men từ khối lượng/CoG

Người dùng cung cấp dòng xuất `teleVaccum` từ EGM_Teleop: robhold=TRUE; tframe XYZ [18,2853; 2,10624; 330] mm, hướng Euler [0;0;0]; mass=1,4 kg, cog=[4,9;0;10,7] mm, aom Euler=[0;0;0], ix=0,044, iy=0,008, iz=0,025 kg·m². Dữ liệu xác nhận đúng TCP và số Load Identify đã lưu. Theo yêu cầu, bỏ qua hộp giấy trong **mô hình sơ bộ** (không đồng nghĩa xác nhận tải thực bằng 0).

Theo ABB *RAPID Instructions, Functions and Data types*, 3HAC050917-001, §3.88 tr.1700–1701, CoG và AOM của robot-held tool tính theo hệ cổ tay, moment quán tính tính quanh hệ trục quán tính tại CoG. Dữ liệu thực xác nhận Ix−Iy−Iz=0,011 kg·m² > 0. Điều này vi phạm Ix≤Iy+Iz đối với tensor quán tính vật lý; không phải sai lệch nhỏ do làm tròn ba chữ số thập phân. Không tự hiệu chỉnh và không nhập lại số khác lên controller. Hai kiểm tra quán tính tải J5=0,056064 và J6=0,025034 kg·m² ở mục 3 chỉ là so sánh số học từ dữ liệu chưa hợp lệ.

Vẫn có thể tính độc lập phần mô-men do khối lượng và chuyển động CoG của tool (không ép tool thành chất điểm trong cấu hình robot thực). Véc-tơ CoG so với TCP trong hệ Tool là r_local=[−0,0133853;−0,00210624;−0,3193] m vì hướng TCP trùng cổ tay; |r_local|=0,319587 m. Với R là hướng TCP trong Base, r=R·r_local. Gia tốc CoG: a_C=a_TCP+α×r+ω×(ω×r). Giả thiết robot đặt thẳng đứng, g=[0;0;−9,81] m/s². Lực F=m(a_C−g), phần mô-men khớp τ_m=J_CᵀF=J_TCPᵀ[F; r×F], với J_C=J_v−[r]×J_ω. Phần còn thiếu tại cổ tay là I_C·α+ω×(I_C·ω) trong Base, cùng động lực học các khâu robot và truyền động. Không dùng tensor I_C sai để tính phần này.

Tại ứng viên knee (T≈4,145160 s, A=0,845560 m/s², J=8,827314 m/s³), tính từ profile S-curve và IK/spline đã dùng ở mục 1.1, 201 nút IK/đoạn, bước thời gian ≤0,25 ms:

| Khớp | Max \|τ trọng lực tool\| (Nm) | Max \|τ do gia tốc CoG\| (Nm) | Max \|τ_m tổng\| (Nm) |
|---|---:|---:|---:|
| J1 | 0,000 | 0,639 | 0,639 |
| J2 | 9,939 | 0,857 | 10,796 |
| J3 | 6,153 | 0,530 | 6,153 |
| J4 | 0,476 | 0,068 | 0,543 |
| J5 | 0,276 | 0,062 | 0,306 |
| J6 | 0,029 | 0,004 | 0,033 |

Các cực trị riêng không nhất thiết xảy ra cùng thời điểm. Gia tốc CoG đỉnh 0,845559 m/s², lực tổng đỉnh 14,917783 N, moment do lực quanh mặt bích đỉnh 0,096670 Nm. Đối chiếu lưới 101 nút và bước ≤0,5 ms, sai khác cực trị tương đối <10⁻⁸; kiểm tra τ_m theo hai cách Jacobian CoG và wrench TCP trùng trong sai số số học. Tái lập không cần script mới: dùng profile và IK/spline trong phần trước; tại mỗi mẫu s tính R, ω, α và a_TCP theo tiến độ, áp dụng công thức trên và lấy max trị tuyệt đối theo từng khớp.

Kết quả cho thấy phần động lực do gia tốc CoG của tool nhỏ hơn phần trọng lực ở J2/J3 trên đường này, nhưng **không phải mô-men tổng của robot hoặc cận an toàn**. File URDF địa phương `assets/abb_irb1200_509_gripper/irb1200.urdf` chứa khối lượng/quán tính các link và Robotiq gripper khác tool đang dùng; effort các khớp robot bằng 0, còn XACRO dẫn ghi chú về giá trị quán tính từ package.xml. Chưa có dữ liệu hãng xác nhận các tham số động lực học cụ thể hoặc trần mô-men/gia tốc/jerk động của controller, nên không dùng model đó để xác nhận khả năng RC. Chưa tìm thấy CAD teleVaccum trong các thư mục model/assets và DA2 đã kiểm tra.

Bước tiếp theo tối thiểu: kiểm tra lại kết quả LoadIdentify theo tài liệu vận hành IRC5 do người đủ điều kiện thực hiện, hoặc lấy mass properties từ CAD với vật liệu/khối lượng đã kiểm chứng; chuẩn bị dữ liệu tải thực (kể cả vật gắp) cho kiểm tra RobotLoad. Sau đó kiểm tra chu kỳ EGM tương ứng trong RobotStudio và đối chiếu khả năng/cảnh báo bằng tín hiệu phù hợp hoặc yêu cầu ABB xác nhận. Không cần yêu cầu người dùng gửi lại dòng teleVaccum vừa cung cấp. Giữ nguyên bộ knee như ứng viên lý thuyết; chưa chốt thông số RC, chưa chuyển sang bài toán 3.

### 5. Kiểm chứng ứng viên tại VC lúc 15:39

Nguồn `logs/RT_20261216_153926_direct_met.csv` và summary cùng phiên. 10.279 mẫu, 8.798 mẫu clutch active, 8.797 mẫu TRACKING (JERK LIMITED), 340 mẫu TOOL X +. Không có clock fault hoặc dropped rows theo log; không có mẫu active bị inhibit. Tách pha tracking và xoay chủ động khỏi các profile braking vì trần dừng được giữ riêng.

| Thông số reference chủ động | Trần thiết kế | Đỉnh đo log | Số mẫu chạm trần |
|---|---:|---:|---:|
| V tịnh tiến (mm/s) | 262,21 | 180,92 | 0/8797 |
| A tịnh tiến (mm/s²) | 845,56 | 845,56 | 18/8797 |
| Jerk tịnh tiến (mm/s³) | 8827,31 | 8827,31 | 6220/8797 |
| W (°/s) | 23,86 | 23,18 | 0/340 |
| A góc (rad/s²) | 1,753 | 1,753 | 29/340 |
| Jerk góc (rad/s³) | 18,302 | 18,302 | 31/340 |

Không mẫu nào vượt trần trong pha chủ động (dung sai tương đối 10⁻⁵). Jerk tịnh tiến chạm trần 70,7% mẫu, A chỉ 0,2%; cho thấy jerk thường chi phối profile reference online trong phiên, không tự động có nghĩa là giới hạn sai. Các đỉnh jerk lớn hơn tại BRAKING (POLYNOMIAL) / SOFT STOP là pha riêng, không đem so với trần chủ động. STOP chưa thiết kế lại.

| Chỉ số | VC 14:27 | VC 15:39 |
|---|---:|---:|
| RTF tổng | 0,812 | 1,000 |
| V reference trung bình active (mm/s) | 32,12 | 47,27 |
| V actual đỉnh (mm/s) | 156,69 | 176,68 |
| Target-reference RMSE (mm) | 6,717 | 6,511 |
| Reference-actual RMSE (mm) | 6,707 | 8,952 |
| Reference-actual P95 (mm) | 13,28 | 18,61 |
| Rotation RMSE active (°) | 0,618 | 0,592 |
| Rotation RMSE riêng TOOL X+ (°) | 2,937 | 2,878 |
| Vision valid khi teleop_active | 696/696 | 664/664 |

RMSE tịnh tiến tăng trong phiên có tốc độ reference cao hơn và đường đi/pose đầu khác. So các khoảng tốc độ reference 20–50 / 50–100 / 100–150 mm/s, RMSE phiên 14:27 là 5,45 / 10,06 / 18,57 mm, phiên 15:39 là 5,12 / 11,00 / 17,81 mm; không có xu hướng cải thiện hoặc suy giảm đồng nhất khi xét tốc độ gần nhau. Không là thử nghiệm A/B điều khiển cùng đầu vào. Tỷ lệ vision hợp lệ cả phiên giảm 90,1%→67,4% nhưng các frame `teleop_active=1` đều hợp lệ ở cả hai phiên, nên không kết luận mất tracking khi đang điều khiển.

Phiên 15:39 bắt đầu ở XYZ [459,635;9,139;264,757] mm. Đối chiếu FK từ q feedback và DH với TCP telePointer [−1,92697;−4,78986;166,486] mm: sai số XYZ 0,000018 mm; với TCP teleVaccum [18,2853;2,10624;330] mm: sai số 164,903 mm. Phiên 14:27 cũng khớp telePointer (sai số 0,000035 mm). Do đó feedback Cartesian hai phiên tương ứng TCP cũ, không phải TCP thiết kế; không suy ra được loaddata thực đang dùng trong VC từ pose. Khoảng cách gần nhất của actual 15:39 đến P10/P11/P12/P13 là 181,36/104,20/63,96/28,78 mm, nên chưa phải thử nghiệm đúng đường đại diện: không kiểm chứng được T=4,145 s của mô hình. Kết luận: ứng viên đã được thực thi đúng trần reference chủ động trong VC, chưa xác nhận độ bám cải thiện, thời gian nhiệm vụ hoặc khả năng robot thật. Giữ ứng viên; kiểm tra `EGMActPose \Tool` và load trong RAPID của VC, thử đúng teleVaccum và cùng đường/chuỗi lệnh lặp lại trong VC trước khi so sánh hiệu năng. Không chỉnh jerk chỉ vì tần suất chạm trần cao.

## Kết quả mô phỏng và phiên VC đã chạy

## Kết luận

Với cặp V = 262,212 mm/s và W = 23,864 °/s của bài toán 1, cấu hình tham chiếu A = 0,600 m/s² và jerk = 20 m/s³ cho thời gian chuyển động lý tưởng có tăng giảm tốc **4,29886 s**. Mô hình đi qua P10 → P11 → P12 → P13 và về vận tốc, gia tốc bằng 0 tại mỗi mốc. Kết quả chưa tính thời gian hút, nhả, lệch đường khi teleop và sai số bám của robot. Đây là phép tính offline cho profile S-curve, không phải kết quả chạy online tracker.

Mốc 3 s từ bài toán 1 là cận lý tưởng không có tăng giảm tốc. Với cùng V và W, tại mỗi đoạn kênh chi phối phải đạt trần tức thời để đạt thời gian đó. Tăng tốc hữu hạn từ trạng thái nghỉ làm thời gian lớn hơn 3 s. Ngay cả khi bỏ giới hạn V, W và jerk, A = 0,600 cho cận dưới tịnh tiến ∑ 2√(d/A) = **3,78369 s** nếu dừng ở từng mốc. Riêng yêu cầu 3 s với dạng đường và giả thiết dừng này buộc A ≥ **0,95442 m/s²** trong mô hình nới lỏng. Đó là điều kiện cần, không đủ để chọn A.

Mức A/jerk có thể xác nhận cho robot thật chưa xác định được. Kết quả dưới đây xác định nhu cầu khớp của ứng viên hiện tại, để đối chiếu sau khi có giới hạn phù hợp với tải và controller.

## Dữ liệu có thể dùng

- Chương 1.5.3.1 trong [ABB IRB 1200 Product specification, 3HAC046982 Rev V](https://library.e.abb.com/public/1d83d6154b384b0d9106e9cca48cbb5c/3HAC046982%20PS%20IRB%201200%20on%20IRC5-en.pdf#page=41) cho 79 m/s² khi chuyển động điều khiển và 94 m/s² khi E-stop, tại CoG của tải danh định và gồm trọng lực. ABB khuyến nghị RobotStudio cho chu trình cụ thể. Bảng này không cung cấp cận gia tốc và jerk từng khớp của đường demo.
- URDF hiện dùng giá trị effort 1000 giống nhau cho sáu trục. Không có căn cứ dùng dãy đó làm giới hạn mô-men ABB. Thông tin tải teleVaccum trong handoff cần đối chiếu với tooldata, tải vật và đơn vị gốc. Nếu Ix, Iy, Iz là các mô-men theo ba trục vuông góc quanh cùng CoG, Ix = 0,044 > Iy + Iz = 0,033 kg·m² vi phạm bất đẳng thức tam giác của mô-men quán tính.
- Ứng viên hiện tại lấy A và jerk tịnh tiến từ cấu hình thử VC. Trần góc V–W lấy từ báo cáo probe. Để tham số hóa thời gian, dùng thêm trần gia tốc và jerk góc hiện có 3,5 rad/s² và 60 rad/s³. Đây là đầu vào tham chiếu, không phải giới hạn nhà sản xuất.

## Mô hình và kết quả

Mỗi đoạn dùng XYZ tuyến tính và SLERP theo cùng tham số tiến độ s ∈ [0,1], bắt đầu và kết thúc ở trạng thái nghỉ. SLERP nối quaternion đo trực tiếp. Trục xoay của đoạn giữa gần Tool X, có sai lệch nhỏ do quaternion đo. Lệnh thực tế dùng trục Tool đã chọn.

Với d tính bằng m và góc θ tính bằng độ, trần cho ṡ là min(V/d, W/θ). Áp dụng cùng cách cho s̈ và s⃛ với các giới hạn tuyến tính và góc tương ứng. Profile đối xứng có jerk hằng từng pha. Với đỉnh tốc độ u, ramp có hai pha jerk dài tⱼ = min(Aₛ/Jₛ, √(u/Jₛ)) và một pha gia tốc hằng dài tₐ = max(0, u/(Jₛtⱼ) − tⱼ). Hai ramp tiêu thụ quãng đường tiến độ u(2tⱼ + tₐ). Giải u thấp hơn trần khi chiều dài không đủ để đạt trần. Phần còn lại chạy đều.

Nối nghiệm IK cùng nhánh ở các mẫu s và nội suy góc khớp unwrapped bằng cubic spline. Dùng quy tắc dây chuyền q̇ = qₛṡ, q̈ = qₛₛṡ² + qₛs̈ và q⃛ = qₛₛₛṡ³ + 3qₛₛṡs̈ + qₛs⃛. Lấy cực đại trị tuyệt đối theo khớp và xét cả hai phía tại điểm jerk nhảy. So sánh lưới IK 101 và 201 nút, thời gian lấy mẫu tối đa 0,5 ms. Kết quả là ước tính từ lấy mẫu, không phải cận được chứng minh cho toàn miền teleop.

| Đoạn | Thời gian (s) | V đỉnh (m/s) | W đỉnh (°/s) |
|---|---:|---:|---:|
| P10 → P11 | 1,48152 | 0,26221 | 0,00346 |
| P11 → P12 | 1,50120 | 0,20089 | 23,86419 |
| P12 → P13 | 1,31613 | 0,26221 | 0,01724 |
| Tổng | **4,29886** | | |

| Khớp | Tốc độ cần (°/s) | Gia tốc cần (°/s²) | Jerk cần (°/s³) |
|---|---:|---:|---:|
| J1 | 24,20 | 56,73 | 1862,48 |
| J2 | 16,21 | 46,87 | 1562,88 |
| J3 | 24,17 | 73,71 | 2457,43 |
| J4 | 23,71 | 70,84 | 2360,37 |
| J5 | 28,74 | 70,81 | 2360,91 |
| J6 | 13,95 | 39,85 | 1328,91 |

Tốc độ dự báo từng khớp nằm dưới cận hãng cho nguồn một pha. Gia tốc và jerk trong bảng là nhu cầu có điều kiện trên đường demo. Chúng chưa đối chiếu được với giới hạn khớp của controller.

## Cập nhật theo dữ liệu Load Identify và chọn ứng viên

Người dùng xác nhận đây là bản xuất Load Identify của teleVaccum. Khối lượng tool là 1,4 kg, CoG [4,9, 0, 10,7] mm và mô-men [0,044, 0,008, 0,025] kg·m² theo bản xuất. Vật gắp là hộp giấy rỗng, chưa có khối lượng đo. Giữ nguyên dữ liệu nguồn. Cần đối chiếu bản RAPID gốc và kết quả nhận dạng trước khi sử dụng các mô-men làm đầu vào động lực học. Theo [định nghĩa loaddata của ABB](https://library.e.abb.com/public/b227fcd260204c4dbeb8a58f8002fe64/Rapid_instructions.pdf#page=1610), ix, iy, iz là mô-men quanh các trục của hệ tải. Bất đẳng thức Ix ≤ Iy + Iz đến từ Iy + Iz − Ix = 2∫x²dm khi các mô-men tính quanh cùng một gốc và ba trục trực giao.

Giữ cặp V–W và hình học demo. Để chọn cặp A và jerk theo thời gian, giảm hoặc tăng cả hai cùng hệ số k so với 0,600 m/s² và 20 m/s³. Khi chạm trần A, thời gian ramp A/jerk giữ ở 30 ms. Đây là quy ước thiết kế dùng để thu gọn bài toán về một biến. Tìm k nhỏ nhất đạt từng mốc qua giải phương trình thời gian bằng Brent. Mốc 4,5 s là đề xuất để mô phỏng VC, sau khi xem kết quả cơ sở 4,29886 s. Mô hình cho thời gian 4,5 s chưa tính IO hoặc các sai lệch khi điều khiển tay.

| Thời gian mô hình (s) | A (m/s²) | Jerk (m/s³) | Hệ số k |
|---:|---:|---:|---:|
| 4,0 | 0,79705 | 26,56833 | 1,32842 |
| 4,29886 | 0,60000 | 20,00000 | 1,00000 |
| 4,5 | 0,51441 | 17,14694 | 0,85735 |
| 5,0 | 0,37975 | 12,65821 | 0,63291 |

Cặp ứng viên 4,5 s làm giảm hai trần lệnh khoảng 14,3% trong khi giữ cùng V–W. Đường đại diện cần tối đa 63,20 °/s² và 2106,87 °/s³ ở J3. Các số đó là nhu cầu dự báo trên đường đại diện. Việc xác nhận đáp ứng yêu cầu trên robot thật phụ thuộc cấu hình tải, khả năng controller và kết quả kiểm chứng chu trình.

## Kiểm chứng VC lúc 14:27

Phiên RT_20261216_142718 có 7386 mẫu đang chạy bộ bám tịnh tiến. Gia tốc reference chạm 514,4 mm/s² tại 347 mẫu và jerk reference chạm 17150 mm/s³ tại 1132 mẫu. Vận tốc reference lớn nhất 161,93 mm/s. RMSE bám vị trí là 6,707 mm. Hệ số thời gian VC trung bình 0,812. Kết quả xác nhận ứng viên có tác động lên reference trong phiên. Chưa có so sánh cùng chuỗi lệnh giữa hai cấu hình A và jerk. Chưa đo thời gian cho ba đoạn P10→P13 trong phiên này.

Bước tiếp theo của bài toán 2 là lặp cùng một chuỗi thao tác trên VC và so sánh A = 0,5144, jerk = 17,15 với A = 0,600, jerk = 20,0. Giữ V, W, camera, playback và cấu hình EGM giống nhau. Nếu không có playback phù hợp, dùng cùng các mốc ảo và ghi thứ tự, đồng thời coi kết quả là so sánh định tính hơn. Ưu tiên đo thời gian ba đoạn, RMSE/P95 bám vị trí và hướng, số mẫu chạm trần và nhịp VC. Chốt ứng viên cho VC theo thời gian nhiệm vụ và độ bám lặp lại. Phần xác nhận cho RC còn cần dữ liệu tải và kiểm chứng trên cấu hình thực.

## Tái lập

Chạy từ thư mục gốc dự án sau khi tạo báo cáo `--task --probe` như trong HANDOFF. Khối PowerShell dưới dùng lại mô hình hiện có và chỉ in kết quả.

```powershell
@'
import json
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, Slerp
from tools import design_velocity_region as robot

with open('tools/velocity_task_config.json') as f:
    cfg=json.load(f)
with open('velocity_design_results/probe/design_report.json') as f:
    selected=json.load(f)['time_tradeoff']['selected']
lo,hi=robot.validate(cfg)
cap_v=selected['V_mm_s']/1000
cap_w=selected['W_deg_s']
acc,jerk=.600,20.
acc_w,jerk_w=np.degrees([3.5,60.])
path=cfg['paths'][cfg['tradeoff']['path_index']-1]

def ramp(speed, a, j):
    rise=min(a/j,np.sqrt(speed/j))
    flat=max(0.,speed/(j*rise)-rise)
    return rise,flat

def profile(speed,a,j):
    # Unit travel. A symmetric ramp pair covers speed * ramp_duration.
    from scipy.optimize import brentq
    def no_cruise(v):
        rise,flat=ramp(v,a,j)
        return v*(2*rise+flat)-1
    if no_cruise(speed)>0:
        speed=brentq(no_cruise,1e-12,speed)
    rise,flat=ramp(speed,a,j)
    cruise=max(0.,1/speed-2*rise-flat)
    s=v=accel=0.
    samples=[]
    for duration,rate in zip([rise,flat,rise,cruise,rise,flat,rise],[j,0,-j,0,-j,0,j]):
        if duration<=0:
            continue
        t=np.linspace(0,duration,max(2,int(np.ceil(duration/.0005))+1))
        samples.append(np.column_stack((s+v*t+accel*t*t/2+rate*t**3/6,v+accel*t+rate*t*t/2,
                                        accel+rate*t,np.full_like(t,rate))))
        s,v,accel,_=samples[-1][-1]
    np.testing.assert_allclose([s,v,accel],[1,0,0],atol=1e-9)
    return 2*(2*rise+flat)+cruise,np.vstack(samples)

def benchmark(nodes):
    total=0
    peak=np.zeros((3,6))
    for start,end in zip(path,path[1:]):
        p0,w0,q0=cfg['measured'][start]
        p1,w1,q1=cfg['measured'][end]
        p=np.asarray([p0,p1])/1000
        r=Rotation.from_quat(np.asarray([w0,w1])[:,[1,2,3,0]])
        length=np.linalg.norm(p[1]-p[0])
        angle=np.degrees((r[0].inv()*r[1]).magnitude())
        limits=np.min(np.array([[cap_v,acc,jerk],[cap_w,acc_w,jerk_w]])/
                      np.array([length,angle])[:,None],axis=0)
        time,samples=profile(*limits)
        t=np.linspace(0,1,nodes)
        interp=Slerp([0,1],r)(t)
        qs=[]
        previous=np.deg2rad(q0)
        for s,rot in zip(t,interp):
            solutions,singular=robot.ik(p[0]+s*(p[1]-p[0]),rot.as_matrix(),lo,hi)
            assert not singular
            previous=min((q for q in solutions if robot.branch_of(q)==robot.branch_of(robot.HOME)),
                          key=lambda q:np.linalg.norm(q-previous))
            qs.append(previous)
        np.testing.assert_allclose(np.degrees(qs[-1]),q1,atol=.001)
        curve=CubicSpline(t,np.degrees(qs))
        s,v,a,j=samples.T[:, :, None]
        s=np.clip(s,0,1).ravel()
        qs1,qs2,qs3=(curve(s,k) for k in (1,2,3))
        rates=np.array([qs1*v, qs2*v*v+qs1*a, qs3*v**3+3*qs2*v*a+qs1*j])
        peak=np.maximum(peak,np.max(np.abs(rates),axis=1))
        total+=time
        print(start,end,'time',round(time,7),'linear vmax/amax/jmax',
              np.max(np.abs(samples[:,1:]),axis=0)*length,'angular',np.max(np.abs(samples[:,1:]),axis=0)*angle)
    print('cap m/s, deg/s:',cap_v,cap_w)
    print('nodes',nodes,'total',total,'peaks deg/s, deg/s², deg/s³')
    print(peak)
    assert np.all(peak[0] <= robot.SPEED_DEG_S[1])
    return total,peak

coarse=benchmark(101)
fine=benchmark(201)
np.testing.assert_allclose(coarse[1],fine[1],rtol=.005)

from scipy.optimize import brentq

def total_time(scale):
    total=0.
    for start,end in zip(path,path[1:]):
        positions,quats,_=zip(cfg['measured'][start],cfg['measured'][end])
        r=Rotation.from_quat(np.asarray(quats)[:,[1,2,3,0]])
        d=np.linalg.norm(np.diff(positions,axis=0))/1000
        theta=np.degrees((r[0].inv()*r[1]).magnitude())
        v,a,j=np.minimum(np.array([cap_v,.6*scale,20*scale])/d,
                         np.array([cap_w,acc_w,jerk_w])/theta)
        def coverage(u):
            tj,ta=ramp(u,a,j)
            return u*(2*tj+ta)
        if coverage(v)>1:
            v=brentq(lambda u: coverage(u)-1,1e-12,v)
        total += (1+coverage(v))/v
    return total

for budget in (4.,4.5,5.):
    factor=brentq(lambda scale:total_time(scale)-budget,.01,100.)
    print(f'{budget:.1f} s  A={.6*factor:.7f}  J={20*factor:.7f}  scale={factor:.7f}')
    if budget==4.5:
        acc,jerk=.6*factor,20*factor
        result=benchmark(201)
        np.testing.assert_allclose(result[0],budget,atol=1e-8)

'@ | .venv/Scripts/python.exe -B -
```
