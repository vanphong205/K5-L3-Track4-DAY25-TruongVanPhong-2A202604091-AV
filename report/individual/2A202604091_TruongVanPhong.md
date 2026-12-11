# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Trương Văn Phong
- MSSV: `2A202604091`
- Repo: https://github.com/vanphong205/K5-L3-Track4-DAY25-TruongVanPhong-2A202604091-AV

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng trong AV-SIM. Khi so sánh hay xếp hạng, ghi rõ **metric** (CTE rms, `jerk_max_settled`, `completed`...) và **điều kiện** (tốc độ m/s, trễ s).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | `Minh doan plan_parking se do thanh cong 3/3 bai voi margin=0.3 m vi lam phong vat can giup duong di xa xe do, nhung goc cua co the sat nguong 0.40 1/m do ban kinh fillet 3 m nho hon ban kinh quay toi thieu cua xe.` | Thành công **3/3** bãi (`valid = True`, tới đích, không va chạm); độ cong lớn nhất lần lượt là `0.334`, `0.335`, `0.412` 1/m | Đúng | Làm phồng vật cản và dịch biên `0.3 m` giữ thân xe cách xa xe đỗ nên bám đường ở `1.5 m/s` không va chạm; riêng seed `9970898367133678996` có đoạn cua gắt vào ô đỗ nên độ cong lên `0.412` 1/m (vượt nhẹ ngưỡng `0.40` 1/m) đúng như dự đoán góc cua sát/vượt ngưỡng |
| A | `Minh doan Stanley se hong truoc Pure Pursuit o toc do 30 m/s va tre 0.2-0.3 s (CTE rms tang manh va lech lan) vi Stanley do sai so tai truc truoc, trong khi quang duong tre v*tau=6-9 m lon, con Pure Pursuit co khoang nhin truoc ld=15 m giup giam dao dong.` | Ở trễ `0.2 s`, Stanley hỏng (`off_road`) tại `23 m/s` (`cte_rms = 0.324 m`, tiến độ `46.9%`) và `30 m/s` (`cte_rms = 0.360 m`, tiến độ `44.2%`); Pure Pursuit vẫn hoàn thành ở cả `15, 23, 30 m/s` tại trễ `0.2 s` (`cte_rms` từ `0.015` đến `0.027 m`) và chỉ hỏng ở trễ `0.3 s` | Đúng (hỏng sớm hơn 1 bậc tốc độ) | Stanley đo sai số tại trục trước (`1.4 m` trước tâm xe) nhỏ hơn quãng đường trễ `v·τ` (`4.6 m` ở `23 m/s` và `6.0 m` ở `30 m/s` khi `τ = 0.2 s`), nên phản hồi trễ pha thành dao động mất lái ngay từ `23 m/s`, còn Pure Pursuit có điểm nhìn trước `l_d = 11.5–15.0 m > v·τ` nên giữ ổn định qua mức trễ `0.2 s` |
| B | `Minh doan bo tham so k_lat, k_soft chon o tre 0.1 s se dat 4/4 hoan thanh va CTE rms <= 0.30 m o tre 0 s, nhung o tre 0.2-0.3 s se tang CTE rms va de dao dong hoac va cham khi doi lan vi lenh lai toi muon.` | Ở `v_set = 23 m/s`: trễ `0 s` đạt `4/4` hoàn thành, trung vị `cte_rms = 0.249 m` ($\le 0.30\text{ m}$); trễ `0.1 s` đạt `4/4` (`cte_rms = 0.249 m`); trễ `0.2 s` và `0.3 s` (không safety filter) đạt `0/4` (`off_road`, trung vị `cte_rms = 0.667 m` và `0.586 m`) | Đúng | Tham số chọn ở trễ `0.1 s` (`k_lat = 2.5, k_soft = 1.0`) bám rất sát ở trễ `0 s` và `0.1 s`, nhưng hệ số khuếch đại ngang cao kết hợp trễ `0.2–0.3 s` làm dao động khi bám và đổi làn khuếch đại nhanh dẫn tới `off_road` (không va chạm nhưng văng khỏi làn) |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở `L = 2,8 m`:
  $$R_{\min} = \frac{L}{\tan(\delta_{\max})} = \frac{2.8}{\tan(0.55)} \approx \frac{2.8}{0.6131} \approx 4.57\text{ m} \text{ (chính xác } 4.567\text{ m)},$$
  tức độ cong cực đại của xe là $\kappa_{\max} = 1 / R_{\min} \approx 0.219\text{ m}^{-1}$.
- So với bán kính fillet `3 m` ($\kappa_{\text{fillet}} = 1 / 3 \approx 0.333\text{ m}^{-1}$) của `plan_parking` và giới hạn độ cong `0,40 1/m` của bãi đỗ: cung bo `3 m` có độ cong lớn hơn khả năng quay tối đa `0,219 1/m` của xe nên bộ bám pure pursuit ở tốc độ `1,5 m/s` không thể bám khít hoàn toàn ở đỉnh cua (phải cắt rộng hơn nhẹ). Tuy vậy, vì giới hạn `check_path` đo trên dây cung `1 m` là `0,40 1/m` và thân xe đã được chừa biên `0,3 m` khi lập kế hoạch, xe vẫn bám tới đích an toàn mà không va chạm.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| `4317389647242214565` | Có | `0.334` | `32.38` | Có (`collision = False`, `max_cte = 0.352 m`) |
| `4067413313873655635` | Có | `0.335` | `32.87` | Có (`collision = False`, `max_cte = 0.339 m`) |
| `9970898367133678996` | Có | `0.412` | `34.94` | Có (`collision = False`, `max_cte = 0.345 m`) |

Nhận xét: Cả `3/3` bãi đỗ đều tạo được đường đi hợp lệ (`valid = True`), xe chạy bằng pure pursuit ở `1,5 m/s` đều tới đích không va chạm với `max_cte` từ `0,339 m` đến `0,352 m`. Hai seed đầu có độ cong lớn nhất `0,334` và `0,335 1/m` ($\le 0,40\text{ 1/m}$), khớp với bán kính fillet `3 m`; seed thứ ba (`9970898367133678996`) có `max_curvature = 0,412 1/m` do `fillet` phải thu nhỏ bán kính ở khúc cua hẹp vào ô đỗ, nhưng vẫn đỗ thành công và không va chạm.

## 2. Trễ actuator (TN A)

Bảng `completed` / `cte_rms` (m), đường trống, seed tuning đầu tiên (`9747862906178998676`):

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | OK / `0.015` | OK / `0.015` | OK / `0.015` | off_road / `0.378` |
| pure pursuit | 23 | OK / `0.023` | OK / `0.023` | OK / `0.023` | off_road / `0.443` |
| pure pursuit | 30 | OK / `0.029` | OK / `0.027` | OK / `0.027` | off_road / `0.518` |
| Stanley | 15 | OK / `0.057` | OK / `0.057` | OK / `0.058` | off_road / `0.391` |
| Stanley | 23 | OK / `0.083` | OK / `0.083` | off_road / `0.324` | off_road / `0.326` |
| Stanley | 30 | OK / `0.098` | OK / `0.098` | off_road / `0.360` | off_road / `0.351` |

- **Luật hỏng trước:** **Stanley** hỏng trước Pure Pursuit (`reason = off_road`) ngay ở mức trễ `0,2 s` tại tốc độ `23 m/s` (tiến độ `46,9%`, `cte_rms = 0,324 m`, `jerk_max_settled = 476,27 m/s³`) và tốc độ `30 m/s` (tiến độ `44,2%`, `cte_rms = 0,360 m`, `jerk_max_settled = 509,61 m/s³`). Trong khi đó ở cùng trễ `0,2 s`, Pure Pursuit hoàn thành cả 3 tốc độ `15 / 23 / 30 m/s` với `cte_rms` rất thấp (`0,015 / 0,023 / 0,027 m`), và chỉ hỏng (`off_road`) khi trễ tăng lên `0,3 s` (tiến độ `52,7%–61,6%`, `cte_rms = 0,378–0,518 m`).
- **Cơ chế.** Quãng đường xe đi được trong thời gian trễ $v \cdot \tau$:
  - Ở `23 m/s`, trễ `0,2 s`: $v \cdot \tau = 23 \times 0.2 = 4.6\text{ m}$ (ở trễ `0,3 s` là $6.9\text{ m}$).
  - Ở `30 m/s`, trễ `0,2 s`: $v \cdot \tau = 30 \times 0.2 = 6.0\text{ m}$ (ở trễ `0,3 s` là $9.0\text{ m}$).
  - Khoảng nhìn trước của pure pursuit là $l_d = \max(4, 0.5 v)$, bằng `7,5 m` (ở `15 m/s`), `11,5 m` (ở `23 m/s`) và `15,0 m` (ở `30 m/s`). Vì $l_d > v \cdot \tau$ ở trễ `0,2 s`, điểm mục tiêu nằm trước vị trí thực hiện lệnh nên tạo pha sớm (phase lead) giúp giảm dao động; chỉ đến trễ `0,3 s` độ trễ pha vượt ngưỡng ổn định khi vào cua mới gây `off_road`.
  - Ngược lại, **Stanley** đo sai số ngay tại trục trước (cách tâm xe chỉ $L/2 = 1.4\text{ m}$). Ở `23 m/s` và `30 m/s` với trễ `0,2 s`, quãng đường trễ `4,6–6,0 m` lớn hơn nhiều so với khoảng cách trục trước `1,4 m`, khiến lệnh lái luôn phản ứng theo sai số quá khứ bị trễ pha nặng, sửa lái quá tay thành dao động biên độ tăng dần và văng khỏi đường (`off_road`).
- **Độ êm:** phải so bằng `jerk_max_settled`, không bằng `jerk_max`, vì khi có trễ `τ > 0 s`, hàng đợi FIFO trong `n = round(τ / 0,05)` bước đầu tiên chỉ xuất lệnh `(0, 0)` (xe chạy thẳng), sau đó lệnh lái thật đầu tiên tới như một bước nhảy làm `jerk_max` trong giây đầu vọt lên `36,15–60,25 m/s³` ở mọi luật lái ngay cả khi phần còn lại chạy rất êm. Bỏ 1 giây đầu (`jerk_max_settled`) mới phản ánh đúng độ êm thực tế (ví dụ ở `23 m/s`, trễ `0,2 s`, Pure Pursuit có `jerk_max = 36,15 m/s³` nhưng `jerk_max_settled = 1,26 m/s³`).

## 3. Controller cao tốc (TN B)

Ghi ít nhất hai chỉ số ở trễ 0 từ `eval.quality.medians` trong `results.json`. Chép số gốc hoặc làm tròn đến 2 hay 3 chữ số thập phân.

- **Tham số chọn trên seed tuning ở trễ `0,1 s`:** `k_lat = 2.5`, `k_soft = 1.0`. Lý do (theo `results/tune.csv` trên 4 seed tuning ở `v_set = 23 m/s`, trễ `0,1 s`): cả 9 tổ hợp trong lưới đều đạt `4/4` hoàn thành, trong đó `(k_lat = 2.5, k_soft = 1.0)` đạt trung vị `cte_rms` nhỏ nhất là `0.329 m` (so với `0.337 m` ở `k_lat = 1.5, k_soft = 1.0` và `0.347 m` ở `k_lat = 0.8, k_soft = 1.0`).
- **Seed eval ở trễ `0 s` (`v_set = 23 m/s`, trung vị 4 seed từ `eval.quality.medians`):**

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | `4/4` | 4/4 | Đạt |
| CTE rms (m) | `0.249` | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | `7.453` | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | `1.054` | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | `51.8` | | |

- **Ở trễ `0,1 / 0,2 / 0,3 s` (`v_set = 23 m/s`, có xe khác, không safety filter):**
  - Trễ `0,1 s`: hoàn thành `4/4`, tiến độ trung bình `100%`, trung vị `cte_rms = 0.249 m`, `jerk_max_settled = 7.56 m/s³`, `lat_acc_max = 1.166 m/s²`, `min_gap = 1.50 m`.
  - Trễ `0,2 s`: hoàn thành `0/4` (`off_road` cả 4 seed), tiến độ trung bình `21.8%`, trung vị `cte_rms = 0.667 m`, `jerk_max_settled = 322.98 m/s³`.
  - Trễ `0,3 s`: hoàn thành `0/4` (`off_road` cả 4 seed), tiến độ trung bình `19.4%`, trung vị `cte_rms = 0.586 m`, `jerk_max_settled = 241.11 m/s³`.
  - **Vì sao:** tương tự cơ chế ở mục 2, `Controller` bám quỹ đạo bằng luật Stanley đo sai số tại trục trước (`1,4 m` trước tâm xe) với hệ số khuếch đại cao `k_lat = 2.5, k_soft = 1.0` vốn tối ưu cho trễ `0,1 s`. Khi lên trễ `0,2–0,3 s`, quãng đường trễ `v·τ` khoảng `4,0–6,9 m` vượt xa điểm đo `1,4 m`, cộng với hệ số `k_lat = 2.5` lớn làm sai số phản hồi muộn bị khuếch đại thành dao động phân kỳ và rời khỏi đường (`off_road`).

## 4. Giới hạn

1. **Chỉ là mô phỏng trong AI20K-AV-SIM:** mô hình xe đạp động học (`wheelbase = 2.8 m`) bỏ qua trượt ngang của lốp, truyền tải trọng, độ dốc mặt đường và động lực học treo, nên các con số `cte_rms` hay ngưỡng mất ổn định theo trễ không suy trực tiếp ra xe thật ngoài thực tế.
2. **TN A chỉ chạy trên một cấu hình đường trống (seed tuning đầu tiên `9747862906178998676`):** mới kiểm tra một hình học đường (đoạn thẳng – cua trái `38°` – đoạn thẳng) và không có nhiễu cảm biến hay xe cắt làn, nên kết luận so sánh Pure Pursuit và Stanley chưa tổng quát cho mọi bán kính cua hay mật độ giao thông.
3. **Mô hình trễ và nhận thức còn đơn giản:** trễ actuator được mô phỏng bằng hàng đợi FIFO cố định bội `0,05 s` ở lớp bọc ngoài `av_lab/delay.py` (chưa phản ánh trễ biến thiên hay đáp ứng bậc một/hai của mô-tơ lái thực), đồng thời giao thông kịch bản trong `drive_course` không phản ứng lại xe ego.

Thảo luận diffusion planner: Quỹ đạo do diffusion planner sinh ra từ dữ liệu vẫn phải đi qua một controller bám quỹ đạo ở tầng thấp và chịu tác động của hàng đợi trễ actuator, nên xu hướng mất ổn định theo quãng đường trễ $v\cdot\tau$ trong TN A về bản chất **không thay đổi** (chỉ khác nếu bản thân mô hình học có bù trễ nội tại). Vì diffusion planner không có đảm bảo toán học chặt như A* hay đa thức bậc 5, trước khi gửi quỹ đạo cho xe bắt buộc phải kiểm tra tính khả thi động học (giới hạn độ cong, gia tốc ngang/dọc, jerk) và kiểm tra va chạm với các vật cản nhận thức được (hoặc đi qua một lớp safety filter / CBF-QP).

## 5. Bonus

- **MPC (`mpc_step`), có và không bù trễ, so với Pure Pursuit và Stanley ở cùng tốc độ (`15, 23, 30 m/s`) và mức trễ (`0 / 0,1 / 0,2 / 0,3 s`, đường trống):**
  - Ở trễ `0 s` và `0,1 s` trên cả 3 tốc độ `15 / 23 / 30 m/s`: MPC không bù trễ đạt độ chính xác bám làn tốt nhất với `cte_rms = 0.013–0.017 m` (so với Pure Pursuit `0.015–0.029 m` và Stanley `0.057–0.098 m`). Tuy nhiên, ở trễ `0,2 s` và `0,3 s` trên mọi tốc độ, MPC không bù trễ đều thất bại (`off_road`, `cte_rms = 0.266–0.407 m`), tức kém hơn Pure Pursuit ở trễ `0,2 s` vì bộ tối ưu giả định lệnh đánh lái hiện tại có tác dụng ngay lập tức.
  - Khi bật **bù trễ** (`comp_delay = τ`): bằng cách lan truyền trạng thái $(e_y, e_\psi)$ qua hàng đợi các lệnh lái đã gửi trước khi giải QP, MPC hoàn thành **9/9** lượt có trễ (`0,1 / 0,2 / 0,3 s` × `15 / 23 / 30 m/s`). Ngay cả ở điều kiện khó nhất (`30 m/s`, trễ `0,3 s`), MPC bù trễ vẫn hoàn thành `100%` với `cte_rms = 0.031 m` và `jerk_max_settled = 10.99 m/s³`, vượt trội hoàn toàn so với cả Pure Pursuit và Stanley (đều `off_road` ở trễ `0,3 s` trên mọi tốc độ).
- **Safety filter (`safety_filter`), so sánh có và không có filter trên 4 seed eval (`v_set = 23 m/s`):**
  - Ở trễ `0 s` và `0,1 s`: filter không cần can thiệp (`0` bước kẹp), cả hai đều đạt `4/4` hoàn thành, trung vị `cte_rms = 0.249 m` và `jerk_max_settled = 7.453 m/s³` (trễ `0 s`) / `7.56 m/s³` (trễ `0,1 s`).
  - Ở trễ `0,2 s`: không có filter đạt `0/4` (`off_road`, trung vị `cte_rms = 0.667 m`, `jerk_max_settled = 322.98 m/s³`); khi bật filter đạt **4/4 hoàn thành** với trung vị `cte_rms = 0.262 m`, `jerk_max_settled = 40.49 m/s³`, `lat_acc_max = 3.174 m/s²`, `min_gap = 1.34 m` (can thiệp kẹp lái `2353` bước).
  - Ở trễ `0,3 s`: không có filter đạt `0/4` (`off_road`, trung vị `cte_rms = 0.586 m`, `jerk_max_settled = 241.11 m/s³`); khi bật filter đạt **4/4 hoàn thành** với trung vị `cte_rms = 0.392 m`, `jerk_max_settled = 48.94 m/s³`, `lat_acc_max = 3.256 m/s²`, `min_gap = 1.01 m` (can thiệp kẹp lái `3029` bước).
  - **Đánh đổi:** safety filter giúp cứu toàn bộ các lượt ở trễ cao (`0,2–0,3 s`) khỏi văng đường bằng cách kẹp góc lái theo giới hạn gia tốc ngang `3,0 m/s²`, nhưng đổi lại làm `jerk_max_settled` tăng vọt lên `40,49–48,94 m/s³` (do lệnh lái liên tục chạm ngưỡng kẹp) và `cte_rms` ở trễ `0,3 s` tăng lên `0,392 m` (độ êm và độ bám giảm để đổi lấy an toàn).
- **Mức thử thách (`tier`):** thử chạy với mã `MA_LOP` ở `v_set = 23.0 m/s` (`k_lat = 2.5, k_soft = 1.0`, trễ `0 s`): hoàn thành `4/4`, không va chạm, `min_gap >= 1.497 m`, `speed_max = 22.997 m/s`, trung vị thời gian `59.825 s`, `jerk_max = 9.953 m/s³`, `lat_acc_max = 1.054 m/s²`, `cte_rms = 0.323 m` → kết quả `chưa đạt` (`+0` điểm, do thời gian `59.825 s` vượt ngưỡng `50.0 s` của mức Challenge; nếu thi theo mã chính thức của Key Coach cần chạy lại với mã đó).

## Ghi nhận hỗ trợ

- Sử dụng trợ lý AI (Antigravity) để hỗ trợ triển khai mã nguồn các hàm TODO 1–7 và 2 hàm Bonus trong `src/av/av_lab/solution.py`, kiểm tra lại logic các bài test và tổng hợp số liệu từ `results.json`/`results/*.csv` vào báo cáo.
- Sử dụng khung mô phỏng **AI20K-AV-SIM** (tác giả Nguyễn Mậu Dũng, MIT licence) và tài liệu tham khảo `docs/READING.md` có sẵn trong repository.
