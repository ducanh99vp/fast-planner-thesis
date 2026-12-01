# Kết quả bước 2 (tiếp): một cấu hình cho ba loại vật cản và sửa các lượt hỏng còn lại (18–28/11)

Tiếp theo `KET-QUA-VAT-CAN-DOI-HUONG-17-11.md` (đợt g1–g4, chốt KUTN cho vật cản đổi hướng). Mã: commit `246fa43`, nhánh `cd2-lam-lai`.

**Chốt 30/11: cấu hình cuối là GD (`TN2P3LDMGT3HC28KUTNWBRAXGD`).** Xem mục "Chốt cấu hình" ở cuối tệp.

## Mục tiêu

Đến 17/11 có hai cấu hình riêng:

- KU cho vật cản đi dọc trục (vận tốc đều và đổi tốc).
- KUTN cho vật cản đổi hướng.

Bước này làm hai việc:

1. Kiểm KUTN trên kịch bản dọc trục, để dùng MỘT cấu hình cho cả ba loại vật cản.
2. Phân tích từng lượt hỏng còn lại, sửa một chỗ, rồi đo lại toàn bộ.

## Bộ thử 280 lượt

| Kịch bản | Vật cản | Nơi | Hạt | Số lượt |
|---|---|---|---|---|
| Đổi hướng | Đồng hồ riêng 1–3 s, hướng mới 0–360°, gia tốc ngang ≤ 1,0 m/s², tốc độ 0,8 m/s (`dyn_var_dir`) | Ngoài trời OUT, 24 vật cản | 1–40 | 40 |
| Đều | Đi dọc trục, vận tốc đều | Ngoài trời OUT | 1–40 | 40 |
| | | Trong nhà, 8 tuyến | 1–10 | 80 |
| Đổi tốc | Đi dọc trục, đổi tốc độ 0,3–1,3 m/s sau mỗi 1–3 s, gia tốc 1 m/s² (`dyn_var_speed`) | Ngoài trời OUT | 1–40 | 40 |
| | | Trong nhà, 8 tuyến | 1–10 | 80 |

- Tám tuyến trong nhà: I1, I3, I3T, I3T5, I4D-R1, I4D-R2, I4D-R3, I5D.
- Tiền tố tệp chỉ là nhãn đợt, các đợt dùng cùng bộ hạt:
  - KUTN dùng g3 / k7 / k8.
  - Các cấu hình sau dùng g5 / k9 / k10.
- **AN TOÀN** = tới đích trong 60 s, VÀ cách vật cản động ≥ 0,267 m, VÀ cách tường ≥ 0,267 m. 0,267 m là bán kính mô hình UAV.
- **η** = độ dài đường bay / đường ngắn nhất.
- Giới hạn UAV giữ như mọi thí nghiệm từ M3: vận tốc tối đa 1,5 m/s, gia tốc tối đa 1,5 m/s².

## Các cấu hình trên chuỗi chính

Mỗi chữ cái chồng thêm một sửa đổi lên dòng trên. Mọi cờ mới đều mặc định TẮT.

| Ký hiệu | Thêm gì | Lượt hỏng dẫn tới sửa đổi |
|---|---|---|
| KUTN | Bản 17/11: vùng bất định hình tròn + dự đoán hai nhánh | — |
| KUTNW | **W**: kiểm tường thật kế hoạch được chọn khi P3H giải lại. Nếu kế hoạch cách tường < 0,28 m thì giải lại với f_d ×0,5 / ×0,25 (`p3_post_rescue`) | KUTN, đều trong nhà, I3 h8, tường 0,264. UAV bị kẹp giữa vùng bất định của vật cản và tường; kế hoạch dự phòng ×1 chỉ cách tường thật 0,248 m |
| KUTNWB | **B**: dự đoán biết biên vùng thử, vật cản bật lại ở biên (`dyn_bound`) | KUTNW, đều OUT h24 (0,140) và đổi hướng h29 (0,236). Vật cản bật lại ở biên x = 14 m 0,74 / 0,92 s trước khi chạm, mà bộ dự đoán không biết biên |
| KUTNWBR | **R**: thêm nhánh dự đoán "rẽ tiếp", giữ tốc độ rẽ hiện tại, tối đa 180° (`dyn_ct`) | KUTNWB với gia tốc 3,0, đổi hướng h37. Vật cản rẽ đều 72°/s rồi va trụ và lao vào UAV; dựng lại offline cho thấy nhánh rẽ tiếp báo sớm hơn 0,8 s |
| KUTNWBRA | **A**: chỉ vật cản cách UAV ≤ 7 m mới có nhánh rẽ tiếp; A* đường toàn cục bỏ qua nhánh này (`dyn_ct_range 7`, `dyn_ct_global false`) | KUTNWBR (đợt g5 bị ngắt ở 34/40 lượt): nghiêng > 25° ở 12/34 lượt (KUTNWB 1/34, p 0,0012). Thêm 10–20 mục dự đoán làm lập kế hoạch chậm, dẫn tới hụt lệnh |
| KUTNWBRAX | **X**: kiểm tường thật 0,28 m cho MỌI kế hoạch, sát thì giải lại với λ2 ×2 / ×4 / ×8 (`p3_post_wall_all`) | KUTNWBRA, đều trong nhà, I5D h8, tường 0,257. Kế hoạch gốc cắt góc cửa, mà phép kiểm tường trước đó chỉ chạy khi có vật cản động ở gần |
| KUTNWBRAXG | **G**: traj_server giữ quỹ đạo cũ thêm 0,25 s trước khi chuyển sang treo (`traj_hold_extra 0,25`) | KUTNWBRAX ngoài trời: 8 lượt nghiêng > 25°. Lập kế hoạch khẩn mất 0,29–0,36 s, dài hơn cửa sổ giữ 0,25 s, nên lệnh bị hụt |
| KUTNWBRAXGD | **D**: đoạn one-shot tới đích được ra ngoài dải z, tới z đích ± 0,05 m (`shot_goal_zm`). Gần đích, FSM chỉ ngừng lập lại khi quỹ đạo thật sự kết thúc ở đích (`near_goal_check`) | KUTNWBRAXG, đều trong nhà, I3 h6, tường 0,244. A* NEAR_END làm quỹ đạo hết khi còn cách đích ~1 m ở 1,2 m/s; FSM lập lại từ odom |
| **KUTNWBRAXGDE** | **E**: thư viện thao tác khẩn cấp, 5 cờ: `p3_em_lib`, `p3_em_plan 0,267`, `p3_em_v2`, `khan_gen`, `p3_em_keep0` | KUTNWBRAXGD, đổi tốc OUT h7, vật cản động 0,262. A* khẩn cấp thất bại, kế hoạch được nhận dù dự đoán chỉ cách 0,11–0,15 m. Kiểm offline: thư viện cứu được nếu được gọi trước t* − 0,3 s |

Dưới đây gọi tắt bằng mấy chữ cuối: RA, X, G, GD, GDE.

Thư viện thao tác khẩn cấp (E):

- Gồm 51 thao tác gia tốc: 16 hướng ngang × góc nâng {−35°, 0°, +35°}, cộng thêm lên, xuống và phanh.
- Mỗi thao tác chạy 1,5 s rồi phanh dừng.
- Thư viện được gọi khi A* hết đường ở mọi biên, hoặc khi kế hoạch cuối có khoảng hở dự đoán < 0,267 m.
- Cách chọn:
  - Trong các thao tác đạt ngưỡng, chọn thao tác tiến về đích nhiều nhất.
  - Không thao tác nào đạt mà thư viện được gọi vì kế hoạch dự đoán chạm thì giữ kế hoạch A*.
  - Không thao tác nào đạt mà thư viện được gọi vì A* hết đường thì chọn thao tác có khoảng hở nhỏ nhất lớn nhất.

## Thí nghiệm phụ (không nằm trên chuỗi chính)

| Cấu hình | Thêm gì so với KUTNWB | Kết quả |
|---|---|---|
| KUTNWB a3,0 | Gia tốc tối đa 3,0 m/s² | Ngoài trời 119/120 so với 118/120 (p 1,0). T_f +2,71 s (p < 0,001); nghiêng > 25° 10 so với 4. Không dùng |
| KUTNWBE | Thư viện, chỉ gọi khi A* hết đường | 119/120. Thư viện chỉ được gọi ở 1/120 lượt, chính là lượt hỏng g5 h23, và gọi quá muộn |
| KUTNWBEP | + gọi cả khi kế hoạch cuối dự đoán < 0,267 m | 120/120. Lượt có gọi tốn thêm η +0,14…0,21; k10 h29 nghiêng 40,5° (B-spline của thao tác có gia tốc 6,56 m/s²) |
| KUTNWBEPG | + thư viện v2: ưu tiên tiến về đích, giữ quỹ đạo cũ nếu đạt, kẹp vận tốc | 119/120; η −0,034 so với EP (p 0,03). Hỏng g5 h32 (−0,196) vì khẩn cấp không bật được ở trạng thái GEN_NEW_TRAJ |
| KUTNWBEPGF | + `khan_gen`: lập kế hoạch thất bại mà quỹ đạo cũ sắp chạm thì bật khẩn cấp | Ngoài trời 120/120 (`khan_gen` kích hoạt ở 1/120 lượt), trong nhà 158/160 → tổng 278/280, bằng KUTNWB |
| KUTNWBEPGFZ | + `guide_zclamp`: kẹp z điểm xuất phát của đường toàn cục vào dải | Thử k9 I3T5 h8 ×3: cả 3 vẫn hết giờ |
| KUTNWBEPGFD | + `p3_em_keep0` | Thử 7 lượt: I3T5 h8 3/3 vẫn hết giờ. 4 lượt ngoài trời an toàn, nhưng thư viện gần như không được gọi nên không chứng minh được gì |

## Kết quả an toàn

| Cấu hình | Đổi hướng OUT | Đều OUT | Đổi tốc OUT | Đều trong nhà | Đổi tốc trong nhà | Ngoài trời | Trong nhà | **Tổng** | KTC 95 % tổng |
|---|---|---|---|---|---|---|---|---|---|
| KUTN | 39/40 | 40/40 | 40/40 | 79/80 | 80/80 | 119/120 | 159/160 | 278/280 | 97,4–99,9 % |
| KUTNW | 38/40 | 39/40 | 39/40 | 80/80 | 80/80 | 116/120 | 160/160 | 276/280 | 96,4–99,6 % |
| KUTNWB | 39/40 | 40/40 | 39/40 | 80/80 | 80/80 | 118/120 | 160/160 | 278/280 | 97,4–99,9 % |
| KUTNWBEPGF | 40/40 | 40/40 | 40/40 | 78/80 | 80/80 | 120/120 | 158/160 | 278/280 | 97,4–99,9 % |
| RA | 40/40 | 40/40 | 40/40 | 79/80 | 80/80 | 120/120 | 159/160 | 279/280 | 98,0–100 % |
| X | 40/40 | 40/40 | 40/40 | 79/80 | 80/80 | 120/120 | 159/160 | 279/280 | 98,0–100 % |
| G | 40/40 | 40/40 | 40/40 | 79/80 | 80/80 | 120/120 | 159/160 | 279/280 | 98,0–100 % |
| GD | 40/40 | 40/40 | 39/40 | 80/80 | 80/80 | 119/120 | 160/160 | 279/280 | 98,0–100 % |
| **GDE** | **40/40** | **40/40** | **40/40** | **79/80** | **80/80** | **120/120** | **159/160** | **279/280** | **98,0–100 %** |

KTC 95 % tính theo Clopper-Pearson.

- So với KUTNWB, không cấu hình nào khác có ý nghĩa về an toàn (Fisher p ≥ 0,69).
- Ở mức 279/280 so với 278/280, một đợt 280 lượt không thể phân biệt hai cấu hình.
- **GDE: 280/280 lượt không va chạm.** Lượt hỏng duy nhất là hết giờ (k9 I3T5 h8): UAV vẫn cách vật cản động 0,397 m và cách tường 0,448 m.

### Lượt suýt chạm ngoài trời (vật cản động < 0,4 m)

| Cấu hình | KUTN | KUTNW | KUTNWB | KUTNWBEPGF | RA | X | G | GD | GDE |
|---|---|---|---|---|---|---|---|---|---|
| Lượt suýt / 120 | 14 | 11 | 7 | 6 | **0** | 1 | **0** | 1 | 1 |
| Vật cản động min (m) | 0,219 | 0,140 | 0,159 | 0,330 | 0,470 | 0,393 | 0,482 | 0,262 | 0,381 |

- Nhánh rẽ tiếp (R + A) là sửa đổi duy nhất của bước này cho thấy tác dụng đo được: số lượt suýt giảm từ 7 (KUTNWB) xuống 0 (RA), Fisher p 0,014.
- Riêng ở đổi hướng g5, khoảng cách tới vật cản động tăng: trung vị 0,890 so với 0,674 m, trung bình +0,251 m (Mann-Whitney không ghép cặp p = 3·10⁻⁷).

## Cái giá

| Cấu hình | η tb ngoài trời | η tb trong nhà | T_f tb ngoài trời (s) | T_f tb trong nhà (s) | Nghiêng > 25° (ngoài / trong) | Tường min trong nhà (m) | Hết giờ |
|---|---|---|---|---|---|---|---|
| KUTN | 1,110 | 1,140 | 35,33 | 23,37 | 2 / 4 | 0,264 | 0 |
| KUTNW | 1,128 | 1,132 | 35,90 | 23,21 | 5 / 2 | 0,274 | 0 |
| KUTNWB | 1,124 | 1,148 | 35,69 | 23,21 | 4 / 1 | 0,271 | 0 |
| KUTNWBEPGF | 1,117 | 1,131 | 35,48 | 23,10 | 4 / 4 | 0,266 | 1 |
| RA | 1,122 | 1,134 | 35,72 | 23,01 | 4 / 4 | 0,257 | 0 |
| X | 1,123 | 1,131 | 36,01 | 23,15 | 8 / 3 | 0,273 | 1 |
| G | 1,106 | 1,145 | 35,04 | 23,32 | 5 / 4 | 0,244 | 0 |
| GD | 1,120 | 1,128 | 35,86 | 23,18 | 8 / 5 | 0,271 | 0 |
| GDE | 1,106 | 1,141 | 35,19 | 23,32 | 6 / 3 | 0,274 | 1 |

So từng cặp liền kề trên chuỗi chính (KUTN → KUTNW → … → GDE), ngoài trời và trong nhà riêng, kiểm định Mann-Whitney không ghép cặp:

- Chênh η nằm trong khoảng −0,017…+0,018, mọi p ≥ 0,20.
- Chênh T_f nằm trong khoảng −0,97…+0,82 s, mọi p ≥ 0,27.
- Nghĩa là **không bước sửa nào làm tăng đường bay hay thời gian bay một cách đo được.**
- Riêng KUTN so với KU trên kịch bản dọc trục (19/11): η +0,02…0,03, T_f ~+1 s.

Nghiêng > 25°: không cặp nào khác có ý nghĩa (ví dụ GD 13 lượt so với G 9). Hai nguồn chính:

- Hụt lệnh khi lập kế hoạch chậm. G đã giảm hụt lệnh > 0,05 s ngoài trời từ 8 lượt xuống 0.
- Mũi quay nhanh (yaw_dot > 150°/s), ví dụ GD g5 h6 nghiêng 63,9° ở 230°/s. Loại này CHƯA sửa.

## Thư viện thao tác khẩn cấp trong GDE

| Kịch bản | Lượt có CHỌN thao tác | Số lần chọn / số lần xét | η lượt có gọi so với G cùng hạt | T_f so với G cùng hạt | Nghiêng max lượt có gọi |
|---|---|---|---|---|---|
| Đổi hướng OUT | 8/40 | 12 / 26 | +0,103 | +4,14 s | 39,5° |
| Đều OUT | 0/40 | 0 / 2 | — | — | — |
| Đổi tốc OUT | 3/40 | 5 / 22 | +0,101 | +5,40 s | 27,7° |
| Đều trong nhà | 6/80 (cả 6 ở I3T5) | 11 / 35 | +0,052 | +2,44 s | 25,7° |
| Đổi tốc trong nhà | 5/80 | 8 / 28 | +0,049 | +3,01 s | 20,6° |

- Thư viện được gọi ở 22/280 lượt.
- Những lượt có gọi đi dài hơn và lâu hơn rõ rệt so với cùng hạt ở G. Lý do là khi được gọi sớm, thư viện thường chọn lùi.
- Gộp cả bộ thử thì η và T_f không khác có ý nghĩa.
- Ở đúng lượt GD hỏng (đổi tốc OUT h7), GDE cách vật cản động 0,657 m. Nhưng thư viện KHÔNG chọn thao tác nào ở lượt này: những lượt có chọn ở đổi tốc OUT là h6, h31, h36. G cùng hạt cũng qua với 0,770 m. Tình huống của GD h7 không lặp lại, vì vật cản ở k10 ngoài trời chỉ tái lập một phần (xem dưới). Do đó chưa có bằng chứng thư viện cứu được kiểu hỏng này ngoài lần kiểm offline.

## Nguyên nhân các lượt hỏng

| Cấu hình | Lượt | Loại | Giá trị (m) | Nguyên nhân |
|---|---|---|---|---|
| KUTN | đổi hướng h19 | vật cản động | 0,219 | Vật cản rẽ gắt lâu hơn 1 s; sai số dự đoán vượt trần 0,5 m (xem tệp 17/11) |
| KUTN | đều trong nhà I3 h8 | tường | 0,264 | Kẹp giữa vùng bất định và tường → sửa W |
| KUTNW | đều OUT h24, đổi hướng h29 | vật cản động | 0,140; 0,236 | Vật cản bật lại ở biên mà bộ dự đoán không biết → sửa B |
| KUTNW | đổi tốc OUT h33 | vật cản động | 0,157 | Dự đoán đúng, nhưng UAV bay 1,4–1,5 m/s vào làn vật cản; từ t* − 1,4 s A* hết đường ở mọi biên → bay quỹ đạo cũ |
| KUTNW | đổi hướng h26 | vật cản động | 0,262 | Vật cản rẽ ~70°/s quay đầu vào UAV; kế hoạch chỉ cách vùng bất định 0,20–0,28 m |
| KUTNWB | đổi tốc OUT h33 | vật cản động | 0,219 | Khe hẹp ~0,6 m giữa cột tĩnh và hộp tăng tốc 0,57 → 1,39 m/s; A* thất bại 10 lần → bay quỹ đạo cũ. Cùng hạt, cùng vật cản với KUTNW |
| KUTNWB | đổi hướng h17 | vật cản động | 0,159 | Hộp rẽ ~60°/s về phía UAV đang né; sai số ở τ = 1,5 s là 1,07 m, vượt trần 0,5 m. Cùng loại với KUTN h19 |
| RA | đều trong nhà I5D h8 | tường | 0,257 | Kế hoạch gốc cắt góc cửa; phép kiểm tường chỉ chạy khi có vật cản động gần → sửa X |
| X | đều trong nhà I3T5 h8 | hết giờ | — | Bị dồn dọc hành lang (xem dưới) |
| G | đều trong nhà I3 h6 | tường | 0,244 | Quỹ đạo NEAR_END hết trước đích; lập lại từ odom → sửa D |
| GD | đổi tốc OUT h7 | vật cản động | 0,262 | A* khẩn cấp thất bại; kế hoạch được nhận với dự đoán 0,11–0,15 m. Ở dưới ngưỡng 0,05–0,10 s, hụt 5 mm → thêm E |
| GDE | đều trong nhà I3T5 h8 | hết giờ | — | Bị dồn dọc hành lang (xem dưới) |

### Hết giờ ở k9 I3T5 h8 (X, KUTNWBEPGF, GDE): bị dồn dọc hành lang

1. VC1 và VC3 đi song song, lấp kín hành lang phía nam, bật lại ở tường đông khoảng 17 s, rồi quay về tây với vận tốc 0,8 m/s.
2. Nếu lần lập kế hoạch đầu sau cất cánh có A* toàn cục thất bại ("open set empty"), UAV chậm khoảng 1 s. Lúc 18 s nó chỉ ở x 6,2–6,7 thay vì ~7,8, nên không kịp rẽ bắc.
   - Đây là nhiễu lúc khởi động: đối chứng KUTNWB trên cùng hạt bị chậm 2/3 lần.
3. UAV đành lùi về tây trước mặt hai vật cản. Có lượt lùi 3–9 m rồi qua được (RA, G, và 2 lượt đối chứng KUTNWB). Có lượt lùi tới cuối hành lang (x −9,5), lên trên 2,0 m trong 27–31 s, mất đường toàn cục rồi hết giờ (X, GDE).
4. Kẹp z điểm xuất phát của đường toàn cục (`guide_zclamp`) KHÔNG cứu được: 3/3 vẫn hết giờ, một lượt chưa bao giờ lên quá 1,5 m. Mất đường toàn cục khi lên cao chỉ là triệu chứng phụ.

| Cấu hình | x lúc 18 s | Lùi tới x | Thời gian z > 2,0 | Kết quả |
|---|---|---|---|---|
| KUTNWB | 7,76 | không lùi | 0 | tới đích 26,1 s |
| GD | 7,88 | không lùi | 0 | tới đích 25,9 s |
| RA | 6,57 | −1,8 | 0 | tới đích 46,6 s |
| G | 6,24 | 2,8 | 0 | tới đích 35,8 s |
| X | 6,69 | −9,5 | 31,3 s | hết giờ |
| GDE | 6,20 | −9,6 | 27,5 s | hết giờ |

→ Ghi nhận là **hạn chế**. Không sửa đổi nào trong bước này nhắm vào trường hợp này.

## Vì sao cấu hình nào cũng còn khoảng 1 lượt hỏng

- Từ RA trở đi, tỉ lệ hỏng khoảng 0,4 % mỗi lượt (5/1400). Với tỉ lệ đó, 280 lượt cho trung bình khoảng 1 lượt hỏng.
- Các lượt hỏng từ RA trở đi đều nông (lấn ≤ 23 mm dưới ngưỡng 0,267) hoặc là hết giờ. KUTNWB còn 2 lượt chạm sâu (0,159; 0,219).
- Mỗi cấu hình có 4–8 lượt qua sát ngưỡng (0,267–0,30 m), gần như toàn là tường ở hành lang hẹp I3 / I3T5. Cùng những lượt đó lặp lại qua các cấu hình:
  - k10 I3 h8 sát ngưỡng ở 6/6 cấu hình (0,273–0,297).
  - k9 I3 h7 sát ngưỡng ở 5/6 cấu hình (thấp nhất 0,271).
- Ở mức dư vài mm, chỉ dao động thời gian đã đủ quyết định lượt nào rơi xuống dưới ngưỡng, chẳng hạn thời gian lập kế hoạch hay tin vật cản đến ở 30 Hz (khoảng ±0,02 m). Vì vậy lượt hỏng "đổi chỗ" giữa các cấu hình mà không do sửa đổi nào gây ra.
- Gốc của các lượt sát tường: tường KHÔNG có ràng buộc cứng ở 0,267 m. Chỉ có lớp phình 0,2 m, ngưỡng ESDF < 0,1 m của FSM và chi phí khoảng cách mềm; từ X mới có phép kiểm tường thật 0,28 m cho mọi kế hoạch.

## Tái lập vật cản

Cùng hạt KHÔNG có nghĩa là cùng chuyển động vật cản. Tỉ lệ vật cản lệch > 1 m so với lần chạy khác cùng hạt:

| Kịch bản | Lúc 20 s | Lúc 30 s |
|---|---|---|
| Đổi hướng g5 | 26 % | 49 % |
| Đổi tốc k10 ngoài trời | 5 % | 10 % |
| Đều k9 ngoài trời | 2 % | 3 % |
| Trong nhà | 0 % | 0–6 % |

- Đổi hướng ngoài trời dùng kiểm định KHÔNG ghép cặp (Mann-Whitney, Fisher). Đổi tốc ngoài trời báo cả hai kiểu kiểm định. Đều và trong nhà dùng ghép cặp.
- Kiểm lại ngày 27/11 bằng kiểm định không ghép cặp: mọi kết luận chính vẫn giữ. Chỉ mất ý nghĩa ở ba so sánh phụ: T_f g3 so với g1, η/T_f BEPG so với BEP, và nghiêng GD so với G.

## Ghi chú và hạn chế

- GD đã chạy trên kịch bản mới ngày 30/11 (hạt 11–20 trong nhà, 41–80 ngoài trời): 279/280, bằng bộ hạt gốc (xem mục cuối).
- I3T5 h8 (bị dồn dọc hành lang khi khởi đầu trễ) là hạn chế.
- k12 I3 h20 (hành lang cụt bị hai vật cản đi thành cụm chặn ngang, hết giờ nhưng an toàn) là hạn chế do kịch bản.
- Tường không có ràng buộc cứng 0,267 m. Các lượt sát tường còn lại phụ thuộc may rủi về thời gian.
- Chưa sửa: nghiêng do mũi quay nhanh (yaw_dot > 150°/s).
- Gia tốc tối đa 3,0 m/s² không tăng an toàn đo được mà làm T_f tăng 2,7 s → giữ 1,5 m/s².
- Mỗi cấu hình đo một đợt 280 lượt trên một bộ hạt. Giữa hai đợt cùng mã có nhiễu η khoảng 0,04 ở 40 lượt (KUTNWBEPGF so với KUTNWBEPG).
- Fast-Planner gốc (cấu hình `M3B`) đã chạy trên bộ thử ngày 30/11–01/12: 58/280 (xem mục cuối). TN2I2C chưa chạy trên bộ thử này.
- So với Fast-Planner gốc, η ngoài trời không cùng không gian tìm kiếm: GD giới hạn A* trong z 0,5–2,0 m, còn gốc bay vượt đỉnh cột 3 m ở 93/120 lượt.
- Ngày 27/11 máy ngủ giữa đợt GD: đồng hồ ROS nhảy 11238 s, k10 h21 ghi hết giờ giả. Lượt này đã chạy lại (tiền tố k10r) và thay vào CSV; bản gốc lưu ở `~/cd2_chan_doan_16-10/runs/sao_luu_k10_gd_may_ngu/`.

## Dữ liệu và script

- CSV: `results/raw/cd2_{out,in}_{g3,k7,k8,g5,k9,k10,g5a3,k9a3,k10a3}_*_tn2p3ldmgt3hc28kutn*_<ngày>.csv`, ngày 20261117–20261127 (không đưa vào git).
- Bag và log: `~/cd2_chan_doan_16-10/bag_b1/`, `~/cd2_chan_doan_16-10/runs/`.
- Bảng trong tệp này: `~/cd2_chan_doan_16-10/scripts/tong_hop_buoc2.py`.
- Lượt hỏng và lượt sát ngưỡng: `~/cd2_chan_doan_16-10/scripts/mot_lan_hong.py`.
- GDE so với GD / G, kèm số lần gọi thư viện: `~/cd2_chan_doan_16-10/scripts/ket_qua_kutnwbraxgde.py`, kết quả ở `runs/ket_qua_kutnwbraxgde_28-11.txt`.
- Tái lập vật cản: `tai_lap_vat_can.py`, `so_khong_ghep_cap.py` (kết quả `runs/so_khong_ghep_cap_27-11.txt`).
- Hết quỹ đạo trước đích: `het_quy_dao_gan_dich.py`.
- GD trên kịch bản mới (30/11): CSV `results/raw/cd2_{in,out}_{k11,k12,g6}_*_tn2p3ldmgt3hc28kutnwbraxgd_20261130.csv`; bảng `tong_hop_gd_moi.py`; đợt chạy `chay_gd_moi.sh`.
- Lượt k12 I3 h20: `xem_i3h20.py`, `xem_i3h20_vc.py` (tham số: đường dẫn bag); khe hành lang đông theo hạt: `khe_i3.py` (chạy trong `bag_b1/`).
- Fast-Planner gốc (30/11–01/12): CSV `results/raw/cd2_{in,out}_{k9,k10,g5}_*_m3b_20261130.csv`; đợt chạy `chay_p0.sh`; bảng `tong_hop_p0.py` (kết quả `runs/tong_hop_p0_30-11.txt`); số cho tài liệu `so_lieu_p0_tai_lieu.py`; sát cột ngoài trời `p0_tuong_out.py`, `p0_do_cao_out.py`, bản đồ tĩnh dựng lại bằng `lay_ban_do_out.py` (kết quả ở `~/cd2_chan_doan_16-10/p0_tuong/`).

## Chốt cấu hình (30/11)

Cấu hình cuối của bước 2, dùng chung cho cả ba loại vật cản: **GD = `TN2P3LDMGT3HC28KUTNWBRAXGD`** (commit `246fa43`).

- Tiêu chí: các cấu hình RA, X, G, GD, GDE đều 279/280 và không phân biệt được về an toàn, nên chọn cấu hình mà mọi thành phần có tác dụng đo được và sửa một kiểu hỏng đã biết nguyên nhân.
- Giữ: R, A (suýt chạm ngoài trời 7 → 0, p 0,014); X (sửa kế hoạch cắt góc cửa, RA I5D h8 0,257); G (hụt lệnh > 0,05 s ngoài trời 8 → 0); D (sửa NEAR_END, G I3 h6 0,244; hết quỹ đạo trước đích 32 → 0).
- Bỏ: E (thư viện thao tác khẩn cấp): chưa chứng minh được tác dụng; ở các lượt có gọi η +0,05…0,10, T_f +2…5 s.
- GD: 279/280 (ngoài trời 119/120, trong nhà 160/160); tường min trong nhà 0,271; lượt hỏng k10 OUT h7 vật cản động 0,262 (lấn 5 mm). Trên kịch bản dọc trục 239/240 (HC28KU 240/240).

## GD trên kịch bản mới (30/11)

Cùng 5 kịch bản như bộ 280 lượt, đổi hạt: trong nhà 8 tuyến × hạt 11–20 (vận tốc đều k11, không đều k12), ngoài trời hạt 41–80 với 24 vật cản (đều k11, không đều k12, đổi hướng g6). Hạt khác bộ gốc nên so sánh không ghép cặp (Fisher, Mann-Whitney).

| Kịch bản | An toàn gốc | An toàn mới | η trung vị gốc / mới | T_f tb gốc / mới (s) |
|---|---|---|---|---|
| Đổi hướng, ngoài trời | 40/40 | 40/40 | 1,171 / 1,115 | 38,9 / 37,4 |
| Vận tốc đều, ngoài trời | 40/40 | 40/40 | 1,059 / 1,059 | 34,2 / 33,4 |
| Vận tốc không đều, ngoài trời | 39/40 | 40/40 | 1,080 / 1,076 | 34,5 / 34,2 |
| Vận tốc đều, trong nhà | 80/80 | 80/80 | 1,033 / 1,050 | 22,7 / 22,8 |
| Vận tốc không đều, trong nhà | 80/80 | 79/80 | 1,070 / 1,062 | 23,6 / 24,3 |
| **Tổng** | **279/280** | **279/280** (CP95 98,0–100 %) | 1,069 / 1,067 (p 0,81) | 28,6 / 28,5 (p 0,75) |

- Fisher an toàn p = 1,0 ở mọi dòng.
- Ngoài trời: suýt chạm (< 0,4 m) 1 so với 1 (lượt mới: g6 h73, 0,305 m); vật cản động min 0,305 so với 0,262.
- Trong nhà: tường min 0,287 so với 0,271; 2 lượt sát ngưỡng, cùng ở I3T5 h19 (0,287–0,299).
- Nghiêng > 25°: 5 so với 13 (chưa kiểm định).

→ Kết quả của GD trên bộ hạt gốc **tái lập** trên bộ hạt mới, cả về an toàn lẫn độ dài đường bay.

### Hết giờ ở k12 I3 h20: hành lang cụt bị hai vật cản đi thành cụm chặn ngang

1. Bản đồ I3 là hành lang chữ L rộng 3 m (tường hành lang đông ở x = 7,0 và 10,0). Đích (8,5; 8,5) nằm ở đầu cụt hành lang đông, không có đường khác.
2. Hai vật cản ở hành lang đông đi cùng chiều về phía UAV: hộp 0,6 × 0,6 × 3,0 m ở x = 8,23 và trụ Ø0,5 m cao 1,8 m ở x = 8,92.
   - Khe còn lại: 0,88 / 0,14 / 0,78 m. Về vật lý chỉ cần 0,534 m (0,267 m mỗi bên).
   - Planner cần khoảng 0,28 m tới tường, 0,3 m tới vật cản và thêm vùng bất định (tới 0,5 m), nên coi như không có khe nào lọt. Đây là ước lượng từ tham số, chưa kiểm bằng log A*.
   - Không bay vượt được: trụ 1,8 + 0,3 = 2,1 m, vượt dải z 2,0 m; hộp cao 3,0 m.
3. UAV dừng ở y = 1,65 (t = 26 s), lùi 11 m về góc hành lang (t = 40 s) và né sang hành lang nam. Sau khi hai vật cản bật lại ở biên, UAV bám sau chúng 1,2–3 m với vận tốc của chúng (0,3–1,2 m/s). Hết 60 s khi còn cách đích khoảng 4–6 m. Vật cản động min 0,713 m, tường min 0,486 m, A* không thất bại lần nào.
4. So sánh với 40 lượt I3 khác của GD (hạt 1–20, hai chế độ vận tốc):

| Hạt (I3) | Khe rộng nhất | Đi thành cụm* | Kết quả (đều / không đều) |
|---|---|---|---|
| h15 | 0,68 m | 4 % | tới đích 29,0 / 30,6 s |
| h16 | 1,08 m | 92 / 85 % | tới đích 38,2 / 45,2 s |
| h20 | 0,88 m | 0 / 74 % | tới đích 28,9 s / hết giờ |

\* Hai vật cản cách nhau theo y dưới 2 m và đi cùng chiều, tính theo tỉ lệ thời gian của cả lượt.

   - Không phải do đông: số vật cản trong hành lang đông thay đổi 0–4 theo hạt. Các hạt có 3–4 vật cản (h5, h7, h14, h17) đều tới đích sau 27,6–35,6 s.
   - Khe hẹp mà không đi thành cụm (h15), hoặc đi thành cụm mà khe rộng (h16), đều tới đích. Hết giờ chỉ xảy ra khi cả hai cùng có.
   - Ở hạt 20, vị trí ngang của hai vật cản giống nhau ở hai chế độ. Chỉ khi vận tốc không đều, đổi tốc mới làm chúng dồn thành cụm.
5. Cùng họ với I3T5 h8 (bị dồn dọc hành lang), nhưng ở đây không cần khởi đầu trễ.

→ Ghi nhận là **hạn chế do kịch bản**. Lượt này an toàn với cả vật cản động và tường. Không sửa đổi nào nhắm vào trường hợp này.

## Fast-Planner gốc trên bộ thử (30/11–01/12)

Thuật toán gốc của CĐ1 (cấu hình `M3B` = `virtual_ceil:=-1.0`: tham số mặc định, không bản đồ trí nhớ, không đường dẫn toàn cục, không xử lý vật cản động) chạy trên đúng 280 kịch bản của bộ hạt gốc (k9, k10 trong nhà và ngoài trời, g5), ngày 20261130. Ghép cặp (McNemar cho an toàn, Wilcoxon cho η và T_f) ở trong nhà và vận tốc đều ngoài trời; không ghép cặp (Fisher, Mann-Whitney) ở đổi tốc và đổi hướng ngoài trời. η và T_f chỉ tính trên các lượt cả hai cùng tới đích (260 lượt; trong nhà bỏ I5D vì gốc hết giờ), nên cột GD trong nhà khác bảng trên.

| Kịch bản | An toàn gốc | An toàn GD | p | Gốc hỏng: hết giờ / động / tĩnh | η trung vị gốc / GD | T_f tb gốc / GD (s) |
|---|---|---|---|---|---|---|
| Đổi hướng, ngoài trời | 7/40 | 40/40 | 1·10⁻¹⁵ | 0 / 31 / 11 | 1,012 / 1,171 | 30,6 / 38,9 |
| Vận tốc đều, ngoài trời | 5/40 | 40/40 | 6·10⁻¹¹ | 0 / 32 / 13 | 1,013 / 1,059 | 30,7 / 34,2 |
| Vận tốc không đều, ngoài trời | 6/40 | 39/40 | 5·10⁻¹⁵ | 0 / 34 / 11 | 1,011 / 1,080 | 30,8 / 34,5 |
| Vận tốc đều, trong nhà | 23/80 | 80/80 | 1·10⁻¹⁷ | 10 / 47 / 1 | 1,004 / 1,030 | 22,1 / 22,8 |
| Vận tốc không đều, trong nhà | 17/80 | 80/80 | 2·10⁻¹⁹ | 10 / 53 / 1 | 1,004 / 1,054 | 22,2 / 23,9 |
| Ngoài trời | 18/120 | 119/120 | 3·10⁻⁴⁷ | 0 / 97 / 35 | 1,012 / 1,093 | 30,7 / 35,9 |
| Trong nhà | 40/160 | 160/160 | 2·10⁻³⁶ | 20 / 100 / 2 | 1,004 / 1,033 | 22,1 / 23,4 |
| **Tổng** | **58/280** (CP95 16,1–25,9 %) | **279/280** | 3·10⁻⁹⁹ | 20 / 197 / 37 | 1,011 / 1,061 (MW p 7·10⁻²³) | 26,1 / 29,1 |

- Cột hỏng đếm riêng từng nguyên nhân; một lượt có thể hỏng vì nhiều nguyên nhân. Vật cản động min −0,296 m. Hết giờ: I5D 20/20 (không có bản đồ trí nhớ, như CĐ1). Tĩnh: 2 ở I5D, 35 ngoài trời (mục dưới).
- Gốc theo tuyến trong nhà (đều + không đều): I1 7/20, I3 7/20, I3T 1/20, I3T5 1/20, I4D-R1 3/20, I4D-R2 12/20, I4D-R3 9/20, I5D 0/20.
- η: GD dài hơn gốc ở từng kịch bản (p ≤ 4·10⁻⁴). T_f trong nhà không khác (p 0,48 và 0,07); ngoài trời GD chậm hơn 3,5–8,3 s (p ≤ 4·10⁻⁸).
- 120 kịch bản vận tốc đều: gốc 28, P2 (f4, `tn2p2zr`) 108, GD 120 (McNemar gốc–P2 p 4·10⁻²², P2–GD p 5·10⁻⁴). Trên 110 kịch bản cả ba cùng tới đích: η trung vị 1,010 / 1,029 / 1,038 (Wilcoxon gốc–P2 p 1,5·10⁻⁵, P2–GD p 0,31).

→ Phần an toàn của GD đến từ cách né vật cản động; cái giá là đường bay dài hơn gốc khoảng 5 %.

### 35 lượt gốc sát vật cản tĩnh ngoài trời: bay vượt đỉnh cột

1. Bản đồ tĩnh ngoài trời dựng lại (random_forest, seed 20260908) cho lại đúng d_min trong CSV ở cả 35 lượt (lệch ≤ 1 mm).
2. Cả 35 lượt đều sát đỉnh cùng một cột cao 3 m quanh (11,6–12,2; −2,5…−1,9), ở z 3,09–3,18 m, t ≈ 26–28 s. d_min 0,136–0,226 m (trung vị 0,184); mỗi lượt một đoạn dưới 0,267 m dài 0,38–0,83 s.
3. Kế hoạch B-spline đang bay lúc đó cũng chỉ cách 0,13–0,22 m (cả đoạn kế hoạch min < 0,267 ở 35/35) → kế hoạch tự cắt vào, không phải bám lệch. Gốc phình vật cản 0,099 m nên coi đường này là không va chạm.
4. Gốc bay vượt đỉnh cột (z > 2,96) ở 93/120 lượt ngoài trời (z max trung vị 3,13, lớn nhất 4,80); GD z max ≤ 2,65 do dải A* 0,5–2,0 m. Trong nhà z max gốc trung vị 2,10 so với GD 1,33.
5. Chỉ 5/35 lượt hỏng riêng vì cột (30 lượt còn lại cũng chạm vật cản động) → bỏ kiểu hỏng này, gốc ngoài trời cũng chỉ 23/120.

→ Chốt 01/12: giữ Fast-Planner gốc đúng như CĐ1, không thêm trần. Ghi η ngoài trời không cùng không gian tìm kiếm là hạn chế của phép so sánh.
