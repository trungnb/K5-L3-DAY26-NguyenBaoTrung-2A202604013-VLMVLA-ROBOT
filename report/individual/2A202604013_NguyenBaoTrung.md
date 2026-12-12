# Báo cáo Day 26 · VLA có người giám sát · Nhánh Robot

- Họ tên — Nguyen Bao Trung
- MSSV — 2A202604013
- [Fork GitHub](https://github.com/trungnb/K5-L3-DAY26-NguyenBaoTrung-2A202604013-VLMVLA-ROBOT)

TN A, B và E dùng mô phỏng 2D. TN C/C2 dùng tay Franka Panda trong MuJoCo. Với TN A, B và C, cấu hình được chọn trên tập tuning rồi kiểm tra trên tập eval. [Kết quả JSON](../../src/robot/results.json) và [bảng CSV](../../src/robot/results/) lưu số liệu từng lượt.

## 0. Dự đoán so với kết quả

| TN | Dự đoán đã ghi trước khi chạy | Kết quả và giải thích |
|---|---|---|
| A | Với biên guard cố định 0,025, hạ ngưỡng từ vô hạn xuống 0,01 sẽ tăng trung bình số takeover mỗi lượt trên seed tuning vì bất đồng nhỏ giữa các mẫu cũng sẽ kích hoạt cổng. | Trên tuning, takeover tăng từ 0,60 lên 1,80 lần/lượt khi hạ τ từ ∞ xuống 0,01. Ở ngưỡng 0,01, trung bình 1,60 lần/lượt do bất đồng giữa các mẫu. |
| B | Khi cổng bất định tắt, tăng biên từ 0 lên 0,05 sẽ giảm số lượt va chạm trên seed tuning vì guard từ chối sớm hơn các đoạn đi sát vật cản cảm nhận. | Cả hai biên đều có 0/5 lượt va chạm trên tuning. Khi tăng biên lên 0,05, khoảng hở nhỏ nhất tăng từ 0,008 lên 0,031 đơn vị workspace và takeover tăng từ 0,60 lên 1,40 lần/lượt. |
| C | Trên seed tuning, guard thân sẽ giảm số lượt va chạm so với guard điểm vì khoảng cách kiểm tra có tính phần thân tay. Trong C2 trên seed eval, replan sẽ nâng được khối ở nhiều lượt hơn resume vì nó cập nhật vị trí khối vừa dời. | Guard thân và guard điểm đều có 0/5 lượt va chạm trên tuning. Trong C2 trên eval, khi khối dời 4 cm, `replan` nâng được khối ở 5/5 lượt và `resume` ở 0/5 lượt. |
| E | Khi đích dời trong lần takeover đầu và dùng expert, trên seed eval replan sẽ có ít takeover mỗi lượt hơn resume do policy cập nhật đích mới sau khi nhận lại quyền. | Khi đích dời trên eval, `replan` có 1,40 takeover/lần và `resume` có 1,80. `replan` cập nhật vị trí đích khi policy nhận lại quyền. |

## 1. Độ bất định và biên guard (TN A, B)

Mỗi ô lần lượt là số lượt tới đích, số lượt va chạm và takeover/lần trên seed tuning.

| TN A, biên 0,025 | τ = ∞ | τ = 0,05 | τ = 0,02 | τ = 0,01 |
|---|---|---|---|---|
| Kết quả | 5/5 · 0/5 · 0,60 | 5/5 · 0/5 · 0,80 | 5/5 · 0/5 · 0,80 | 5/5 · 0/5 · 1,80 |

| TN B, τ = ∞ | Biên 0 | Biên 0,025 | Biên 0,05 | Biên 0,08 |
|---|---|---|---|---|
| Kết quả | 5/5 · 0/5 · 0,60 | 5/5 · 0/5 · 0,60 | 5/5 · 0/5 · 1,40 | 5/5 · 0/5 · 1,60 |

τ được chọn trên tuning là ∞ với biên 0,025. Trên 5 seed eval, cấu hình này tới đích 5/5 lượt, có 0/5 va chạm và takeover/lần 0,20. Khoảng hở nhỏ nhất là 0,0095 đơn vị workspace.

Biên được chọn trên tuning là 0 với τ = ∞. Trên 5 seed eval, cấu hình này tới đích 5/5 lượt, có 0/5 va chạm và takeover/lần 0,20. Trên tuning, tăng biên từ 0 lên 0,08 làm khoảng hở nhỏ nhất tăng từ 0,008 lên 0,056 đơn vị workspace và takeover tăng từ 0,60 lên 1,60 lần/lượt. Cả hai biên đều ghi nhận 0/5 va chạm, nên chênh lệch quan sát được nằm ở khoảng hở và số lần can thiệp.

Guard kiểm tra trực tiếp chuyển động mà policy đề xuất. Một lỗi `spike` có thể xuất hiện ở cả các mẫu, khi đó guard vẫn bắt được bước quá nhanh. Cổng τ dùng độ bất đồng giữa các mẫu nên có thể chặn chunk `drift` hoặc `spread` đã qua guard. Trên tuning của TN A, với biên 0,025, cổng này kích hoạt trung bình 0,60 lần/lượt ở τ = 0,05 và 0 lần/lượt ở τ = ∞. Hai cấu hình đều có 0/5 va chạm.

## 2. Tay Panda (TN C)

Mỗi ô lần lượt là số lượt nâng được khối, số lượt va chạm và takeover/lần trên seed tuning. Các thiết kế bật guard dùng biên 0,025 m.

| Thiết kế | `no_guard` | `point_guard` | `body_guard` | `body_guard_tau` |
|---|---|---|---|---|
| Kết quả | 0/5 · 1/5 · 0,00 | 2/5 · 0/5 · 14,20 | 2/5 · 0/5 · 14,20 | 5/5 · 0/5 · 14,80 |

Tập tuning chọn `body_guard_tau` với τ = 0,02. Trên eval, cấu hình này nâng được khối 5/5 lượt, có 0/5 va chạm, 13,80 takeover/lần và khoảng hở nhỏ nhất 0,0869 m. Với guard thân trên tuning, bật cổng τ = 0,02 tăng số lượt nâng được khối từ 2/5 lên 5/5. Số chu kỳ có lỗi lọt giảm từ 1,60 xuống 0,00/lượt, còn takeover tăng từ 14,20 lên 14,80/lượt.

Khi tay thấp hơn đỉnh cột, guard điểm kiểm khoảng cách từ điểm công tác (TCP) đến cột theo bán kính cột ước lượng cộng biên 0,025 m. Guard thân cộng thêm 0,050 m cho phần tay. Khoảng cộng này loại thêm các đường mà TCP có thể đi qua trong khi phần tay có nguy cơ chạm cột. Trên tuning ở τ = ∞, hai guard có cùng số lượt nâng được khối, cùng 0/5 va chạm và đều có khoảng hở TCP nhỏ nhất xấp xỉ 0,085 m.

Trong C2 trên eval, khối dời 4 cm và τ = 0,02. Với `replan`, tay nâng được khối ở 5/5 lượt, trung bình 24,00 takeover/lần và 459,8 bước/lượt. Với `resume`, tay vẫn nhắm vị trí cũ và nâng được khối ở 0/5 lượt, với 17,20 takeover/lần và 319 bước/lượt. Cả hai có 0/5 va chạm. Ở chế độ `replan`, tay lập lại kế hoạch ở cả 5 lượt, trong đó 4 lượt phải lùi ra để nhìn lại khối và 2 lượt đi vòng qua đỉnh cột.

Detector ước lượng bán kính cột từ hộp bao màu xanh và độ sâu. Sai số ở mỗi đại lượng đều ảnh hưởng đến khoảng cách mà guard dùng để từ chối chunk. MuJoCo 4.1.0 trên máy này báo thiếu `ARB_clip_control`, làm giới hạn độ chính xác của ảnh độ sâu.

Lượt TN C đầu tiên dừng khi đọc tệp mesh Panda trên Desktop, trước khi ghi kết quả. Lượt lấy số liệu dùng cùng phiên bản MuJoCo và bộ model Panda đã ghim, đặt ở thư mục tạm cục bộ.

## 3. Trao quyền và dữ liệu (TN E)

Trên seed eval, dùng expert, τ = 0,02 và biên 0,05. Ở điều kiện có dời, mô phỏng cộng một véctơ dịch chuyển dài 0,15 đơn vị workspace vào vị trí đích ở cuối lần takeover đầu. Tọa độ đích mới được giới hạn từ 0,1 đến 0,9 trên mỗi trục.

| handback | Đích dời | Operator | Tới đích | Takeover/lần | Lỗi/lượt | Số bước | Đoạn takeover/lượt |
|---|---|---|---|---|---|---|---|
| replan | không | expert | 5/5 | 1,40 | 0,00 | 17,2 | 1,40 |
| replan | có | expert | 5/5 | 1,40 | 0,00 | 21,2 | 1,40 |
| resume | có | expert | 4/5 | 1,80 | 3,60 | 137,6 | 1,40 |

Khi đích dời trên eval, `resume` có một lượt timeout. Policy vẫn dùng vị trí đích cũ sau khi expert trả quyền, nên có thể đưa quỹ đạo trở lại vị trí đó. `replan` quan sát lại đích và giữ yên hai bước mỗi lần trả quyền. Với `replan`, điều kiện đích dời và đối chứng đều có 1,40 takeover/lần. Số bước trung bình lần lượt là 21,2 và 17,2, trong đó có 2,0 và 1,2 bước giữ yên.

Ba điều kiện đều có trung bình 1,40 đoạn takeover/lượt. Nhiều chu kỳ takeover liên tiếp được tính là một đoạn. Trong dữ liệu kiểu LeRobot, nhãn quyền điều khiển từng bước, khoảng `[start, end)` và nhãn `trigger` giúp chọn các cặp quan sát và hành động quanh lần can thiệp. Chỉ lấy các đoạn đó sẽ làm tập huấn luyện nghiêng về những trạng thái mà guard từ chối hoặc policy có độ bất đồng cao.

## 4. Giới hạn

1. **Policy.** Mô phỏng 2D lấy mẫu từ policy có nhiễu và lỗi cài sẵn. Tay Panda dùng kế hoạch teacher có nhiễu và lỗi. Hiệu quả đo được của τ phụ thuộc vào các lỗi này. Ngưỡng phù hợp cho VLA thật cần được đo riêng.
2. **Detector.** Panda dùng ảnh RGB-D kết xuất từ mô phỏng và detector ngưỡng màu. Kết quả guard phản ánh sai số nhận thức trong cảnh đã dựng. Khi ảnh thay đổi, sai số vị trí và kích thước cột có thể thay đổi theo.
3. **Operator.** Expert là bộ lập kế hoạch viết sẵn. Takeover/lần đếm số chu kỳ bộ lập kế hoạch này cầm quyền. Thời gian phản ứng và cách xử lý của người vận hành thật nằm ngoài phép đo.
4. **Độ trễ.** Chương trình đưa độ trễ và thời gian chờ vào mô phỏng theo số tick. Để biết thời gian phản ứng trên hệ thống thật, cần đo từ lúc nhận ảnh đến lúc gửi lệnh điều khiển.

## 5. Bonus

Sau khi thêm hai hàm bonus vào `solution.py`, các thí nghiệm bắt buộc được chạy lại để kết quả khớp với phiên bản mã mới. Các lượt bắt buộc cho số liệu giống lần trước. Nhật ký giữ cả hai lần chạy và các dự đoán đã khóa.

### TN D · Bất đồng ensemble và ACC

Trên tập tuning, với τ = ∞ và `n_exec = 4`, AUROC phát hiện chunk lỗi là 0,628 khi dùng độ bất đồng của 5 thành viên và 0,364 khi dùng ACC một mẫu. Tỉ lệ chunk lỗi trong nhóm dùng để tính AUROC cho độ bất đồng là 31,6% theo nhãn của mô phỏng. Trung vị thời gian suy luận trên CPU này lần lượt là 0,054 ms và 0,026 ms.

Ở τ = 0,02 trên cùng tập tuning, ACC tới đích 5/5 lượt, có 0/5 va chạm và 2,20 takeover/lần. Khi dùng độ bất đồng 5 thành viên, các số tương ứng là 4/5, 1/5 và 1,80. AUROC đo khả năng xếp hạng chunk lỗi khi tắt cổng bất định. Khi chạy vòng kín, cùng một ngưỡng có thể kích hoạt khác nhau vì hai cách tính điểm có thang đo khác nhau.

### TN F · Jerk khi đổi quyền

Trên 5 seed tuning với τ = 0,02 và `n_exec = 8`, đỉnh jerk trung bình quanh lần đổi quyền là 0,0700 (5 sự kiện). Ở biên chunk thường, giá trị này là 0,0370 (2 sự kiện). Jerk ở đây là độ lớn sai phân bậc ba của vị trí. Số sự kiện ít, nên so sánh chỉ mô tả các lượt đã chạy. TN F dùng quỹ đạo của bộ điều khiển gốc. Test riêng của `blend_switch` kiểm hệ số trộn và xác nhận hàm giữ nguyên mảng đầu vào.

### TN G · Độ trễ suy luận và số bước thực thi

Trên CPU dùng cho bài này, trung vị một lần gọi ensemble là 0,068 ms. Mô phỏng làm tròn lên theo bước 20 ms, nên hồ sơ `this_cpu` dùng độ trễ 1 tick. Hồ sơ `smolvla_orin` dùng giá trị tham chiếu 200 ms của đề cho Jetson Orin Nano, tương ứng 10 tick. Hồ sơ đối chứng `none` dùng 0 tick.

Kết quả trên 5 seed tuning với τ = 0,02, dùng ensemble và không tiêm lỗi. Mỗi ô lần lượt là số lượt tới đích, số lượt va chạm và takeover/lần.

| Cấu hình trễ | `n_exec = 4` | `n_exec = 8` |
|---|---|---|
| `none` | 4/5 · 1/5 · 1,80 | 4/5 · 1/5 · 1,00 |
| `this_cpu` | 5/5 · 0/5 · 1,80 | 4/5 · 1/5 · 1,40 |
| `smolvla_orin` | 5/5 · 0/5 · 4,00 | 5/5 · 0/5 · 2,00 |

Cấu hình 10 tick cộng 200 ms vào tuổi quan sát, vượt ngưỡng 100 ms của guard. Ở cả hai giá trị `n_exec` trên tuning, cấu hình này có 0/5 va chạm và số takeover cao nhất trong ba hồ sơ. Trong mô phỏng, độ trễ này khiến expert tiếp quản khi quan sát quá cũ.

### Sửa chunk trước khi chuyển quyền

Trên 5 seed tuning của TN B, với τ = ∞, cả hai cách đều tới đích 5/5 và có 0/5 lượt va chạm ở mỗi biên.

| Biên guard | Takeover/lần gốc | Takeover/lần có sửa | Bước/lượt gốc | Bước/lượt có sửa |
|---|---:|---:|---:|---:|
| 0 | 0,60 | 0,40 | 16,0 | 20,8 |
| 0,025 | 0,60 | 0,40 | 16,0 | 20,8 |
| 0,05 | 1,40 | 0,40 | 16,8 | 40,0 |
| 0,08 | 1,60 | 0,80 | 17,2 | 66,4 |

Khi guard từ chối một chunk đúng hợp đồng và quan sát còn mới, hàm sửa giữ các bước an toàn ở đầu chunk rồi thay phần còn lại bằng các bước đứng yên. Ở biên 0,05 trên tuning, sửa chunk giảm takeover từ 1,40 xuống 0,40 lần/lượt. Số lần guard từ chối tăng từ 1,40 lên 3,40/lượt và số bước tăng từ 16,8 lên 40,0/lượt. `faults_run` tăng từ 0,00 lên 1,20/lượt vì cách đếm cũng bao gồm những chunk đã sửa có đề xuất gốc mang nhãn lỗi.

### Operator mô phỏng có lỗi

So sánh trên 5 seed eval cho mỗi điều kiện, khi đích dời, τ = 0,02 và biên 0,05.

| Handback | Operator | Tới đích | Takeover/lần | Lỗi/lượt | Bước/lượt |
|---|---|---:|---:|---:|---:|
| `replan` | expert | 5/5 | 1,40 | 0,00 | 21,2 |
| `replan` | surrogate | 5/5 | 1,40 | 0,00 | 26,8 |
| `resume` | expert | 4/5 | 1,80 | 3,60 | 137,6 |
| `resume` | surrogate | 3/5 | 2,60 | 4,40 | 222,4 |

Surrogate thêm nhiễu, lặp bước và trễ phản ứng vào điều khiển takeover. Với `replan` trên eval, expert và surrogate đều tới đích 5/5 lượt và có 1,40 takeover/lần. Surrogate dùng trung bình 26,8 bước, so với 21,2 của expert. Với `resume`, surrogate có thêm một lượt timeout và số takeover tăng từ 1,80 lên 2,60 lần/lượt.

## Ghi nhận hỗ trợ

Codex triển khai TODO 1–10 và hai hàm bonus repair_chunk, blend_switch, soạn và ghi dự đoán trước khi chạy, chạy các thí nghiệm và bộ kiểm, rồi tổng hợp các số đo do mã trong repo sinh ra.
