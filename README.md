# Bài toán phủ toàn bộ bản đồ lưới (Grid-based CCPP)

Bài tập lớn môn Giải thuật nâng cao (CO5115), chủ đề 6, Nhóm 04: *Grid-based CCPP: STC, Wavefront, BA\* và
giảm số lần quay*.

Robot phải đi qua mọi ô trống của một bản đồ lưới với ít bước và ít lần quay nhất có thể. Repo này gồm mã
nguồn C++17 của các thuật toán, bộ thực nghiệm, script sinh bảng và đồ thị, và báo cáo.

**Báo cáo:** [`Latex_report/main.pdf`](Latex_report/main.pdf)

## Các thuật toán

| Tên | File trong `src/` | Dựa trên |
|---|---|---|
| `stc` | `stc.cpp` | Gabriely & Rimon 2001. Bỏ qua các khối 2 × 2 chạm vật cản |
| `stc_opt` | `stc_opt.cpp` | Ý tưởng của TMSTC\* (Lu và cộng sự 2023): chọn cây khung ít lần quay hơn |
| `wavefront` | `wavefront.cpp` | Lan sóng khoảng cách của Zelinsky và cộng sự 1993 |
| `wavefront_opt` | `wavefront.cpp` | Như trên, nhưng đi thẳng tiếp bất cứ khi nào có thể |
| `ba_star` | `ba_star.cpp` | Viet và cộng sự 2013, theo bài báo. Có thể dừng khi chưa phủ hết |
| `ba_star_opt` | `ba_star.cpp` | Như trên, đường quay lui ngắn hơn, ít lần quay hơn, và luôn phủ hết |
| `naive_dfs` | `planners.cpp` | Mốc so sánh: duyệt theo chiều sâu, khi kẹt thì đi lùi lại |

## Cấu trúc thư mục

| Thư mục | Nội dung |
|---|---|
| `src/`, `include/ccpp/` | Thuật toán, bản đồ lưới, hàm đo metric, lời giải tối ưu cho bản đồ nhỏ |
| `tests/` | Unit test (GoogleTest) |
| `experiments/` | Chương trình chạy thực nghiệm và file cấu hình `config.txt` |
| `scripts/` | Script Python sinh bảng, đồ thị và ảnh động |
| `maps/` | Bản đồ; nguồn và mô tả ở [`maps/README.md`](maps/README.md) |
| `results/` | Số liệu (CSV), đồ thị và ảnh động đã sinh |
| `Latex_report/` | Mã nguồn LaTeX và bản PDF của báo cáo |

## Cài đặt

Cần có:

- Trình biên dịch C++17. Nên dùng **GCC** để ra đúng số liệu của STC (xem [bước 2](#bước-2-kết-quả-riêng-của-stc)).
- **CMake 3.24 trở lên**.
- Python 3.10 trở lên.
- Mạng Internet ở lần biên dịch đầu tiên, để CMake tải GoogleTest.

Mọi lệnh trong file này chạy từ thư mục gốc của repo. Trên Windows, dùng Git Bash.

```bash
git clone https://github.com/ngocnhi030402/AdvancedAlgo_Topic6_CCPP.git
cd AdvancedAlgo_Topic6_CCPP
pip install -r requirements.txt     # numpy, pandas, scipy, matplotlib
```

Biên dịch và chạy kiểm thử:

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Nếu không có Ninja: dùng `-G "MinGW Makefiles"` trên Windows, hoặc bỏ hẳn `-G Ninja` trên Linux và macOS.
Kết quả đúng là cả 6 bộ kiểm thử đều đạt.

## Chạy thử một thuật toán

```bash
./build/demo                                             # liệt kê các thuật toán
./build/demo wavefront maps/dev/room-32-32-4.map         # chạy trên một bản đồ
./build/demo stc maps/dev/room-32-32-4.map 2             # cùng bản đồ, mỗi ô chia thành 2 x 2 ô
./build/demo stc maps/dev/room-32-32-4.map 2 path.csv    # ghi thêm đường đi ra file
```

Chương trình vẽ bản đồ (`x` là ô bị bỏ sót), kiểm tra đường đi và in các metric.

## Chạy lại toàn bộ kết quả của báo cáo

Chạy lần lượt 5 bước dưới đây sau khi biên dịch, tổng cộng khoảng 7 phút. Các lệnh **ghi đè** lên số liệu có sẵn
trong `results/` và `Latex_report/`. Mọi thuật toán đều tất định và seed đã cố định, nên khi chạy lại chỉ thời
gian chạy và bộ nhớ thay đổi theo máy.

| Bước | Nội dung | Thời gian |
|---|---|---|
| 1 | Benchmark chung: so sánh mọi thuật toán | 1–2 phút |
| 2 | Kết quả riêng của STC | khoảng 2 phút |
| 3 | Kết quả riêng của Wavefront | khoảng 1 phút |
| 4 | Kết quả riêng của BA\* | khoảng 2 phút |
| 5 | Đưa hình vào báo cáo và biên dịch PDF | |

### Bước 1: Benchmark chung

```bash
./build/run_experiments          # sinh results/benchmark/*.csv
python scripts/summarize.py      # in bảng chính; sinh bảng và đồ thị của báo cáo
python scripts/draw_examples.py  # vẽ hình minh họa: đường đi, bản đồ
```

`summarize.py` cũng liệt kê những con số trong câu văn của báo cáo không còn khớp với bảng. Khi đó cần đọc lại
cả phần nhận xét xung quanh.

| Thí nghiệm | Câu hỏi | Bản đồ |
|---|---|---|
| `cost` | Thuật toán nào cần ít bước, ít lần quay, ít thời gian hơn? (kết quả chính) | 26 bản đồ ở tỉ lệ 2, mỗi bản đồ 10 ô xuất phát |
| `coverage` | Phủ được bao nhiêu phần của bản đồ gốc? | 26 bản đồ trên, giữ nguyên |
| `resolution` | Ô lớn hơn hoặc nhỏ hơn thì thay đổi gì? | 5 bản đồ phòng và mê cung ở tỉ lệ 0.5, 1, 2, 3, 4 |
| `optimal` | Cách lời giải tối ưu bao xa? | 13 bản đồ nhỏ, tối đa 16 ô |
| `scaling` | Thời gian chạy và bộ nhớ tăng thế nào? | 3 bản đồ, tới khoảng 1 triệu ô |

Chỉ chạy một vài thí nghiệm: `./build/run_experiments cost optimal`.

### Bước 2: Kết quả riêng của STC

```bash
./build/bench_stc results maps                # sinh results/stc_*.csv
python scripts/plot_stc_results.py results    # vẽ results/figures/fig1 đến fig5
python scripts/animate_stc.py results         # ảnh động (GIF)
```

Số liệu trong repo được tạo bằng `g++ 13.2.0` (MinGW-W64, bản Release). Một phần bản đồ ở bước này được sinh ngẫu
nhiên bằng thư viện chuẩn của C++. Thư viện khác, ví dụ `libc++` của Clang trên macOS, sinh ra bản đồ khác dù
cùng seed, nên số liệu cũng khác. Các bước còn lại không bị ảnh hưởng.

Bước này dùng bộ bản đồ riêng của STC (`maps/movingai/`, `maps/floorplan_office_*.map` và bản đồ tự sinh), không
phải 26 bản đồ của benchmark chung.

### Bước 3: Kết quả riêng của Wavefront

```bash
./build/bench_wavefront results maps                # sinh results/wavefront_*.csv
python scripts/plot_wavefront_results.py results    # sinh results/wavefront_summary.md và 3 hình
```

### Bước 4: Kết quả riêng của BA\*

```bash
./build/bench_ba_star                    # sinh ba_star_ablation.csv, ba_star_scaling.csv, in giá trị trung bình
./build/ba_star_demo_paths               # đường đi dùng để vẽ ảnh động
python scripts/plot_ba_star_results.py   # đồ thị thời gian chạy và số lần quay
python scripts/animate_ba_star.py        # ảnh động (GIF)
```

### Bước 5: Cập nhật báo cáo

Bước 1 ghi thẳng bảng và hình vào `Latex_report/`. Hình của STC và Wavefront nằm trong `results/figures/`, cần
chép sang:

```bash
cp results/figures/fig[1235]_*.png results/figures/wavefront_*.png Latex_report/figures/
```

Sau đó biên dịch `Latex_report/main.tex` bằng pdfLaTeX, ví dụ trên Overleaf.

## Cấu hình và seed

- **Benchmark chung:** bản đồ, tỉ lệ, số ô xuất phát và seed nằm trong [`experiments/config.txt`](experiments/config.txt).
  Ô xuất phát dùng seed 2026, bản đồ tự sinh dùng seed 1 đến 5.
- **Thí nghiệm riêng:** seed đặt trong mã của từng chương trình. Seed 7 dùng khi chỉnh tham số và cho ablation của
  STC và BA\*; seed 2026 dùng cho số liệu báo cáo (riêng STC dùng thêm seed 42 và 101).
- **Tách tập bản đồ:** 26 bản đồ của benchmark chung (6 bản đồ trong `maps/benchmark/` và 20 bản đồ tự sinh) chỉ
  dùng để báo cáo, không dùng để phát triển hay chỉnh tham số. Việc đó làm trên `maps/dev/`.

## Cách so sánh các thuật toán

Mọi thuật toán chạy trên cùng bản đồ, cùng ô xuất phát, và được đo bằng cùng một hàm `measure()` trong
`include/ccpp/planners.h`:

| Metric | Định nghĩa |
|---|---|
| Độ phủ (coverage) | số ô đã đi qua / số ô đến được từ ô xuất phát, tính bằng % |
| Số bước (steps) | số lần đi sang ô kề, tính tới khi phủ ô mới cuối cùng |
| Số lần quay (turns) | tổng góc đổi hướng / 90°: quay 90° = 1, quay đầu = 2 |
| Overlap | số lần đi lại ô cũ / số ô đã đi qua, tính bằng % |
| Thời gian (time) | số bước + 2 × số lần quay |

- Đường đi được tính tới ô mới cuối cùng. STC quay về ô xuất phát còn các thuật toán khác thì không, nên đoạn
  đường về không tính cho thuật toán nào.
- STC bỏ qua mọi khối 2 × 2 chạm vật cản: khi cửa chỉ rộng 1 ô, nó chỉ phủ 0.6 % của `room-32-32-4`. Đường đi
  ngắn mà bỏ sót ô thì không phải là đường tốt. Vì vậy số bước, số lần quay và thời gian được so ở tỉ lệ 2, nơi
  STC cũng phủ 100 %, và chỉ trên bản đồ mà mọi thuật toán đều phủ hết. Bản đồ gốc dùng để so độ phủ.
- Mọi thuật toán chạy tới khi xong, không giới hạn thời gian. Vì chúng tất định, không cần lặp lại với nhiều seed:
  mẫu thống kê là các bản đồ, mỗi bản đồ 10 ô xuất phát. Kết luận "A tốt hơn B" phải kèm kiểm định Wilcoxon
  signed-rank trên các bản đồ.
- Một lần quay = 2 bước là giả định. Với robot của TMSTC\* (Lu và cộng sự 2023: 0.5 m/s, 0.6 m/s², 0.8 rad/s, ô
  0.5 m), quay 90° tốn thời gian bằng 1.4 đến 2.8 bước.

## Thêm hoặc sửa thuật toán

- `demo`, `test_contract` và benchmark chung chạy mọi thuật toán có trong `src/planners.cpp`. Thêm một thuật toán
  hoặc biến thể thì chỉ cần thêm một dòng ở đó; nếu có file `.cpp` mới thì thêm vào `CMakeLists.txt`.
- Quy định về đường đi trả về nằm trong `include/ccpp/planners.h`, và `test_contract` kiểm tra các quy định này.
  Chỉ kiểm tra một thuật toán: `./build/test_contract --gtest_filter="*/wavefront*"`.

## Nguồn mã và dữ liệu

- **Thuật toán:** nhóm tự cài đặt từ ý tưởng của các bài báo ở bảng đầu trang, không chép mã của tác giả.
- **Bản đồ:** `maps/dev/`, `maps/benchmark/` và `maps/movingai/` lấy từ [Moving AI Lab](https://movingai.com/benchmarks/)
  và giữ nguyên. Các bản đồ còn lại do mã của nhóm sinh ra. Chi tiết ở [`maps/README.md`](maps/README.md).
- **Thư viện:** GoogleTest 1.15.2 (kiểm thử); numpy, pandas, scipy, matplotlib (bảng và đồ thị).
- **Phân công, khai báo công cụ AI và tài liệu tham khảo:** xem phụ lục A, E, F và mục tài liệu tham khảo của báo cáo.
