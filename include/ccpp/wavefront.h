#pragma once

#include "ccpp/grid.h"
#include "ccpp/metrics.h"

#include <cstddef>
#include <string>
#include <vector>

namespace ccpp {

// Wavefront coverage (theo ý tưởng distance transform của Zelinsky et al., 1993).
//
//   Bước 1: lan "sóng" từ ô đích, mỗi ô x nhận D(x) = khoảng cách tới đích.
//   Bước 2: robot luôn đi sang ô kề CHƯA phủ có điểm cao nhất:
//               score(y) = D(y) - turn_weight * [đi sang y thì phải quay]
//   Bước 3: hết ô kề chưa phủ (điểm chết) -> BFS tới ô chưa phủ gần nhất, rồi lặp lại bước 2.

enum class WaveField {
    MANHATTAN, // BFS 4 hướng: D = số bước đi thật tới đích
    CHAMFER,   // Dijkstra 8 hướng: bước thẳng = 1, bước chéo = sqrt(2), không cắt góc tường
    NONE       // D = 0 ở mọi ô: tắt sóng, chỉ dùng cho ablation
};

// Giá trị đại diện cho chế độ "ít quay", chọn trên tập tuning.
constexpr double kLowTurnWeight = 3.0;

struct WavefrontOptions {
    WaveField field = WaveField::MANHATTAN;

    // Dùng giá trị >= 0. Với MANHATTAN, hai ô kề nhau luôn có D lệch đúng 1, nên các ô kề chỉ có
    // thể có D là d+1 hoặc d-1. Vì vậy turn_weight chỉ tạo ra 3 chế độ (tránh dùng đúng 2: khi đó
    // hai chế độ sau hoà nhau và thứ tự N, E, S, W quyết định):
    //   = 0       : bản cơ sở, hoà điểm thì theo thứ tự cố định N, E, S, W
    //   trong (0,2): hoà điểm thì ưu tiên đi thẳng
    //   > 2       : đi thẳng được là đi thẳng, chỉ xét D khi buộc phải rẽ (kLowTurnWeight)
    double turn_weight = 0.0;

    bool use_custom_goal = false; // false: đích = ô xuất phát
    Cell goal{};
};

struct WavefrontStats {
    size_t dead_ends = 0;          // Số lần bị kẹt, phải gọi BFS
    size_t relocation_moves = 0;   // Tổng số bước đi trong các lần thoát kẹt
    size_t wave_expanded = 0;      // Số ô lấy ra khỏi hàng đợi ở bước 1
    size_t relocation_expanded = 0;// Số ô BFS đã duyệt ở bước 3
    double wave_ms = 0.0;
    double sweep_ms = 0.0;
    double relocation_ms = 0.0;
};

struct WavefrontResult {
    CoverageResult coverage;
    WavefrontStats stats;
};

// D(x) cho mọi ô (theo Grid::index). Ô là vật cản hoặc không tới được goal có giá trị -1.
std::vector<double> compute_wave_field(const Grid& grid, const Cell& goal, WaveField field,
                                       size_t* expanded = nullptr);

WavefrontResult run_wavefront(const Grid& grid, const Cell& start,
                              const WavefrontOptions& options = {});

// Bản rút gọn, cùng kiểu trả về với các thuật toán khác trong nhóm.
CoverageResult plan_wavefront(const Grid& grid, const Cell& start,
                              const WavefrontOptions& options = {});

std::string to_string(WaveField field);

} // namespace ccpp
