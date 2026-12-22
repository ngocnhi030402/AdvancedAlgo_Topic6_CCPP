#include "ccpp/wavefront.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <utility>

namespace ccpp {

namespace {

using Clock = std::chrono::steady_clock;

double ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

// BFS từ `src` tới ô chưa phủ gần nhất. Các mảng được cấp phát một lần và dùng lại;
// `stamp_` cho biết ô nào đã thăm trong lần gọi hiện tại, nhờ đó không phải xoá mảng O(N) mỗi lần.
class NearestUncoveredSearch {
public:
    explicit NearestUncoveredSearch(const Grid& grid)
        : grid_(grid), stamp_(grid.cell_count(), 0), parent_(grid.cell_count()) {}

    // Trả về đường đi (không gồm src, có gồm ô đích tìm được); rỗng nếu không còn ô nào.
    // Nhiều ô cùng gần nhất thì chọn ô có D lớn nhất.
    std::vector<Cell> find(const Cell& src, const std::vector<uint8_t>& covered,
                           const std::vector<double>& dist, size_t& expanded) {
        ++round_;
        stamp_[grid_.index(src)] = round_;
        level_.assign(1, src);
        while (!level_.empty()) {
            next_.clear();
            bool found = false;
            Cell best{};
            for (const Cell& cur : level_) {
                ++expanded;
                for (int d = 0; d < 4; ++d) {
                    const Cell y{cur.r + kDr[d], cur.c + kDc[d]};
                    if (!grid_.is_free(y)) continue;
                    const size_t yi = grid_.index(y);
                    if (stamp_[yi] == round_) continue;
                    stamp_[yi] = round_;
                    parent_[yi] = cur;
                    next_.push_back(y);
                    if (!covered[yi] && (!found || dist[yi] > dist[grid_.index(best)])) {
                        best = y;
                        found = true;
                    }
                }
            }
            if (found) {
                std::vector<Cell> route;
                for (Cell p = best; p != src; p = parent_[grid_.index(p)]) route.push_back(p);
                std::reverse(route.begin(), route.end());
                return route;
            }
            peak_queue_ = std::max(peak_queue_, level_.size() + next_.size());
            level_.swap(next_);
        }
        return {};
    }

    size_t memory_bytes() const {
        return stamp_.size() * sizeof(uint32_t) + parent_.size() * sizeof(Cell) +
               peak_queue_ * sizeof(Cell);
    }

private:
    const Grid& grid_;
    std::vector<uint32_t> stamp_;
    std::vector<Cell> parent_;
    std::vector<Cell> level_, next_;
    uint32_t round_ = 0;
    size_t peak_queue_ = 0;
};

int direction_between(const Cell& a, const Cell& b) {
    for (int d = 0; d < 4; ++d) {
        if (a.r + kDr[d] == b.r && a.c + kDc[d] == b.c) return d;
    }
    return -1;
}

} // namespace

std::vector<double> compute_wave_field(const Grid& grid, const Cell& goal, WaveField field,
                                       size_t* expanded) {
    std::vector<double> dist(grid.cell_count(), -1.0);
    size_t pops = 0;
    if (!grid.is_free(goal)) {
        if (expanded) *expanded = 0;
        return dist;
    }

    if (field != WaveField::CHAMFER) {
        // BFS: hàng đợi FIFO nên ô được gán số theo đúng thứ tự khoảng cách tăng dần.
        const double step = (field == WaveField::MANHATTAN) ? 1.0 : 0.0;
        std::queue<Cell> q;
        dist[grid.index(goal)] = 0.0;
        q.push(goal);
        while (!q.empty()) {
            const Cell x = q.front();
            q.pop();
            ++pops;
            for (int d = 0; d < 4; ++d) {
                const Cell y{x.r + kDr[d], x.c + kDc[d]};
                if (grid.is_free(y) && dist[grid.index(y)] < 0.0) {
                    dist[grid.index(y)] = dist[grid.index(x)] + step;
                    q.push(y);
                }
            }
        }
    } else {
        // Dijkstra: các bước có độ dài khác nhau (1 và sqrt 2) nên cần hàng đợi ưu tiên.
        const double inf = std::numeric_limits<double>::infinity();
        std::vector<double> best(grid.cell_count(), inf);
        using Item = std::pair<double, Cell>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pq;
        best[grid.index(goal)] = 0.0;
        pq.push({0.0, goal});
        while (!pq.empty()) {
            const auto [dx, x] = pq.top();
            pq.pop();
            if (dx > best[grid.index(x)]) continue;
            ++pops;
            for (int dr = -1; dr <= 1; ++dr) {
                for (int dc = -1; dc <= 1; ++dc) {
                    if (dr == 0 && dc == 0) continue;
                    const Cell y{x.r + dr, x.c + dc};
                    if (!grid.is_free(y)) continue;
                    const bool diagonal = (dr != 0 && dc != 0);
                    if (diagonal && !(grid.is_free(x.r + dr, x.c) && grid.is_free(x.r, x.c + dc))) {
                        continue;
                    }
                    const double cand = dx + (diagonal ? std::sqrt(2.0) : 1.0);
                    if (cand < best[grid.index(y)]) {
                        best[grid.index(y)] = cand;
                        pq.push({cand, y});
                    }
                }
            }
        }
        for (size_t i = 0; i < best.size(); ++i) {
            // Làm tròn để 1 + sqrt(2) và sqrt(2) + 1 bằng nhau tuyệt đối; nếu không, sai số dấu phẩy
            // động sẽ quyết định các trường hợp hoà điểm.
            if (best[i] < inf) dist[i] = std::round(best[i] * 1e6) / 1e6;
        }
    }
    if (expanded) *expanded = pops;
    return dist;
}

WavefrontResult run_wavefront(const Grid& grid, const Cell& start, const WavefrontOptions& options) {
    WavefrontResult out;
    CoverageResult& res = out.coverage;
    WavefrontStats& st = out.stats;
    res.algorithm = "Wavefront";

    const auto t_begin = Clock::now();
    if (!grid.is_free(start)) {
        res.note = "start is not a free cell";
        return out;
    }
    const Cell goal = options.use_custom_goal ? options.goal : start;

    // --- Bước 1: lan sóng ---
    const std::vector<double> dist = compute_wave_field(grid, goal, options.field, &st.wave_expanded);
    st.wave_ms = ms_since(t_begin);
    if (dist[grid.index(start)] < 0.0) {
        res.note = "goal is blocked or not connected to start";
        return out;
    }

    // Ô cần phủ = ô sóng chạm tới (cùng vùng liên thông với start).
    const auto reachable = static_cast<size_t>(
        std::count_if(dist.begin(), dist.end(), [](double v) { return v >= 0.0; }));

    std::vector<uint8_t> covered(grid.cell_count(), 0);
    NearestUncoveredSearch search(grid);
    Cell cur = start;
    int heading = -1; // chưa có hướng ở bước đầu tiên
    covered[grid.index(start)] = 1;
    size_t remaining = reachable - 1;
    res.path.reserve(reachable + reachable / 4);
    res.path.push_back(start);

    while (remaining > 0) {
        // --- Bước 2: sang ô kề chưa phủ có điểm cao nhất ---
        int best_dir = -1;
        double best_score = 0.0;
        for (int d = 0; d < 4; ++d) {
            const Cell y{cur.r + kDr[d], cur.c + kDc[d]};
            if (!grid.is_free(y) || covered[grid.index(y)]) continue;
            const bool must_turn = (heading >= 0 && d != heading);
            const double score = dist[grid.index(y)] - (must_turn ? options.turn_weight : 0.0);
            if (best_dir < 0 || score > best_score) {
                best_dir = d;
                best_score = score;
            }
        }
        if (best_dir >= 0) {
            cur = Cell{cur.r + kDr[best_dir], cur.c + kDc[best_dir]};
            heading = best_dir;
            covered[grid.index(cur)] = 1;
            --remaining;
            res.path.push_back(cur);
            continue;
        }

        // --- Bước 3: điểm chết, đi tới ô chưa phủ gần nhất ---
        const auto t_reloc = Clock::now();
        const std::vector<Cell> route = search.find(cur, covered, dist, st.relocation_expanded);
        st.relocation_ms += ms_since(t_reloc);
        if (route.empty()) break; // không thể xảy ra khi remaining > 0; chỉ để phòng lỗi
        ++st.dead_ends;
        st.relocation_moves += route.size();
        for (const Cell& y : route) {
            heading = direction_between(cur, y);
            cur = y;
            res.path.push_back(y);
        }
        covered[grid.index(cur)] = 1; // chỉ ô cuối là ô mới, các ô giữa đường đều đã phủ
        --remaining;
    }

    res.success = (remaining == 0);
    res.nodes_expanded = st.wave_expanded + st.relocation_expanded;
    // Ước lượng theo kích thước các mảng chính, không phải số đo của hệ điều hành.
    res.peak_memory_bytes = dist.size() * sizeof(double) + covered.size() * sizeof(uint8_t) +
                            search.memory_bytes() + res.path.capacity() * sizeof(Cell);
    res.runtime_ms = ms_since(t_begin);
    st.sweep_ms = res.runtime_ms - st.wave_ms - st.relocation_ms;
    return out;
}

CoverageResult plan_wavefront(const Grid& grid, const Cell& start, const WavefrontOptions& options) {
    return run_wavefront(grid, start, options).coverage;
}

std::string to_string(WaveField field) {
    switch (field) {
        case WaveField::MANHATTAN: return "manhattan";
        case WaveField::CHAMFER: return "chamfer";
        case WaveField::NONE: return "none";
    }
    return "unknown";
}

} // namespace ccpp
