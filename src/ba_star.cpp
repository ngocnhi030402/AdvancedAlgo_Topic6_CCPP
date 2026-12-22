#include "ccpp/ba_star.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <queue>
#include <tuple>

namespace ccpp {

namespace {

using Clock = std::chrono::steady_clock;

double elapsed_ms(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}

// s1..s8 of the paper: E, NE, N, NW, W, SW, S, SE.
constexpr std::array<int, 8> kDr8 = {0, -1, -1, -1, 0, 1, 1, 1};
constexpr std::array<int, 8> kDc8 = {1, 1, 0, -1, -1, -1, 0, 1};

constexpr std::array<Direction, 4> kOrderNS = {DIR_N, DIR_S, DIR_E, DIR_W};
constexpr std::array<Direction, 4> kOrderEW = {DIR_W, DIR_E, DIR_S, DIR_N}; // kOrderNS transposed

constexpr uint32_t kInf = std::numeric_limits<uint32_t>::max();
constexpr int kNoDir = -1;

Cell step(const Cell& p, int d) {
    return Cell{p.r + kDr[static_cast<size_t>(d)], p.c + kDc[static_cast<size_t>(d)]};
}

class Planner {
public:
    Planner(const Grid& grid, const BaStarOptions& options)
        : grid_(grid),
          opt_(options),
          order_(options.sweep == BaStarSweep::NORTH_SOUTH ? kOrderNS : kOrderEW),
          covered_(grid.cell_count(), 0),
          list_pos_(grid.cell_count(), kInf),
          stamp_(grid.cell_count(), 0),
          dist_(grid.cell_count(), 0) {
        if (opt_.turn_aware) {
            turns_.resize(grid.cell_count());
        }
        if (opt_.start_cost == BaStarStartCost::EUCLIDEAN && !opt_.turn_aware) {
            parent_.resize(grid.cell_count(), 0);
        }
    }

    BaStarResult run(const Cell& start) {
        BaStarResult res;
        const auto t0 = Clock::now();
        double spt_ms = 0.0;

        path_.push_back(start);
        cover(start);
        while (true) {
            // Step 2: boustrophedon motion until a critical point.
            ++res.stats.regions;
            res.stats.region_start.push_back(path_.size() - 1);
            for (int d = next_sweep_dir(path_.back()); d != kNoDir; d = next_sweep_dir(path_.back())) {
                move(d);
                cover(path_.back());
            }
            res.stats.region_end.push_back(path_.size() - 1);
            res.stats.max_list_size = std::max(res.stats.max_list_size, list_.size());

            // Steps 3-6: L is maintained by cover(); choose a start point and a route through M.
            const auto ts = Clock::now();
            const bool use_fallback = list_.empty();
            std::vector<Cell> route;
            if (!use_fallback || opt_.frontier_fallback) {
                route = plan_backtrack(use_fallback);
            }
            const auto te = Clock::now();
            res.stats.search_ms += elapsed_ms(ts, te);
            if (route.empty()) {
                break; // Step 4
            }

            // Step 8: follow the route.
            ++res.stats.backtracks;
            res.stats.fallbacks_used += use_fallback ? 1 : 0;
            res.stats.backtrack_length += route.size() - 1;
            if (opt_.measure_spt) {
                const auto t_spt = Clock::now();
                measure_spt(route, res.stats);
                spt_ms += elapsed_ms(t_spt, Clock::now());
            }
            for (size_t i = 1; i < route.size(); ++i) {
                heading_ = direction_between(route[i - 1], route[i]);
                path_.push_back(route[i]);
            }
        }

        const double total_ms = elapsed_ms(t0, Clock::now()) - spt_ms;
        res.stats.motion_ms = total_ms - res.stats.search_ms;
        res.coverage.runtime_ms = total_ms;
        res.coverage.nodes_expanded = nodes_expanded_;
        res.coverage.peak_memory_bytes =
            covered_.capacity() * sizeof(uint8_t) +
            (list_pos_.capacity() + stamp_.capacity() + dist_.capacity()) * sizeof(uint32_t) +
            parent_.capacity() * sizeof(uint8_t) +
            turns_.capacity() * sizeof(std::array<uint32_t, 4>) +
            (path_.capacity() + list_.capacity() + peak_queue_) * sizeof(Cell);

        // Outside the timed section: compare with an offline flood fill.
        const size_t reachable = grid_.reachable_free_count(start);
        res.coverage.success = (covered_count_ == reachable);
        if (!res.coverage.success) {
            res.coverage.note = "backtracking list empty with " +
                                std::to_string(reachable - covered_count_) + " reachable cells uncovered";
        }
        res.coverage.path = std::move(path_);
        return res;
    }

private:
    const Grid& grid_;
    const BaStarOptions opt_;
    const std::array<Direction, 4> order_;

    std::vector<Cell> path_;
    int heading_ = kNoDir;
    std::vector<uint8_t> covered_; // M
    size_t covered_count_ = 0;

    // L as an unordered array + position index: O(1) insert and erase.
    std::vector<Cell> list_;
    std::vector<uint32_t> list_pos_;

    // Search workspace. A cell's entries are valid only if stamp_ == query_, so starting a
    // new search costs O(1) instead of clearing O(N) memory.
    std::vector<uint32_t> stamp_;
    uint32_t query_ = 0;
    std::vector<uint32_t> dist_;
    std::vector<uint8_t> parent_;                // A* only: direction used to enter the cell
    std::vector<std::array<uint32_t, 4>> turns_; // turn_aware only: min turns when entering by dir
    size_t nodes_expanded_ = 0;
    size_t peak_queue_ = 0;

    bool is_covered(const Cell& p) const { return grid_.in_bounds(p) && covered_[grid_.index(p)] != 0; }
    bool is_open(const Cell& p) const { return grid_.is_free(p) && covered_[grid_.index(p)] == 0; }

    static int direction_between(const Cell& a, const Cell& b) {
        for (int d = 0; d < 4; ++d) {
            if (step(a, d) == b) return d;
        }
        return kNoDir;
    }

    int next_sweep_dir(const Cell& p) const {
        for (Direction d : order_) {
            if (is_open(step(p, d))) return d;
        }
        return kNoDir;
    }

    void move(int d) {
        path_.push_back(step(path_.back(), d));
        heading_ = d;
    }

    // ---- Step 3: incremental backtracking list ----

    void cover(const Cell& p) {
        covered_[grid_.index(p)] = 1;
        ++covered_count_;
        // Covering p can only change mu() of p itself and of its 8 neighbours.
        refresh(p);
        for (size_t k = 0; k < 8; ++k) {
            const Cell q{p.r + kDr8[k], p.c + kDc8[k]};
            if (is_covered(q)) refresh(q);
        }
    }

    int mu(const Cell& p) const {
        std::array<bool, 8> open{};
        std::array<bool, 8> blocked{};
        for (size_t k = 0; k < 8; ++k) {
            // For the East-West sweep look at the neighbourhood transposed.
            const bool ns = opt_.sweep == BaStarSweep::NORTH_SOUTH;
            const Cell q{p.r + (ns ? kDr8[k] : kDc8[k]), p.c + (ns ? kDc8[k] : kDr8[k])};
            open[k] = is_open(q);
            blocked[k] = !open[k];
        }
        return ba_star_mu(open, blocked);
    }

    void refresh(const Cell& p) {
        const size_t i = grid_.index(p);
        const bool wanted = mu(p) >= 1;
        const bool present = list_pos_[i] != kInf;
        if (wanted && !present) {
            list_pos_[i] = static_cast<uint32_t>(list_.size());
            list_.push_back(p);
        } else if (!wanted && present) {
            const uint32_t pos = list_pos_[i];
            list_[pos] = list_.back();
            list_pos_[grid_.index(list_[pos])] = pos;
            list_.pop_back();
            list_pos_[i] = kInf;
        }
    }

    // ---- Steps 5-6: start point selection and route through M ----

    // Returns the route [critical point, ..., new start point], or {} if there is no candidate.
    std::vector<Cell> plan_backtrack(bool use_fallback) {
        const Cell from = path_.back();
        if (use_fallback) {
            return breadth_first(from, [this](const Cell& p) { return next_sweep_dir(p) != kNoDir; });
        }
        if (opt_.start_cost == BaStarStartCost::PATH_COST) {
            return breadth_first(from, [this](const Cell& p) { return list_pos_[grid_.index(p)] != kInf; });
        }
        const Cell goal = nearest_euclidean(from);
        if (opt_.turn_aware) {
            return breadth_first(from, [goal](const Cell& p) { return p == goal; });
        }
        return a_star(from, goal);
    }

    Cell nearest_euclidean(const Cell& from) const {
        auto key = [&](const Cell& p) {
            const long long dr = p.r - from.r;
            const long long dc = p.c - from.c;
            return std::make_tuple(dr * dr + dc * dc, p.r, p.c); // Ties: row-major order
        };
        return *std::min_element(list_.begin(), list_.end(),
                                 [&](const Cell& a, const Cell& b) { return key(a) < key(b); });
    }

    bool seen(size_t i) const { return stamp_[i] == query_; }

    // A* on M with unit 4-connected moves and the Manhattan heuristic (consistent).
    std::vector<Cell> a_star(const Cell& from, const Cell& goal) {
        ++query_;
        auto h = [&](const Cell& p) {
            return static_cast<uint32_t>(std::abs(p.r - goal.r) + std::abs(p.c - goal.c));
        };
        struct Node {
            uint32_t f;
            uint32_t g;
            Cell p;
        };
        // Smallest f first; among equal f prefer the deeper node, then row-major order.
        auto later = [](const Node& a, const Node& b) {
            if (a.f != b.f) return a.f > b.f;
            if (a.g != b.g) return a.g < b.g;
            return b.p < a.p;
        };
        std::priority_queue<Node, std::vector<Node>, decltype(later)> open(later);
        stamp_[grid_.index(from)] = query_;
        dist_[grid_.index(from)] = 0;
        open.push({h(from), 0, from});
        while (!open.empty()) {
            peak_queue_ = std::max(peak_queue_, open.size() * sizeof(Node) / sizeof(Cell));
            const Node cur = open.top();
            open.pop();
            if (cur.g != dist_[grid_.index(cur.p)]) continue; // Stale entry
            ++nodes_expanded_;
            if (cur.p == goal) {
                std::vector<Cell> route{goal};
                while (route.back() != from) {
                    const auto in = static_cast<Direction>(parent_[grid_.index(route.back())]);
                    route.push_back(step(route.back(), opposite_dir(in)));
                }
                std::reverse(route.begin(), route.end());
                return route;
            }
            for (int d = 0; d < 4; ++d) {
                const Cell q = step(cur.p, d);
                if (!is_covered(q)) continue;
                const size_t j = grid_.index(q);
                const uint32_t g = cur.g + 1;
                if (seen(j) && dist_[j] <= g) continue;
                stamp_[j] = query_;
                dist_[j] = g;
                parent_[j] = static_cast<uint8_t>(d);
                open.push({g + h(q), g, q});
            }
        }
        return {};
    }

    // Multi-goal search on M: all moves cost 1, so breadth-first order is Dijkstra order and the
    // first layer containing a goal holds every nearest goal.
    //
    // turn_aware: turns_[q][d] = fewest turns of a shortest path entering q with heading d.
    // Every predecessor of q on a shortest path lies in the previous layer and has already been
    // expanded, so each entry is final when q itself is expanded. The turn into the first
    // boustrophedon move after arrival is counted too.
    template <class IsGoal>
    std::vector<Cell> breadth_first(const Cell& from, IsGoal is_goal) {
        ++query_;
        std::vector<Cell> queue{from};
        stamp_[grid_.index(from)] = query_;
        dist_[grid_.index(from)] = 0;

        uint32_t goal_dist = kInf;
        uint32_t best_turns = kInf;
        Cell best_goal;
        int best_in = kNoDir;

        for (size_t head = 0; head < queue.size(); ++head) {
            const Cell p = queue[head];
            const size_t i = grid_.index(p);
            if (dist_[i] > goal_dist) break;
            ++nodes_expanded_;
            if (is_goal(p)) {
                if (!opt_.turn_aware) {
                    best_goal = p;
                    goal_dist = dist_[i];
                    break;
                }
                goal_dist = dist_[i];
                const int out = next_sweep_dir(p);
                for (int d = 0; d < 4; ++d) {
                    const uint32_t t = (p == from) ? 0 : turns_[i][static_cast<size_t>(d)];
                    if (t == kInf) continue;
                    const uint32_t total = t + (d != out ? 1u : 0u);
                    if (total < best_turns) {
                        best_turns = total;
                        best_goal = p;
                        best_in = d;
                    }
                }
                continue;
            }
            if (goal_dist != kInf) continue; // Only finish the current layer
            for (int d = 0; d < 4; ++d) {
                const Cell q = step(p, d);
                if (!is_covered(q)) continue;
                const size_t j = grid_.index(q);
                if (!seen(j)) {
                    stamp_[j] = query_;
                    dist_[j] = dist_[i] + 1;
                    if (opt_.turn_aware) turns_[j].fill(kInf);
                    queue.push_back(q);
                }
                if (opt_.turn_aware && dist_[j] == dist_[i] + 1) {
                    turns_[j][static_cast<size_t>(d)] = turns_leaving(p, from, d);
                }
            }
        }
        peak_queue_ = std::max(peak_queue_, queue.capacity());
        if (goal_dist == kInf) {
            return {};
        }

        std::vector<Cell> route{best_goal};
        int in = best_in;
        while (route.back() != from) {
            const Cell p = route.back();
            if (!opt_.turn_aware) {
                for (int d = 0; d < 4; ++d) {
                    const Cell q = step(p, d);
                    if (is_covered(q) && seen(grid_.index(q)) &&
                        dist_[grid_.index(q)] + 1 == dist_[grid_.index(p)]) {
                        route.push_back(q);
                        break;
                    }
                }
                continue;
            }
            const uint32_t t = turns_[grid_.index(p)][static_cast<size_t>(in)];
            const Cell q = step(p, opposite_dir(static_cast<Direction>(in)));
            route.push_back(q);
            if (q == from) break;
            for (int d = 0; d < 4; ++d) {
                const uint32_t tq = turns_[grid_.index(q)][static_cast<size_t>(d)];
                if (tq != kInf && tq + (d != in ? 1u : 0u) == t) {
                    in = d;
                    break;
                }
            }
        }
        std::reverse(route.begin(), route.end());
        return route;
    }

    // Fewest turns on a shortest path from -> p that then leaves p with heading d.
    uint32_t turns_leaving(const Cell& p, const Cell& from, int d) const {
        if (p == from) {
            return (heading_ != kNoDir && heading_ != d) ? 1u : 0u;
        }
        uint32_t best = kInf;
        const auto& t = turns_[grid_.index(p)];
        for (int e = 0; e < 4; ++e) {
            const uint32_t v = t[static_cast<size_t>(e)];
            if (v != kInf) best = std::min(best, v + (e != d ? 1u : 0u));
        }
        return best;
    }

    // ---- Step 7 (diagnostic): A*SPT any-angle smoothing ----

    // True if the straight segment a-b stays on covered tiles. When it passes exactly through a
    // tile corner, both side tiles must be covered as well (no squeezing between obstacles).
    bool line_of_sight(const Cell& a, const Cell& b) const {
        const int dr = std::abs(b.r - a.r);
        const int dc = std::abs(b.c - a.c);
        const int sr = b.r > a.r ? 1 : -1;
        const int sc = b.c > a.c ? 1 : -1;
        Cell p = a;
        int ir = 0;
        int ic = 0;
        while (ir < dr || ic < dc) {
            // Compare the parameters at which the next row / column boundary is crossed.
            const long long lhs = (1LL + 2LL * ic) * dr;
            const long long rhs = (1LL + 2LL * ir) * dc;
            if (lhs == rhs) {
                if (!is_covered({p.r + sr, p.c}) || !is_covered({p.r, p.c + sc})) return false;
                p.r += sr;
                p.c += sc;
                ++ir;
                ++ic;
            } else if (lhs < rhs) {
                p.c += sc;
                ++ic;
            } else {
                p.r += sr;
                ++ir;
            }
            if (!is_covered(p)) return false;
        }
        return true;
    }

    void measure_spt(const std::vector<Cell>& route, BaStarStats& stats) const {
        size_t i = 0;
        while (i + 1 < route.size()) {
            size_t j = route.size() - 1; // Farthest visible waypoint
            while (j > i + 1 && !line_of_sight(route[i], route[j])) --j;
            stats.spt_length += std::hypot(static_cast<double>(route[j].r - route[i].r),
                                           static_cast<double>(route[j].c - route[i].c));
            ++stats.spt_segments;
            i = j;
        }
    }
};

std::string variant_name(const BaStarOptions& o) {
    const bool path_cost = o.start_cost == BaStarStartCost::PATH_COST;
    std::string name = "BA*";
    if (path_cost && o.turn_aware && o.frontier_fallback) {
        name += "-Opt";
    } else if (!path_cost && !o.turn_aware && !o.frontier_fallback) {
        name += "-Paper";
    } else {
        if (path_cost) name += "+PathCost";
        if (o.turn_aware) name += "+Turn";
        if (o.frontier_fallback) name += "+Fallback";
    }
    if (o.sweep == BaStarSweep::EAST_WEST) name += "-EW";
    return name;
}

} // namespace

BaStarOptions ba_star_paper_options() {
    return BaStarOptions{};
}

BaStarOptions ba_star_opt_options() {
    BaStarOptions o;
    o.start_cost = BaStarStartCost::PATH_COST;
    o.turn_aware = true;
    o.frontier_fallback = true;
    return o;
}

int ba_star_mu(const std::array<bool, 8>& open, const std::array<bool, 8>& blocked) noexcept {
    // b(si, sj) = 1 iff si is open and sj is blocked.
    auto b = [&](size_t i, size_t j) { return (open[i - 1] && blocked[j - 1]) ? 1 : 0; };
    return b(1, 8) + b(1, 2) + b(5, 6) + b(5, 4) + b(7, 6) + b(7, 8);
}

BaStarResult run_ba_star(const Grid& grid, const Cell& start, const BaStarOptions& options) {
    BaStarResult res;
    if (grid.is_free(start)) {
        res = Planner(grid, options).run(start);
    } else {
        res.coverage.note = "start cell is out of bounds or blocked";
    }
    res.coverage.algorithm = variant_name(options);
    return res;
}

CoverageResult plan_ba_star(const Grid& grid, const Cell& start, const BaStarOptions& options) {
    return run_ba_star(grid, start, options).coverage;
}

} // namespace ccpp
