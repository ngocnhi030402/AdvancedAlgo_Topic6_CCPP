#include "ccpp/stc_opt.h"

#include <array>
#include <chrono>
#include <vector>

namespace ccpp {

namespace {

struct TreeEdgeRef {
    int u = -1;
    int v = -1;
    uint8_t dir_uv = 0;
};

// Compute exact change in closed-tour turn count when adding (u, v) along dir_uv
// and removing (x, y) along dir_xy. Handles shared endpoints without double-counting.
int swap_turn_delta(const std::vector<uint8_t>& adj,
                    int u, int v, uint8_t dir_uv,
                    int x, int y, uint8_t dir_xy) noexcept {
    // Collect unique affected vertex IDs (at most 4).
    std::array<int, 4> nodes = {u, v, x, y};
    int n_unique = 0;
    std::array<int, 4> uniq{};
    std::array<uint8_t, 4> old_m{};
    std::array<uint8_t, 4> new_m{};

    auto add_node = [&](int id) {
        for (int i = 0; i < n_unique; ++i) {
            if (uniq[i] == id) return;
        }
        uniq[n_unique] = id;
        old_m[n_unique] = adj[static_cast<size_t>(id)];
        new_m[n_unique] = old_m[n_unique];
        ++n_unique;
    };
    for (int id : nodes) add_node(id);

    auto apply_bit = [&](int id, uint8_t bit, bool set_on) {
        for (int i = 0; i < n_unique; ++i) {
            if (uniq[i] == id) {
                if (set_on) new_m[i] |= bit;
                else new_m[i] &= static_cast<uint8_t>(~bit);
                return;
            }
        }
    };

    const uint8_t b_uv = kDirBit[dir_uv];
    const uint8_t b_vu = kDirBit[opposite_dir(static_cast<Direction>(dir_uv))];
    const uint8_t b_xy = kDirBit[dir_xy];
    const uint8_t b_yx = kDirBit[opposite_dir(static_cast<Direction>(dir_xy))];

    apply_bit(u, b_uv, true);
    apply_bit(v, b_vu, true);
    apply_bit(x, b_xy, false);
    apply_bit(y, b_yx, false);

    int delta = 0;
    for (int i = 0; i < n_unique; ++i) {
        delta += mega_local_turns(new_m[i]) - mega_local_turns(old_m[i]);
    }
    return delta;
}

// Rooted-tree parent pointers for fast fundamental cycle extraction.
struct RootedTree {
    std::vector<int> parent;
    std::vector<int> depth;
    std::vector<uint8_t> parent_dir; // Direction from node -> parent

    void build(const CoarseGrid& cg) {
        const size_t n = cg.cell_count();
        parent.assign(n, -1);
        depth.assign(n, 0);
        parent_dir.assign(n, 0);

        const int root = cg.index(cg.start_mr, cg.start_mc);
        std::vector<int> stack;
        stack.reserve(n);
        stack.push_back(root);
        parent[static_cast<size_t>(root)] = root;

        while (!stack.empty()) {
            const int u = stack.back();
            stack.pop_back();
            const int ur = u / cg.mega_cols;
            const int uc = u % cg.mega_cols;
            const uint8_t mask = cg.tree_adj[static_cast<size_t>(u)];
            for (int d = 0; d < 4; ++d) {
                if (!(mask & kDirBit[d])) continue;
                const int vr = ur + kDr[d];
                const int vc = uc + kDc[d];
                const int v = cg.index(vr, vc);
                if (parent[static_cast<size_t>(v)] != -1) continue;
                parent[static_cast<size_t>(v)] = u;
                depth[static_cast<size_t>(v)] = depth[static_cast<size_t>(u)] + 1;
                parent_dir[static_cast<size_t>(v)] = static_cast<uint8_t>(opposite_dir(static_cast<Direction>(d)));
                stack.push_back(v);
            }
        }
    }
};

// Rebuild parent/depth/parent_dir after each accepted swap to keep LCA traversal consistent.
// Candidate evaluation reads the existing arrays in O(cycle_length).
struct CandidateEdge {
    int u;
    int v;
    uint8_t dir; // E or S so each non-tree edge is listed exactly once
};

bool find_best_swap_for_edge(const CoarseGrid& cg, const RootedTree& rt,
                             const CandidateEdge& cand,
                             size_t& eval_counter,
                             int& out_best_delta,
                             TreeEdgeRef& out_rem) {
    out_best_delta = 0;
    int a = cand.u;
    int b = cand.v;

    // Walk up from deeper node to LCA, inspecting every edge on the fundamental cycle.
    while (rt.depth[static_cast<size_t>(a)] > rt.depth[static_cast<size_t>(b)]) {
        const int p = rt.parent[static_cast<size_t>(a)];
        const uint8_t d = rt.parent_dir[static_cast<size_t>(a)];
        ++eval_counter;
        const int delta = swap_turn_delta(cg.tree_adj, cand.u, cand.v, cand.dir, a, p, d);
        if (delta < out_best_delta) {
            out_best_delta = delta;
            out_rem = TreeEdgeRef{a, p, d};
        }
        a = p;
    }
    while (rt.depth[static_cast<size_t>(b)] > rt.depth[static_cast<size_t>(a)]) {
        const int p = rt.parent[static_cast<size_t>(b)];
        const uint8_t d = rt.parent_dir[static_cast<size_t>(b)];
        ++eval_counter;
        const int delta = swap_turn_delta(cg.tree_adj, cand.u, cand.v, cand.dir, b, p, d);
        if (delta < out_best_delta) {
            out_best_delta = delta;
            out_rem = TreeEdgeRef{b, p, d};
        }
        b = p;
    }
    while (a != b) {
        const int pa = rt.parent[static_cast<size_t>(a)];
        const uint8_t da = rt.parent_dir[static_cast<size_t>(a)];
        ++eval_counter;
        const int delta_a = swap_turn_delta(cg.tree_adj, cand.u, cand.v, cand.dir, a, pa, da);
        if (delta_a < out_best_delta) {
            out_best_delta = delta_a;
            out_rem = TreeEdgeRef{a, pa, da};
        }
        a = pa;

        const int pb = rt.parent[static_cast<size_t>(b)];
        const uint8_t db = rt.parent_dir[static_cast<size_t>(b)];
        ++eval_counter;
        const int delta_b = swap_turn_delta(cg.tree_adj, cand.u, cand.v, cand.dir, b, pb, db);
        if (delta_b < out_best_delta) {
            out_best_delta = delta_b;
            out_rem = TreeEdgeRef{b, pb, db};
        }
        b = pb;
    }

    return out_best_delta < 0;
}

} // namespace

StcOptResult run_stc_opt(const Grid& grid, const Cell& start, const StcOptOptions& options) {
    StcOptResult res;
    res.coverage.algorithm = "STC-Opt";

    const auto t0 = std::chrono::steady_clock::now();

    CoarseGrid cg = build_coarse_grid(grid, start, res.stats);
    const auto t_coarse = std::chrono::steady_clock::now();
    res.opt.profile.coarse_build_ms = std::chrono::duration<double, std::milli>(t_coarse - t0).count();

    if (!grid.is_free(start)) {
        res.coverage.note = "start cell is out of bounds or blocked";
        return res;
    }
    if (!cg.is_free(cg.start_mr, cg.start_mc)) {
        res.coverage.note = "start 2x2 mega-cell is partially occupied or outside coarse grid";
        return res;
    }

    // 1. Choose initial spanning tree (multi-start biased initialization or single strategy).
    std::vector<StcTreeStrategy> init_strategies;
    if (options.try_multi_init) {
        init_strategies = {
            StcTreeStrategy::AUTO_STRAIGHT,
            StcTreeStrategy::HORIZONTAL_BIAS,
            StcTreeStrategy::VERTICAL_BIAS,
            StcTreeStrategy::DFS,
            StcTreeStrategy::BFS
        };
    } else {
        init_strategies = {options.base_strategy};
    }

    CoarseGrid best_cg = cg;
    size_t best_turns = static_cast<size_t>(-1);
    size_t total_nodes_expanded = 0;

    for (StcTreeStrategy s : init_strategies) {
        CoarseGrid trial = cg;
        const size_t visited = build_spanning_tree(trial, s, options.tie_break_seed);
        total_nodes_expanded += trial.nodes_expanded;
        if (visited == 0) continue;
        const size_t turns = compute_formula_turns(trial, nullptr);
        if (turns < best_turns) {
            best_turns = turns;
            best_cg = std::move(trial);
            res.opt.chosen_init_strategy = s;
        }
    }

    cg = std::move(best_cg);
    res.opt.initial_turns = best_turns;
    const auto t_init = std::chrono::steady_clock::now();
    res.opt.profile.init_search_ms = std::chrono::duration<double, std::milli>(t_init - t_coarse).count();

    // 2. Collect all reachable grid edges once for fast non-tree candidate iteration.
    std::vector<CandidateEdge> all_edges;
    all_edges.reserve(cg.cell_count() * 2);
    for (int mr = 0; mr < cg.mega_rows; ++mr) {
        for (int mc = 0; mc < cg.mega_cols; ++mc) {
            const int u = cg.index(mr, mc);
            if (!cg.reachable[static_cast<size_t>(u)]) continue;
            if (mc + 1 < cg.mega_cols) {
                const int v = cg.index(mr, mc + 1);
                if (cg.reachable[static_cast<size_t>(v)]) {
                    all_edges.push_back(CandidateEdge{u, v, DIR_E});
                }
            }
            if (mr + 1 < cg.mega_rows) {
                const int v = cg.index(mr + 1, mc);
                if (cg.reachable[static_cast<size_t>(v)]) {
                    all_edges.push_back(CandidateEdge{u, v, DIR_S});
                }
            }
        }
    }

    // 3. Fundamental-cycle single-edge swap local search (first-improvement per edge).
    RootedTree rt;
    rt.build(cg);

    for (int pass = 0; pass < options.max_passes; ++pass) {
        bool improved_this_pass = false;
        ++res.opt.passes_run;

        for (const CandidateEdge& cand : all_edges) {
            // Skip edges already in the spanning tree.
            if (cg.tree_adj[static_cast<size_t>(cand.u)] & kDirBit[cand.dir]) {
                continue;
            }
            int best_delta = 0;
            TreeEdgeRef rem;
            if (find_best_swap_for_edge(cg, rt, cand, res.opt.swaps_evaluated, best_delta, rem)) {
                // Apply swap: remove rem, add cand.
                cg.tree_adj[static_cast<size_t>(rem.u)] &= static_cast<uint8_t>(~kDirBit[rem.dir_uv]);
                cg.tree_adj[static_cast<size_t>(rem.v)] &=
                    static_cast<uint8_t>(~kDirBit[opposite_dir(static_cast<Direction>(rem.dir_uv))]);

                cg.tree_adj[static_cast<size_t>(cand.u)] |= kDirBit[cand.dir];
                cg.tree_adj[static_cast<size_t>(cand.v)] |=
                    kDirBit[opposite_dir(static_cast<Direction>(cand.dir))];

                rt.build(cg);
                ++res.opt.swaps_accepted;
                ++total_nodes_expanded;
                improved_this_pass = true;
            }
        }
        if (!improved_this_pass) {
            break;
        }
    }

    const auto t_ls = std::chrono::steady_clock::now();
    res.opt.profile.local_search_ms = std::chrono::duration<double, std::milli>(t_ls - t_init).count();

    res.opt.final_turns = compute_formula_turns(cg, &res.stats);
    if (res.opt.initial_turns >= res.opt.final_turns) {
        res.opt.turns_saved = res.opt.initial_turns - res.opt.final_turns;
    }
    res.opt.turn_reduction_pct = (res.opt.initial_turns > 0)
                                     ? (100.0 * static_cast<double>(res.opt.turns_saved) /
                                        static_cast<double>(res.opt.initial_turns))
                                     : 0.0;

    res.coverage.path = trace_stc_path(cg, start, options.order, options.return_to_start);

    const auto t1 = std::chrono::steady_clock::now();
    res.opt.profile.path_trace_ms = std::chrono::duration<double, std::milli>(t1 - t_ls).count();
    res.coverage.runtime_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    res.coverage.nodes_expanded = total_nodes_expanded;
    res.coverage.peak_memory_bytes =
        cg.mega_free.capacity() * sizeof(uint8_t) +
        cg.reachable.capacity() * sizeof(uint8_t) +
        cg.tree_adj.capacity() * sizeof(uint8_t) +
        all_edges.capacity() * sizeof(CandidateEdge) +
        rt.parent.capacity() * sizeof(int) +
        rt.depth.capacity() * sizeof(int) +
        rt.parent_dir.capacity() * sizeof(uint8_t) +
        res.coverage.path.capacity() * sizeof(Cell);

    // Verify exact path turn count matches our degree-mask theorem and coverage is valid.
    const size_t actual_turns = count_turns(res.coverage.path, options.return_to_start);
    const bool turns_match = (!options.return_to_start) || (actual_turns == res.stats.formula_turns);
    res.stats.verified_single_visit =
        turns_match && (res.coverage.path.size() == res.stats.visited_mega_cells * 4 + (options.return_to_start ? 1 : 0));
    res.coverage.success = (res.stats.visited_mega_cells > 0 && res.stats.verified_single_visit);
    if (!res.coverage.success) {
        res.coverage.note = "STC-Opt invariant check failed";
    }
    return res;
}

CoverageResult plan_stc_opt(const Grid& grid, const Cell& start, const StcOptOptions& options) {
    return run_stc_opt(grid, start, options).coverage;
}

size_t solve_exact_min_turns_stc(const Grid& grid, const Cell& start,
                                 size_t* out_trees_explored,
                                 bool* out_proven_optimal,
                                 size_t node_limit) {
    StcStats st;
    CoarseGrid cg = build_coarse_grid(grid, start, st);
    if (!grid.is_free(start) || !cg.is_free(cg.start_mr, cg.start_mc)) {
        if (out_trees_explored) *out_trees_explored = 0;
        if (out_proven_optimal) *out_proven_optimal = false;
        return 0;
    }
    const size_t n_vis = build_spanning_tree(cg, StcTreeStrategy::AUTO_STRAIGHT, 0);
    if (n_vis == 0) {
        if (out_trees_explored) *out_trees_explored = 0;
        if (out_proven_optimal) *out_proven_optimal = false;
        return 0;
    }
    if (n_vis == 1) {
        if (out_trees_explored) *out_trees_explored = 1;
        if (out_proven_optimal) *out_proven_optimal = true;
        return 4;
    }

    // Compact vertex indices for the reachable component.
    std::vector<int> vid(cg.cell_count(), -1);
    int V = 0;
    for (size_t i = 0; i < cg.cell_count(); ++i) {
        if (cg.reachable[i]) vid[i] = V++;
    }
    struct Edge {
        int u, v;
        uint8_t du, dv;
    };
    std::vector<Edge> edges;
    std::vector<uint8_t> max_possible_mask(static_cast<size_t>(V), 0);
    for (int mr = 0; mr < cg.mega_rows; ++mr) {
        for (int mc = 0; mc < cg.mega_cols; ++mc) {
            const int u = vid[static_cast<size_t>(cg.index(mr, mc))];
            if (u < 0) continue;
            if (mc + 1 < cg.mega_cols) {
                const int v = vid[static_cast<size_t>(cg.index(mr, mc + 1))];
                if (v >= 0) {
                    edges.push_back(Edge{u, v, kDirBit[DIR_E], kDirBit[DIR_W]});
                    max_possible_mask[static_cast<size_t>(u)] |= kDirBit[DIR_E];
                    max_possible_mask[static_cast<size_t>(v)] |= kDirBit[DIR_W];
                }
            }
            if (mr + 1 < cg.mega_rows) {
                const int v = vid[static_cast<size_t>(cg.index(mr + 1, mc))];
                if (v >= 0) {
                    edges.push_back(Edge{u, v, kDirBit[DIR_S], kDirBit[DIR_N]});
                    max_possible_mask[static_cast<size_t>(u)] |= kDirBit[DIR_S];
                    max_possible_mask[static_cast<size_t>(v)] |= kDirBit[DIR_N];
                }
            }
        }
    }

    // Tight initial upper bound from STC-Opt.
    StcOptResult init_opt = run_stc_opt(grid, start);
    int best_turns = static_cast<int>(init_opt.stats.formula_turns);

    // Precompute best achievable local turns for every (current_mask, remaining_avail_mask).
    // Uses a 16x16 lookup table (only 256 entries) so lower-bound pruning is O(1) per vertex!
    std::array<std::array<int, 16>, 16> min_turns_tbl{};
    for (int cur = 0; cur < 16; ++cur) {
        for (int rem = 0; rem < 16; ++rem) {
            int mn = 4;
            for (int add = rem; ; add = (add - 1) & rem) {
                const int m = cur | add;
                // Every vertex in a spanning tree with V>=2 has degree >= 1.
                if (m != 0) {
                    const int t = mega_local_turns(static_cast<uint8_t>(m));
                    if (t < mn) mn = t;
                }
                if (add == 0) break;
            }
            min_turns_tbl[static_cast<size_t>(cur)][static_cast<size_t>(rem)] = mn;
        }
    }

    const int E = static_cast<int>(edges.size());
    const int need_edges = V - 1;
    std::vector<uint8_t> cur_mask(static_cast<size_t>(V), 0);
    std::vector<uint8_t> rem_mask = max_possible_mask;
    std::vector<int> uf_parent(static_cast<size_t>(V));
    for (int i = 0; i < V; ++i) uf_parent[static_cast<size_t>(i)] = i;

    // Update rem_mask incrementally on backtracking instead of precomputing suffix arrays.
    auto uf_find = [&](int x) {
        while (uf_parent[static_cast<size_t>(x)] != x) {
            x = uf_parent[static_cast<size_t>(x)];
        }
        return x;
    };

    size_t explored = 0;
    bool hit_limit = false;

    auto lower_bound = [&]() noexcept -> int {
        int lb = 0;
        for (int i = 0; i < V; ++i) {
            lb += min_turns_tbl[cur_mask[static_cast<size_t>(i)]][rem_mask[static_cast<size_t>(i)]];
            if (lb >= best_turns) return lb;
        }
        return lb;
    };

    auto dfs = [&](auto&& self, int eidx, int chosen) -> void {
        if (hit_limit) return;
        if (chosen == need_edges) {
            ++explored;
            int total = 0;
            for (int i = 0; i < V; ++i) {
                total += mega_local_turns(cur_mask[static_cast<size_t>(i)]);
            }
            if (total < best_turns) {
                best_turns = total;
            }
            return;
        }
        if (E - eidx < need_edges - chosen) return;
        if (++explored > node_limit) {
            hit_limit = true;
            return;
        }
        // Check that no vertex is left isolated with zero incident & zero remaining edges.
        for (int i = 0; i < V; ++i) {
            if (cur_mask[static_cast<size_t>(i)] == 0 && rem_mask[static_cast<size_t>(i)] == 0) {
                return;
            }
        }
        if (lower_bound() >= best_turns) return;

        const Edge& ed = edges[static_cast<size_t>(eidx)];
        rem_mask[static_cast<size_t>(ed.u)] &= static_cast<uint8_t>(~ed.du);
        rem_mask[static_cast<size_t>(ed.v)] &= static_cast<uint8_t>(~ed.dv);

        // Branch 1: include edge (if it doesn't form a cycle).
        const int ru = uf_find(ed.u);
        const int rv = uf_find(ed.v);
        if (ru != rv) {
            uf_parent[static_cast<size_t>(rv)] = ru;
            cur_mask[static_cast<size_t>(ed.u)] |= ed.du;
            cur_mask[static_cast<size_t>(ed.v)] |= ed.dv;
            self(self, eidx + 1, chosen + 1);
            cur_mask[static_cast<size_t>(ed.u)] &= static_cast<uint8_t>(~ed.du);
            cur_mask[static_cast<size_t>(ed.v)] &= static_cast<uint8_t>(~ed.dv);
            uf_parent[static_cast<size_t>(rv)] = rv;
        }

        // Branch 2: exclude edge.
        self(self, eidx + 1, chosen);

        rem_mask[static_cast<size_t>(ed.u)] |= ed.du;
        rem_mask[static_cast<size_t>(ed.v)] |= ed.dv;
    };

    dfs(dfs, 0, 0);

    if (out_trees_explored) *out_trees_explored = explored;
    if (out_proven_optimal) *out_proven_optimal = !hit_limit;
    return static_cast<size_t>(best_turns);
}

} // namespace ccpp
