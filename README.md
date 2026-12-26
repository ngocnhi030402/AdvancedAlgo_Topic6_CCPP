# AdvancedAlgo_Topic6_CCPP

Grid-based complete coverage path planning: visit every free cell of a grid map with few steps and few turns.

| Algorithm | Code | Based on |
|---|---|---|
| `stc` | `stc.cpp` | Gabriely & Rimon 2001. Skips 2 × 2 blocks that touch an obstacle |
| `stc_opt` | `stc_opt.cpp` | idea of TMSTC\* (Lu et al. 2023): a spanning tree with fewer turns |
| `wavefront` | `wavefront.cpp` | distance transform of Zelinsky et al. 1993 |
| `wavefront_opt` | `wavefront.cpp` | the same, but goes straight on whenever it can |
| `ba_star` | `ba_star.cpp` | Viet et al. 2013, as published. Can stop before everything is covered |
| `ba_star_opt` | `ba_star.cpp` | the same with shorter ways back and fewer turns, and covers everything |
| `naive_dfs` | `planners.cpp` | baseline: depth-first search that walks back when stuck |

## Build and test

Needs a C++17 compiler and CMake. The first build downloads GoogleTest.

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Without Ninja: `-G "MinGW Makefiles"` on Windows, no `-G` on Linux and macOS.

## Try an algorithm on a map

```bash
./build/demo stc maps/dev/room-32-32-4.map      # ./build/demo alone lists all algorithms
./build/demo stc maps/dev/room-32-32-4.map 2    # the same map, every cell split into 2 x 2 cells
./build/demo stc maps/dev/room-32-32-4.map 2 path.csv    # also write the path, to draw or animate it
```

It draws the map (`x` = missed cell), checks the path and prints the metrics below.

## How algorithms are compared

Same map, same start cell, and one function, `measure()` in `planners.h`, for every algorithm:

| Metric | Definition |
|---|---|
| Coverage | visited cells / cells reachable from the start, in % |
| Steps | moves to a neighbouring cell, until the last new cell is covered |
| Turns | total change of heading / 90°: a 90° turn = 1, a U-turn = 2 |
| Overlap | repeated visits / visited cells, in % |
| Time | steps + 2 × turns |

- The path ends at the last new cell. STC returns to its start and the others do not, so the way
  back is not counted for anyone.
- STC skips every 2 × 2 block that touches an obstacle: with 1-cell doors it covers 0.6 % of
  `room-32-32-4`. A short path that skips cells is not a good path, so steps, turns and time are
  compared at scale 2, where STC covers 100 % too, and only on maps that everyone covers completely.
  The original maps compare coverage.
- Every algorithm is deterministic and runs until it is done, without a time limit. So a run is not
  repeated with other seeds: the samples are the maps, with 10 start cells each. "A is better than B"
  needs a Wilcoxon signed-rank test over the maps.
- One turn = 2 steps is an assumption: with the robot of TMSTC\* (Lu et al. 2023: 0.5 m/s, 0.6 m/s²,
  0.8 rad/s, 0.5 m cells) a 90° turn takes as long as 1.4 to 2.8 steps.

## Change or add an algorithm

- The demo, `test_contract` and the benchmark run every algorithm listed in `src/planners.cpp`. A new
  algorithm or variant needs one line there and nothing else.
- The rules for the returned path are in `include/ccpp/planners.h`; `test_contract` checks them. For one
  algorithm only: `./build/test_contract --gtest_filter="*/wavefront*"`.
- Develop and tune on `maps/dev/`, never on `maps/benchmark/` (`maps/README.md`).

## Benchmark of all algorithms

```bash
./build/run_experiments          # 1 to 2 minutes, writes results/benchmark/*.csv
pip install -r requirements.txt  # numpy, pandas, scipy, matplotlib
python scripts/summarize.py      # prints the main table, writes the tables and figures of the report
python scripts/draw_examples.py  # pictures for the report: paths, maps
```

`summarize.py` also lists the numbers in the text of the report that no longer match its tables; the remarks
around them must be read again.

| Experiment | Question | Maps |
|---|---|---|
| `cost` | Who needs fewer steps, turns, time? (main result) | 26 maps at scale 2, 10 start cells each |
| `coverage` | How much of the original maps is covered? | the same 26 maps as they are |
| `resolution` | What changes with larger or smaller cells? | 5 of these maps (room, maze) at scales 0.5, 1, 2, 3, 4 |
| `optimal` | How far from the exact optimum? | 13 maps of at most 16 cells |
| `scaling` | How do runtime and memory grow? | 3 maps, up to 1 million cells |

Maps, seeds and scales are set in `experiments/config.txt`. Run only some of the experiments with
`./build/run_experiments cost optimal`. The 26 maps are never used to develop
or tune an algorithm (`maps/README.md`).

## Reproduce the STC results

This overwrites the files in `results/`. Only the runtimes differ from one computer to another.
Exact reproduction of the synthetic maps uses **`g++ 13.2.0`** (MinGW-W64 `x86_64-ucrt-posix-seh`, `libstdc++`, C++17, Release); other standard libraries (e.g. Clang `libc++`) implement `std::uniform_*_distribution` differently and may generate slightly different synthetic maps for the same seed.
Note: `bench_stc` evaluates a complementary STC suite (`maps/movingai/` native crops, `floorplan_office_*.map`, and 2 × 2-aligned synthetic maps) separate from the shared 26-map benchmark (`maps/benchmark/`).

```bash
./build/bench_stc results maps
python scripts/plot_stc_results.py results
python scripts/animate_stc.py results          # animated paths (GIF)
```

## Reproduce the Wavefront results

This overwrites `results/wavefront_*`. Only the runtimes differ from one computer to another.

```bash
./build/bench_wavefront results maps
python scripts/plot_wavefront_results.py results    # tables (wavefront_summary.md) and figures of the report
```

## Reproduce the BA\* results

This overwrites `results/ba_star_ablation.csv` and `results/ba_star_scaling.csv`, and prints their averages.
Only the runtimes differ from one computer to another.

```bash
./build/bench_ba_star
./build/ba_star_demo_paths               # the paths to animate
python scripts/plot_ba_star_results.py   # runtime, phases and turns (PNG)
python scripts/animate_ba_star.py        # animated paths (GIF)
```
