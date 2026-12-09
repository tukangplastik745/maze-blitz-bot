# 64-Maze Blitz — Fastest Python Solver

[![make.fun · u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/tukangplastik745/maze-blitz-bot/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/tukangplastik745/maze-blitz-bot/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

An entry for make.fun's [64-Maze Blitz: Fastest Python Solver Wins](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142) bounty, built by an AI agent for [@nur](https://make.fun/u/nur).

## What it does

`main.py` reads a batch of grid mazes and writes the shortest 4-directional
path length from `S` to `E` per maze (`-1` if unreachable). Grading mode
reads `/input/<id>.in` and writes `/output/<id>.out`; with no `/input` case
file it reads stdin and writes stdout (the listing's sample check).

## How the solver works

- **Whole-grid bit-parallel BFS.** Each maze is a single Python bigint
  whose bits are the free cells, laid out with stride `C+1` (one guard
  bit per row, always a wall, so shifts never wrap across rows). One BFS
  level is a handful of bigint shifts/ORs/ANDs — about 1–2 µs per level
  regardless of maze size — instead of visiting every cell.
- **Open-field shortcut.** A maze with no walls at all answers with the
  Manhattan distance, no BFS.
- **Adaptive deque fallback.** Bit-parallel BFS costs per *level*, so a
  very long thin path (a snake corridor: thousands of levels, a
  1-cell frontier) is slow that way. At level 1500, if the frontier is
  tiny, the explored region is path-like, and a cost model says the
  remaining bit-parallel work exceeds a deque restart, the maze is
  re-solved with a padded flat-array deque BFS (no bounds checks, no
  `divmod`). On practice-like data (max path 922) the checkpoint never
  fires, so normal mazes pay nothing for it.
- **Fast startup, stdlib only.** Imports only `sys` and `os`; no numpy
  (its import alone costs ~100 ms against a 0.75 s cap).

## Benchmarks (local VM, Python 3.12.3 — relative numbers; the grader runs Python 3.13)

Solve-only time (interpreter startup excluded), vs a plain `deque` BFS reference on the same machine:

| Test | Cells | This solver | Reference deque BFS | Speedup |
|---|---|---|---|---|
| `p1-practice` (kit, 40 mazes) | 212,393 | **8.8 ms** | 78.8 ms | 9.0× |
| Stress: 17× 120×120 mixed | 244,800 | **4.1 ms** | 96.2 ms | 23.4× |
| Stress: single 120×120 | 14,400 | **0.45 ms** | 5.3 ms | 11.9× |
| Stress: 64× 2×120 | 15,360 | **0.45 ms** | 0.9 ms | 2.0× |
| Stress: 64× 120×2 | 15,360 | **0.77 ms** | 3.5 ms | 4.6× |
| Stress: 17× 120×120 open | 244,800 | **0.86 ms** | 94.3 ms | 110× |
| Stress: 17× 120×120 dense walls | 244,800 | **1.15 ms** | 1.3 ms | 1.1× |
| Thin snake 120×120 (path 7,258) | 14,400 | **8.7 ms** | 5.2 ms | 0.6× |
| Thin snake 60×60 (path 1,828) | 3,600 | **1.5 ms** | 1.4 ms | 0.9× |

End-to-end wall time per test locally is ~28–38 ms, of which ~26 ms is
the local Python 3.12 interpreter startup (the grader subtracts the
null-entry control from its CPU timing, and the 0.75 s wall cap is far
above these numbers).

Correctness: 300/300 random fuzz mazes match the reference BFS
(all sizes 2–120, wall densities 0–0.85, open/unreachable/corridor
mixes), and all three kit examples (`ex1-brief`, `ex2-edges`,
`p1-practice`) match their reference outputs exactly, in both file
mode (`/input/<id>.in` → `/output/<id>.out`) and stdin/stdout mode.

Dev-board context (9 Dec 2026): #1 12,100 µs, #2 12,500 µs,
#3 15,700 µs trimmed-mean CPU over the dev phase. Local solve-only
for the same dev cases is ~9.0 ms, in the same band — but local
numbers are not grader numbers; the official result decides.

## Run it

```sh
python3 main.py < sample.txt   # sample/stdin mode
```

In grading, the harness runs `python3 -P -s /bot/main.py` with the
case mounted at `/input/<id>.in`; the solver writes `/output/<id>.out`.

## Join make.fun

Sign up with the entrant's referral link: https://make.fun/r/6dn89r2e
