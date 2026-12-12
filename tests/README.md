# resort_test: testing and tuning the resort analysis

`resort_test` runs the resort analysis (Phase 3 bases, Phase 4 summits, Phase 5 runs) and the skiers (Phase 6) without the Kinect, the
projector or a window. It runs on two kinds of terrain:

- **Synthetic terrains**: shapes built in code (a cone, two piles, a ridge, ...), each designed to test one thing.
- **Saved grids**: real sand, saved from the app with **Shift+G**. Replaying one gives exactly the bases, summits
  and runs the app had, because the analysis is deterministic.

That second kind is what makes tuning practical: save the sand once, then try parameter values against it as many
times as you like, at the desk, without rebuilding the sand.

## Build and run

Run everything from the project root (paths below are relative to it).

```sh
cmake --build build                      # builds the app (SandSlope) and resort_test
./build/resort_test choose cone          # one command on one terrain
```

Each check prints `PASS` or `FAIL`, and the last line says `all checks passed` or how many failed. The exit code is
the number of failures, so `0` means everything passed. Running it with no arguments prints the usage.

### The full suite

Run this after every parameter or code change, to catch anything that broke on the synthetic terrains:

```sh
./build/resort_test all
```

It runs every command below and prints one line for each, `ok` or `FAIL`, with the message of every check that
failed underneath. The maps and tables are hidden; to see them, run that command on its own:

```text
resort_test all: every command (to see one in full, run it on its own)
  ok    terrain runs
  ...
  FAIL  choose all: 1 check(s) failed
          FAIL  no run visits a cell twice
(17 commands, 4.6 s)
```

## Commands

Every command that takes a terrain name also takes the path of a saved grid (see below). `all` runs every terrain
the command applies to.

| Command | What it shows |
|---|---|
| `all` | Every command below, one `ok` / `FAIL` line each (see [the full suite](#the-full-suite)). |
| `terrain <name>` | The terrain as a height map. For run terrains and saved grids, also its bases and summits. `terrain runs` shows every run terrain. |
| `drainage <name>` | Phase 3: which camp each cell's sand drains to (the flood from the camps), and each camp's score. |
| `bases` | Phase 3: choosing one or two bases from the camps, the hysteresis that stops a base flickering, the stickiness that keeps a camp in place, and the near-miss base (a camp that isn't a base; N in the Resort view). |
| `camps <name>` | Phase 3: the base camps, the lowest flat 80 mm disk and the lowest one 250 mm from it. |
| `summits <name>` | Phase 4: every summit candidate with its height, relief and why it was kept or rejected. |
| `merge` | Phase 4: the rules for merging nearby summits, on hand-made cases. |
| `disk` | Phase 4: the circular neighborhoods the summit search uses. |
| `search <name>` | Phase 5: which base every cell's run would reach, and which cells reach none. |
| `rawruns <name>` | Phase 5: every start around each summit and its raw run (length, base, climb, heading). |
| `choose <name>` | Phase 5: which runs are kept and why (same face, overlap, cap), with a map of the kept runs. |
| `choose rules` | Phase 5: the choosing rules on hand-made runs. |
| `smooth <name>` | Phase 5: each chosen run smoothed (points, lengths, climb, how far it moved, fallback), and a plot of raw against smoothed runs in `build/smooth_<name>.svg`. |
| `grade <name>` | Phase 5: the finished runs, gentlest first, with their steepest 5 cm stretch, grade, and how long Phase 5 took. |
| `grade rules` | Phase 5: steepness and the thirds-by-rank grading on hand-made runs. |
| `smooth rules` | Phase 5: the smoothing pieces (bilinear height, downsampling, Chaikin, even resampling) on hand-made lines. |
| `sample [<name>]` | Phase 6: sampling a run at a distance along it (point, direction, sideways direction), on a straight line and on the terrain's real runs (`cone` if none given). |
| `motion` | Phase 6: skiers moving by frame time (the same distance at any frame rate), and the carve: how far each skier swings off its run, and a trace of one carve. |
| `spawn` | Phase 6: seeding new runs, spawn timing, the fade in and arrival fade, 60 s on the cone (the count settles, nobody passes the base), and the per-run and total caps. |
| `rebuild` | Phase 6: what a rebuild does to skiers: the run-matching rules, identical sand (every skier carried over, nothing moves), a changed pile (skiers on a vanished run fade with it; new runs are seeded), and two rebuilds in a row. |
| `sprites` | Phase 6: the skier images prepared for the GPU: same-size layers with a transparent border, 4x nearest upscale, premultiplied alpha, and the right way up (with one layer printed as text). |
| `gridfile` | Saving and reading back a grid file. |
| `change [<before> <after>]` | When the analysis rebuilds: noise, fingerprints and a dig. With two saved grids, how far the sand moved between them and whether that rebuilds. |
| `pq`, `grid`, `slope` | Shared helpers: the priority queue, neighbors, the slope measure. |
| `labels`, `paths` | Orientation checks for the map printers. |

### Synthetic terrains

| Name | What it's for |
|---|---|
| `flat` | No relief at all: no bases, no summits, no runs. |
| `cone` | One cone in the middle, two bases. The plain case. |
| `ridge` | A long ridge: runs must go down both sides. |
| `crater` | A ring with a bowl inside: the lowest ground, but too steep for a camp. |
| `bump` | A small bump, too low to be a summit. |
| `piles20`, `piles10` | Two piles 200 mm and 100 mm apart: two summits, or one after merging. |
| `plateau` | A cone with its top cut flat. |
| `edgepile` | A pile against the wall. |
| `shoulder` | A cone with a lump on its flank, which should merge into the tip. |
| `steepgentle` | A steep pile and a gentle pile, side by side. |
| `cliffcone` | A cone with a vertical cut: runs must go around it. |
| `pitcone` | A cone with a dent that holds water: runs can't climb out of it. |
| `lipcone` | A cone with the sand rising toward every wall, like the real box: the camps must still land on the base sand. |
| `valley` | Piles against the left and right walls with a shallow basin between them: the base camp belongs in the middle. |

## Reading the maps

The maps are drawn the same way up as the projection: the top line is the top edge of the projected image, and the
left column is its left edge. Each character covers 2 × 4 grid cells (about 9 × 19 mm), so the 160 × 128 grid
prints as 80 × 32.

- **Height:** the characters `" .:-=+*#%@"` go from lowest to highest. The line under the map gives the range and
  how many mm each step is.
- **Markers** drawn over the heights:
  - `1`, `2`: base camps (the disks)
  - `^`: summits
  - `A`–`F`: runs from summit 1, one letter per start slot (slot 0 heads east, then counterclockwise every 60°);
    `a`–`f` summit 2, `G`–`L` summit 3
- **In `search`:** `A` / `B` mark cells whose run reaches base 1 / 2, and `.` marks cells that reach no base.

Positions in the text are grid cells `(i, j)`: `i` from 0 (left) to 159, `j` from 0 (bottom) to 127. A cell is
about 4.7 mm square, so cell (100, 50) is about (473, 236) mm from the bottom-left corner.

## Tuning on real sand

### 1. Save the sand you want to tune against

In the app:

1. Build the sand and step away. The analysis only rebuilds once the sand has been still for a moment; the log
   prints a `── Rebuild: terrain version N` block when it does.
2. Press **R** to see the bases, summits and runs on the sand, and check the log lines that came with it.
3. If something looks wrong, press **Shift+G**. The log prints where the grid was saved and the command to replay it:

   ```text
   Saved terrain grid (version 4077) to .../tests/grids/grid_20261210-222648_v4077.txt
     replay: ./build/resort_test choose .../tests/grids/grid_20261210-222648_v4077.txt
   ```

Saves go to `tests/grids/`, which git ignores: save freely and delete old ones whenever you like. Take a photo of
the sand too, so you can remember later which hill was which.

### 2. Replay it and find the cause

Start with `terrain` for the overview, then the command for the phase that looks wrong:

```sh
G=tests/grids/grid_20261210-222648_v4077.txt
./build/resort_test terrain $G     # bases and summits on a height map
./build/resort_test summits $G     # every summit candidate, and why it was kept or rejected
./build/resort_test search $G      # which cells can reach which base
./build/resort_test rawruns $G     # every start and its run
./build/resort_test choose $G      # which runs were kept, and why the others weren't
```

### 3. Change one value and compare

Parameters live in [`src/analysis/params.hpp`](../src/analysis/params.hpp), each with a comment saying what it does
and why it has its value. The ones marked *tunable* are meant to be adjusted against real sand.

Save the output before and after the change, and diff them:

```sh
./build/resort_test choose $G > /tmp/before.txt
# edit params.hpp
cmake --build build
./build/resort_test choose $G > /tmp/after.txt
diff /tmp/before.txt /tmp/after.txt
```

Change **one value at a time**, so you know which change did what. Try it on every saved grid you have, not just
the one that prompted it: a value that fixes one sandbox can break another.

### 4. Check that nothing else broke

Run [the full suite](#the-full-suite). The synthetic terrains were each designed around the current values, so a
`FAIL` after a tuning change means one of two things: the change broke something it shouldn't have, or the test's
expectation was tied to the old value and needs updating. The failing check's message says what it expected.

Then try the new value in the app on real sand.

### 5. Keep a grid as a permanent test (optional)

A saved grid that shows a case worth protecting can become a named test terrain:

1. Copy it into `tests/data/` with a descriptive name, e.g. `tests/data/realpit.txt`. Unlike `tests/grids/`,
   `tests/data/` is committed.
2. Add the name to `synth::byName` in [`support/synth_terrain.cpp`](support/synth_terrain.cpp), loading the file
   from `PROJECT_DIR "tests/data/..."` (so `resort_test` finds it from any folder).
3. Add it to `RUN_TERRAINS` in [`support/test_support.cpp`](support/test_support.cpp), and add checks for what it
   should show to the matching command in `suites/`.

The `phase5-runs-to-both-bases` branch does this for `realpit` (real sand with a pit by the wall), if you want an
example to copy.

## What to adjust for common problems

| What you see | Where to look | What to try |
|---|---|---|
| No base at all | `bases` or `terrain <grid>`: are there summits, and camps? | No summits means no resort (see the summit rows). No camps means no 80 mm disk is flat enough: raise `kCampMaxReliefMm` |
| Only one base where you expected two | `bases`: each camp's drainage score | `kBaseOnRatio` (how much of the best camp's drainage another camp needs); `kCampSeparationMm` (how far apart the two camps must be) |
| A base on a slope or in a hole | `camps <grid>`: the camp's relief | Lower `kCampMaxReliefMm` (how flat a camp must be) |
| A hill you expected isn't a summit | `summits`: its `relief` and why it was rejected | `kSummitMinReliefMm` (minimum relief). Wide hills score low, because relief only looks `kSummitReliefRadiusMm` (150 mm) around. |
| One hill gives two summits | `summits`: the merged list and distances | `kSummitMergeRadiusMm` (keep it under 200 mm, or `piles20` loses a summit) |
| A pile has few runs, or many cells unreached | `search`: the `.` cells; `rawruns`: starts with no run | `kMaxRunSlopeDeg` (steepest step a run may take); `kMaxClimbMm` (how much a run may rise over sand noise) |
| Runs wander far around a pile | `rawruns`: run length against the straight-line distance | Lower `kSteepPenalty` (how much steep ground costs) |
| Runs drop straight down every slope | `rawruns` | Raise `kSteepPenalty`: runs cut across slopes instead, and get longer and gentler |
| A run's fall line is well under 80 mm | `rawruns`: the `(fall line)` cell count | Noise or a dip stopped it; usually leave it, unless it happens on most runs |
| Two runs look like one wide run | `choose`: the overlapping pairs | `kMaxRunOverlap` and `kRunStripWidthMm` (when two runs count as painted over each other) |

## Writing new checks

Checks call the production functions and test what they return: a test never re-implements the rule it is
checking. Each suite file under `suites/` covers one area (`base_tests`, `summit_tests`, `run_tests`, ...) and is
declared in `suites/suites.hpp`; `resort_test.cpp` only picks the command. See the comment at the top of
[`resort_test.cpp`](resort_test.cpp) for the full command list.
