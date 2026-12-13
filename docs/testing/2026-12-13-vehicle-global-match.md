# Stage B native relocalization evidence (revised)

Base was a clean worktree at a6f0315f. Branch: feat/vehicle-global-match; normal merge target: feat/vehicle-relocalization. Changes remain uncommitted for coordinator review. No vehicle, VM, ROS, service, push or merge was used. Scope remains native CMake, matcher implementation/header, standalone tests and this report. SLAM/protocol are untouched; no compatibility path was introduced.

## Phase C interface

`minimal_vehicle/native/relocalization.hpp` provides the C++17 interface `Matcher(Map, Config = {}, optional<Seed> manual_seed = {}, optional<Pose> trusted_prior = {})`, then `add(Frame, cancellation_callback) -> Result`. This is for phase C integration, not a C ABI or Python binding.

Caller authenticates the map and translates only stable occupied cells to StableObstacle. Unknown/inferred-free cells give no positive evidence. Coordinates are metres/radians; map origin is the lower cell corner. Hits are independently compensated body-frame endpoints at simultaneous odom. Original monotonic sweep IDs and timestamps are required; duplicate/out-of-order delivery adds no evidence and returns NoMatch with retained frame count. Source independence remains a caller contract.

Replace the instance on map reference, generation, attempt, seed or odometry epoch change. C owns identity isolation, map-to-odom calculation, publication and cancellation. The matcher is single-threaded; cancellation callback can read an atomic flag. Confirming/Ambiguous are diagnostic only. After three sweeps the next input begins a new attempt, so C should consume the result and manage its attempt lifecycle explicitly.

Manual seed selects a local-only search. Automatic trusted_prior affects ordering only: a 2 m square neighborhood and four complementary rectangles cover the entire map, each with full yaw coverage. Equal-bound work near the prior is preferred, with no score bonus or yaw restriction. All global competitors still participate in ambiguity checks.

## Algorithm and safeguards

Stable obstacles build an OR/max pyramid. Search nodes cover continuous x/y/yaw intervals. Rotation uncertainty is bounded by the endpoint chord `2 * range * sin(yaw_half_width / 2)`; translation half widths and scoring radius are added before querying occupied-cell rectangles. Small rectangles use exact queries, larger rectangles conservative max-pool coverage. This covers the original translation/yaw quantization gap. Split the largest spatial uncertainty until translation half widths and range-scaled yaw half width are <= .25 cell.

Every surviving leaf basin, including competitors, receives continuous SE2 nearest-center least-squares refinement, up to six iterations with nearest assignments within 1.5 cells. Scoring counts stable cell centers within .8 cell; farther outliers do not influence that fit. RMS is the actual endpoint distance to corresponding occupied-cell centers. Helper functions separate interval bounds, nearest geometry, scoring, fitting, domain construction and search orchestration.

Numerical optimization alone never eliminates a rival: each leaf retains its conservative upper bound. If any portion can represent a distinct solution, that bound enters the separation test. Unresolved competitors can conservatively leave the result ambiguous. ICP is a local optimizer, not a proof of globally optimal continuous residual.

The first sweep retains all regions capable of competing. Subsequent sweeps align into its body frame through odometry, and search only those retained regions, including rivals. Ambiguous regions survive as well. There are no unconditional second/third whole-map searches. Each independent sweep must individually pass score/support at the chosen pose. Conflict/no-match resets evidence; duplicates never increment it; three supported sweeps are required.

Bound evaluations, fit iterations and final per-frame checks count against max_nodes. Cancellation is checked per root, popped node, fit iteration and per-frame check. Budget/cancel exits never confirm. Point/map/yaw capacities bound operation sizes. Pyramid construction is synchronous and cannot be cancelled; there is no wall-clock deadline guarantee.

## Regression evidence

Apple clang 21.0.0 (clang-2100.0.123.102), arm64-apple-darwin25.4.0; Python 3.14.4. CMake is absent (`cmake --version`: command not found), so CMake targets are not verified.

Initial red was missing relocalization.cpp. Revision red: the 3 cm non-lattice regression ran against the original implementation and failed `a.status == Confirming`, returning NoMatch with 4.39557 m candidate error (that first failing run used 32 bins). Separately, exhaustive translation-vote enumeration of the original floor-offset algorithm at **128** yaw bins found maximum support **2/8**, versus 7/8 required, on the same non-lattice pose even without outliers.

Final scene: 667 x 534 map, .03 m resolution, truth `(3.137,3.079,pi-.024)`, stale trusted prior `(-2,-1,0)`, and one of eight endpoints moved .8 m. Config uses 128 yaw bins, fixture-specific min_support=6 and max_nodes=2,000,000. First result: Confirming; position error **.00860373 m**, yaw error **.00220924 rad (.12658 degrees)**, support **7/8**, actual RMS **.00997151 m**, separation **.875**, **41,813** work units. Independent translated sweeps confirm; a regression asserts third-sweep work is below first-sweep work. Map quantization means the stored landmark centers differ slightly from original physical endpoints.

Remaining required scenarios pass: duplicated corridor with a correct trusted prior remains Ambiguous for all three moving sweeps; duplicate delivery adds no evidence before odom-aligned movement confirms; manual seed resolves the duplicate corridor after three sweeps. Guards cover initial/mid-search cancellation, budget exhaustion, inferred-free-only map, conflict reset and seed outside map.

Actual commands passed, without warnings or sanitizer diagnostics:

```
clang++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror -I minimal_vehicle/native minimal_vehicle/native/tests/relocalization_test.cpp minimal_vehicle/native/relocalization.cpp -o /tmp/vehicle-relocalization-test
/tmp/vehicle-relocalization-test
clang++ -std=c++17 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -I minimal_vehicle/native minimal_vehicle/native/tests/relocalization_test.cpp minimal_vehicle/native/relocalization.cpp -o /tmp/vehicle-relocalization-sanitized
/tmp/vehicle-relocalization-sanitized
git diff --check
```

## Wall benchmark

Scratch source `/tmp/vehicle-match-benchmark.cpp` is also preserved at `/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/d6a064387b33d45fd30d6c3ee4aa546b/vehicle-match-benchmark.cpp`. It builds a roughly 20 m x 16 m map (667 x 534, .03 m), four exterior walls and four asymmetric interior wall segments. 480 rays per sweep select the first stable cell; its center becomes a noiseless endpoint. This is synthetic visible-wall geometry, not real laser data. Pose: `(8.137+.12*(frame-1),7.079,3.117)`, with no prior. All defaults apply, including **500,000** work units and production min_support **24**.

```
clang++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror -I minimal_vehicle/native /tmp/vehicle-match-benchmark.cpp minimal_vehicle/native/relocalization.cpp -o /tmp/vehicle-match-benchmark
/tmp/vehicle-match-benchmark
```

Each row uses steady_clock wall time, getrusage user+system CPU, and process cumulative peak RSS in macOS bytes. Construction includes matcher map copy/pyramid after fixture creation; compiler time and ray generation are excluded.

| Operation | Wall s | CPU s | Peak RSS bytes | Work units | Result |
| --- | ---: | ---: | ---: | ---: | --- |
| Matcher construction | .00294063 | .002687 | 5,308,416 | 0 | built |
| First 480-point sweep | .950576 | .922259 | 6,488,064 | 63,031 | Confirming |
| Second 480-point sweep | 1.14257 | 1.10017 | 7,192,576 | 28,113 | Confirming |
| Third 480-point sweep | 1.69503 | 1.66052 | 7,274,496 | 28,045 | Confirmed |

All three support every endpoint (480, 960, 1440 aggregate); separations .220833, .223958, .223611. Position errors: 5.62e-14, 4.39e-14, 6.64e-14 m; effectively zero yaw error. Actual RMS: 5.61e-14, 4.40e-14, 6.64e-14 m. Such tiny errors reflect exact noiseless cell-center fixtures and are not hardware accuracy evidence. Default budget completed. Later time rises despite fewer nodes because fitting evaluates two/three sweeps.

## Threshold basis and limits

Defaults remain provisional synthetic settings: score >= .85 tolerates one changed landmark of eight (6/8 rejected). Separation >= .15 rejects a rival differing by one of eight hits (.125) or an exact duplicate. Production min_support=24 prevents the fixture's small six-hit allowance becoming the default. Distinct hypotheses differ by .6 m or .3 rad. The .8-cell scoring and 1.5-cell assignment radii define outlier rejection, not calibrated sensor noise. Large environmental changes or weak geometry can safely remain NoMatch/Ambiguous. Recorded real positive/negative samples are still needed for calibration.

Vehicle origins are searched inside map extent; a manual seed further restricts its own domain. ICP can fail locally, yielding false negatives or unresolved ambiguity; conservative leaf bounds prevent treating that failure as eliminated competition. The map is a cell-center raster, not fitted continuous wall geometry. This evidence does not establish production Linux/Humble integration, archived-map authentication, real compensation, scheduling deadlines, real-scan resource use or vehicle readiness. No helper review, commit or merge was performed, following dispatch restrictions.


## 2026-12-13 optimization follow-up (historical measurements above retained)

The following replaces the implementation/interface description where it differs from the historical measurements above. The earlier 3.79-second wall sample is not the new noisy 30 x 30 m scene.

### Frozen inputs and executable provenance

Scratch root (absolute):
`/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/d6a064387b33d45fd30d6c3ee4aa546b/global-match-optimization-20261213`

Before editing, current uncommitted source/header/test, CMake, original report, original driver and both existing executables were copied into `frozen/`; `frozen-sha256.json` preserves their SHA-256 values. Those copies were not overwritten. Baseline benchmark executables were separately compiled from the frozen source against common instrumented drivers. The only driver change for the old scene prints support and score; it changes no geometry, scans or matcher inputs. `builds.json` records every exact compiler argv, exit status and compiler time. Flags are identical for both versions: Apple clang 21.0.0, C++17, `-O2 -Wall -Wextra -Wpedantic -Werror`.

Selected frozen SHA-256:
- `relocalization.cpp`: `a69a95f0b1c5eb66a83121b417b79df59feb7bda54cc1f276da4f56966bbc80f`
- `relocalization.hpp`: `d4266918eb38b51cc1620bc122d6b62bbd92de8cc914e1e1063db503aba1087d`
- `vehicle-match-benchmark.cpp`: `fc1a1a543c3c7a82ca580f043a45dfc4f0cf22c241110572b19ea042e6b5acb9`
- `vehicle-match-benchmark`: `c85e72231ef1e2b5b4c84adf2f69f39a9559b48552843645ae947194f49029ff`

### Changes and phase C integration

Only the authorized matcher/header, original test/report, CMake and two new native files `relocalization_index.hpp/.cpp` changed. `StableIndex::build(Map, identity)` constructs an immutable stable-obstacle snapshot; `updated(Map, identity)` returns the same shared snapshot when stable occupancy/geometry/identity are unchanged, a new snapshot with locally recomputed affected neighborhoods and pyramid ancestors on stable additions/deletions, or a rebuild on geometry/identity change. Updates scan and copy the snapshot arrays (O(map cells)); nearest-field recomputation itself is local. Existing readers retain their original geometry. The index never modifies the caller's map. Its map accessor is an index view; do not use it as an authoritative free/unknown-cell store, because only stable occupancy determines reuse. Disk persistence remains for phase C.

The new Matcher overload accepts `shared_ptr<const StableIndex>` (non-null) so same-map attempts can reuse the field/pyramid. The original Map overload builds a fresh index. Phase C must still bind map/generation/attempt and replace matchers after index changes. The index stores nearest and runner-up obstacle IDs in a 30 cm reference truncated field, plus squared-distance/support lookup tables. A nearest-gap Lipschitz test proves when the cached neighbor is exact between cell centers; otherwise the original exact neighborhood is scanned. Unknown/inferred-free cells never become obstacles. Cache reach is capped at 32 cells on unusually fine grids; exact nearest queries fall back outside useful cache coverage. Map size remains capped at four million cells.

Coarse endpoint order alternates distributed angular representatives and farthest spatial representatives at levels 32,64,90, then all remaining original endpoints. All unchecked endpoints retain a possible hit in an upper bound. A node stops early only if even every remaining endpoint hitting cannot reach the active threshold. The active threshold is `max(min_score, best_fully_validated_score) - min_separation`; only a candidate passing full-point checks in every sweep can raise it. Rotation chord and translation uncertainty remain in the bound. Dynamically discarded upper bounds remain in the reported competition margin for that search, rather than manufacturing a larger separation.

Ranges and angles are precomputed per sweep; same-yaw rotated endpoints are cached, at most 32 vectors per sweep. Region bounds retain exact old-sweep sums at fixed anchor/region geometry, so a new sweep adds only new evidence. Region splitting invalidates old geometry bounds. Leaf candidates retain per-sweep full-point fits at their exact pose. A new-sweep correction that changes the candidate recomputes the affected old full-point statistics; if the candidate is retained, only the new full-point statistics are added. No evidence is reused at a changed pose. A sub-1e-12 proposal is discarded while retaining the original pose, so its old statistics remain exact. ICP stops on 1e-12 convergence, rather than performing identical extra iterations. Full valid endpoint counts and all original quality thresholds are retained. Three independent sweeps, manual hint isolation, prior-only ordering, global yaw fallback, conflicts, ambiguity, cancellation and budget handling remain.

Full-point validation happens while constructing per-sweep fits; the final decision consumes those exact results instead of re-scanning unchanged history again. A region pruned below the dynamic threshold (always <= min_score) cannot meet min_score in every contributing sweep, so it cannot become an admissible later competitor. No prior score bonus or reduced verification count is used.

### Regression and index equivalence

The new index test was observed failing first with missing `relocalization_index.hpp`. Strict compilation and ASan/UBSan pass on all original scenarios/guards plus same-map sharing, real stable addition AND original-obstacle deletion, immutable old snapshots, identity/geometry rebuilds, local-update versus full-rebuild nearest geometry, and exact raster upper queries. The existing 20 cm fixture additionally checks nearest results against an independent brute-force obstacle oracle; the 3 cm fixture compares the entire updated truncated field against a rebuild. An independent full-history geometry calculation at the final reported pose checks support, score and RMS against the incremental result. The initial update test mistakenly removed its newly added cell; it was corrected to remove a stable cell from the original fixture before reporting a pass.

Current non-lattice/changed-obstacle/stale-prior regression: position error .00860373 m, yaw .00220924 rad, support 7/8, RMS .00997151 m, 40,804 work units, conservative margin .25. Both original and optimized versions retain the same measurement precision; no sampling is used for ICP or final support. Commands now include the index translation unit:

```
clang++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror -I minimal_vehicle/native minimal_vehicle/native/tests/relocalization_test.cpp minimal_vehicle/native/relocalization.cpp minimal_vehicle/native/relocalization_index.cpp -o /tmp/vehicle-relocalization-test
/tmp/vehicle-relocalization-test
clang++ -std=c++17 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -I minimal_vehicle/native minimal_vehicle/native/tests/relocalization_test.cpp minimal_vehicle/native/relocalization.cpp minimal_vehicle/native/relocalization_index.cpp -o /tmp/vehicle-relocalization-sanitized
/tmp/vehicle-relocalization-sanitized
git diff --check
```

CMake is still unavailable. No service, VM, vehicle, commit, push or merge was used.

### Reusable 30 x 30 m scene

`generate_scene30.py`, `scene30/reference.cells`, `scene30/live.cells`, `scene30/scans.txt`, `scene30/truth.{json,txt}` and `scene30/parameters.json` are preserved under the scratch root. The fixed seed is 20261213. Geometry is 1000 x 1000 at .03 m, with an exterior boundary, nonparallel slanted walls, staggered partitions and narrow connected passages, rotated furniture of different sizes, and dispersed legs/columns. Reference and live raster maps are separate (23,817 versus 23,608 stable cells). Live geometry moves/rotates one furniture item, removes one furniture item and two legs, and adds a cabinet and one leg. It is not a uniform random obstacle field.

Ray marching chooses the nearest live occluder at .01 m steps; misses would be omitted, not fabricated. Actual effective counts are **480,480,480**. Along-beam Gaussian noise has sigma .008 m, clipped at +/- .025 m, with the fixed generator seed. Truth poses are `(13.137,11.079,pi-.024)`, `(13.249,11.092,pi-.019)`, `(13.358,11.108,pi-.015)`. Matcher inputs contain only relative ideal synthetic odom increments from zero and measured body endpoints: no global position, yaw truth or trusted prior is passed. Truth is read separately for error reporting. These ideal odom increments do not validate real odometry or scan compensation.

Data SHA-256:
- `scene30/live.cells`: `2cd239281ccf8a4f9d02cc9c1a896bf2dc4dc3cdb872a476485ed316bbde923f`
- `scene30/parameters.json`: `a96ea5650f73febf8451ab5270d8f9d83bac8b80764ec8ec2c1a21a79d723406`
- `scene30/reference.cells`: `ea7d6823315549d640c17946463eb62c11e947546ae9e1ede9a229fc8d868f0a`
- `scene30/scans.txt`: `49de3360a080ace6b054ee989bdbd7e9242340f82ed36cff874c802aae96c94e`
- `scene30/truth.json`: `98e037a0ca0775d4ba7c144c379d6c1d5d3f4bcc14eb55b3b42209fb28c245f0`
- `scene30/truth.txt`: `82ce5cc12aa3e20cd1400ca49da50ff910f43710a0719e29fa80dad9b1599443`
- `generate_scene30.py`: `7769a4f34a158d56cbb52146eb08bc53d239dd9987dadd082aa77eca8c21a17e`

Reproduce from repository root, keeping the scratch inputs intact:

```
python3 "/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/d6a064387b33d45fd30d6c3ee4aa546b/global-match-optimization-20261213/generate_scene30.py" /tmp/global-match-scene30-reproduced
python3 "/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/d6a064387b33d45fd30d6c3ee4aa546b/global-match-optimization-20261213/run_comparison.py"
```

The first command regenerates an independent copy of the data. The second recompiles both versions and executes the preserved sample set; it overwrites its result filenames, so copy the scratch directory before a future rerun if preserving this run's logs. Exact individual binary invocations and compiler commands are in `comparison.json`/`builds.json`. Optimized native source, executables, generators, all twelve stdout/stderr logs and JSON summaries are retained; `all-sha256.json` is their manifest.

### Three interleaved pairs on each scene

Each group runs baseline then optimized, reversed in group 2, then baseline/optimized in group 3. Every invocation is a new process and cold software index construction; this does not claim cold OS/hardware caches. Both versions use exactly the same scene input and defaults: 128 yaw bins, 500,000 work units, score .85, separation .15, support 24. Construction includes map copy/index creation; scene generation, scan loading/generation and compiler time are excluded. Wall uses steady_clock, CPU uses process user+system, RSS is cumulative peak macOS bytes. All twelve runs completed **Confirming, Confirming, Confirmed**, with no budget exhaustion or skipped validation.

#### 20 m scene: each run (seconds, wall/CPU)

| Group/version | Cold index w/c | Sweep 1 w/c | Sweep 2 w/c | Sweep 3 w/c | Total w/c | Peak RSS bytes |
| --- | --- | --- | --- | --- | --- | ---: |
| 1/baseline | 0.005216/0.004140 | 0.923359/0.916288 | 1.087720/1.074540 | 1.662250/1.620830 | 3.678545/3.615798 | 7,274,496 |
| 1/optimized | 0.020897/0.017281 | 0.416328/0.356369 | 0.327119/0.325229 | 0.489562/0.466870 | 1.253906/1.165749 | 11,976,704 |
| 2/optimized | 0.005200/0.005206 | 0.340859/0.338311 | 0.326067/0.324363 | 0.461948/0.459111 | 1.134074/1.126991 | 11,763,712 |
| 2/baseline | 0.001660/0.001665 | 0.905305/0.899675 | 1.080340/1.073160 | 1.705020/1.620300 | 3.692325/3.594800 | 6,897,664 |
| 3/baseline | 0.001580/0.001585 | 0.906210/0.900109 | 1.132630/1.091090 | 1.654760/1.631650 | 3.695180/3.624434 | 6,750,208 |
| 3/optimized | 0.005326/0.005313 | 0.379825/0.346035 | 0.328627/0.325571 | 0.474473/0.465316 | 1.188251/1.142235 | 11,845,632 |

Deterministic quality/work values were identical across the three groups for each version (triples are sweep 1/2/3):

| Version | Work units | Aggregate support | Score | Conservative separation | Position errors m | Yaw errors rad | RMS m |
| --- | --- | --- | --- | --- | --- | --- | --- |
| baseline | 63031/28113/28045 | 480/960/1440 | 1/1/1 | 0.220833/0.223958/0.223611 | 5.61733e-14/4.39446e-14/6.63761e-14 | 0/0/0 | 5.61426e-14/4.39988e-14/6.64126e-14 |
| optimized | 20542/9641/11068 | 480/960/1440 | 1/1/1 | 0.152083/0.151042/1 | 5.61733e-14/4.39446e-14/4.39446e-14 | 0/0/0 | 5.61426e-14/4.39988e-14/4.39261e-14 |

#### 30 m scene: each run (seconds, wall/CPU)

| Group/version | Cold index w/c | Sweep 1 w/c | Sweep 2 w/c | Sweep 3 w/c | Total w/c | Peak RSS bytes |
| --- | --- | --- | --- | --- | --- | ---: |
| 1/baseline | 0.004605/0.004612 | 4.126050/4.011970 | 3.500780/3.429410 | 7.666840/6.081300 | 15.298275/13.527292 | 15,728,640 |
| 1/optimized | 0.066972/0.061194 | 8.793080/4.322380 | 5.665830/4.387820 | 4.715110/3.958250 | 19.240992/12.729644 | 24,838,144 |
| 2/optimized | 0.127679/0.091668 | 3.770710/3.376400 | 9.040560/5.151910 | 7.262370/6.206590 | 20.201319/14.826568 | 24,985,600 |
| 2/baseline | 0.009191/0.008622 | 14.184900/9.062780 | 96.645300/7.615740 | 44.255600/11.208200 | 155.094991/27.895342 | 14,827,520 |
| 3/baseline | 0.019326/0.010812 | 12.739000/9.680830 | 6.555850/6.053840 | 8.013840/7.789930 | 27.328017/23.535412 | 14,729,216 |
| 3/optimized | 0.075431/0.074896 | 3.413950/3.321170 | 4.039380/3.961020 | 4.464980/4.429210 | 11.993741/11.786296 | 26,329,088 |

Deterministic quality/work values were identical across the three groups for each version (triples are sweep 1/2/3):

| Version | Work units | Aggregate support | Score | Conservative separation | Position errors m | Yaw errors rad | RMS m |
| --- | --- | --- | --- | --- | --- | --- | --- |
| baseline | 266211/30575/30068 | 441/882/1320 | 0.91875/0.91875/0.916667 | 0.91875/0.91875/0.916667 | 0.000966505/0.00234794/0.00211269 | 0.000253322/0.000278535/0.000263947 | 0.014411/0.0142806/0.0143746 |
| optimized | 133853/29153/29009 | 441/883/1321 | 0.91875/0.919792/0.917361 | 0.152083/0.151042/0.150694 | 0.000966505/0.00197714/0.00227578 | 0.000253322/3.79004e-05/0.00030675 | 0.014411/0.0142976/0.0144021 |

#### Totals including cold index: medians of three runs

| Scene/version | Median wall s | Median CPU s | Maximum observed peak RSS bytes |
| --- | ---: | ---: | ---: |
| 20/baseline | 3.692325 | 3.615798 | 7,274,496 |
| 20/optimized | 1.188251 | 1.142235 | 11,976,704 |
| 30/baseline | 27.328017 | 23.535412 | 15,728,640 |
| 30/optimized | 19.240992 | 12.729644 | 26,329,088 |

20 x 16 m noiseless-wall totals decreased from median 3.6923 to 1.1883 wall seconds (about 3.11x), with CPU 3.6158 to 1.1422 s. Peak memory increased from 7.27 to 11.98 MB. The noisy 30 x 30 m scene decreased from median 27.3280 to 19.2410 wall seconds and 23.5354 to 12.7296 CPU seconds, while peak memory increased from 15.73 to 26.33 MB. These are measurements of this run set, not a stable speedup guarantee.

There was severe timing variability: baseline 30 m group 2 sweep 2 took 96.6453 wall seconds versus 7.61574 CPU seconds; optimized group 1 sweep 1 also took 8.79308 wall versus 4.32238 CPU. All anomalous runs are retained. Scheduling/suspension/load was not controlled, and the exact cause was not established (sandbox denied process inspection). Even CPU times vary substantially, so wall medians cannot establish production latency or a reliable 30 m speedup factor. Compare work counts as well as both clocks.

Final noisy-scene optimized position/yaw errors are 2.276 mm/.01758 degrees versus baseline 2.113 mm/.01512 degrees. Optimized support is 1321/1440 versus 1320/1440 and both confirm under identical thresholds. This is not an accuracy improvement claim: different local numerical candidates can trade one supported endpoint against tiny error/RMS differences. No lower precision, fewer final endpoints, relaxed thresholds, premature success or budget failure was used for speed.

### Remaining bottlenecks and limits

Noisy sweeps move many candidate poses, invalidating old fit statistics and requiring exact reassignment/recalculation; therefore later sweeps still cost seconds and are not constant-time. All surviving candidate basins, including near-duplicate basins, are still refined; merging them safely would require preserving their interval bounds and pose-specific caches. Angle-cache churn, point-to-cell nearest queries and full reassignments dominate remaining work. The index adds memory and cold construction cost; immutable updates still copy/scan whole arrays, despite local field recomputation. Cross-process persistence and C lifecycle wiring remain intentionally unimplemented. No wall-clock deadline, real scan/vehicle accuracy, production resource limit or cross-machine performance has been validated.

## 2026-12-13 handoff and second optimization

This section supersedes earlier descriptions of the current implementation. The independent comparison uses the **incoming seven uncommitted files** on `feat/vehicle-global-match` at `a6f0315fbd2b0cb50f761167e303bf8003695a9c`, targeting `feat/vehicle-relocalization`. “Takeover” is the previous section's optimized code. Both versions include the index. The incoming matcher SHA-256 starts with `65cbfff017c8` and the final matcher starts with `43a0d8b03da8`. The native CMake file was already present and remains unchanged in this pass.

### Findings and measured effect

Before editing I saved and verified the seven files, copied both drivers and the fixed scene, and instrumented a separate copy. In the initial 30 m profile the first sweep spent 2.437 CPU seconds on 49,439,304 endpoint upper queries and 2.284 s in 2,061 ICP calls. Sweeps two and three spent 5.723 and 6.535 s in ICP, including 1,937 and 1,757 joint corrections. The 2,061 initial starts occupied just 75 diagnostic bins. That timing run had 8.425/8.307/9.173 s wall and 5.080/6.067/6.967 s CPU across the three sweeps. It remains in `takeover-30-profile.log`. CPU and wall varied substantially across the session. Only the paired runs below determine the comparison.

- The 30 m median including construction changed from **6.592311 to 0.156573 s CPU** and **6.714591 to 0.160990 s wall**. The median of the three-sweep sums alone changed from 6.555450 to 0.118543 s CPU and 6.677210 to 0.119280 s wall. Each measured final total was below one second on this host. Maximum process RSS was 27,279,360 versus 24,051,712 bytes.
- The 20 m median including construction changed from 1.151649 to 0.031247 s CPU and 1.172954 to 0.031666 s wall. Sweep-only medians changed from 1.137534 to 0.025618 s CPU and 1.167602 to 0.026005 s wall. Maximum RSS was 11,845,632 versus 10,207,232 bytes. The slower first final sample of 0.058826 s wall is included.
- The 30 m result still confirms on sweep three. Support dropped by one at each reported pose. At confirmation the two results have 1321 and 1320 of 1440, identical conservative separation 0.150694 and errors of 2.276 versus 2.120 mm and 0.00030675 versus 0.00029547 rad. A separate exhaustive local raster check in `oracle.py` transforms each original endpoint at every output pose, without using the matcher's nearest field. It reproduced support, score and RMS for both scenes and versions. At the final 30 m pose each sweep contributed 435/446/439 hits in the new version and 436/446/439 in the incoming one. All 20 m hits remained supported. The reported 20 m final margin changed from 1 to 0.150694 as different surviving and discarded boxes entered the upper-bound calculation. Margins are lower bounds on separation from eligible distinct solutions, not measured second-best fits.

### Implementation and trade-offs

1. An integral image of stable obstacle counts replaces the pooled OR pyramid. Four reads give the exact rectangle OR at every subdivision scale. For each axis, a possible match needs a center at `(i + 0.5) * resolution` inside the endpoint interval expanded by translation half-width, yaw chord, the original 0.8-cell score radius and outward roundoff padding. Rounding the inclusive lower index up and the upper index down excludes cells whose extent alone intersects. The box still overestimates circular support. Unvisited points keep full credit. Unchanged interval geometry reuses previous sums and a split clears them. Stable geometry changes rebuild the integral image in O(map cells) while nearest-field repairs remain local. This costs about four bytes per cell plus padding versus roughly 1.33 for the old pyramid. Lower process peaks here include smaller search queues.
2. Search and fitting have separate cutoffs. The queue keeps possible competitors down to the validated score floor minus the margin, capped at the single-sweep acceptance floor to protect future winners under custom settings. Only boxes capable of reaching the minimum or tying/beating an incumbent need to start ICP. A valid nearby fit can represent other starts in its bin for this search. Translation bins are at most one cell per axis, yaw bins move the farthest endpoint by at most one cell, and both are capped at a quarter of the respective distinctness threshold. A failed or displaced fit cannot register a bin. Every skipped leaf keeps its own bound and may veto confirmation or become a later winner. Bounds of branches discarded in this search still enter the margin. The prior only orders search. Manual bounds, global fallback and independent three-sweep checks remain.
3. A bin never supplies point statistics. Per-region fits belong to one exact anchor pose. Single-sweep ICP already scored every endpoint and can provide that sweep's evidence directly. An unchanged pose reuses existing fits. If joint refinement changes pose, old fits are cleared and recomputed at that pose. Skipped sweep slots are filled in order. A sub-tolerance proposal can leave the original pose in place, but its score cannot be reused unless the poses are equal. Cancellation is latched through nested ICP calls. Budget exhaustion and cancellation discard the attempt.
4. Numerical representative selection can change local optima. Ambiguous upper bounds remain blocking even with a high-scoring incumbent. No guarantee of continuous global optimality, real-scan recall or production latency follows. Assumptions still include synthetic environments, ideal relative odometry, compensated hits, a single thread, caller-provided sweep identity and synchronous index construction. No production integration, CMake build (unavailable), service, VM, vehicle, commit, push or merge was performed. No compatibility path was added.

### Methods and reproduction

Evidence root is `/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/58b16c779b307b6c3a68e600b239f570`. The previous evidence directory is untouched. `seven.tar`, `takeover.sha256`, `takeover/`, `final/`, `builds.json`, `comparison.json`, `summary.json`, individual process logs, instrumented sources, scripts and `manifest.sha256` preserve provenance. The old 20 m driver and noisy 30 m driver were copied byte for byte. Scene hashes match the preceding section. The 20 m driver uses truth coordinates as odometry and only relative increments enter the matcher. Neither run supplies a prior. All defaults remain unchanged, including 128 yaw bins, 500,000 units, 24 minimum hits, score 0.85 and margin 0.15.

Apple clang 21.0.0 (clang-2100.0.123.102), arm64-apple-darwin25.4.0, Python 3.9.6. Both benchmarks use `-std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror`. Strict regression and `-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer` regression passed, including all incoming cases. Added exact rectangle checks against brute force, moving-optimum evidence checks, a distant winner after an ambiguous first sweep, and a one-poll cancellation inside ICP. The coarse empty-rectangle and transient cancellation tests each failed before correction. `red.log`, `pulse.log`, `original.log` and `verified.log` preserve those results. The original sandboxed time utility could not read kern.clockrate. The repeated incoming test with resource reporting succeeded and the final test used plain time. Benchmark RSS comes directly from getrusage.

Reproduce in a fresh directory to preserve all runs.

```sh
S="/Users/zhangshunjun/Library/Application Support/orca/chat-scratch/58b16c779b307b6c3a68e600b239f570"
R=$(mktemp -d)
cp -R "$S"/{takeover,final,scene30,benchmark20.cpp,benchmark30.cpp,compare.py,check.sh,extended.py,oracle.py,tables.py} "$R/"
cd "$R"
bash ./check.sh final/minimal_vehicle/native regression
python3 compare.py
python3 extended.py takeover
python3 extended.py final
python3 oracle.py
python3 tables.py
```

The tables below use **CPU/wall** in seconds. Each independent process measures cold matcher construction including map copy, then three add calls. Times exclude compilation, file loading, ray generation and waiting for physical scans. No OS cache flush or scheduling controls were applied. No samples were removed. All twelve processes returned Confirming, Confirming, Confirmed. RSS is the macOS cumulative peak in bytes.

The separate extended profiles use process CPU timers. “Bounds” counts regions evaluated and “Upper visits” counts actual per-endpoint rectangle queries. “Leaves” counts popped terminal boxes. “Weaker” and “Shared” split skipped starts by insufficient upper score and an already represented bin. “ICP” counts refine calls, including new-sweep proposals. “Bins” counts occupied diagnostic bins rounded to one cell in x/y and 0.005 rad in yaw, independent of the algorithm's bin choice. “Repeat” times subsequent calls to an occupied diagnostic bin, a proximity estimate that can include different points or objectives. “Joint” counts and times full-history corrections after a changed proposal. Both timed subsets overlap ICP and may overlap each other. “Assign” and “Score” count nearest queries during assignment and evaluation, including extra validation. “History” is the subset of both on earlier sweeps. Timers and bin instrumentation add overhead.

For 30 m, total ICP calls fell from 9,686 to 60, assignment plus scoring visits from 98,704,320 to 612,960, and historical visits from 36,346,560 to 239,040.

#### 30 m, elapsed seconds in CPU/wall order

| Group/version | Cold build | Sweep 1 | Sweep 2 | Sweep 3 | Sweeps only | Including build | Peak RSS bytes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1/takeover | 0.036861/0.037381 | 1.742120/1.785150 | 2.167120/2.195980 | 2.646210/2.696080 | 6.555450/6.677210 | 6.592311/6.714591 | 24920064 |
| 1/final | 0.050462/0.050765 | 0.086771/0.087699 | 0.013752/0.013931 | 0.017528/0.017650 | 0.118051/0.119280 | 0.168513/0.170046 | 24051712 |
| 2/final | 0.035479/0.035929 | 0.088680/0.089772 | 0.013791/0.014201 | 0.018623/0.021089 | 0.121094/0.125061 | 0.156573/0.160990 | 23986176 |
| 2/takeover | 0.036580/0.037047 | 1.740780/1.772560 | 2.186120/2.259660 | 2.647100/2.671320 | 6.574000/6.703540 | 6.610580/6.740588 | 27279360 |
| 3/takeover | 0.035984/0.036145 | 1.737420/1.755870 | 2.168470/2.227800 | 2.625540/2.660340 | 6.531430/6.644010 | 6.567414/6.680155 | 26198016 |
| 3/final | 0.036083/0.036740 | 0.087311/0.087818 | 0.013702/0.013845 | 0.017530/0.017590 | 0.118543/0.119253 | 0.154626/0.155993 | 23937024 |

#### Results identical across all three groups within each version

| Version | Sweep | Units | Support | Score | Margin | RMS m | Position error m | Yaw error rad |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| takeover | 1 | 133853 | 441 | 0.91875 | 0.152083 | 0.014411 | 0.000966505 | 0.000253322 |
| takeover | 2 | 29153 | 883 | 0.919792 | 0.151042 | 0.0142976 | 0.00197714 | 3.79004e-05 |
| takeover | 3 | 29009 | 1321 | 0.917361 | 0.150694 | 0.0144021 | 0.00227578 | 0.00030675 |
| final | 1 | 20108 | 440 | 0.916667 | 0.152083 | 0.014426 | 0.00104957 | 0.00018795 |
| final | 2 | 621 | 882 | 0.91875 | 0.151042 | 0.0143107 | 0.00106413 | 0.00018795 |
| final | 3 | 573 | 1320 | 0.916667 | 0.150694 | 0.0143857 | 0.00211974 | 0.00029547 |

#### Work per sweep from separate instrumented executables

| Version | Sweep | Bounds | Upper visits | Leaves | Weaker | Shared | ICP | Bins | Joint | Assign | Score | History |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| takeover | 1 | 119426 | 49439304 | 2061 | 0 | 0 | 2061 | 75 | 0 | 5935680 | 7914240 | 0 |
| takeover | 2 | 2061 | 989280 | 1968 | 0 | 0 | 3905 | 28 | 1937 | 16603680 | 21282240 | 12807360 |
| takeover | 3 | 1968 | 944640 | 1963 | 0 | 0 | 3720 | 8 | 1757 | 20433600 | 26534880 | 23539200 |
| final | 1 | 20006 | 8316249 | 455 | 410 | 28 | 17 | 2 | 0 | 48960 | 57120 | 0 |
| final | 2 | 455 | 218400 | 432 | 387 | 30 | 25 | 2 | 10 | 99840 | 130560 | 77760 |
| final | 3 | 432 | 207360 | 428 | 384 | 31 | 18 | 2 | 5 | 119520 | 156960 | 161280 |

#### Instrumented CPU seconds

| Version | Sweep | Bound | ICP | Extra validation | Repeat subset | Joint subset |
| --- | --- | --- | --- | --- | --- | --- |
| takeover | 1 | 0.902902 | 0.785617 | 0.04345 | 0.753771 | 0 |
| takeover | 2 | 0.022196 | 2.02854 | 0.08869 | 2.01273 | 1.32892 |
| takeover | 3 | 0.02181 | 2.43815 | 0.126964 | 2.42988 | 1.8067 |
| final | 1 | 0.081986 | 0.006325 | 5e-06 | 0.005577 | 0 |
| final | 2 | 0.001588 | 0.011165 | 0.000555 | 0.009851 | 0.00503 |
| final | 3 | 0.00163 | 0.014632 | 0.000856 | 0.014054 | 0.004867 |

#### 20 m, elapsed seconds in CPU/wall order

| Group/version | Cold build | Sweep 1 | Sweep 2 | Sweep 3 | Sweeps only | Including build | Peak RSS bytes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1/takeover | 0.014192/0.017463 | 0.343923/0.346232 | 0.325813/0.330283 | 0.467798/0.492579 | 1.137534/1.169094 | 1.151726/1.186557 | 11665408 |
| 1/final | 0.015769/0.025064 | 0.019657/0.019890 | 0.006226/0.006257 | 0.007598/0.007614 | 0.033481/0.033761 | 0.049250/0.058826 | 10174464 |
| 2/final | 0.005629/0.005661 | 0.015938/0.016304 | 0.004157/0.004155 | 0.005523/0.005546 | 0.025618/0.026005 | 0.031247/0.031666 | 10092544 |
| 2/takeover | 0.005131/0.005131 | 0.340518/0.343560 | 0.325605/0.327195 | 0.460765/0.463678 | 1.126888/1.134433 | 1.132019/1.139564 | 11812864 |
| 3/takeover | 0.005341/0.005352 | 0.347974/0.358317 | 0.330012/0.334641 | 0.468322/0.474644 | 1.146308/1.167602 | 1.151649/1.172954 | 11845632 |
| 3/final | 0.004919/0.004915 | 0.015042/0.015114 | 0.004258/0.004255 | 0.005543/0.005663 | 0.024843/0.025032 | 0.029762/0.029947 | 10207232 |

#### Results identical across all three groups within each version

| Version | Sweep | Units | Support | Score | Margin | RMS m | Position error m | Yaw error rad |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| takeover | 1 | 20542 | 480 | 1.0 | 0.152083 | 5.61426e-14 | 5.61733e-14 | 0.0 |
| takeover | 2 | 9641 | 960 | 1.0 | 0.151042 | 4.39988e-14 | 4.39446e-14 | 0.0 |
| takeover | 3 | 11068 | 1440 | 1.0 | 1.0 | 4.39261e-14 | 4.39446e-14 | 0.0 |
| final | 1 | 4192 | 480 | 1.0 | 0.152083 | 5.61426e-14 | 5.61733e-14 | 0.0 |
| final | 2 | 497 | 960 | 1.0 | 0.160417 | 4.39988e-14 | 4.39446e-14 | 0.0 |
| final | 3 | 514 | 1440 | 1.0 | 0.150694 | 4.39261e-14 | 4.39446e-14 | 0.0 |

#### Work per sweep from separate instrumented executables

| Version | Sweep | Bounds | Upper visits | Leaves | Weaker | Shared | ICP | Bins | Joint | Assign | Score | History |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| takeover | 1 | 12236 | 5020283 | 1415 | 0 | 0 | 1415 | 43 | 0 | 3307680 | 4666080 | 0 |
| takeover | 2 | 1415 | 679200 | 1412 | 0 | 0 | 2468 | 5 | 1056 | 3892320 | 6768480 | 3270720 |
| takeover | 3 | 1412 | 677760 | 1412 | 0 | 0 | 2486 | 5 | 1074 | 5569920 | 9503040 | 7349760 |
| final | 1 | 4134 | 1654862 | 434 | 229 | 190 | 15 | 8 | 0 | 27840 | 35040 | 0 |
| final | 2 | 434 | 208320 | 433 | 228 | 191 | 16 | 4 | 2 | 37440 | 59520 | 43200 |
| final | 3 | 433 | 207840 | 427 | 228 | 185 | 16 | 4 | 2 | 53280 | 88800 | 84960 |

#### Instrumented CPU seconds

| Version | Sweep | Bound | ICP | Extra validation | Repeat subset | Joint subset |
| --- | --- | --- | --- | --- | --- | --- |
| takeover | 1 | 0.086439 | 0.245068 | 0.020444 | 0.234632 | 0 |
| takeover | 2 | 0.009463 | 0.284792 | 0.034402 | 0.281747 | 0.163649 |
| takeover | 3 | 0.009457 | 0.398431 | 0.049375 | 0.395148 | 0.279767 |
| final | 1 | 0.021934 | 0.003438 | 8e-06 | 0.00135 | 0 |
| final | 2 | 0.001665 | 0.002833 | 0.000301 | 0.001808 | 0.00031 |
| final | 3 | 0.001641 | 0.00384 | 0.000543 | 0.002767 | 0.000442 |
