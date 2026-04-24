# BasinSearch Follow-up Ablation Study (`BS-A11` to `BS-A14`)

This document defines a second-stage ablation suite for the current `BasinSearch` framework.
It is intended to be used **after** merging the findings of:

- `BS-A3-NoDualDescent`
- `BS-A5-AlwaysRandom`

into the main codebase.

In other words, the baseline for this follow-up study is **not** the original BasinSearch from `A1` to `A10`.
The baseline here is the **current broker framework**:

- random restart only
- no post-selection greedy descent
- no post-repair sweep descent in ALNS

## Scope

- Algorithm: `BasinSearch`
- Baseline branch: `BS-Base-A3A5`
- Budget regimes:
  - `Normal`: `-stp 0 -exp 0`
  - `10x`: `-stp 0 -exp 1`
- Multithreading: enabled (`-mth 1`)
- Logging: enabled (`-log 1`)
- All non-targeted parameters remain fixed

## Baseline Configuration

Use the same parameter configuration under both budget regimes, changing only `-exp`.

### Normal budget

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 \
  -low_margin 1.015 -noise_lb 0.96 -noise_ub 1.08 \
  -basin_start_dev 0.0167 -basin_diversity 0.9 \
  -basin_candidates 7 -basin_idle 17 -his_len 3604 -max_attempts 372
```

### 10x budget

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -exp 1 \
  -low_margin 1.015 -noise_lb 0.96 -noise_ub 1.08 \
  -basin_start_dev 0.0167 -basin_diversity 0.9 \
  -basin_candidates 7 -basin_idle 17 -his_len 3604 -max_attempts 372
```

## Experimental Protocol

To keep the follow-up ablation comparable across variants:

1. Use the same instance set for all variants.
2. Use the same random seeds for all variants.
3. Compare each variant under both `Normal` and `10x` budgets.
4. Keep all non-targeted parameters identical.
5. Report mean, standard deviation, and relative gap per instance.
6. Report win/tie/loss counts against the current baseline.

Recommended repeated-run setup:

- 10 runs per instance
- Seeds: `0, 1, ..., 9`

## Core Interpretation Rule

These follow-up experiments are designed to answer:

`Is this component worth keeping under a fixed budget?`

So if a variant improves the final result, that should be interpreted as:

`The removed component did not justify the budget it consumed under this stopping rule.`

This matters especially for:

- `BS-A11-NoRestartSweep`
- `BS-A12-NoBootstrapGreedy`
- `BS-A13-NoOnlineFollower`

because each of them can free substantial search effort for other stages.

## Follow-up Ablation Matrix

| ID | Branch Name | Variant Name | Exact Change | Main Target |
|---|---|---|---|---|
| `BS-A11` | `BS-A11-NoRestartSweep` | No Restart Sweep | Remove `leader->sweep_descent(seed_solution)` from `prepare_random_seed()` | Restart-side pre-ALNS intensification |
| `BS-A12` | `BS-A12-NoBootstrapGreedy` | No Bootstrap Greedy | Remove `run_profiled_greedy_descent(current.get())` from `run_bootstrap_cycle()` | First-cycle bootstrap intensification |
| `BS-A13` | `BS-A13-NoOnlineFollower` | No Online Follower | Disable LAHC-time follower triggering; only perform a final lower-level solve on `global_best_upper` at the end | Online bilevel coupling |
| `BS-A14` | `BS-A14-NoAcceptanceDeviation` | No Acceptance Deviation | Make ALNS accept only strict stage-best improvements; disable record-deviation slack | Exploration-oriented ALNS acceptance |

## Precise Variant Definitions

### `BS-A11-NoRestartSweep`

Current baseline behavior:

1. construct a random restart seed
2. apply one sweep descent
3. enter the ALNS stage

This variant removes Step 2 only.

Implementation point:

- [`prepare_random_seed()`](/Users/yhq/Desktop/AI-Code/b-LAHC/src/basin_search.cpp:327)

Question answered:

`Should restart remain a cheap basin jump, or does a quick local clean-up already pay for itself?`

Expected interpretation:

- If `BS-A11` is better under `Normal`, restart sweep is likely too expensive in tight budgets.
- If baseline catches up under `10x`, restart sweep may still be structurally useful once budget pressure is reduced.

### `BS-A12-NoBootstrapGreedy`

Current baseline behavior:

1. construct the initial seed
2. run one bootstrap greedy descent
3. skip ALNS in cycle 1
4. enter LAHC intensification

This variant removes Step 2 only.

Implementation point:

- [`run_bootstrap_cycle()`](/Users/yhq/Desktop/AI-Code/b-LAHC/src/basin_search.cpp:206)

Question answered:

`Is the first cycle over-intensified, or is that initial greedy polish essential for the rest of the search?`

Expected interpretation:

- If `BS-A12` is better in `Normal`, the first cycle is probably too heavy.
- If baseline remains stronger in `10x`, bootstrap greedy likely helps stabilize the first basin before the long search begins.

### `BS-A13-NoOnlineFollower`

Current baseline behavior:

- during LAHC, follower evaluation is triggered online when:
  - a move is accepted, and
  - the upper cost is sufficiently close to the current best according to `low_opt_trigger_margin`

This variant changes the bilevel interaction as follows:

1. keep the upper-level framework unchanged:
   - restart
   - ALNS
   - candidate selection
   - LAHC
2. disable the online LAHC-time call:
   - `run_follower_and_update(current.get())`
3. do not update `global_best_lower` during the search
4. at the end of the run, perform one final lower-level solve on a copy of `global_best_upper`
5. return the lower cost of that final refined/evaluated upper-level incumbent

Implementation point:

- online trigger in [`run_lahc_stage()`](/Users/yhq/Desktop/AI-Code/b-LAHC/src/basin_search.cpp:1160)

Question answered:

`Does online bilevel coupling really matter, or is a two-stage solve (upper first, lower once at the end) already enough?`

Expected interpretation:

- If `BS-A13` stays close to baseline, online lower-level coupling may be too expensive relative to its contribution.
- If `BS-A13` degrades clearly, online follower information is a core part of the framework rather than a secondary refinement.

## Important implementation note for `BS-A13`

For a clean comparison, this variant should **not** simply skip follower calls and still return `global_best_lower`, because that would leave the run with an uninformative lower incumbent.

Instead, the final solution should be derived from `global_best_upper`:

- if `-refine 1`: run `follower->refine(...)`
- if `-refine 0`: run `follower->run_with_variables(...)`

This keeps the comparison faithful to the intended question:

`online lower-level coupling vs final offline lower-level solve`

### `BS-A14-NoAcceptanceDeviation`

Current baseline behavior:

- ALNS always accepts a strict stage-best improvement
- ALNS may also accept a slightly worse candidate if its normalized gap stays below the current `acceptance_deviation()`

This variant removes the second rule entirely.

Implementation points:

- [`acceptance_deviation()`](/Users/yhq/Desktop/AI-Code/b-LAHC/src/basin_search.cpp:745)
- [`should_accept()`](/Users/yhq/Desktop/AI-Code/b-LAHC/src/basin_search.cpp:758)

Recommended implementation:

```cpp
bool BasinSearch::should_accept(const double candidate_upper) const {
    return candidate_upper < stage_best_upper_cost - EPSILON;
}
```

Question answered:

`Does BasinSearch genuinely benefit from an exploration-oriented acceptance rule, or is strict improvement-only acceptance sufficient?`

Expected interpretation:

- If `BS-A14` gets worse, the deviation-based acceptance is doing real exploratory work.
- If `BS-A14` gets better, the current slack may be too permissive and may be wasting budget inside weak basins.

## Recommended Naming Convention

| ID | Branch Name |
|---|---|
| `BS-A11` | `BS-A11-NoRestartSweep` |
| `BS-A12` | `BS-A12-NoBootstrapGreedy` |
| `BS-A13` | `BS-A13-NoOnlineFollower` |
| `BS-A14` | `BS-A14-NoAcceptanceDeviation` |

## Recommended Reporting Layout

For each variant under both budgets, report:

1. mean gap over all instances
2. instance-wise win/tie/loss against baseline
3. per-instance mean gap differences
4. an explanation of whether the removed component was:
   - beneficial in tight budgets
   - beneficial only in long budgets
   - consistently unnecessary
   - consistently important

For `BS-A13`, it is especially useful to discuss:

- whether online lower-level feedback improves basin choice
- whether final offline refinement is enough to recover lower-level quality
- whether the answer changes between `Normal` and `10x` budgets
