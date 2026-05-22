# BasinSearch Experiment Protocol

This document defines the planned experiments for validating the mechanisms of the final BasinSearch configuration.

The final BasinSearch parameter set is:

```bash
-alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 \
-low_margin 1.015 \
-basin_start_dev 0.0 \
-basin_diversity 0.9 \
-basin_candidates 7 \
-noise_lb 0.96 -noise_ub 1.08 \
-basin_idle 17 \
-his_len 3604 \
-max_attempts 372
```

For each cloned repository, use the same build procedure:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ln -sf build/Run Run
```

## Experiment 0: Normal Budget vs 10x Budget

### Purpose

This experiment studies whether the BasinSearch mechanism becomes more active when the computational budget is increased. The key question is whether 10x budget leads to more completed cycles, more ALNS-generated promising basins, more LAHC intensification, and more follower evaluations.

### Repository Folders

```bash
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp00-budget-normal
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp00-budget-10x
```

### Normal Budget Command

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

### 10x Budget Command

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -exp 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

## Experiment 1: Full BasinSearch vs LAHC-only

### Purpose

This experiment tests whether the basin mechanism provides value beyond a strong LAHC baseline. It compares the full BasinSearch algorithm against LAHC with the same LAHC-related parameters.

### Repository Folders

```bash
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp01-full-basinsearch
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp01-lahc-only
```

### Full BasinSearch Command

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

### LAHC-only Command

```bash
srun ./Run -alg lahc -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -noise_lb 0.96 -noise_ub 1.08 -his_len 3604 -max_attempts 372
```

## Experiment 2: No-ALNS-Candidate Ablation

### Purpose

This experiment tests whether the ALNS stage is useful for generating promising basin candidates. Setting `basin_idle=0` makes the ALNS stage effectively inactive, so each cycle is mainly driven by restart and LAHC intensification.

### Repository Folders

```bash
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp02-baseline-alns-candidate
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp02-no-alns-candidate
```

### Baseline Command

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

### No-ALNS-Candidate Command

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 0 -his_len 3604 -max_attempts 372
```

## Experiment 3: No-Diversity Ablation

### Purpose

This experiment tests whether the explored-basin archive and diversity-based candidate selection are useful. Setting `basin_diversity=0.0` effectively disables the diversity preference because candidates will almost never satisfy the condition required to be selected as diverse. The algorithm therefore falls back to selecting the best candidate in the pool.

### Repository Folders

```bash
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp03-baseline-diversity
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp03-no-diversity
```

### Baseline Diversity Command

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

### No-Diversity Command

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.0 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

## Experiment 4: Candidate Pool Size Ablation

### Purpose

This experiment studies whether the promising candidate pool size affects BasinSearch performance. A pool size of 1 removes most of the selection flexibility, while larger pools give the diversity mechanism more candidate basins to choose from.

### Repository Folders

```bash
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp04-basin-candidates-1
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp04-basin-candidates-3
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp04-basin-candidates-7
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp04-basin-candidates-15
```

### Commands

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 1 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 3 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 15 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

## Experiment 5: ALNS/LAHC Budget Allocation

### Purpose

This experiment studies how `basin_idle` controls the balance between ALNS exploration and LAHC intensification. Smaller values give ALNS less time to generate candidates, while larger values allocate more budget to ALNS before entering LAHC.

### Repository Folders

```bash
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp05-basin-idle-0
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp05-basin-idle-6
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp05-basin-idle-17
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp05-basin-idle-45
```

### Commands

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 0 -his_len 3604 -max_attempts 372
```

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 6 -his_len 3604 -max_attempts 372
```

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 45 -his_len 3604 -max_attempts 372
```

## Experiment 6: Diversity Threshold Sensitivity

### Purpose

This experiment studies how the diversity threshold affects basin selection. Lower thresholds impose a stricter diversity requirement, while higher thresholds make it easier for candidates to be accepted as diverse. The main focus is the relationship between diversity threshold, selected candidate similarity, candidate selection mode, and final solution quality.

### Repository Folders

```bash
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp06-basin-diversity-0.75
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp06-basin-diversity-0.85
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp06-basin-diversity-0.90
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp06-basin-diversity-0.95
```

### Commands

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.75 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.85 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.90 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.95 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

## Experiment 7: No-LAHC Intensification Ablation

### Purpose

This experiment tests whether ALNS-generated basin candidates can produce strong bilevel solutions without the LAHC intensification stage. The no-LAHC variant keeps ALNS candidate generation, diversity-based candidate selection, and follower evaluation, but replaces LAHC basin deepening with a direct bilevel evaluation of the selected candidate. This helps separate the role of ALNS as a basin generator from the role of LAHC as a basin intensifier.

### Repository Folders

```bash
git clone -b main git@github.com:KingQino/E-CVRP-Learning.git exp07-full-basinsearch
git clone -b codex/no-lahc-intensification-ablation git@github.com:KingQino/E-CVRP-Learning.git exp07-no-lahc-intensification
```

### Full BasinSearch Command

```bash
srun ./Run -alg basinsearch -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

### No-LAHC Intensification Command

```bash
srun ./Run -alg basinsearch_no_lahc -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372
```

## Experiment 8: TwoStageAlns IRACE Configuration

### Purpose

This experiment runs the TwoStageAlns baseline using the parameter configuration tuned by IRACE. It provides an additional algorithmic reference point against the final BasinSearch configuration and the mechanism ablations above.

### Repository Folder

```bash
git clone -b codex/no-lahc-intensification-ablation git@github.com:KingQino/E-CVRP-Learning.git exp08-two-stage-alns-irace
```

### Command

```bash
srun ./Run -alg two_stage_alns -ins "$CASE" -log 1 -stp 0 -mth 1 --tsa_random_seed 1 --tsa_min_destroy_abs 5 --tsa_max_destroy_abs 150 --tsa_start_dev 0.012 --tsa_decay 0.9762 --tsa_score_acc 2 --tsa_score_imp 3 --tsa_score_best 11 --tsa_min_destroy_ratio 0.0523 --tsa_max_destroy_ratio 0.3598 --tsa_geo_bias 6.1626 --tsa_hist_bias 3.5529 --tsa_repair_bias 2.3558
```

## Analysis Metrics

When the full `stats` folders are available, analyze the following metrics for every experiment:

```text
final best lower objective
mean, best, worst, and standard deviation over 10 runs
number of completed cycles
number of cycle_summary.csv rows
alns_total_iters
lahc_total_iters
follower_run_calls
follower_refine time
candidate_selected mode: best_upper, diverse, fallback_front
archive_similarity
selected candidate upper cost
basin best upper cost
basin best lower cost
evols.<instance>.csv convergence curve
```

The key point in the final analysis is to explain not only whether BasinSearch improves the final objective, but also how the mechanism works: ALNS generates promising basins, the candidate pool preserves multiple options, the explored-basin archive encourages diverse basin selection, LAHC intensifies the selected basin, and the follower records improvements in the complete lower-level solution.
