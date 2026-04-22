# E-CVRP

- This project contains a specific algorithm implementation for solving Electric Capacitated Vehicle Routing Problem (E-CVRP).

- **b-LAHC** is evaluated on a widely used benchmark suite developed for the **IEEE WCCI-2020 Competition on Evolutionary Computation for the Electric Vehicle Routing Problem (EVRP)**.
  In total, **41 benchmark instances** are considered, including **17 original WCCI-2020 EVRP instances** [@mavrovouniotis2020techreport] and **24 additional instances from the extended benchmark suite** [@mavrovouniotis2020benchmark].

- Paper:

  > Our paper.

- **Table of Contents**

  1. [Usage](#Usage)
  2. [Architecture](#Architecture)
  3. [Algorithms](#Algorithms)
  4. [Experiments](#Experiments)
  5. [Script](#Script)
  6. [References](#References)
  7. [Licence](#Licence)



## Usage

1. Requirement

  - Compiler: GCC ≥ 7 or Clang ≥ 5 (C++17 support required)
  - Build tool: CMake ≥ 3.15
  - Dependency: OpenMP (for multithreading)
  - Optional: GoogleTest (for Debug mode testing)

2. Compile

   ```shell
   mkdir build && cd build
   cmake -DCMAKE_BUILD_TYPE=Release ..
   make
   ```

3. Run

   ```shell
   ./Run -alg basinsearch -ins E-n22-k4.evrp -log 1 -stp 0 -mth 1 -his_len 5723 -max_attempts 60 -low_margin 1.05 -noise_lb 0.95 -noise_ub 1.05 -basin_start_dev 0.0167 -basin_idle 50 -basin_candidates 5 -basin_guided_prob 0.80 -basin_diversity 0.85
   ```

   Parameters Instruction

   ```c++
   /* ===============================================================================*/
   Usage: ./Run [options]
   Options:
     -alg [enum]            : Algorithm name (e.g., Lahc, Shscs, BasinSearch)
     -ins [filename]        : Problem instance filename
     -log [0|1]             : Enable logging (default: 0)
     -stp [0|1]             : Stopping criteria, 0: max-evals, 1: max-time (default: 0)
     -mth [0|1]             : Enable multi-threading (default: 1)
     -exp [0|1]             : Activate experimental mode (default: 0)
     -seed [int]            : Random seed (default: 0)
     -his_len [int]         : LAHC history length (default: 5723)
     -max_attempts [int]    : max attempts (default: 60)
     -low_margin [double]   : margin is the best upper cost for lower optimisation, >= 1.0 (default: 1.05)
     -noise_lb [double]     : lower bound of noise range for history list value (default: 0.95)
     -noise_ub [double]     : upper bound of noise range for history list value (default: 1.05)
     -max_chain_len [int]   : LAHC maximum chain length for Luby sequence in SHCS (default: 1024)
     -basin_start_dev [double] : BasinSearch initial record-deviation gap (default: 0.0167)
     -basin_decay [double]  : BasinSearch adaptive-weight decay (default: 0.99)
     -basin_score_acc [double] : BasinSearch score for accepted solutions (default: 2.0)
     -basin_score_imp [double] : BasinSearch score for improving solutions (default: 4.0)
     -basin_score_best [double] : BasinSearch score for new best upper solutions (default: 10.0)
     -basin_min_destroy_ratio [double] : BasinSearch minimum relative destroy size (default: 0.10)
     -basin_max_destroy_ratio [double] : BasinSearch maximum relative destroy size (default: 0.40)
     -basin_min_destroy_abs [int] : BasinSearch minimum absolute destroy size (default: 10)
     -basin_max_destroy_abs [int] : BasinSearch maximum absolute destroy size (default: 50)
     -basin_geo_bias [double] : BasinSearch geo destroy bias (default: 5.0)
     -basin_hist_bias [double] : BasinSearch history destroy bias (default: 5.0)
     -basin_repair_bias [double] : BasinSearch randomized regret factor (default: 1.5)
     -basin_idle [int]      : BasinSearch exploration idle limit per cycle (default: 50)
     -basin_candidates [int]: BasinSearch promising basin candidates returned per cycle (default: 5)
     -basin_guided_prob [double] : BasinSearch guided restart probability (default: 0.80)
     -basin_diversity [double]   : BasinSearch incumbent-similarity threshold (default: 0.85)
     -basin_bootstrap_pool [int] : BasinSearch cycle-1 bootstrap screening pool size (default: adaptive by instance size, about 14-48)
     -basin_bootstrap_keep [int] : BasinSearch cycle-1 bootstrap shortlist size for full greedy descent (default: adaptive by instance size/pool)
     -basin_bootstrap_diversity [double] : BasinSearch bootstrap shortlist diversity threshold (default: adaptive by instance size, about 0.78-0.84)
   /* ===============================================================================*/
   ```

   Instance names `-ins`

   ```
   E-n22-k4.evrp
   E-n23-k3.evrp
   E-n30-k3.evrp
   E-n33-k4.evrp
   E-n51-k5.evrp
   E-n76-k7.evrp
   E-n101-k8.evrp
   X-n143-k7.evrp
   X-n214-k11.evrp
   X-n351-k40.evrp
   X-n459-k26.evrp
   X-n573-k30.evrp
   X-n685-k75.evrp
   X-n749-k98.evrp
   X-n819-k171.evrp
   X-n916-k207.evrp
   X-n1001-k43.evrp
   ```



## Architecture

- Data Handling Layer
  - `Case`: Stores **raw E-CVRP instance data**
  - `Preprocessor`: Computes **preprocessed data**, used in the optimisation process
  - `Individual`: Stores solutions (routes for vehicles)
  - `PartialSolution`: Stores partial solutions. This structure is specifically designed to coordinate the leader and follower, to avoid pass the whole solution (too expensive)
  - `CommandLine`: Parses **runtime parameters** (e.g., `-alg lahc`, `-ins E-n22-k4.evrp`, `-log 1`, `-his_len 5000`).
  - `Parameters`: parse arguments from command line to the parameters.
- Optimisation Layer

  - `Initializer`: Solution initialisation methods, split method for splitting the chromosome into multiple routes

  - `Leader`: Optimizes **route structures**, ensuring **vehicle capacity feasibility** but **ignores charging decisions**
    - `LeaderSingle`: Single-operator neighbourhood exploration
    - `LeaderSequential`: Sequential Heuristic Chain Sampling (SHCS)
  - `Follower`: Makes **charging decisions**, ensuring **route feasibility for electric vehicles** while maintaining the given path.
- Heuristic Algorithm Layer

  - `HeuristicInterface`: Abstract class defining the structure for **heuristic algorithms**, it holds the unified __stop critria__ for the algorithms.
  - `Lahc`: Bilevel late acceptance hill climbing
  - `BasinSearch`: Hybrid controller that uses short-budget adaptive ruin-and-recreate exploration for cross-basin search and LAHC for basin-level intensification
- Statistical Analysis Layer

  - `StatsInterface`: Provides methods for **tracking algorithm performance**, recording iteration details, and analyzing convergence.

---

- How do `Leader` and `Follower` interact?

  `Individual` and `PartialSolution` are two different information carriers, which pass the solution to <u>Optimisation Layers</u>.

  > Interact with
  >
  > - `Initializer` => using solution constructor
  >
  > - `Leader` => using function `load_solution` and `export_solution`, and all upper-level optimisation are compeleted in the `leader`
  >
  > - `Follower` => using function `load_solution` and `export_solution`, and all upper-level optimisation are compeleted in the `follower`
      >   - lower_cost

- how to make moves (<u>upper-level optimisation</u>) and update the current solution?

  - we don't need to load a `Individual` into the `leader` every time before making a move => too redundant
  - Instead, in the entire optimisation process, we load it once at the start of the optimisation, the `leader` then directly makes moves and updates the solution in place

- how to make the <u>lower-level optimisation</u>?

  - In `Follower`, load `solution`/`Individual` to its data structure, then optimising. In the end, the updated cost is exported to the `Individual`.
  - To output the final result, we just need to make the lower-level optimisation to the `Solution` upper-level solution again, and then we can get the exactly same solution.



## Algorithms

### Stop Criteria

- Max Evals (suggested in the IEEE WCCI 2020 benchmark):

  ​								![Max Evals](https://latex.codecogs.com/svg.image?\text{Max%20Evals}%20=%2025{,}000%20\times%20pz)

  where _pz_ is the number of depot, customers and charging stations. Each complete evaluation has a time complexity of O(n<sup>2</sup>). Notably, each access to an arc weight _d<sub>ij</sub>_ consumes a fraction _1/pz_ of the budget, meaning that every neighbourhood move contributes to the overall evaluation count.

- Max Time (introduced by Ya-Hui et al.):

  ​								![Max Time Formula](https://latex.codecogs.com/svg.image?\text{Max%20Time}%20=%20v%20\cdot%20\frac{|V_c|%20+%20|V_f|}{100}%20\quad%20\text{(hours)})

  where the parameter _v_ is set to 1, 2, and 3 for instance groups E22–E101, X143–X916, and X1001 respectively.

### Overview of Methods on the WCCI-2020 EVRP Benchmark

| Methods  | Stop Criteria | Language/Tool | Code Available |
| -------- | ------------- | ------------- | -------------- |
| MILP     | Max Evals     | Gurobi        | No             |
| VNS      | Max Evals     | C++           | Yes            |
| SA       | Max Evals     | C++           | No             |
| GA       | Max Evals     | C++           | Yes            |
| HHASA-TS | Max Evals     | MATLAB        | Yes            |
| BACO     | Max Time      | C++           | Yes            |
| CBACO-I  | Max Time      | C++           | Yes            |
| TAMLS    | Max Time      | C++           | No             |
| CBMA     | Max Time      | C++           | Yes            |
| B-LAHC   | Both          | C++           | Yes            |

- MILP: [technical report](https://mavrovouniotis.github.io/EVRPcompetition2020/)
- VNS: [original code](https://github.com/wolledav/VNS-EVRP-2020), [modified code](https://github.com/KingQino/VNS-EVRP-2020/tree/broker)
- GA: [paper](https://www.researchgate.net/profile/Cong-Dao-Tran/publication/360604653_A_greedy_search_based_evolutionary_algorithm_for_electric_vehicle_routing_problem/links/641d203a315dfb4ccea54309/A-greedy-search-based-evolutionary-algorithm-for-electric-vehicle-routing-problem.pdf), [original code](https://github.com/NeiH4207/EVRP), [modified code](https://github.com/KingQino/HMAGS-Hien)
- HHASA-TS: [paper](https://www.sciencedirect.com/science/article/pii/S0957417424010637), [code](https://github.com/erickre12/HHASARL.git)
- BACO: [paper](https://ieeexplore.ieee.org/document/9409782), [original code](https://github.com/Flyki/CEVRP), [modified code](https://github.com/KingQino/CBACO-Yahui/)
- CBACO-I: [paper](https://ieeexplore.ieee.org/document/9684529), [original code](https://github.com/Flyki/CEVRP), [modified code](https://github.com/KingQino/CBACO-Yahui/)
- TAMLS: [paper](https://ieeexplore.ieee.org/document/10382457)
- CBMA: [paper](https://ieeexplore.ieee.org/abstract/document/10611804), [code](https://github.com/KingQino/CEVRP-with-Adaptive-Selection)

*The modified code* includes my modifications on the original version, including (1) uniform stopping criteria, and (2) enhanced statistical logging.



## Experiments

> All experimental data generated in this study are publicly available via the [Globus link](https://app.globus.org/file-manager?origin_id=8581615c-a264-4327-a9d7-28b8c027f005&origin_path=%2F).
>
> Globus is a widely adopted research data management platform that enables high-speed, reliable, and secure file transfers. Users affiliated with most universities and research institutions in the **United States**, **United Kingdom**, and **Europe** can typically log in directly using their institutional credentials via **single sign-on (SSO)**.
>
> For users whose institutions are not integrated with Globus, it is still possible to **register a free Globus ID** at [https://www.globus.org](https://www.globus.org?utm_source=chatgpt.com) and access the dataset without restrictions. Since the dataset is **publicly shared**, no special authorisation is required.
>
> ------

- Experimental data including:

  - Correlation vs. Misalignment: Validating ϕ(x) as a Surrogate Objective
  - Comparison with state-of-the-art algorithms (max-evals, max-time)
  - Ablation study on key components
  - Sensitivity Analysis of Hyperparameters



## Script

- Benchmark runs

  - Max-evals benchmark: `./stats/[Algorithm]/benchmark_max_evals.sh`
  - Max-time benchmark: `./stats/[Algorithm]/benchmark_max_time.sh`
  - Supported algorithm folders: `LAHC`, `SHSCS`, `BASINSEARCH`

- Update statistical results - `./stats/[Algorithm]/update_all_stats.sh`

  ```sh
  #!/bin/bash
  
  # Find all instance directories (e.g., E-n101-k8, X-n819-k171)
  INSTANCES=$(ls -d X-n* E-n* 2>/dev/null)
  
  for INSTANCE in $INSTANCES; do
      # Skip if not a directory
      [ ! -d "$INSTANCE" ] && continue
  
      echo "Processing instance: $INSTANCE"
  
      # Define stats file path
      STATS_FILE="$INSTANCE/stats.$INSTANCE.evrp"
      
      # Clear/create stats file
      > "$STATS_FILE"
  
      # Process each run directory (1-10)
      for RUN in {1..10}; do
          SOLUTION_FILE="$INSTANCE/$RUN/solution.$INSTANCE.txt"
          
          if [ -f "$SOLUTION_FILE" ]; then
              # Extract first line, round to 2 decimals
              VALUE=$(head -n 1 "$SOLUTION_FILE" | awk '{printf "%.2f", $1}')
              echo "$VALUE" >> "$STATS_FILE"
          else
              echo "Warning: $SOLUTION_FILE not found!" >&2
          fi
      done
  
      # Compute statistics only if we have data
      if [ -s "$STATS_FILE" ]; then
          awk '
              {
                  sum += $1;
                  sumsq += ($1)^2;
                  if (NR == 1 || $1 < min) min = $1;
                  if (NR == 1 || $1 > max) max = $1;
              }
              END {
                  mean = sum / NR;
                  if (NR > 1) {
                      variance = (sumsq - sum^2 / NR) / (NR - 1);
                  } else {
                      variance = 0;
                  } 
                  # Handle case when all values are identical (variance ~0)
                  stddev = (variance < 0 ? 0 : sqrt(variance));
                  printf "Mean: %.2f\t\tStd Dev: %.2f\n", mean, stddev;
                  printf "Min : %.2f\n", min;
                  printf "Max : %.2f\n", max;
              }
          ' "$STATS_FILE" >> "$STATS_FILE"
          echo "Updated stats: $STATS_FILE"
      else
          echo "Error: No valid data found for $INSTANCE" >&2
      fi
  done
  
  echo "All instances processed."
  ```

- Experimental results collection - `./stats/[Algorithm]/objective.sh`

  ```sh
  #!/bin/bash
  
  output_file="a.txt"
  > "$output_file" # Clear or create the output file
  
  # List of directories and their specific stats files in the desired order
  declare -A stats_files=(
      [E-n22-k4]="stats.E-n22-k4.evrp"
      [E-n23-k3]="stats.E-n23-k3.evrp"
      [E-n30-k3]="stats.E-n30-k3.evrp"
      [E-n33-k4]="stats.E-n33-k4.evrp"
      [E-n51-k5]="stats.E-n51-k5.evrp"
      [E-n76-k7]="stats.E-n76-k7.evrp"
      [E-n101-k8]="stats.E-n101-k8.evrp"
      [X-n143-k7]="stats.X-n143-k7.evrp"
      [X-n214-k11]="stats.X-n214-k11.evrp"
      [X-n351-k40]="stats.X-n351-k40.evrp"
      [X-n459-k26]="stats.X-n459-k26.evrp"
      [X-n573-k30]="stats.X-n573-k30.evrp"
      [X-n685-k75]="stats.X-n685-k75.evrp"
      [X-n749-k98]="stats.X-n749-k98.evrp"
      [X-n819-k171]="stats.X-n819-k171.evrp"
      [X-n916-k207]="stats.X-n916-k207.evrp"
      [X-n1001-k43]="stats.X-n1001-k43.evrp"
  )
  
  # Process files in the given sequence
  for dir in E-n22-k4 E-n23-k3 E-n30-k3 E-n33-k4 E-n51-k5 E-n76-k7 E-n101-k8 \
             X-n143-k7 X-n214-k11 X-n351-k40 X-n459-k26 X-n573-k30 X-n685-k75 \
             X-n749-k98 X-n819-k171 X-n916-k207 X-n1001-k43; do
      file_path="$dir/${stats_files[$dir]}"
      if [ -f "$file_path" ]; then
          tail -n 3 "$file_path" >> "$output_file"
      else
          echo "File not found: $file_path" >&2
      fi
  done
  
  # Process the output file to ensure results follow the sequence
  awk '
  /Mean/ {
      mean_value = $2;
      std_dev_value = $NF;
  }
  /Min:/ {
      min_value = $2;
      print min_value;
      print mean_value;
      print std_dev_value;
  }' "$output_file"
  
  output_file="a.txt"
  
  awk '
  /^Mean/ {
      mean = $2
      std = $NF   # Std Dev 
  }
  /^Min/ {
      min = $3
      print min
      print mean
      print std
  }
  ' "$output_file"
  
  rm -f "$output_file"
  ```

- Per-run logs

  - Cycle summary: `stats/[Algorithm]/[Instance]/[Seed]/cycle_summary.csv`
  - ALNS trace: `stats/[Algorithm]/[Instance]/[Seed]/explore_trace.[Instance].csv`
  - LAHC trace: `stats/[Algorithm]/[Instance]/[Seed]/lahc_trace.[Instance].csv`
  - Key events: `stats/[Algorithm]/[Instance]/[Seed]/events.csv`
  - Final solution: `stats/[Algorithm]/[Instance]/[Seed]/solution.[Instance].txt`
  - Lightweight profile: `stats/[Algorithm]/[Instance]/[Seed]/profile.[Instance].txt`



## References

```bibtex
@techreport{mavrovouniotis2020techreport,
title       = {Benchmark set for the IEEE WCCI-2020 competition on evolutionary computation for the electric vehicle routing problem},
author      = {Mavrovouniotis, M. and Menelaou, C. and Timotheou, S. and Panayiotou, C. and Ellinas, G. and Polycarpou, M.},
year        = {2020},
institution = {KIOS CoE, University of Cyprus},
note        = {Technical Report},
url         = {https://mavrovouniotis.github.io/EVRPcompetition2020/}
}


@inproceedings{mavrovouniotis2020benchmark,
title     = {A benchmark test suite for the electric capacitated vehicle routing problem},
author    = {Mavrovouniotis, Michalis and Menelaou, Charalambos and Timotheou, Stelios and Ellinas, Georgios and Panayiotou, Christos and Polycarpou, Marios},
booktitle = {Proceedings of the IEEE Congress on Evolutionary Computation (CEC)},
year      = {2020},
pages     = {1--8}
}
```



## Licence

[![Licence](http://img.shields.io/:license-mit-blue.svg?style=flat-square)](https://yinghao.mit-license.org/license.html)

- **[MIT licence](https://yinghao.mit-license.org/license.html)**
- Copyright(c) 2025 Yinghao Qin
