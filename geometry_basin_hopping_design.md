# Geometry/Cluster-Based Basin Hopping

This document describes the geometry/cluster-based basin-hopping generator implemented in branch `codex/geometry-basin-hopping`.

## Purpose

This branch implements a third alternative promising basin candidate generator for BA-b-LAHC. The original BA-b-LAHC uses ALNS destroy-repair exploration. This variant replaces the ALNS generator with geometry-driven basin jumps, while keeping the rest of the basin-aware framework unchanged.

The unchanged components are:

- Bootstrap LAHC cycle.
- Explored Basin Archive.
- Archive-aware candidate selection.
- Candidate duplicate filtering.
- LAHC intensification.
- Follower evaluation and final refinement.
- Default BA-b-LAHC parameter values used in the experiment.

The original `-alg basinsearch` entry remains unchanged. This branch adds:

```bash
srun ./Run -alg basinsearch_geometry -ins "$CASE" -log 1 -stp 0 -mth 1 -low_margin 1.015 -basin_start_dev 0.0 -basin_diversity 0.9 -basin_candidates 7 -noise_lb 0.96 -noise_ub 1.08 -basin_idle 17 -his_len 3604 -max_attempts 372 -exp 1
```

Equivalent accepted names include `basinsearchgeometry`, `geometry_basinsearch`, `basin_search_geometry`, and `cluster_basinsearch`.

## Principle

Geometry-based basin hopping assumes that useful upper-level routing basins often have meaningful spatial structure. Instead of modifying a solution with ALNS destroy-repair operators, this generator creates new customer sequences from geometric information such as angular order, radial distance, local customer clusters, and route centroids.

Each generated sequence is converted into a capacity-feasible route solution by the existing Prins split procedure. Greedy descent then maps the generated route solution to a nearby local basin representative. The resulting representative is inserted into the same promising candidate pool used by BA-b-LAHC.

This makes the ablation clean: only the promising basin candidate generator changes.

## Implemented Geometry Jumps

The generator rotates across five methods:

| Method label | Description |
| --- | --- |
| `angular_sweep` | Sort customers by randomized angular order around the depot. |
| `radial_bands` | Sort customers into radial distance bands, then order each band angularly. |
| `sector_shuffle` | Partition customers into angular sectors and randomly reorder sectors. |
| `cluster_relocate` | Select a local nearest-neighbor customer cluster and relocate it inside the current sequence. |
| `route_centroid` | Reorder whole route blocks by randomized route-centroid angle. |

The first three methods are mostly global geometric reconstructions. The last two are source-aware jumps that modify the current route structure while preserving some of its geometry.

## Logging

The new algorithm writes results under:

```text
stats/BASINSEARCH_GEOMETRY/<instance>/<seed>/
```

For compatibility with existing analysis scripts, the generator trace is still stored in:

```text
alns_trace.<instance>.csv
```

In this variant, the operator columns are:

```text
destroy = geometry
repair  = cluster
```

The `events.csv` file records `candidate_built` events. The `detail` column stores the geometry method label, such as `angular_sweep`, `cluster_relocate`, or `route_centroid`.

## LaTeX Pseudocode

```latex
\begin{algorithm}[t]
\caption{Geometry-Based Basin Candidate Generation}
\label{alg:geometry-basin-hopping}
\begin{algorithmic}[1]
\Require Current basin seed $x$, geometry method set $\mathcal{G}$, candidate pool size $P$, attempt budget $B$
\Ensure Promising basin candidate pool $\mathcal{C}$
\State $\mathcal{C} \gets \emptyset$
\For{$b = 1$ to $B$}
    \State Select a geometry jump rule $g \in \mathcal{G}$
    \State $\pi \gets \Call{BuildGeometrySequence}{x,g}$
    \State $z \gets \Call{Split}{\pi}$ \Comment{Rebuild capacity-feasible routes}
    \State $z \gets \Call{GreedyDescent}{z}$ \Comment{Map to a local basin representative}
    \If{$z$ is promising and not a duplicate}
        \State Insert $z$ into $\mathcal{C}$
    \EndIf
    \If{$z$ improves the stage-best upper cost}
        \State $x \gets z$
    \EndIf
\EndFor
\State \Return $\mathcal{C}$
\end{algorithmic}
\end{algorithm}
```

The selected candidate from $\mathcal{C}$ is then handled by the unchanged BA-b-LAHC pipeline:

```latex
\begin{algorithm}[t]
\caption{BA-b-LAHC with Geometry-Based Basin Hopping}
\label{alg:ba-blahc-geometry}
\begin{algorithmic}[1]
\State Run the bootstrap LAHC cycle and initialize the explored basin archive
\While{the global budget is not exhausted}
    \State Generate geometry-based promising basin candidates
    \State Select one candidate using archive-aware diversity selection
    \State Apply LAHC intensification from the selected candidate
    \State Evaluate promising complete solutions using the follower
    \State Update the best complete lower-level incumbent and explored basin archive
\EndWhile
\State \Return the best complete lower-level solution
\end{algorithmic}
\end{algorithm}
```

## Experimental Interpretation

This variant tests whether spatially meaningful route restructuring alone can provide useful basin jumps. If it improves over LAHC-only, it supports the broader basin-aware idea that LAHC benefits from being moved between different upper-level basins. If it is weaker than ALNS-based BA-b-LAHC, it suggests that ALNS does more than create geometric diversity: it generates more locally promising basin candidates before LAHC deepening.
