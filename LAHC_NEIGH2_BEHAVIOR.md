# LAHC with `-neigh 2` (LeaderMigrating)

This note describes the current behavior of LAHC when `-neigh 2` is used.

## 1. Main difference: `LeaderSingle` vs `LeaderMigrating`

> Mainly: `LeaderSingle` is immediate single-move LAHC, while`LeaderMigrating` is chain-based working-copy LAHC.
>
> - `LeaderSingle` samples one operator per neighborhood call and tries up to `max_attempts` inside wrappers before giving up; acceptance is checked inside the operator path, and accepted changes are applied directly to the individual state. See `src/leader_single.cpp`, `src/leader_single.cpp`.
> - `LeaderMigrating` builds a working solution (`w_*`), runs a Luby-length chain, then does one late-accept check at chain tail; only then it materializes changes back. See `src/leader_migrating.cpp`, `src/leader_migrating.cpp`.
> - `LeaderMigrating` has two operator tables (`ops` and `ops_no_cost`) and switches by chain length threshold; no-cost mode does one tail full-cost recomputation + eval charge. `LeaderSingle` has only cost operators. See `src/leader_migrating.cpp`, `src/leader_migrating.cpp`.
> - Operationally: `LeaderSingle` is more myopic/cheap per call; `LeaderMigrating` is more exploratory with delayed acceptance and COW-style buffering.

Both are upper-level neighborhood engines, but their control logic is different.

### Move granularity

- `LeaderSingle`:
  - One neighborhood call targets one successful move.
  - It can retry sampling up to `max_attempts` inside wrappers.

- `LeaderMigrating`:
  - One neighborhood call runs a whole chain of sampled operators.
  - Chain length follows Luby and is capped by `max_chain_len`.

### Acceptance timing

- `LeaderSingle`:
  - Acceptance is effectively operator-level/immediate.
  - A successful accepted move is applied directly to the loaded solution state.

- `LeaderMigrating`:
  - Acceptance is delayed to chain tail (single LAHC check per chain).
  - Intermediate moves are accumulated on working buffers first.

### State update model

- `LeaderSingle`:
  - In-place updates on the active individual state.

- `LeaderMigrating`:
  - Copy-on-write style working state (`w_*` + touched-route buffers).
  - Only materializes to the individual after tail acceptance.

### Cost/no-cost operator policy

- `LeaderSingle`:
  - Cost-based operators only (`get_distance`-based deltas).

- `LeaderMigrating`:
  - Hybrid policy:
    - short chains -> cost operators;
    - long chains -> no-cost operators + one chain-tail full upper-cost recomputation.

### Parameter relevance

- `LeaderSingle`:
  - Strongly affected by `max_attempts`.
  - Does not use chain length.

- `LeaderMigrating`:
  - Driven by `max_chain_len` (and Luby progression).
  - `max_attempts` is not used.

