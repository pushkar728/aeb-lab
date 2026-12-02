# AEB-Lab

![CI](https://github.com/pushkar728/aeb-lab/actions/workflows/ci.yml/badge.svg)

A scenario-based regression framework for an **Autonomous Emergency Braking (AEB)** function, written in C++17 and built with Bazel. Euro NCAP-style car-to-car scenarios run in a simulator with synthetic radar noise, and CI fails the build if any scenario collides or stops closer than 1 m.

Everything is simulated in software. There is no hardware and no real sensor data.

## Architecture

```mermaid
flowchart LR
  S["Scenario config"] --> SIM["Simulator: ego + lead car"]
  SIM -->|"true gap"| R["Synthetic radar: gap + noise"]
  R --> K["Kalman tracker"]
  K -->|"gap, closing speed"| T["TTC"]
  T --> A["AEB state machine"]
  A -->|"brake deceleration"| SIM
  SIM --> L["CSV logs"]
  L --> P["Python report"]
```

| Component | File | What it does |
|---|---|---|
| TTC | `src/ttc.cc` | Time-to-collision = gap / closing speed |
| Tracker | `src/kalman_tracker.cc` | Constant-velocity Kalman filter: smooths noisy radar range into gap and closing-speed estimates |
| AEB controller | `src/aeb_controller.cc` | State machine: Idle, Warning, Partial brake, Full brake. Once braking it holds the brake until the threat is gone |
| Simulator | `src/simulator.cc` | Ego and lead vehicle, 10 ms time step, seeded radar noise, CSV logging |
| Scenario runner | `src/scenario_runner.cc` | Runs the scenario suite, exits non-zero on a failure |
| Report | `tools/report.py` | Plots and an HTML pass/fail report from the CSV logs |

## Scenarios and pass criteria

Pass means **no collision and a final gap of at least 1.0 m**.

| Scenario | Ego speed | Lead vehicle | Min gap |
|---|---|---|---|
| CCRs_20kph | 20 km/h | stationary | 4.84 m |
| CCRs_30kph | 30 km/h | stationary | 5.35 m |
| CCRs_50kph | 50 km/h | stationary | 5.76 m |
| CCRm_50_vs_20kph | 50 km/h | moving at 20 km/h | 5.35 m |
| CCRb_50kph | 50 km/h | 50 km/h, then brakes at 2 m/s2 | 2.96 m |

![CCRs 50 km/h](docs/ccrs_50kph.png)

## Quality gates (every commit, GitHub Actions)

- clang-tidy static analysis (warnings are errors)
- 14 GoogleTest unit tests
- The same tests under AddressSanitizer and UndefinedBehaviorSanitizer
- The full scenario suite, which fails the build on a collision or a gap under 1 m
- HTML report and raw logs uploaded as build artifacts

## Build and run

Requires Clang and Bazelisk (Linux or WSL).

```bash
bazel test //...                                  # unit tests
bazel test --config=asan //...                    # tests with ASan + UBSan
bazel run //src:scenario_runner -- "$PWD/logs"    # run all scenarios
python3 tools/report.py logs report               # build the HTML report
```

## Scope and limitations

- Single-lane, straight road, longitudinal motion only
- Radar is synthetic: the true gap plus Gaussian noise
- Scenarios are defined in C++ today. Moving them to a scripting layer (for example Lua) is a possible next step
- The nodes are plain C++ components in one process. Splitting them into separate processes over SOME/IP is a possible next step and is not implemented

## Performance

`bazel run -c opt //src:latency_benchmark` times the decision path (Kalman update, TTC and AEB state machine) over 1,000,000 cycles.

| Metric | Result |
|---|---|
| mean | ~42 ns |
| p99 | ~51 ns |
| max | ~0.2 ms (one-off spike, most likely OS scheduling) |

Measured on WSL2. The numbers include the cost of reading the clock, so they are an upper bound for the algorithm itself.

## Code coverage

`bazel coverage //...` (Clang + llvm-cov) measures line coverage of `src/`. Current result: **93.4%** (113 of 121 lines). CI fails the build if it drops below 80%.

```bash
bazel coverage //...
tools/coverage_summary.sh
```
