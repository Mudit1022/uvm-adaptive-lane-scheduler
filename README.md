# UVM Verification of an Adaptive Multi-Lane Scheduler

A UVM 1.2 environment for a scheduler made of a synchronous FIFO, a weighted round-robin dispatcher, a feature monitor and a rule-based weight tuner. Simulated with Cadence Xcelium.

## DUT
`in_valid/in_ready/in_data` push into a FIFO. The dispatcher grants free lanes in round-robin order, limited by per-lane credits. Every `WINDOW_CYCLES` the monitor reports per-lane busy/stall/serve counts and the tuner updates lane weights (MIN=1, MID=2, MAX=4).

## Environment
| Component | Role |
|---|---|
| in_agent | Valid/ready driver (random gaps, back-to-back bursts) and monitor |
| lane_agent | Per-lane `lane_ready` driver (configurable ready %) and monitor (dispatch and completion events) |
| scoreboard | FIFO-order reference model; flags DROPPED, DATA, PHANTOM, OVERWRITE, LOST, STUCK, HANG |
| sched_if assertions | `lane_valid`/`lane_data` hold until ready; no X data on a valid lane |
| tuner_chk | Checks `lane_weight` against the tuner rules each window |
| coverage | Covergroups for dispatch lane x busy lanes and input back-pressure (enable coverage in the run to collect) |

## Tests
| Test | Purpose |
|---|---|
| sched_smoke_test | 4 back-to-back items, all lanes ready |
| sched_rand_test | 500 random items, random per-lane readiness |
| sched_backpressure_test | All lanes blocked, FIFO fills, then released |
| sched_slow_lane_test | Lane 0 never ready; checks no deadlock and tuner response |

## Bugs found
| # | Symptom | Found by | Root cause | Fix |
|---|---|---|---|---|
| 1 | First item of a burst never delivered; a later lane read an empty FIFO slot (X data) | smoke test (DROPPED/DATA/LOST, SVA a_known) | Grant, FIFO read and lane capture were separated by different register delays, so the capture cycle missed the first item | Grant, FIFO read and capture in the same cycle |
| 2 | Lane weights never changed from MID | backpressure test ([TUNER]) | `window_done` and counter clear on the same edge, so the tuner read zeroed counters | Clear counters one cycle after `window_done` |
| 3 | Simulation hangs with one stuck lane | slow-lane test (timeout, now HANG watchdog) | Credit reload needed all credits zero, but a busy lane kept its credit forever | Reload when no free lane has credit |
| 4 | Elaboration errors (MULAXX) | first compile in Xcelium | Shared loop variable and signals driven from multiple always_ff blocks | Local loop variables, one driver per signal |

## Results
All four tests pass on the fixed RTL across multiple random seeds. Failing logs from the original RTL are in `logs/before/`; passing logs are in `logs/after/`.

## Run
Compile order matters: defs package, interface, UVM package, top.
```
xrun -uvm -sv -access +rwc -timescale 1ns/1ns rtl/scheduler_fixed.sv \
  tb/sched_defs_pkg.sv tb/sched_if.sv tb/sched_pkg.sv tb/tb_top.sv \
  +UVM_TESTNAME=sched_smoke_test +UVM_VERBOSITY=UVM_LOW
```
Other tests: `sched_rand_test`, `sched_backpressure_test`, `sched_slow_lane_test`. Add `+ntb_random_seed=<n>` to vary the seed.

To reproduce the failures, replace `rtl/scheduler_fixed.sv` with `rtl/scheduler_buggy.sv`. The buggy file already has the elaboration errors removed so it compiles, but it still contains the three functional bugs.

EDA Playground: paste an RTL file into `design.sv` and `tb/all_in_one_for_eda_playground.sv` into `testbench.sv`; choose UVM 1.2 and a Cadence Xcelium run.

## Limitations and next steps
- Functional coverage is defined but no coverage report is included yet.
- No mid-run reset test.
- The scoreboard checks data order, lane legality and liveness, but not the exact round-robin and credit sequence.
