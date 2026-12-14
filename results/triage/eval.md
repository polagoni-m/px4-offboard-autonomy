# Triage evaluation

- Fault runs: 20; expected subsystem among the tickets: **18/20**; top-1 suspected subsystem correct: **18/20**
- Nominal runs with at least one ticket-worthy event: **1/6**; clusters (tickets) that include a nominal run: 1 of 23 (1 with nominal runs only)
- Clustering purity (instances whose fault label is the majority label of their cluster): **90 %**
- Runs with missing detector inputs (not counted as clean evidence): 0/26

## Per fault

| Scenario | Expected subsystem | Runs | Detected | Top-1 | Other subsystems ticketed |
|---|---|---|---|---|---|
| nominal | (none) | 6 | false-ticket runs: 1/6 | - | estimator_inconsistency |
| fault_gain | controller | 4 | 2/4 | 2/4 | PX4 failsafe |
| fault_latency | offboard link | 4 | 4/4 | 4/4 | host timing |
| fault_thrust | controller | 4 | 4/4 | 4/4 | host timing |
| fault_thrust_mild | controller | 4 | 4/4 | 4/4 | PX4 failsafe, estimator, host timing |
| fault_dropout | offboard link | 4 | 4/4 | 4/4 | estimator |

## Per run

| Run | Expected | Top event (subsystem) | Detected | Top-1 | Ticket-worthy event types |
|---|---|---|---|---|---|
| fault_dropout_baseline_ff_seed1 | offboard link | tracking_excursion (offboard link) | yes | yes | analyzer_tracking, estimator_inconsistency, setpoint_dropout, tracking_excursion |
| fault_dropout_baseline_ff_seed2 | offboard link | setpoint_dropout (offboard link) | yes | yes | setpoint_dropout |
| fault_dropout_mpc_seed1 | offboard link | setpoint_dropout (offboard link) | yes | yes | setpoint_dropout |
| fault_dropout_mpc_seed2 | offboard link | setpoint_dropout (offboard link) | yes | yes | setpoint_dropout |
| fault_gain_baseline_ff_seed1 | controller | - | no | no | - |
| fault_gain_baseline_ff_seed2 | controller | px4_failsafe_flag (PX4 failsafe) | no | no | px4_failsafe_flag |
| fault_gain_mpc_seed1 | controller | rate_spike (controller) | yes | yes | analyzer_oscillation, rate_oscillation, rate_spike |
| fault_gain_mpc_seed2 | controller | rate_spike (controller) | yes | yes | analyzer_oscillation, analyzer_tracking, rate_oscillation, rate_spike, tracking_excursion |
| fault_latency_baseline_ff_seed1 | offboard link | command_delay (offboard link) | yes | yes | analyzer_lag, analyzer_tracking, command_delay, tracking_excursion |
| fault_latency_baseline_ff_seed2 | offboard link | command_delay (offboard link) | yes | yes | analyzer_lag, analyzer_tracking, command_delay, estimator_inconsistency, tracking_excursion |
| fault_latency_mpc_seed1 | offboard link | command_delay (offboard link) | yes | yes | analyzer_oscillation, command_delay |
| fault_latency_mpc_seed2 | offboard link | command_delay (offboard link) | yes | yes | analyzer_oscillation, command_delay |
| fault_thrust_baseline_ff_seed1 | controller | thrust_saturation (controller) | yes | yes | thrust_saturation |
| fault_thrust_baseline_ff_seed2 | controller | thrust_saturation (controller) | yes | yes | thrust_saturation |
| fault_thrust_mpc_seed1 | controller | thrust_saturation (controller) | yes | yes | recorder_stall, thrust_saturation |
| fault_thrust_mpc_seed2 | controller | thrust_saturation (controller) | yes | yes | thrust_saturation |
| fault_thrust_mild_baseline_ff_seed1 | controller | thrust_saturation (controller) | yes | yes | analyzer_tracking, estimator_inconsistency, recorder_stall, thrust_saturation, tracking_excursion |
| fault_thrust_mild_baseline_ff_seed2 | controller | thrust_saturation (controller) | yes | yes | estimator_inconsistency, px4_failsafe_flag, thrust_saturation |
| fault_thrust_mild_mpc_seed1 | controller | thrust_saturation (controller) | yes | yes | recorder_stall, thrust_saturation |
| fault_thrust_mild_mpc_seed2 | controller | thrust_saturation (controller) | yes | yes | estimator_inconsistency, thrust_saturation |
| nominal_baseline_ff_seed1 | none | - | - | - | - |
| nominal_baseline_ff_seed2 | none | - | - | - | - |
| nominal_baseline_ff_seed3 | none | - | - | - | - |
| nominal_mpc_seed1 | none | estimator_inconsistency (host timing) | - | - | estimator_inconsistency |
| nominal_mpc_seed2 | none | - | - | - | - |
| nominal_mpc_seed3 | none | - | - | - | - |

## Clusters

| # | Type | Subsystem | Instances | Labels | Majority share |
|---|---|---|---|---|---|
| 0 | analyzer_lag | offboard link | 2 | fault_latency 2 | 100 % |
| 1 | analyzer_oscillation | controller | 2 | fault_gain 2 | 100 % |
| 2 | analyzer_oscillation | offboard link | 2 | fault_latency 2 | 100 % |
| 3 | analyzer_tracking | controller | 2 | fault_gain 1, fault_thrust_mild 1 | 50 % |
| 4 | analyzer_tracking | offboard link | 3 | fault_dropout 1, fault_latency 2 | 67 % |
| 5 | command_delay | offboard link | 4 | fault_latency 4 | 100 % |
| 6 | estimator_inconsistency | estimator | 1 | fault_dropout 1 | 100 % |
| 7 | estimator_inconsistency | estimator | 1 | fault_thrust_mild 1 | 100 % |
| 8 | estimator_inconsistency | estimator | 1 | fault_thrust_mild 1 | 100 % |
| 9 | estimator_inconsistency | host timing | 3 | fault_latency 1, fault_thrust_mild 2 | 67 % |
| 10 | estimator_inconsistency | host timing | 1 | nominal 1 | 100 % |
| 11 | px4_failsafe_flag | PX4 failsafe | 2 | fault_gain 1, fault_thrust_mild 1 | 50 % |
| 12 | rate_oscillation | controller | 2 | fault_gain 2 | 100 % |
| 13 | rate_spike | controller | 2 | fault_gain 2 | 100 % |
| 14 | recorder_stall | host timing | 2 | fault_thrust 1, fault_thrust_mild 1 | 50 % |
| 15 | recorder_stall | host timing | 1 | fault_thrust_mild 1 | 100 % |
| 16 | setpoint_dropout | offboard link | 4 | fault_dropout 4 | 100 % |
| 17 | thrust_saturation | controller | 4 | fault_thrust 4 | 100 % |
| 18 | thrust_saturation | controller | 4 | fault_thrust_mild 4 | 100 % |
| 19 | tracking_excursion | controller | 1 | fault_gain 1 | 100 % |
| 20 | tracking_excursion | controller | 1 | fault_thrust_mild 1 | 100 % |
| 21 | tracking_excursion | offboard link | 1 | fault_dropout 1 | 100 % |
| 22 | tracking_excursion | offboard link | 2 | fault_latency 2 | 100 % |
