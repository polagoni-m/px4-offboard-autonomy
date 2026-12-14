# Telemetry analyzer evaluation

26 runs; ground truth in tools/telemetry_analyzer/ground_truth.yaml, limits in tools/telemetry_analyzer/limits.yaml.

| Check | TP | FN | FP | TN | Recall | False-positive rate | Unscored runs flagged / not flagged | Not evaluated |
|---|---|---|---|---|---|---|---|---|
| tracking | 0 | 0 | 0 | 6 | n/a | 0 % | 5 / 15 | 0 |
| lag | 2 | 2 | 0 | 6 | 50 % | 0 % | 0 / 16 | 0 |
| oscillation | 2 | 2 | 0 | 6 | 50 % | 0 % | 2 / 14 | 0 |
| saturation | 4 | 4 | 0 | 10 | 50 % | 0 % | 0 / 8 | 0 |
| dropouts | 4 | 0 | 3 | 19 | 100 % | 14 % | 0 / 0 | 0 |

## Per run

| Run | Final state | tracking | lag | oscillation | saturation | dropouts |
|---|---|---|---|---|---|---|
| fault_dropout_baseline_ff_seed1 | COMPLETE | FLAG (0.291) UNSCORED_FLAG | OK (0.271) UNSCORED_OK | OK (0.0163) UNSCORED_OK | OK (0) TN | FLAG (7) TP |
| fault_dropout_baseline_ff_seed2 | COMPLETE | OK (0.185) UNSCORED_OK | OK (0.182) UNSCORED_OK | OK (0.00844) UNSCORED_OK | OK (0) TN | FLAG (7) TP |
| fault_dropout_mpc_seed1 | COMPLETE | OK (0.061) UNSCORED_OK | OK (0.075) UNSCORED_OK | OK (0.0064) UNSCORED_OK | OK (0) TN | FLAG (7) TP |
| fault_dropout_mpc_seed2 | COMPLETE | OK (0.0562) UNSCORED_OK | OK (0.0757) UNSCORED_OK | OK (0.00621) UNSCORED_OK | OK (0) TN | FLAG (7) TP |
| fault_gain_baseline_ff_seed1 | COMPLETE | OK (0.111) UNSCORED_OK | OK (0.123) UNSCORED_OK | OK (0.00421) FN | OK (0) UNSCORED_OK | OK (0) TN |
| fault_gain_baseline_ff_seed2 | COMPLETE | OK (0.112) UNSCORED_OK | OK (0.119) UNSCORED_OK | OK (0.00491) FN | OK (0) UNSCORED_OK | OK (0) TN |
| fault_gain_mpc_seed1 | COMPLETE | OK (0.0891) UNSCORED_OK | OK (0.0534) UNSCORED_OK | FLAG (0.0537) TP | OK (0) UNSCORED_OK | OK (0) TN |
| fault_gain_mpc_seed2 | COMPLETE | FLAG (0.195) UNSCORED_FLAG | OK (0.123) UNSCORED_OK | FLAG (0.0939) TP | OK (0) UNSCORED_OK | OK (0) TN |
| fault_latency_baseline_ff_seed1 | COMPLETE | FLAG (0.583) UNSCORED_FLAG | FLAG (0.475) TP | OK (0.00827) UNSCORED_OK | OK (0) UNSCORED_OK | OK (0) TN |
| fault_latency_baseline_ff_seed2 | COMPLETE | FLAG (0.576) UNSCORED_FLAG | FLAG (0.486) TP | OK (0.00867) UNSCORED_OK | OK (0) UNSCORED_OK | OK (0) TN |
| fault_latency_mpc_seed1 | COMPLETE | OK (0.105) UNSCORED_OK | OK (0.0883) FN | FLAG (0.022) UNSCORED_FLAG | OK (0) UNSCORED_OK | OK (0) TN |
| fault_latency_mpc_seed2 | COMPLETE | OK (0.112) UNSCORED_OK | OK (0.0777) FN | FLAG (0.0269) UNSCORED_FLAG | OK (0) UNSCORED_OK | OK (0) TN |
| fault_thrust_baseline_ff_seed1 | COMPLETE | OK (0.177) UNSCORED_OK | OK (0.169) UNSCORED_OK | OK (0.0051) UNSCORED_OK | FLAG (0.0506) TP | OK (0) TN |
| fault_thrust_baseline_ff_seed2 | COMPLETE | OK (0.165) UNSCORED_OK | OK (0.163) UNSCORED_OK | OK (0.00578) UNSCORED_OK | FLAG (0.0524) TP | OK (0) TN |
| fault_thrust_mild_baseline_ff_seed1 | COMPLETE | FLAG (0.202) UNSCORED_FLAG | OK (0.187) UNSCORED_OK | OK (0.00944) UNSCORED_OK | OK (0.0251) FN | FLAG (1) FP |
| fault_thrust_mild_baseline_ff_seed2 | COMPLETE | OK (0.191) UNSCORED_OK | OK (0.179) UNSCORED_OK | OK (0.00603) UNSCORED_OK | OK (0.0245) FN | OK (0) TN |
| fault_thrust_mild_mpc_seed1 | COMPLETE | OK (0.0617) UNSCORED_OK | OK (0.0777) UNSCORED_OK | OK (0.00505) UNSCORED_OK | OK (0.0206) FN | FLAG (1) FP |
| fault_thrust_mild_mpc_seed2 | COMPLETE | OK (0.101) UNSCORED_OK | OK (0.0974) UNSCORED_OK | OK (0.00754) UNSCORED_OK | OK (0.0212) FN | OK (0) TN |
| fault_thrust_mpc_seed1 | COMPLETE | OK (0.0859) UNSCORED_OK | OK (0.0879) UNSCORED_OK | OK (0.00507) UNSCORED_OK | FLAG (0.0702) TP | FLAG (1) FP |
| fault_thrust_mpc_seed2 | COMPLETE | OK (0.0854) UNSCORED_OK | OK (0.0771) UNSCORED_OK | OK (0.00549) UNSCORED_OK | FLAG (0.0698) TP | OK (0) TN |
| nominal_baseline_ff_seed1 | COMPLETE | OK (0.176) TN | OK (0.187) TN | OK (0.00632) TN | OK (0) TN | OK (0) TN |
| nominal_baseline_ff_seed2 | COMPLETE | OK (0.154) TN | OK (0.174) TN | OK (0.00486) TN | OK (0) TN | OK (0) TN |
| nominal_baseline_ff_seed3 | COMPLETE | OK (0.155) TN | OK (0.163) TN | OK (0.00501) TN | OK (0) TN | OK (0) TN |
| nominal_mpc_seed1 | COMPLETE | OK (0.147) TN | OK (0.121) TN | OK (0.0129) TN | OK (0) TN | OK (0) TN |
| nominal_mpc_seed2 | COMPLETE | OK (0.0545) TN | OK (0.0742) TN | OK (0.0049) TN | OK (0) TN | OK (0) TN |
| nominal_mpc_seed3 | COMPLETE | OK (0.0508) TN | OK (0.0746) TN | OK (0.00423) TN | OK (0) TN | OK (0) TN |

Cell format: verdict (metric value) outcome. Metrics: tracking = RMSE [m], lag = s, oscillation = high-passed error RMS [m], saturation = duty (fraction), dropouts = gap count.
