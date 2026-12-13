# MPC velocity-lag time constant: tau = 0.3 s vs 0.6 s

Linear MPC on the nominal 6-waypoint mission, Gazebo seeds 1-5 for each tau (tau_xy = tau_z).
Both sets were flown in one session on the same host, with the same build; the tau = 0.3 s runs
are the MPC runs of the verification rerun (`verification_rerun/`). The tau = 0.6 s runs only
override `mpc.tau_xy` and `mpc.tau_z`. Per-run values: `tau_sensitivity.csv`.

| tau [s] | Runs (complete) | Mission RMSE [m] | Max error [m] | RMSE xy / z [m] | Takeoff RMSE [m] |
|---|---|---|---|---|---|
| 0.3 | 5 (5) | 0.055 ± 0.001 | 0.228 ± 0.007 | 0.042 ± 0.001 / 0.035 ± 0.001 | 1.093 ± 0.021 |
| 0.6 | 5 (4) | 0.072 ± 0.009 | 0.196 ± 0.054 | 0.061 ± 0.009 / 0.039 ± 0.003 | 0.706 ± 0.048 |

Mean ± std over all 5 runs per tau. The tau = 0.6 s seed-3 run did not complete: 30.0 s into the
30.6 s mission PX4 left OFFBOARD (failsafe, then AUTO_LAND) right after its uXRCE-DDS time
synchroniser logged a WSL2 "time jump"; the node was still publishing setpoints (largest gap
38 ms). Its MISSION-phase metrics up to that point are included above.
