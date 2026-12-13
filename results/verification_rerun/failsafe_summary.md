| scenario | controller | trigger | trigger_after_mission_start_s | node_event | node_reaction_delay_s | px4_mode_after | px4_mode_change_delay_s | landed_disarmed_after_s | final_state | max_x_m |
|---|---|---|---|---|---|---|---|---|---|---|
| geofence | mpc | geofence (x_max = 9 m) predicted/actual breach | 5.64 | MISSION -> FAILSAFE_LAND: geofence breach | -0.00 | AUTO_LAND | 0.03 | 8.29 | ABORTED | 9.37 |
| link_loss | mpc | setpoint stream stopped | 8.02 | MISSION -> PX4_FAILSAFE: PX4 left OFFBOARD (failsafe or override) | 1.08 | AUTO_LAND | 1.07 | 9.98 | ABORTED | n/a |
| position_loss | mpc | vehicle_local_position input dropped at node | 8.02 | MISSION -> FAILSAFE_LAND: position estimate lost | 0.48 | AUTO_LAND | 0.50 | 9.45 | ABORTED | n/a |
