"""Telemetry analyzer for px4-offboard-autonomy SITL runs.

Reads a run folder (recorder CSV logs + PX4 ULog), computes tracking error,
command-to-response lag, oscillation, thrust/actuator saturation and setpoint
dropouts, flags anomalies against limits.yaml and writes a one-page debrief.
"""
