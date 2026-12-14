# Triage runtime

Wall time of `python3 -m vnv.triage scan` (all detectors plus the existing analyzer checks, one process, `nice -n 10`, WSL2 on a Ryzen 5 8645HS laptop, files on the WSL ext4 disk). Bytes = PX4 ULog + recorder CSV + run.json actually read. Source: `results/triage/scans/*/runtime.json`.

| Scan | Runs | GB read | Wall [s] | Runs / min |
|---|---|---|---|---|
| calib (development runs (calibration)) | 12 | 0.200 | 2.7 | 264 |
| eval (evaluation: 20 fault + 6 nominal runs) | 26 | 0.459 | 6.7 | 232 |
| other (step, failsafe and Docker-check runs) | 14 | 0.192 | 2.9 | 292 |
| release_b (release B (rate-gain regression)) | 4 | 0.075 | 1.0 | 232 |
| **total** | **56** | **0.926** | **13.3** | **252** |

pyulog parses only the 10 topics the detectors use, which keeps one run (~18 MB ULog) at about 0.2-0.3 s.
