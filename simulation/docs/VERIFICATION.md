# Artifact verification

- Source: original `ur5_rrt_servo_relaxed_v1_8_1_SEARCH_FIX.zip`.
- Source Python, ROS package metadata and tests copied without modifications.
- 11 original offline Python tests passed locally (`python3 -m pytest -q tests`).
- Shell scripts were checked with `bash -n`.
- ZIP archive integrity and source-file hashes checked when packaged.
- **Not** run against a live ROS 2 graph in this packaging environment; the successful mock execution is from the previous user's test, not a new live test here.
- No real robot control or real-hardware executable is included.
