# Experiment organization and paper planning

Suggested topics for future research (not completed results):

1. **Baseline planning:** evaluate RRTConnect planning success, time, path length and path variability across reproducible start-goal scenes.
2. **Replanning:** measure response to virtual scene changes and performance after a verified stopped state.
3. **Execution mismatch:** compare commanded and measured joint trajectories, stop latency and trajectory deviation under controlled speed scaling.
4. **Perception-driven future study:** extend the virtual obstacle trigger to a validated sensor pipeline, with explicit end-to-end latency and error budgets.

Keep a versioned record of runs in `experiment_log_template.csv` or a separate private data store, including failures and invalid runs. Only label a test as `hardware_executed` after physical logs establish actual motion. Papers need repeatability, statistical evaluation across runs/scenes, appropriate baselines and honest limitations; the repository alone is not publication evidence.

**Do not push robot calibration, IP topology outside an approved lab context, names, raw potentially sensitive sensor data, or institution-specific configuration to a public GitHub repo.**
