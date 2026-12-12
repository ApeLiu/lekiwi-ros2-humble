# LSX fixes and responsive following

User requested all findings from the read-only review be fixed and lower latency leader following. Keep the dual YUYV cameras, machine paths, calibration, gripper protection and the 300 degree/s GUI maximum.

Implementation choices: separate control/follow rate from dataset/camera fps; send only the latest commands; send full leader targets from the first cycle and keep watchdogs; remove camera encoding from the servo command loop where practical. User clarified that startup catch-up and measured-alignment waits must be removed to match the previous direct teleop behavior. Do not predict or amplify leader motion. Actual hardware latency needs measurement on the robot PC.

1. Recording/deployment: reproduce missing recording controls and six-position homing; add N/next, R/re-record, Q/Esc/stop handling, partial-episode preservation, shared policy cameras and checkpoint preflight, dataset ID from runtime. Add hardware-free regression tests.
2. Follow/transport: trace all serial/ZMQ/ROS timing stages, isolate camera publication from control, validate independent rates, retain latest-value queues and safety shutdown, add measurable cycle statistics and tests. Default control/follow 60 Hz, cameras/dataset 30 Hz if supported by the existing stack.
3. Calibration/driver: make default recenter a genuinely read-only bus connection; snapshot files and EEPROM before apply, rollback on exceptions and interrupts; make speed cap changes verifiable/retried after failed or unacknowledged writes. Add simulated tests.
4. Workbench/GUI: accept and describe 300 degree/s consistently, cancel finite residual joint movement on release, wait for actual follow readiness instead of Popen success; test readiness/exit behavior.
5. Integrate tests, Python/Shell syntax checks and full locally runnable suite; document controls, rate configuration, limits and hardware checks; inspect diff, then request only the filesystem permission required to apply to /Users/xiao/Downloads/lsx. Do not commit, push or operate hardware.
