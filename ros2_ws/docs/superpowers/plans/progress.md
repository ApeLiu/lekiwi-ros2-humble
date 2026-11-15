# Execution ledger
Plan: 2026-11-15-lekiwi-ros2.md
Architecture approved in chat; user instructed start.
Environment provisioning started; original source fingerprint recorded.

Completed: independent ROS/LeRobot environments; CUDA128 compatible torch2.11 GPU matrix and ACT steps verified.
Completed: core/transport/ROS/topics/services/child lifecycle and mock/real startup; real hardware never opened.
Completed: fresh review Important findings both reproduced with failing tests and corrected; dataset public API and immediate stop/exit_early, longer finalize grace.
Additional regression: old recording task exit cannot clear a new ROS command.
Checks: 15 pytest tests, colcon package detection/build, actual installed mock launch and clean shutdown, dependency compatibility, GPU forward/backward/checkpoint/inference, dual-camera video dataset and CLI CUDA train/resume.
Ruling: official PyPI route slow; used temporary tunnel then public TUNA mirror for non-CUDA dependencies. CUDA wheels from official PyTorch cu128/CPU indexes. Temporary proxy/tunnel stopped; no persistent proxy settings.
Ruling: new isolated Git workspace on feature/ros2-humble (source export had no Git repo); existing source contents unchanged by hash audit.
Limit: no connected serial/camera devices; real capture/actions, desktop keyboard and mechanical calibration not verified.
