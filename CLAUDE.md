# CLAUDE.md

Guidance for Claude Code (claude.ai/code) when working with this repository.

## What this is

DISO, Direct Imaging Sonar Odometry (ICRA 2024, doi 10.1109/ICRA57147.2024.10611064): odometry from a
forward-looking imaging sonar. It aligns consecutive sonar images directly on acoustic intensity at
high-gradient points, tracks against a window of keyframes, and optimises the window with odometry
constraints. C++17, ROS 1 Noetic, CPU only.

## Build and run

- Upstream: `cd docker && docker compose up` builds `diso.DockerFile` (OpenCV, PCL, Eigen, g2o, fmt and Sophus from
  source) and starts `aracati2017.launch` with RViz. The bag is played from the companion repository
  `SenseRoboticsLab/Aracati2017_DISO`.
- Headless demo: `docker/Dockerfile.demo` (see its header for the three commands).

## Architecture

- `src/run_aracati2017.cpp`: node entry point; the only argument is a YAML file from `config/`.
- `src/System.cpp`: ROS input. Synchronises `/son/compressed` with `/odom_pose` (approximate time), halves the image,
  calls the tracker for each frame. The x and y of the odometry are swapped on purpose.
- `src/Frame.cpp`: image pyramid, and keypoints with the highest gradients on a 4-pixel grid.
- `src/Track.cpp`: frame-to-frame, then frame-to-window alignment; falls back to the odometry prediction when fewer
  than `LossThreshold` points are tracked; keyframe selection (1 to 5 s); reset after 6 s without a keyframe.
- `src/LocalMapping.cpp`: keyframe thread; data association and window optimisation with g2o.
- `src/OptimizationType.*`: g2o vertices and edges.

## Outputs

`Track::SavePath` and `System::Save` write `stamped_traj_estimate.txt` (DISO) and `stamped_groundtruth_gt.txt` (the
poses of `OdomTopic`, despite the name) to a hard-coded folder,
`/home/da/project/ros/direct_sonar_ws/src/direct_sonar_odometry/evaluation`. If it does not exist, nothing is written
and no error is shown.

## Docker demo files

- `docker/Dockerfile.demo`: Ubuntu 20.04 packages plus g2o, fmt and Sophus at the upstream commits.
- `docker/demo/fetch_data.py`: downloads only the part of the Aracati2017 bag that DISO uses.
- `docker/demo/diso_headless.launch`, `run_demo.bash`: play the bag without RViz.
- `docker/demo/evaluate.py`, `check.py`: errors as in Table II of the paper, dropped frames, and the PASS/FAIL line.
