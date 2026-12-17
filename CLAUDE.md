# CLAUDE.md

## What this is

`hmip_ros` is the ROS 1 (Noetic) implementation of "A 3D Vector Field and Gaze Data Fusion
Framework for Hand Motion Intention Prediction in Human-Robot Collaboration" (Jayasuriya et
al., ICRA 2024). It predicts which of a set of known objects a human hand is reaching for by
fusing (a) a 3D vector-field representation of the hand trajectory with (b) gaze fixations,
weighted by stationary gaze entropy, in a Naive Bayes classifier. Python only, no training.

## Packages

- `prediction_msgs` - `Prediction.msg` (header, probabilities[], labels[], best, best_probability, best_label).
- `hmip_framework` - the method:
  - `src/predict_hand_vf.py`: subscribes `/hand_tracker/hand_traj` (JointTrajectoryPoint:
    positions = hand xyz [m], velocities = hand velocity). Builds a live 3D vector field on a
    41^3 grid ([-1,1] m, `disc_param` 0.05) and one "database" field per object (straight
    line from the trajectory start to the object's `h` location); score = cosine similarity
    over cells behind the hand's motion plane (`include/hmip_framework/vf3D_class.py`,
    `dynamic_target.py`, `vf_recognize.py`). Fields reset after 0.1 s of zero velocity.
    Publishes `~prediction`.
  - `src/predict_gaze.py`: subscribes `/gaze_tracker/gaze_traj` (positions = eye position,
    velocities = gaze direction); a fixation hits object `g` if cos(angle) > `gaze_hit_threshold`.
    Publishes one-hot `~prediction`.
  - `src/predict_nbc.py`: half-normal likelihood on VF scores + gaze counts posterior scaled by
    (1 - stationary gaze entropy), summed in log space; publishes `~comb_prediction`,
    `~hand_prediction`, `~gaze_prediction` at 30 Hz. Gaze counts reset when the hand stops.
  - `config/object_locations*.yaml`: per-object `h` (hand target, m, camera frame), `g` (gaze target), `id`.
  - `launch/dataset_full_pipeline.launch`: trackers + three predictors + image_view (used with the authors' rosbag).
- `hand_gaze_trackers` - mediapipe-based hand (`handtrack.py`) and face/iris gaze (`gazetrack.py`)
  trackers reading `/usb_cam/image_raw` + `camera_info`. Optional; any tracker publishing the two topics works.

## Build

Catkin workspace, ROS Noetic, Python 3.8:

    cd ~/catkin_ws/src && git clone https://github.com/maleenj/hmip_ros
    cd .. && catkin_make && source devel/setup.bash

Python deps: numpy, scipy, tf (python3-tf), mediapipe + opencv for the trackers.
`prediction_msgs` also needs `moveit_msgs`, `nav_msgs`, `visualization_msgs`.

## Run

Authors' route (dataset no longer downloadable): `roslaunch hmip_framework dataset_full_pipeline.launch`
then `rosbag play 2023-09-07-hi-g-exp01-raw01.bag`. Real time: the per-modality launch files with a `usb_cam`.

## Docker (replication)

- `Dockerfile` (ros:noetic-ros-base-focal, apt-only deps, catkin_make -j3, non-root user `hmip`).
- `docker/run_demo.sh` (default CMD): roslaunch `docker/demo.launch` (the three predictor nodes
  with the dataset01 config and the parameters of `dataset_full_pipeline.launch`), then
  `docker/synthetic_reach.py` publishes synthetic minimum-jerk reaches and gaze rays, scores
  VF-only and NBC predictions at 50 % / end of each reach and prints `[demo] RESULT: PASS|FAIL`.
  `HMIP_TRIALS` (default 3) sets reaches per target and condition; `HMIP_OUT_DIR` keeps the CSV.
- mediapipe is not installed: no release with the legacy `mp.solutions` API for Python 3.8 is left on PyPI,
  so `hand_gaze_trackers` nodes are built but cannot run in the image.

    docker build -t osrr/maleenj__hmip_ros:demo .
    docker run --rm --cpus=3 osrr/maleenj__hmip_ros:demo
