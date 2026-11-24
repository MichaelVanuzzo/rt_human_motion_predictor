# rt_human_motion_predictor

Model-agnostic ROS 2 C++ node for real-time human motion prediction in the [**RT-HMP**](https://github.com/MichaelVanuzzo/rt-hmp) framework.

It buffers incoming `rt_hmp_interfaces/HumanPose` messages, resamples the observation window to match the model's training framerate, invokes the selected Python predictor (`ZERO`, `PVRED`, `HRI`, `DMGNN`, or `AUXFORMER`) via `pybind11` (`rt_hmp_utils`), applies forward kinematics when needed (`hmp_utils`), and publishes the predicted poses as `hiros_skeleton_msgs/SkeletonGroup` (and optionally `rt_hmp_interfaces/HumanPoseSeq` and TF transforms).

## Dependencies

- ROS 2 (Humble) with `rclcpp`, `std_msgs`, `geometry_msgs`, `tf2`, `tf2_ros`, `tf2_geometry_msgs`
- `hiros_skeleton_msgs` (from `pose-estimation`)
- `rt_hmp_interfaces`
- `pybind11`, `yaml-cpp`, `Eigen3`, `Boost`
- Python packages `hmp_utils` and `rt_hmp_utils`

## Node

### `rt_human_motion_predictor`

Executable: `rt_human_motion_predictor` (default node name: `pose_processor`, renamed to `<model>_rt_human_motion_predictor` by `predictor.launch.py`).

Supported models:

- `ZERO`: zero-velocity baseline
- `PVRED`: RNN-based encoder-decoder (joint rotations)
- `HRI`: attention-driven DCT + GCNN network (3D joint positions)
- `DMGNN`: dynamic multiscale graph neural network (joint rotations)
- `AUXFORMER`: spatio-temporal transformer with auxiliary tasks (3D joint positions)

Key parameters:

- `human_pose_input_topic` (`string`): input `rt_hmp_interfaces/HumanPose` topic
- `correction_factor_topic` (`string`, default `""` in node, `"/pose_estimation/correction_factor"` in `predictor.launch.py`): optional `std_msgs/Float64` topic; if non-empty, waits at startup for the anthropometric scale factor before initializing FK (set to `""` to skip calibration and use `1.0`)
- `predicted_skeletons_output_topic` (`string`): output `hiros_skeleton_msgs/SkeletonGroup` topic
- `predicted_human_pose_sequence_output_topic` (`string`, default `""`): optional output `rt_hmp_interfaces/HumanPoseSeq` topic (disabled if empty)
- `publish_skeletons_tfs` (`bool`, default `false` in node, `true` in `predictor.launch.py`): broadcast TF frames for predicted skeleton markers and links
- `starting_predicted_skeletons_id` (`int`, default `1000`): base skeleton ID assigned to predicted frames
- `publish_current_pose` (`bool`, default `true`): prepend the latest observed pose to the published sequence
- `hmp_processing_framerate` (`int`, default `25`): prediction invocation frequency `f_P` (Hz)
- `max_input_framerate` (`int`, default `150`): maximum expected input pose rate (Hz) used to size the circular buffer and warn on faster streams
- `resample_tolerance_percentage` (`double`, default `1.0` in node, `0.1` in `predictor.launch.py`): timestamp jitter tolerance (%) before triggering linear/SLERP resampling (`<= 0` disables resampling)
- `hmp_model` (`string`, default `"ZERO"`): model backend (`ZERO`, `PVRED`, `HRI`, `DMGNN`, `AUXFORMER`)
- `hmp_model_config_file_path` (`string`): path to the model YAML configuration file
- `apply_root_trans` (`bool`, default `true`): apply predicted root translation
- `apply_root_rotation` (`bool`, default `true`): apply root rotation to current and predicted poses
- `indices_to_publish` (`int[]`, default `[]`): subset of frame indices to populate (empty publishes all frames)
- `timing_log_dir` (`string`, default `""`): if non-empty, logs callback/publish timestamps to `predictor_callback_times.csv`, `predictor_publish_times.csv`, and processing durations to `hmp_processing_times.npz` inside `<timing_log_dir>`
- `use_sim_time` (`bool`, default `false` in `predictor.launch.py`): use `/clock` simulation time (e.g., during `ros2 bag play --clock`)

## Usage

Build inside your ROS 2 workspace:

```bash
colcon build --packages-select rt_human_motion_predictor --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Launch directly (or via `pose_prediction_launch`):

```bash
ros2 launch rt_human_motion_predictor predictor.launch.py \
  model:=HRI \
  config_file_path:=/path/to/config_amass_25.yaml \
  human_pose_input_topic:=/pose_estimation/xsens2smpl/human_pose \
  predicted_skeletons_output_topic:=/pose_prediction/skeleton_group \
  predicted_human_pose_sequence_output_topic:=""
```

To run standalone without waiting for `correction_factor` (e.g., for testing with `scale = 1.0`) or with rosbag simulation time:

```bash
ros2 launch rt_human_motion_predictor predictor.launch.py \
  model:=HRI \
  config_file_path:=/path/to/config_amass_25.yaml \
  human_pose_input_topic:=/pose_estimation/xsens2smpl/human_pose \
  predicted_skeletons_output_topic:=/pose_prediction/skeleton_group \
  predicted_human_pose_sequence_output_topic:="" \
  correction_factor_topic:="" \
  use_sim_time:=true
```

## Configuration & Pre-trained Weights

YAML configuration templates for each supported model are provided in [`rt_hmp_utils`](https://github.com/MichaelVanuzzo/rt_hmp_utils). Update the checkpoint path inside the YAML file before running learned models (`HRI`, `AUXFORMER`, `DMGNN`, `PVRED`); the `ZERO` baseline requires no checkpoint.

Pre-trained model weights are **not** included in this repository. See the main [**RT-HMP repository**](https://github.com/MichaelVanuzzo/rt-hmp) for instructions on how to request access to the checkpoints used in the paper.

## Citation

If you use this package or the RT-HMP framework, please cite:

```bibtex
@article{vanuzzo2026rthmp,
  title   = {RT-HMP: A Modular and Extensible Framework for Real-Time Human Motion Prediction},
  author  = {Vanuzzo, Michael and Amadio, Fabio and Guidolin, Mattia and Ivaldi, Serena and Reggiani, Monica},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {11},
  number  = {11},
  pages   = {13207--13214},
  month   = {nov},
  year    = {2026},
  doi     = {10.1109/LRA.2026.3737043}
}
```

## License

Apache License 2.0; see [LICENSE](LICENSE).
