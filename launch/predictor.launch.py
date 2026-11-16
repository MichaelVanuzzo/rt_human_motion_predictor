from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    ld = LaunchDescription()

    declare_model_arg = DeclareLaunchArgument(
        "model",
        description="Human Motion Predictor model to use. Options: ZERO, PVRED, HRI, DMGNN, AUXFORMER",
    )
    ld.add_action(declare_model_arg)
    model = LaunchConfiguration("model")

    declare_config_file_path_arg = DeclareLaunchArgument(
        "config_file_path",
        description="Path to the configuration file for the selected model",
    )
    ld.add_action(declare_config_file_path_arg)
    config_file_path = LaunchConfiguration("config_file_path")

    declare_human_pose_input_topic_arg = DeclareLaunchArgument("human_pose_input_topic", description="Input topic for human pose data")
    ld.add_action(declare_human_pose_input_topic_arg)
    human_pose_input_topic = LaunchConfiguration("human_pose_input_topic")

    declare_predicted_skeletons_output_topic_arg = DeclareLaunchArgument("predicted_skeletons_output_topic", description="Output topic for predicted skeletons")
    ld.add_action(declare_predicted_skeletons_output_topic_arg)
    predicted_skeletons_output_topic = LaunchConfiguration("predicted_skeletons_output_topic")

    declare_predicted_human_pose_sequence_output_topic_arg = DeclareLaunchArgument(
        "predicted_human_pose_sequence_output_topic",
        description="Output topic for predicted human pose sequence",
    )
    ld.add_action(declare_predicted_human_pose_sequence_output_topic_arg)
    predicted_human_pose_sequence_output_topic = LaunchConfiguration("predicted_human_pose_sequence_output_topic")

    declare_use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (bag) clock if true",
    )
    ld.add_action(declare_use_sim_time_arg)
    use_sim_time = LaunchConfiguration("use_sim_time")

    declare_correction_factor_topic_arg = DeclareLaunchArgument(
        "correction_factor_topic",
        default_value="/pose_estimation/correction_factor",
        description="Float64 topic for anthropometric scale correction factor (empty to use 1.0)",
    )
    ld.add_action(declare_correction_factor_topic_arg)
    correction_factor_topic = LaunchConfiguration("correction_factor_topic")

    declare_timing_log_dir_arg = DeclareLaunchArgument(
        "timing_log_dir",
        default_value="",
        description="Optional directory for timing CSV/NPZ logs (disabled if empty)",
    )
    ld.add_action(declare_timing_log_dir_arg)
    timing_log_dir = LaunchConfiguration("timing_log_dir")

    predictor_node = Node(
        package="rt_human_motion_predictor",
        executable="rt_human_motion_predictor",
        name=[model, "_rt_human_motion_predictor"],
        output="screen",
        parameters=[
            {
                "human_pose_input_topic": human_pose_input_topic,
                "correction_factor_topic": correction_factor_topic,
                "predicted_skeletons_output_topic": predicted_skeletons_output_topic,
                "predicted_human_pose_sequence_output_topic": predicted_human_pose_sequence_output_topic,
                "publish_skeletons_tfs": True,
                "starting_predicted_skeletons_id": 1000,
                "publish_current_pose": True,
                "hmp_processing_framerate": 25,
                "max_input_framerate": 150,
                "resample_tolerance_percentage": 0.1,
                "hmp_model": model,
                "hmp_model_config_file_path": config_file_path,
                "apply_root_trans": True,
                "apply_root_rotation": True,
                "timing_log_dir": timing_log_dir,
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                # "indices_to_publish": [], # Uncomment if you want to specify indices to publish (0 is the first preredicted frame)
            }
        ],
    )
    ld.add_action(predictor_node)

    return ld
