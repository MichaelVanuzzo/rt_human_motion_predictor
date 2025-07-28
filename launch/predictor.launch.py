from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    declare_model_arg = DeclareLaunchArgument(
        "model",
        description="Human Motion Predictor model to use. Options: ZERO, PVRED, HRI, DMGNN",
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

    predictor_node = Node(
        package="rt_human_motion_predictor",
        executable="rt_human_motion_predictor",
        name=[model, "_rt_human_motion_predictor"],
        output="screen",
        parameters=[
            {
                "human_pose_input_topic": human_pose_input_topic,
                "correction_factor_topic": "/pose_estimation/correction_factor",  # TODO make this configurable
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
                # "indices_to_publish": [], # Uncomment if you want to specify indices to publish (0 is the first preredicted frame)
            }
        ],
    )
    ld.add_action(predictor_node)

    return ld
