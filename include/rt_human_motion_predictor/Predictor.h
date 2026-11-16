#ifndef RT_HUMAN_MOTION_PREDICTOR_PREDICTOR_H
#define RT_HUMAN_MOTION_PREDICTOR_PREDICTOR_H

#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <filesystem>
#include <fstream>
#include <Eigen/Dense>
#include <boost/circular_buffer.hpp>

#include <pybind11/pybind11.h>

#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/float64.hpp>
#include "rt_hmp_interfaces/msg/human_pose.hpp"
#include "rt_hmp_interfaces/msg/human_pose_seq.hpp"
#include "hiros_skeleton_msgs/msg/skeleton_group.hpp"
#include "hiros_skeleton_msgs/msg/skeleton.hpp"
#include "tf2_ros/transform_broadcaster.h"

#define BASH_MSG_RESET "\033[0m"
#define BASH_MSG_GREEN "\033[32m"
#define BASH_MSG_YELLOW "\033[33m"
#define BASH_MSG_RED "\033[31m"

namespace rt_hmp
{

class Predictor : public rclcpp::Node
{
public:
  Predictor();
  ~Predictor();

private:
  pybind11::object predictor_;
  pybind11::object fk_;

  std::string body_model_type_str_;
  int num_joints_;
  std::vector<std::string> joint_names_;
  std::vector<int> parents_;

  // Correction factor handling
  double correction_factor_;
  bool correction_factor_received_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr correction_factor_subscriber_;

  int model_framerate_;
  int input_frames_;
  int output_frames_;
  bool skip_forward_kinematic_;

  double input_frame_period_ns_;
  double input_timespan_ns_;
  double resample_tolerance_;
  double min_frame_period_ns_;

  int hmp_processing_framerate_;

  bool apply_root_trans_;
  bool apply_root_rotation_;

  std::string msg_frame_;

  std::vector<int64_t> indices_to_publish_;
  int starting_predicted_skeletons_id_;
  bool publish_current_pose_;
  bool publish_skeletons_tfs_;

  rclcpp::Subscription<rt_hmp_interfaces::msg::HumanPose>::SharedPtr human_pose_subscriber_;
  rclcpp::Publisher<hiros_skeleton_msgs::msg::SkeletonGroup>::SharedPtr predicted_skeletons_publisher_;
  rclcpp::Publisher<rt_hmp_interfaces::msg::HumanPoseSeq>::SharedPtr predicted_human_pose_sequence_publisher_;
  rclcpp::TimerBase::SharedPtr hmp_processing_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  int new_frames_;
  boost::circular_buffer<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>> rots_;  // [frames, joints,
                                                                                            // features]
  boost::circular_buffer<Eigen::Vector3d> trans_;                                           // [frames, 1, features]
  boost::circular_buffer<rcl_time_point_value_t> msg_times_ns_;                             // [frames]

  // Performance monitoring (enabled when timing_log_dir is non-empty)
  std::string timing_log_dir_;
  std::ofstream callback_times_csv_;
  std::ofstream publish_times_csv_;
  std::vector<double> processing_times_ms_;
  size_t processing_times_index_;

  // Initialize parameters
  void initialize();

  // Correction factor callback
  void correction_factor_callback(const std_msgs::msg::Float64::SharedPtr msg);

  // Message callbacks
  void human_pose_msg_callback(const rt_hmp_interfaces::msg::HumanPose::SharedPtr msg);

  // Processing callbacks
  void hmp_processing_callback();

  // Helper functions
  void
  compute_forward_kinematics(const std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>& rotations,
                             const std::vector<Eigen::Vector3d>& translations,
                             const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>& current_rot,
                             const Eigen::Vector3d& current_trans, std::vector<Eigen::MatrixX3d>& keypoints);

  void assign_input_rots_trans_from_buffer(
      std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>& input_rots,
      std::vector<Eigen::Vector3d>& input_trans, int64_t& current_timestamp_ns);

  void
  publish_prediction(const std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>& predicted_joints,
                     const std::vector<Eigen::Vector3d>& predicted_trans, const rcl_time_point_value_t& timestamp,
                     const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>& current_rot =
                         Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>(),
                     const Eigen::Vector3d& current_tran = Eigen::Vector3d());

  void assign_skeleton(hiros_skeleton_msgs::msg::Skeleton& skeleton, const Eigen::MatrixX3d& keypoints,
                       const Eigen::MatrixX3d& rots, const rclcpp::Time& src_time, const int& skeleton_id);

  void assign_human_pose(rt_hmp_interfaces::msg::HumanPose& human_pose, const Eigen::MatrixX3d& rot,
                         const Eigen::Vector3d& tran, const rclcpp::Time& msg_time);

  void publish_skeleton_group_tfs(const hiros_skeleton_msgs::msg::SkeletonGroup& skeleton_group);
};

}  // namespace rt_hmp

#endif  // RT_HUMAN_MOTION_PREDICTOR_PREDICTOR_H