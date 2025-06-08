#ifndef RT_HUMAN_MOTION_PREDICTOR_PREDICTOR_H
#define RT_HUMAN_MOTION_PREDICTOR_PREDICTOR_H

#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <filesystem>
#include <Eigen/Dense>
#include <boost/circular_buffer.hpp>

#include <pybind11/pybind11.h>

#include "rclcpp/rclcpp.hpp"
#include "rt_hmp_interfaces/msg/human_pose.hpp"
#include "rt_hmp_interfaces/msg/human_pose_seq.hpp"
#include "hiros_skeleton_msgs/msg/skeleton_group.hpp"
#include "hiros_skeleton_msgs/msg/skeleton.hpp"
#include "tf2_ros/transform_broadcaster.h"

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

  // Initialize parameters
  void initialize();

  // Message callbacks
  void human_pose_msg_callback(const rt_hmp_interfaces::msg::HumanPose::SharedPtr msg);

  // Processing callbacks
  void hmp_processing_callback();

  // Helper functions
  void assign_input_rots_trans_from_buffer(
      std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>& input_rots,
      std::vector<Eigen::Vector3d>& input_trans, int64_t& last_timestamp_ns);

  void publish_prediction(const std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>& rots,
                          const std::vector<Eigen::Vector3d>& trans, const rcl_time_point_value_t& timestamp,
                          const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>& last_rot =
                              Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>(),
                          const Eigen::Vector3d& last_tran = Eigen::Vector3d());

  void assign_skeleton(hiros_skeleton_msgs::msg::Skeleton& skeleton, const Eigen::MatrixX3d& keypoints,
                       const Eigen::MatrixX3d& rots, const rclcpp::Time& src_time, const int& skeleton_id);

  void assign_human_pose(rt_hmp_interfaces::msg::HumanPose& human_pose, const Eigen::MatrixX3d& rot,
                         const Eigen::Vector3d& tran, const rclcpp::Time& msg_time);

  void publish_skeleton_grup_tfs(const hiros_skeleton_msgs::msg::SkeletonGroup& skeleton_group);
};

}  // namespace rt_hmp

#endif  // RT_HUMAN_MOTION_PREDICTOR_PREDICTOR_H