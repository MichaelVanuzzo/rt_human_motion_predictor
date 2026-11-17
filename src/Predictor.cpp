#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <iostream>
#include <cmath>
#include <cstdlib>
#include <map>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "rt_hmp_interfaces/msg/human_pose.hpp"
#include "rt_hmp_interfaces/msg/human_pose_seq.hpp"
#include "hiros_skeleton_msgs/msg/skeleton_group.hpp"
#include "hiros_skeleton_msgs/msg/skeleton.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "rt_human_motion_predictor/Predictor.h"
#include "rt_hmp_interfaces/Utils.h"

#include <pybind11/pybind11.h>
#include <pybind11/embed.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>
namespace py = pybind11;

rt_hmp::Predictor::Predictor() : Node("pose_processor"), correction_factor_(1.0), correction_factor_received_(false)
{
  RCLCPP_INFO(this->get_logger(), "Node pose_processor started - waiting for correction factor");

  // Declare parameter for correction factor topic
  this->declare_parameter("correction_factor_topic", "");

  // Create subscription to correction factor topic
  auto correction_factor_topic = this->get_parameter("correction_factor_topic").as_string();
  if (!correction_factor_topic.empty())
  {
    correction_factor_subscriber_ = this->create_subscription<std_msgs::msg::Float64>(
        correction_factor_topic, rclcpp::QoS(10).transient_local(),
        std::bind(&rt_hmp::Predictor::correction_factor_callback, this, std::placeholders::_1));

    // Wait for correction factor
    RCLCPP_INFO(this->get_logger(), "Waiting for correction factor on topic: %s", correction_factor_topic.c_str());
    while (!correction_factor_received_ && rclcpp::ok())
    {
      rclcpp::spin_some(this->get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (correction_factor_received_)
    {
      RCLCPP_INFO(this->get_logger(), "Correction factor received: %f", correction_factor_);
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Failed to receive correction factor, using default value: %f",
                  correction_factor_);
    }
  }
  else
  {
    RCLCPP_WARN(this->get_logger(), "No correction factor topic specified, using default value: %f",
                correction_factor_);
  }

  initialize();
}

rt_hmp::Predictor::~Predictor()
{
  if (callback_times_csv_.is_open())
  {
    callback_times_csv_.close();
  }
  if (publish_times_csv_.is_open())
  {
    publish_times_csv_.close();
  }

  // Save processing times to NPZ file before shutdown
  if (!timing_log_dir_.empty() && !processing_times_ms_.empty())
  {
    try
    {
      py::gil_scoped_acquire acquire;

      // Import numpy
      py::module_ np = py::module_::import("numpy");

      // Convert vector to numpy array
      py::array_t<double> times_array(processing_times_ms_.size());
      auto buf = times_array.request();
      double* ptr = static_cast<double*>(buf.ptr);
      std::copy(processing_times_ms_.begin(), processing_times_ms_.end(), ptr);

      // Save as NPZ file
      auto filename = (std::filesystem::path(timing_log_dir_) / "hmp_processing_times.npz").string();
      py::dict data;
      data["processing_times_ms"] = times_array;
      data["count"] = py::cast(processing_times_index_);

      np.attr("savez")(filename, **data);

      RCLCPP_INFO(get_logger(), "Saved %zu processing times to %s", processing_times_index_, filename.c_str());
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(get_logger(), "Failed to save processing times: %s", e.what());
    }
  }

  // Shutdown the Python interpreter safely
  // Only finalize if the interpreter is still initialized
  if (Py_IsInitialized())
  {
    // Acquire the GIL before finalizing
    py::gil_scoped_acquire acquire;
    py::finalize_interpreter();
  }
}

void rt_hmp::Predictor::initialize()
{
  RCLCPP_INFO(get_logger(), "Node pose_processor started");

  // Declare parameters
  this->declare_parameter("human_pose_input_topic", "");
  this->declare_parameter("predicted_skeletons_output_topic", "");
  this->declare_parameter("predicted_human_pose_sequence_output_topic", "");
  this->declare_parameter("publish_skeletons_tfs", false);
  this->declare_parameter("starting_predicted_skeletons_id", 1000);
  this->declare_parameter("publish_current_pose", true);
  this->declare_parameter("hmp_processing_framerate", 25);
  this->declare_parameter("max_input_framerate", 150);
  this->declare_parameter("resample_tolerance_percentage", 1.0);
  this->declare_parameter("hmp_model", "ZERO");
  this->declare_parameter("hmp_model_config_file_path", "");
  this->declare_parameter("apply_root_trans", true);
  this->declare_parameter("apply_root_rotation", true);
  this->declare_parameter("indices_to_publish", std::vector<int>{});
  this->declare_parameter("timing_log_dir", "");

  // Create subscription
  std::string human_pose_input_topic = get_parameter("human_pose_input_topic").as_string();
  human_pose_subscriber_ = create_subscription<rt_hmp_interfaces::msg::HumanPose>(
      human_pose_input_topic, 10, std::bind(&rt_hmp::Predictor::human_pose_msg_callback, this, std::placeholders::_1));

  // Create publishers
  std::string predicted_skeletons_output_topic = get_parameter("predicted_skeletons_output_topic").as_string();
  predicted_skeletons_publisher_ =
      create_publisher<hiros_skeleton_msgs::msg::SkeletonGroup>(predicted_skeletons_output_topic, 10);

  starting_predicted_skeletons_id_ = get_parameter("starting_predicted_skeletons_id").as_int();
  publish_current_pose_ = get_parameter("publish_current_pose").as_bool();

  std::string predicted_human_pose_sequence_output_topic =
      get_parameter("predicted_human_pose_sequence_output_topic").as_string();
  if (!predicted_human_pose_sequence_output_topic.empty())
  {
    predicted_human_pose_sequence_publisher_ =
        create_publisher<rt_hmp_interfaces::msg::HumanPoseSeq>(predicted_human_pose_sequence_output_topic, 10);
  }

  publish_skeletons_tfs_ = get_parameter("publish_skeletons_tfs").as_bool();
  if (publish_skeletons_tfs_)
  {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  // Create timer for hmp processing
  hmp_processing_framerate_ = get_parameter("hmp_processing_framerate").as_int();
  hmp_processing_timer_ =
      create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / hmp_processing_framerate_)),
                        std::bind(&rt_hmp::Predictor::hmp_processing_callback, this));

  // Load the configuration file path
  std::string config_file_path = get_parameter("hmp_model_config_file_path").as_string();
  config_file_path = rt_hmp::expand_user(config_file_path);

  // Initialize Python interpreter
  py::initialize_interpreter();
  RCLCPP_INFO(this->get_logger(), "Python interpreter initialized");

  // Import the hmp_utils module
  auto hmp_utils_module = pybind11::module_::import("hmp_utils");
  auto body_model_type_smpl = hmp_utils_module.attr("BodyModelType").attr("SMPL");
  auto body_model_type_h36m = hmp_utils_module.attr("BodyModelType").attr("H36M");

  // Import the rt_hmp_utils module
  auto rt_hmp_utils_module = pybind11::module_::import("rt_hmp_utils");

  // Output skeleton parameters
  apply_root_trans_ = get_parameter("apply_root_trans").as_bool();
  apply_root_rotation_ = get_parameter("apply_root_rotation").as_bool();
  indices_to_publish_ = get_parameter("indices_to_publish").as_integer_array();

  // Processor initialization
  std::string hmp_model_name = get_parameter("hmp_model").as_string();
  auto hmp_model = rt_hmp_utils_module.attr("HmpModels").attr(hmp_model_name.c_str());
  predictor_ = rt_hmp_utils_module.attr("HumanMotionPredictor")(
      hmp_model, config_file_path, py::arg("apply_root_rotation") = apply_root_rotation_);
  auto processor = predictor_.attr("get_processor")();
  model_framerate_ = processor.attr("get_framerate")().cast<int>();
  auto model_frames = processor.attr("get_model_frames")().cast<std::tuple<int, int>>();
  std::tie(input_frames_, output_frames_) = model_frames;
  auto body_model_type = processor.attr("get_body_model_type")();

  // Set up body constants
  pybind11::object body_constants;
  if (body_model_type.is(body_model_type_smpl))
  {
    body_constants = hmp_utils_module.attr("SmplConstants");
    body_model_type_str_ = "smpl";
  }
  else if (body_model_type.is(body_model_type_h36m))
  {
    body_constants = hmp_utils_module.attr("H36MConstants");
    body_model_type_str_ = "h36m";
  }
  else
  {
    std::string error_message = "Unknown body model type: " + py::str(body_model_type).cast<std::string>();
    RCLCPP_ERROR(get_logger(), error_message.c_str());
    throw std::runtime_error(error_message);
  }
  joint_names_ = body_constants.attr("JOINT_NAMES").cast<std::vector<std::string>>();
  parents_ = body_constants.attr("PARENTS").cast<std::vector<int>>();

  // Forward kinematic initialization
  skip_forward_kinematic_ = processor.attr("forward_kinematic_in_process")().cast<bool>();
  fk_ = hmp_utils_module.attr("ForwardKinematics")(body_constants.attr("OFFSETS"), body_constants.attr("PARENTS"),
                                                   py::arg("correction_factor") = correction_factor_);
  fk_.attr("set_body_model_type")(body_constants.attr("BODY_MODEL_TYPE"));

  // Set resampling-related parameters
  int max_framerate = get_parameter("max_input_framerate").as_int();
  min_frame_period_ns_ = 1e9 / static_cast<double>(max_framerate);
  int max_frame_rate_factor =
      static_cast<int>(std::ceil(static_cast<double>(max_framerate) / static_cast<double>(model_framerate_)));
  input_frame_period_ns_ = 1e9 / model_framerate_;
  input_timespan_ns_ = input_frames_ * input_frame_period_ns_;
  int buffer_size = input_frames_ * max_frame_rate_factor;
  double resample_tolerance_percentage_ = get_parameter("resample_tolerance_percentage").as_double();
  resample_tolerance_ = resample_tolerance_percentage_ / 100.0;

  // If indices_to_publish_ is empty, publish all frames (including the current pose if enabled).
  // If indices_to_publish_ is provided and publish_current_pose_ is true, shift all indices by 1
  // to account for the current pose being prepended to the output sequence.
  if (indices_to_publish_.empty())
  {
    int total_frames = output_frames_ + (publish_current_pose_ ? 1 : 0);
    for (int i = 0; i < total_frames; ++i)
    {
      indices_to_publish_.push_back(i);
    }
  }
  else
  {
    if (publish_current_pose_)
    {
      for (auto& index : indices_to_publish_)
      {
        ++index;
      }
    }
  }

  // Initialize the buffers with appropriate sizes
  num_joints_ = body_constants.attr("NUM_KEYPOINTS").cast<int>();
  rots_.set_capacity(buffer_size);
  trans_.set_capacity(buffer_size);
  msg_times_ns_.set_capacity(buffer_size);

  new_frames_ = 0;

  // Optional timing logging
  timing_log_dir_ = rt_hmp::expand_user(get_parameter("timing_log_dir").as_string());
  processing_times_index_ = 0;
  if (!timing_log_dir_.empty())
  {
    std::filesystem::create_directories(timing_log_dir_);
    auto cb_path = std::filesystem::path(timing_log_dir_) / "predictor_callback_times.csv";
    auto pub_path = std::filesystem::path(timing_log_dir_) / "predictor_publish_times.csv";

    callback_times_csv_.open(cb_path, std::ios::app);
    if (!callback_times_csv_.is_open())
    {
      RCLCPP_WARN(get_logger(), "Unable to open %s for writing", cb_path.c_str());
    }

    publish_times_csv_.open(pub_path, std::ios::app);
    if (!publish_times_csv_.is_open())
    {
      RCLCPP_WARN(get_logger(), "Unable to open %s for writing", pub_path.c_str());
    }

    processing_times_ms_.reserve(100000);
    RCLCPP_INFO(get_logger(), "Logging timing data to: %s", timing_log_dir_.c_str());
  }

  RCLCPP_INFO(get_logger(), "Initialization complete.");
}

void rt_hmp::Predictor::correction_factor_callback(const std_msgs::msg::Float64::SharedPtr msg)
{
  correction_factor_ = msg->data;
  correction_factor_received_ = true;
  RCLCPP_INFO(this->get_logger(), "Correction factor received: %f", correction_factor_);
}

void rt_hmp::Predictor::human_pose_msg_callback(const rt_hmp_interfaces::msg::HumanPose::SharedPtr msg)
{
  int64_t starting_time = callback_times_csv_.is_open() ? this->now().nanoseconds() : 0;

  // Check if the received msg is of the correct body model type
  if (msg->body_model_type != body_model_type_str_)
  {
    RCLCPP_ERROR(get_logger(), "Received body model type '%s' does not match the loaded model's type '%s'.",
                 msg->body_model_type.c_str(), body_model_type_str_.c_str());
    return;
  }

  // Check if the received msg has the correct number of joints
  if (static_cast<int>(msg->num_joints) != num_joints_)
  {
    RCLCPP_ERROR(get_logger(), "Received number of joints (%d) does not match the expected number of joints (%d).",
                 msg->num_joints, num_joints_);
    return;
  }

  // Check if the received msg has the correct number of rotations
  if (msg->rots.size() != static_cast<size_t>(num_joints_ * 3))
  {
    RCLCPP_ERROR(get_logger(), "Invalid rotation data size: got %zu, expected %d", msg->rots.size(), num_joints_ * 3);
    return;
  }

  // Save the received msg to the buffers
  rots_.push_back(
      Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>(msg->rots.data(), num_joints_, 3));
  trans_.push_back(Eigen::Vector3d(msg->trans.x, msg->trans.y, msg->trans.z));
  const auto new_timestamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
  if (!msg_times_ns_.empty())
  {
    const auto prev_timestamp_ns = msg_times_ns_.back();
    if (std::abs(new_timestamp_ns - prev_timestamp_ns) < min_frame_period_ns_)
    {
      RCLCPP_WARN(get_logger(),
                  BASH_MSG_YELLOW
                  "Received 2 messages with a time difference that is too small: %.1f ns < %.1f ns. The input frame "
                  "rate may be higher than the one indicated in the node configuration." BASH_MSG_RESET,
                  static_cast<double>(new_timestamp_ns - prev_timestamp_ns), min_frame_period_ns_);
    }
  }
  msg_times_ns_.push_back(new_timestamp_ns);

  if (msg->header.frame_id != msg_frame_)
  {
    msg_frame_ = msg->header.frame_id;
  }

  new_frames_++;

  if (callback_times_csv_.is_open())
  {
    int64_t timestamp = rclcpp::Time(msg->header.stamp).nanoseconds();
    callback_times_csv_ << timestamp << "," << starting_time << "\n";
  }
}

void rt_hmp::Predictor::hmp_processing_callback()
{
  // Check if there are enough new frames to process
  if (new_frames_ < input_frames_)
  {
    RCLCPP_WARN(get_logger(),
                BASH_MSG_YELLOW "Not enough new frames to process: %d < %d. Waiting for more frames." BASH_MSG_RESET,
                new_frames_, input_frames_);
    return;
  }
  new_frames_ = input_frames_ - 1;

  // Resample the data if needed, keep the original if not
  std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>> input_rots;
  std::vector<Eigen::Vector3d> input_trans;
  int64_t current_timestamp_ns;
  assign_input_rots_trans_from_buffer(input_rots, input_trans, current_timestamp_ns);

  if (input_rots.empty() || input_trans.empty())
  {
    RCLCPP_ERROR(get_logger(), "Input rotations or translations are empty after resampling.");
    return;
  }

  // Allocate output vectors for the predicted rotations and translations
  std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>> output_rots;
  std::vector<Eigen::Vector3d> output_trans;
  output_rots.resize(output_frames_);
  output_trans.resize(output_frames_);

  // Process the buffers with the hmp model
  auto start_time = std::chrono::high_resolution_clock::now();

  try
  {
    // Create contiguous buffers for input rotations and translations
    auto buffer_rots = std::make_unique<double[]>(input_frames_ * num_joints_ * 3);
    auto buffer_trans = std::make_unique<double[]>(input_frames_ * 3);

    // Copy data from vector of matrices to contiguous buffer
    for (int frame_idx = 0; frame_idx < input_frames_; frame_idx++)
    {
      std::memcpy(buffer_rots.get() + frame_idx * num_joints_ * 3, input_rots[frame_idx].data(),
                  sizeof(double) * num_joints_ * 3);
      std::memcpy(buffer_trans.get() + frame_idx * 3, input_trans[frame_idx].data(), sizeof(double) * 3);
    }

    auto prediction = predictor_.attr("hmp_processing_callback")(
        py::array_t<double>({ input_frames_, num_joints_, 3 },
                            { num_joints_ * 3 * sizeof(double), 3 * sizeof(double), sizeof(double) },
                            buffer_rots.get()),
        py::array_t<double>({ input_frames_, 1, 3 }, { 3 * sizeof(double), 3 * sizeof(double), sizeof(double) },
                            buffer_trans.get()));

    // Extract the predicted rotations and translations from the Python prediction object
    py::array_t<double> pred_rots = prediction.attr("__getitem__")(0).cast<py::array_t<double>>();
    py::array_t<double> pred_trans = prediction.attr("__getitem__")(1).cast<py::array_t<double>>();

    // Get the raw data pointers and strides for the predicted rotations and translations
    auto rots_info = pred_rots.request();
    auto trans_info = pred_trans.request();
    double* rots_ptr = static_cast<double*>(rots_info.ptr);
    double* trans_ptr = static_cast<double*>(trans_info.ptr);
    const size_t rots_frame_stride = rots_info.strides[0] / sizeof(double);
    const size_t rots_joint_stride = rots_info.strides[1] / sizeof(double);
    const size_t rots_coord_stride = rots_info.strides[2] / sizeof(double);
    const size_t trans_frame_stride = trans_info.strides[0] / sizeof(double);
    const size_t trans_coord_stride = trans_info.strides[2] / sizeof(double);

    // Fill the output vectors with the predicted rotations and translations
    for (int frame_idx = 0; frame_idx < output_frames_; frame_idx++)
    {
      // Rotations
      output_rots[frame_idx] = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>(num_joints_, 3);
      for (int joint_idx = 0; joint_idx < num_joints_; joint_idx++)
      {
        for (int coordinate_idx = 0; coordinate_idx < 3; coordinate_idx++)
        {
          output_rots[frame_idx](joint_idx, coordinate_idx) =
              rots_ptr[frame_idx * rots_frame_stride + joint_idx * rots_joint_stride +
                       coordinate_idx * rots_coord_stride];
        }
      }

      // Translations
      if (apply_root_trans_)
      {
        for (size_t coordinate_idx = 0; coordinate_idx < 3; coordinate_idx++)
        {
          output_trans[frame_idx](coordinate_idx) =
              trans_ptr[frame_idx * trans_frame_stride + coordinate_idx * trans_coord_stride];
        }
      }
      else
      {
        output_trans[frame_idx] = Eigen::Vector3d::Zero();
      }
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(get_logger(), "Exception during hmp processing: %s", e.what());
    return;
  }

  auto end_time = std::chrono::high_resolution_clock::now();
  double hmp_processing_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
  double hmp_processing_framerate = 1000.0 / hmp_processing_time_ms;

  // Store processing time for later analysis when timing logging is enabled
  if (!timing_log_dir_.empty() && processing_times_index_ < processing_times_ms_.capacity())
  {
    processing_times_ms_.push_back(hmp_processing_time_ms);
    processing_times_index_++;
  }

  RCLCPP_DEBUG(get_logger(), "HMP Processing time: %.3f ms, HMP Processing FPS: %.1f fps", hmp_processing_time_ms,
               hmp_processing_framerate);

  if (hmp_processing_framerate < hmp_processing_framerate_)
  {
    RCLCPP_WARN(get_logger(),
                BASH_MSG_YELLOW "Processing is too slow! Achieved: %.1f fps, Required: %d fps" BASH_MSG_RESET,
                hmp_processing_framerate, hmp_processing_framerate_);
  }

  // Publish the prediction
  if (publish_current_pose_)
  {
    publish_prediction(output_rots, output_trans, current_timestamp_ns, input_rots.back(), input_trans.back());
  }
  else
  {
    publish_prediction(output_rots, output_trans, current_timestamp_ns);
  }
}

void rt_hmp::Predictor::assign_input_rots_trans_from_buffer(
    std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>& input_rots,
    std::vector<Eigen::Vector3d>& input_trans, int64_t& current_timestamp_ns)
{
  // Check if the time window of the arrived frames is wide enough
  if ((msg_times_ns_.back() - msg_times_ns_.front()) < input_timespan_ns_)
  {
    RCLCPP_INFO(get_logger(),
                "Skipping this processor callback because there's not enough time between the first and last "
                "message: "
                "%.2fms < %.2fms",
                (msg_times_ns_.back() - msg_times_ns_.front()) / 1e6, input_timespan_ns_ / 1e6);
    input_rots.clear();
    input_trans.clear();
    return;
  }

  // Filter and sort frames based on timestamp
  std::vector<int> filtered_indices;
  filtered_indices.reserve(msg_times_ns_.size());
  rcl_time_point_value_t threshold_time = msg_times_ns_.back() - input_timespan_ns_ - input_frame_period_ns_;

  // Filter indices based on the threshold time
  for (size_t i = 0; i < msg_times_ns_.size(); ++i)
  {
    if (msg_times_ns_[i] >= threshold_time)
    {
      filtered_indices.emplace_back(i);
    }
  }

  // Sort indices based on their timestamps
  std::sort(filtered_indices.begin(), filtered_indices.end(),
            [this](int a, int b) { return msg_times_ns_[a] < msg_times_ns_[b]; });

  // Prepare the output vectors with the filtered and sorted data
  std::vector<int64_t> sorted_timestamps;
  std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>> sorted_rots;
  std::vector<Eigen::Vector3d> sorted_trans;

  sorted_timestamps.reserve(filtered_indices.size());
  sorted_rots.reserve(filtered_indices.size());
  sorted_trans.reserve(filtered_indices.size());

  // Fill the sorted vectors with the filtered and sorted data
  for (int idx : filtered_indices)
  {
    sorted_timestamps.emplace_back(msg_times_ns_[idx]);
    sorted_rots.emplace_back(rots_[idx]);
    sorted_trans.emplace_back(trans_[idx]);
  }

  // Resample the data if necessary
  bool need_resample = false;
  if (resample_tolerance_ > 0)
  {
    if (sorted_timestamps.size() < static_cast<std::size_t>(input_frames_))
    {
      need_resample = true;
    }
    else
    {
      // Check if the timestamps are within the expected frame period
      for (size_t i = 1; i < sorted_timestamps.size(); ++i)
      {
        int64_t delta = sorted_timestamps[i] - sorted_timestamps[i - 1];
        int64_t upper_limit = input_frame_period_ns_ * (1.0 + resample_tolerance_);
        int64_t lower_limit = input_frame_period_ns_ * (1.0 - resample_tolerance_);

        if (delta > upper_limit || delta < lower_limit)
        {
          need_resample = true;
          break;
        }
      }
    }
  }

  if (need_resample)
  {
    if (sorted_timestamps.size() < 2)
    {
      input_rots.clear();
      input_trans.clear();
      return;
    }

    // Create resampling timestamps
    std::vector<int64_t> resampling_timestamps(input_frames_);
    int64_t start_time = sorted_timestamps.back() - input_frame_period_ns_ * (input_frames_ - 1);
    for (int i = 0; i < input_frames_; ++i)
    {
      resampling_timestamps[i] = start_time + i * input_frame_period_ns_;
    }

    // Resample rots and trans
    resampleArray(sorted_rots, sorted_timestamps, resampling_timestamps, input_rots);
    resampleArray(sorted_trans, sorted_timestamps, resampling_timestamps, input_trans);
  }
  else
  {
    // If no resampling is needed, move the sorted data
    input_rots = std::move(sorted_rots);
    input_trans = std::move(sorted_trans);
  }

  // Ensure input_rots and input_trans does not exceed input_frames_ size
  if (input_rots.size() > static_cast<std::size_t>(input_frames_))
  {
    input_rots.erase(input_rots.begin(), input_rots.begin() + (input_rots.size() - input_frames_));
  }
  if (input_trans.size() > static_cast<std::size_t>(input_frames_))
  {
    input_trans.erase(input_trans.begin(), input_trans.begin() + (input_trans.size() - input_frames_));
  }

  if (input_rots.size() < static_cast<std::size_t>(input_frames_) ||
      input_trans.size() < static_cast<std::size_t>(input_frames_))
  {
    input_rots.clear();
    input_trans.clear();
    return;
  }

  // Assign the current timestamp from the sorted timestamps
  current_timestamp_ns = sorted_timestamps.back();
  return;
}

void rt_hmp::Predictor::publish_prediction(
    const std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>& predicted_joints,
    const std::vector<Eigen::Vector3d>& predicted_trans, const rcl_time_point_value_t& timestamp_ns,
    const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>& current_rot, const Eigen::Vector3d& current_tran)
{
  int add_current_frame_flag = current_rot.isZero() ? 0 : 1;

  // Get keypoint positions using forward kinematics if needed
  std::vector<Eigen::MatrixX3d> rotations;
  std::vector<Eigen::MatrixX3d> keypoints;
  rotations.resize(predicted_joints.size() + add_current_frame_flag);
  keypoints.resize(predicted_joints.size() + add_current_frame_flag);

  if (skip_forward_kinematic_)
  {
    // If the current rotation and translation are provided, add them to the keypoints
    if (add_current_frame_flag == 1)
    {
      std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>> empty_rots;
      std::vector<Eigen::Vector3d> empty_trans;
      compute_forward_kinematics(empty_rots, empty_trans, current_rot, current_tran, keypoints);
    }

    // Scale predicted 3D joint positions and apply root translations
    for (size_t frame_idx = 0; frame_idx < predicted_joints.size(); ++frame_idx)
    {
      keypoints[frame_idx + add_current_frame_flag] = predicted_joints[frame_idx] * correction_factor_;
      keypoints[frame_idx + add_current_frame_flag].rowwise() += predicted_trans[frame_idx].transpose();
    }

    // With skip_forward_kinematic_, the rotations are not provided, so we fill them with zeros
    for (auto& rot : rotations)
    {
      rot = Eigen::MatrixX3d::Zero(num_joints_, 3);
    }
  }
  else
  {
    // If forward kinematics is not skipped, compute the keypoints using the provided rotations and translations
    compute_forward_kinematics(predicted_joints, predicted_trans, current_rot, current_tran, keypoints);

    if (add_current_frame_flag == 1)
    {
      rotations[0] = current_rot;
    }
    for (size_t i = 0; i < predicted_joints.size(); ++i)
    {
      rotations[i + add_current_frame_flag] = predicted_joints[i];
    }
  }

  // Create SkeletonGroup message
  hiros_skeleton_msgs::msg::SkeletonGroup skeleton_group = hiros_skeleton_msgs::msg::SkeletonGroup();
  skeleton_group.header.stamp = rclcpp::Time(timestamp_ns);
  skeleton_group.header.frame_id = msg_frame_;
  skeleton_group.skeletons.reserve(keypoints.size());

  // Create HumanPoseSeq message if needed
  rt_hmp_interfaces::msg::HumanPoseSeq human_pose_seq;
  if (predicted_human_pose_sequence_publisher_ != nullptr)
  {
    human_pose_seq = rt_hmp_interfaces::msg::HumanPoseSeq();
    human_pose_seq.header.stamp = rclcpp::Time(timestamp_ns);
    human_pose_seq.header.frame_id = msg_frame_;
    human_pose_seq.framerate = model_framerate_;
    human_pose_seq.poses.reserve(keypoints.size());
  }

  for (size_t idx = 0; idx < keypoints.size(); ++idx)
  {
    // Check if index should be published and continue if not
    if (!indices_to_publish_.empty())
    {
      // Skip this iteration if the current index is not in indices_to_publish_
      if (std::find(indices_to_publish_.begin(), indices_to_publish_.end(), static_cast<int>(idx)) ==
          indices_to_publish_.end())
        continue;
    }

    rclcpp::Time prediction_timestamp =
        rclcpp::Time(timestamp_ns + (idx + 1 - add_current_frame_flag) * input_frame_period_ns_);

    // Create and add Skeleton message
    skeleton_group.skeletons.emplace_back();
    assign_skeleton(skeleton_group.skeletons.back(), keypoints[idx], rotations[idx], prediction_timestamp,
                    starting_predicted_skeletons_id_ + idx + 1 - add_current_frame_flag);

    // Add HumanPose message to sequence if publisher exists
    if (predicted_human_pose_sequence_publisher_ != nullptr)
    {
      const Eigen::Vector3d& pose_trans =
          (add_current_frame_flag == 1 && idx == 0) ? current_tran : predicted_trans[idx - add_current_frame_flag];
      human_pose_seq.poses.emplace_back();
      assign_human_pose(human_pose_seq.poses.back(), rotations[idx], pose_trans, prediction_timestamp);
    }
  }

  // Publish messages
  predicted_skeletons_publisher_->publish(skeleton_group);

  if (publish_times_csv_.is_open())
  {
    int64_t ending_time = this->now().nanoseconds();
    int64_t timestamp = rclcpp::Time(skeleton_group.header.stamp).nanoseconds();
    publish_times_csv_ << timestamp << "," << ending_time << "\n";
  }

  if (publish_skeletons_tfs_)
  {
    publish_skeleton_group_tfs(skeleton_group);
  }

  if (predicted_human_pose_sequence_publisher_ != nullptr)
  {
    predicted_human_pose_sequence_publisher_->publish(human_pose_seq);
  }
}

void rt_hmp::Predictor::compute_forward_kinematics(
    const std::vector<Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>& rotations,
    const std::vector<Eigen::Vector3d>& translations,
    const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>& current_rot, const Eigen::Vector3d& current_trans,
    std::vector<Eigen::MatrixX3d>& keypoints)
{
  int add_current_frame_flag = current_rot.isZero() ? 0 : 1;
  int total_frames = rotations.size() + add_current_frame_flag;

  // Create contiguous buffers for rotations and translations
  auto buffer_rots = std::make_unique<double[]>(total_frames * num_joints_ * 3);
  auto buffer_trans = std::make_unique<double[]>(total_frames * 3);

  // If current frame is included, copy current rotation and translation to buffers
  if (add_current_frame_flag == 1)
  {
    std::memcpy(buffer_rots.get(), current_rot.data(), sizeof(double) * num_joints_ * 3);
    std::memcpy(buffer_trans.get(), current_trans.data(), sizeof(double) * 3);
  }

  // Fill the buffers with the rotations and translations
  for (size_t frame_idx = 0; frame_idx < rotations.size(); frame_idx++)
  {
    std::memcpy(buffer_rots.get() + (frame_idx + add_current_frame_flag) * num_joints_ * 3, rotations[frame_idx].data(),
                sizeof(double) * num_joints_ * 3);
    std::memcpy(buffer_trans.get() + (frame_idx + add_current_frame_flag) * 3, translations[frame_idx].data(),
                sizeof(double) * 3);
  }

  // Compute forward kinematics using the Python FK processor
  auto py_keypoints =
      fk_.attr("compute_fk")(
             py::array_t<double>({ total_frames, num_joints_, 3 },
                                 { num_joints_ * 3 * sizeof(double), 3 * sizeof(double), sizeof(double) },
                                 buffer_rots.get()),
             apply_root_rotation_,
             py::array_t<double>({ total_frames, 1, 3 }, { 3 * sizeof(double), 3 * sizeof(double), sizeof(double) },
                                 buffer_trans.get()))
          .cast<py::array_t<double>>();

  // Get the raw data pointers and strides for the keypoints
  auto keypoints_info = py_keypoints.request();
  double* keypoints_ptr = static_cast<double*>(keypoints_info.ptr);
  const size_t keypoints_frame_stride = keypoints_info.strides[0] / sizeof(double);
  const size_t keypoints_joint_stride = keypoints_info.strides[1] / sizeof(double);
  const size_t keypoints_coord_stride = keypoints_info.strides[2] / sizeof(double);

  // Fill the keypoints vector with the computed keypoints
  for (int frame_idx = 0; frame_idx < total_frames; ++frame_idx)
  {
    keypoints[frame_idx] = Eigen::MatrixX3d(num_joints_, 3);
    for (int joint_idx = 0; joint_idx < num_joints_; ++joint_idx)
    {
      for (int coordinate_idx = 0; coordinate_idx < 3; ++coordinate_idx)
      {
        keypoints[frame_idx](joint_idx, coordinate_idx) =
            keypoints_ptr[frame_idx * keypoints_frame_stride + joint_idx * keypoints_joint_stride +
                          coordinate_idx * keypoints_coord_stride];
      }
    }
  }
}

void rt_hmp::Predictor::assign_skeleton(hiros_skeleton_msgs::msg::Skeleton& skeleton, const Eigen::MatrixX3d& keypoints,
                                        const Eigen::MatrixX3d& rots, const rclcpp::Time& src_time,
                                        const int& skeleton_id)
{
  skeleton.id = skeleton_id;
  skeleton.src_time = src_time;
  skeleton.src_frame = msg_frame_;

  rt_hmp::add_skeleton_markers(skeleton.markers, skeleton.max_markers, keypoints, rots, joint_names_,
                               body_model_type_str_ == "smpl");

  rt_hmp::add_skeleton_links(skeleton.markers, skeleton.links, skeleton.max_links, parents_);

  rt_hmp::assign_centroid_from_markers(skeleton.bounding_box.center.pose.position, skeleton.markers);
}

void rt_hmp::Predictor::assign_human_pose(rt_hmp_interfaces::msg::HumanPose& human_pose, const Eigen::MatrixX3d& rot,
                                          const Eigen::Vector3d& tran, const rclcpp::Time& msg_time)
{
  human_pose.header.stamp = msg_time;
  human_pose.header.frame_id = msg_frame_;
  human_pose.body_model_type = body_model_type_str_;
  human_pose.num_joints = num_joints_;

  // Convert the joint rotations matrix into a flattened vector
  human_pose.rots.resize(rot.size());
  for (int i = 0; i < rot.rows(); ++i)
  {
    for (int j = 0; j < rot.cols(); ++j)
    {
      human_pose.rots[i * rot.cols() + j] = rot(i, j);
    }
  }

  human_pose.trans.x = tran.x();
  human_pose.trans.y = tran.y();
  human_pose.trans.z = tran.z();
}

void rt_hmp::Predictor::publish_skeleton_group_tfs(const hiros_skeleton_msgs::msg::SkeletonGroup& skeleton_group)
{
  geometry_msgs::msg::TransformStamped tf;
  std::string tf_name;

  for (const auto& skeleton : skeleton_group.skeletons)
  {
    // Publish marker transforms
    for (const auto& marker : skeleton.markers)
    {
      tf_name = "s" + std::to_string(skeleton.id) + "_m" + std::to_string(marker.id);
      assign_pose_to_transform(tf, skeleton_group.header, tf_name, marker.center.pose);
      tf_broadcaster_->sendTransform(tf);
    }

    // Publish link transforms
    for (const auto& link : skeleton.links)
    {
      tf_name = "s" + std::to_string(skeleton.id) + "_l" + std::to_string(link.id);
      assign_pose_to_transform(tf, skeleton_group.header, tf_name, link.center.pose);
      tf_broadcaster_->sendTransform(tf);
    }
  }
}
