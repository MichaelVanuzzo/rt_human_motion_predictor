#include "rt_human_motion_predictor/Predictor.h"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rt_hmp::Predictor>();

  try
  {
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("rt_human_motion_predictor"), "Exception: %s", e.what());
  }

  rclcpp::shutdown();
  return 0;
}