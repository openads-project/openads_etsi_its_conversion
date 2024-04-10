#pragma once

#include <ad2etsi_converters/Converters.hpp>

#include <lifecycle_msgs/msg/transition.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

namespace ad2etsi {
class ConverterNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  explicit ConverterNode(const rclcpp::NodeOptions& options);

 protected:
  // constants
  static const std::string kInputTopicCam;
  static const std::string kOutputTopicCam;
  static const std::string kInputTopicEgoData;
  static const std::string kOutputTopicEgoData;

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& state) override;
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& state) override;
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& state) override;
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_cleanup(
      const rclcpp_lifecycle::State& state) override;
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_shutdown(
      const rclcpp_lifecycle::State& state) override;

 private:
  void declareParameters();
  void loadParameters();

  template <typename T>
  void declare_parameter_if_not_exists(const std::string& name, const T& type_or_default, const std::string& desc);

  void setup();
  void cleanUp();

  rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter>& parameters);

  void camCallback(etsi_its_cam_msgs::msg::CAM::ConstSharedPtr msg);
  void egoDataCallback(perception_msgs::msg::EgoData::ConstSharedPtr msg);

  OnSetParametersCallbackHandle::SharedPtr parameters_callback_;

  rclcpp_lifecycle::LifecyclePublisher<etsi_its_cam_msgs::msg::CAM>::SharedPtr cam_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<perception_msgs::msg::EgoData>::SharedPtr egodata_publisher_;

  rclcpp::Subscription<etsi_its_cam_msgs::msg::CAM>::SharedPtr cam_subscriber_;
  rclcpp::Subscription<perception_msgs::msg::EgoData>::SharedPtr egodata_subscriber_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace ad2etsi