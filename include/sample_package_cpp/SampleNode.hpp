#pragma once

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sample_interfaces/action/sample_action.hpp>
#include <sample_interfaces/msg/sample_message.hpp>
#include <sample_interfaces/srv/sample_service.hpp>

namespace sample_package_cpp {
class SampleNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  explicit SampleNode(const rclcpp::NodeOptions& options);

 protected:
  // constants
  static const std::string kInputTopic;
  static const std::string kOutputTopic;

  // parameter names
  static const std::string kPeriodParam;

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

  void publishTimerCallback();

  void topicCallback(sample_interfaces::msg::SampleMessage::ConstSharedPtr msg);

  void serviceCallback(std::shared_ptr<sample_interfaces::srv::SampleService::Request> request,
                       std::shared_ptr<sample_interfaces::srv::SampleService::Response> response);

  rclcpp_action::GoalResponse actionHandleGoal(
      const rclcpp_action::GoalUUID& uuid, std::shared_ptr<const sample_interfaces::action::SampleAction::Goal> goal);

  rclcpp_action::CancelResponse actionHandleCancel(
      std::shared_ptr<rclcpp_action::ServerGoalHandle<sample_interfaces::action::SampleAction>> goal_handle);

  void actionHandleAccepted(
      std::shared_ptr<rclcpp_action::ServerGoalHandle<sample_interfaces::action::SampleAction>> goal_handle);

  void actionExecute(
      std::shared_ptr<rclcpp_action::ServerGoalHandle<sample_interfaces::action::SampleAction>> goal_handle);

  OnSetParametersCallbackHandle::SharedPtr parameters_callback_;

  rclcpp::TimerBase::SharedPtr publish_timer_;

  rclcpp_lifecycle::LifecyclePublisher<sample_interfaces::msg::SampleMessage>::SharedPtr publisher_;

  rclcpp::Subscription<sample_interfaces::msg::SampleMessage>::SharedPtr subscriber_;

  rclcpp::Service<sample_interfaces::srv::SampleService>::SharedPtr service_server_;

  rclcpp_action::Server<sample_interfaces::action::SampleAction>::SharedPtr action_server_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  double period_ = 1.0;

  int count_ = 0;
};

}  // namespace sample_package_cpp