#include "ad2etsi_converter_node/ConverterNode.hpp"

#include <math.h>

#include <chrono>
#include <functional>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>

#include <thread>

#include "rclcpp_components/register_node_macro.hpp"

namespace ad2etsi {
// constants
const std::string ConverterNode::kInputTopicCam = "~/cam_out"; //"/etsi_its_conversion/cam/out"; //original name: "~/cam_in";
const std::string ConverterNode::kOutputTopicCam = "~/cam_out";
const std::string ConverterNode::kInputTopicEgoData = "/ego_data"; //original name: "~/egodata_in";
const std::string ConverterNode::kOutputTopicEgoData = "~/egodata_out";

/**
 * @brief Creates the sample node inheriting from the Node class.
 *
 */
ConverterNode::ConverterNode(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("ad2etsi_converter_node", options) {
  declareParameters();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  int startup_state = this->get_parameter("startup_state").as_int();
  if (startup_state > lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) {
    trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  }
  if (startup_state > lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
  }
}

/**
 * @brief Declares a parameter, if it is not already declared
 * @tparam T anything convertible to either rclcpp::ParameterValue or
 * rclcpp::ParameterType
 */
template <typename T>
void ConverterNode::declare_parameter_if_not_exists(const std::string& name, const T& type_or_default,
                                                    const std::string& desc) {
  auto params = list_parameters({name}, 1);
  if (std::find(params.names.begin(), params.names.end(), name) == params.names.end()) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = desc;
    declare_parameter(name, type_or_default, descriptor);
  }
}

/**
 * @brief Declares all parameters that this node uses no matter which
 * architecture is used
 */
void ConverterNode::declareParameters() {
  // declare parameter with a simple text description
  declare_parameter_if_not_exists("startup_state", lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
                                  "State to go to in startup");
}

/**
 * @brief Loads ROS parameters used in the node.
 *
 */
void ConverterNode::loadParameters() {}

/**
 * @brief Sets up subscribers, publishers, and more.
 *
 */
void ConverterNode::setup() {
  // create a callback for dynamic parameter configuration
  parameters_callback_ =
      this->add_on_set_parameters_callback(std::bind(&ConverterNode::parametersCallback, this, std::placeholders::_1));

  // create subscribers for handling incoming messages
  cam_subscriber_ = this->create_subscription<etsi_its_cam_msgs::msg::CAM>(
      kInputTopicCam, 10, std::bind(&ConverterNode::camCallback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", cam_subscriber_->get_topic_name());
  egodata_subscriber_ = this->create_subscription<perception_msgs::msg::EgoData>(
      kInputTopicEgoData, 10, std::bind(&ConverterNode::egoDataCallback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", egodata_subscriber_->get_topic_name());

  // create a publisher for publishing messages
  cam_publisher_ = this->create_publisher<etsi_its_cam_msgs::msg::CAM>(kOutputTopicCam, 10);
  egodata_publisher_ = this->create_publisher<perception_msgs::msg::EgoData>(kOutputTopicEgoData, 10);
}

/**
 * @brief This callback is invoked when a parameter value has changed
 *
 * @param[in] parameters                                  input
 *
 * @return    rcl_interfaces::msg::SetParametersResult    output
 */
rcl_interfaces::msg::SetParametersResult ConverterNode::parametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
  // update timer with newly configured period parameter value
  rcl_interfaces::msg::SetParametersResult result;
  for (const auto& param : parameters) {
    if (param.get_name() == "TODO") {
      //TODO: Does this node need parameters?
    }
  }

  // mark parameter change successful
  result.successful = true;
  result.reason = "success";

  return result;
}

/**
 * @brief This callback is invoked when the subscriber receives a message
 *
 * @param[in] msg   input
 */
void ConverterNode::camCallback(etsi_its_cam_msgs::msg::CAM::ConstSharedPtr msg) {
  // convert the received message and publish the result
  perception_msgs::msg::EgoData::UniquePtr egodata = std::make_unique<perception_msgs::msg::EgoData>();
  try{
    ad2etsi::cam2egodata(*msg, *egodata, *tf_buffer_.get(), this->now().seconds());
    egodata_publisher_->publish(std::move(egodata));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Error converting CAM to EgoData: %s", e.what());
  }
}

/**
 * @brief This callback is invoked when the subscriber receives a message
 *
 * @param[in] msg   input
 */
void ConverterNode::egoDataCallback(perception_msgs::msg::EgoData::ConstSharedPtr msg) {
  // convert the received message and publish the result
  etsi_its_cam_msgs::msg::CAM::UniquePtr cam = std::make_unique<etsi_its_cam_msgs::msg::CAM>();
  ad2etsi::egodata2cam(*msg, *cam, *tf_buffer_.get());
  cam_publisher_->publish(std::move(cam));
}

/**
 * @brief Resets all unique or shared pointers to subcomponents, in particular
 * publisher/subscriber
 */
void ConverterNode::cleanUp() {
  cam_subscriber_.reset();
  egodata_subscriber_.reset();
  cam_publisher_.reset();
  egodata_publisher_.reset();
  parameters_callback_.reset();
}

/// Transition callback for state configuring
/**
 * on_configure callback is being called when the lifecycle node
 * enters the "configuring" state.
 * Depending on the return value of this function, the state machine
 * either invokes a transition to the "inactive" state or stays
 * in "unconfigured".
 * TRANSITION_CALLBACK_SUCCESS transitions to "inactive"
 * TRANSITION_CALLBACK_FAILURE transitions to "unconfigured"
 * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing"
 */
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn ConverterNode::on_configure(
    const rclcpp_lifecycle::State& state) {
  RCLCPP_INFO(get_logger(), "on_configure() is called from state %s.", state.label().c_str());

  loadParameters();
  setup();

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

/// Transition callback for state activating
/**
 * on_activate callback is being called when the lifecycle node
 * enters the "activating" state.
 * Depending on the return value of this function, the state machine
 * either invokes a transition to the "active" state or stays
 * in "inactive".
 * TRANSITION_CALLBACK_SUCCESS transitions to "active"
 * TRANSITION_CALLBACK_FAILURE transitions to "inactive"
 * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing"
 */
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn ConverterNode::on_activate(
    const rclcpp_lifecycle::State& state) {
  RCLCPP_INFO(get_logger(), "on_activate() is called from state %s.", state.label().c_str());

  cam_publisher_->on_activate();
  egodata_publisher_->on_activate();

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

/// Transition callback for state deactivating
/**
 * on_deactivate callback is being called when the lifecycle node
 * enters the "deactivating" state.
 * Depending on the return value of this function, the state machine
 * either invokes a transition to the "inactive" state or stays
 * in "active".
 * TRANSITION_CALLBACK_SUCCESS transitions to "inactive"
 * TRANSITION_CALLBACK_FAILURE transitions to "active"
 * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing"
 */
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn ConverterNode::on_deactivate(
    const rclcpp_lifecycle::State& state) {
  RCLCPP_INFO(get_logger(), "on_deactivate() is called from state %s.", state.label().c_str());

  cam_publisher_->on_deactivate();
  egodata_publisher_->on_deactivate();

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

/// Transition callback for state cleaningup
/**
 * on_cleanup callback is being called when the lifecycle node
 * enters the "cleaningup" state.
 * Depending on the return value of this function, the state machine
 * either invokes a transition to the "unconfigured" state or stays
 * in "inactive".
 * TRANSITION_CALLBACK_SUCCESS transitions to "unconfigured"
 * TRANSITION_CALLBACK_FAILURE transitions to "inactive"
 * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing"
 */
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn ConverterNode::on_cleanup(
    const rclcpp_lifecycle::State& state) {
  RCLCPP_INFO(get_logger(), "on cleanup is called from state %s.", state.label().c_str());

  cleanUp();

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

/// Transition callback for state shutting down
/**
 * on_shutdown callback is being called when the lifecycle node
 * enters the "shuttingdown" state.
 * Depending on the return value of this function, the state machine
 * either invokes a transition to the "finalized" state or stays
 * in its current state.
 * TRANSITION_CALLBACK_SUCCESS transitions to "finalized"
 * TRANSITION_CALLBACK_FAILURE transitions to current state
 * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing"
 */
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn ConverterNode::on_shutdown(
    const rclcpp_lifecycle::State& state) {
  RCLCPP_INFO(get_logger(), "on shutdown is called from state %s.", state.label().c_str());

  if (state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    on_deactivate(state);
  }
  if (state.id() >= lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    on_cleanup(state);
  }

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

}  // namespace ad2etsi

RCLCPP_COMPONENTS_REGISTER_NODE(ad2etsi::ConverterNode)
