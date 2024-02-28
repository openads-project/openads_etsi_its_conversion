#include <math.h>

#include <chrono>
#include <functional>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <sample_package_cpp/SampleNode.hpp>
#include <thread>

#include "rclcpp_components/register_node_macro.hpp"

/**
 * @brief Namespace for sample node
 *
 */
namespace sample_package_cpp {
// parameter names
const std::string SampleNode::kPeriodParam{"period"};

// constants
const std::string SampleNode::kInputTopic{"~/input_topic"};
const std::string SampleNode::kOutputTopic{"~/output_topic"};

/**
 * @brief Creates the sample node inheriting from the Node class.
 *
 */
SampleNode::SampleNode(const rclcpp::NodeOptions& options) : rclcpp_lifecycle::LifecycleNode("sample_node", options) {
  declareParameters();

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
void SampleNode::declare_parameter_if_not_exists(const std::string& name, const T& type_or_default,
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
void SampleNode::declareParameters() {
  // declare parameter with a simple text description
  declare_parameter_if_not_exists("startup_state", lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
                                  "State to go to in startup");

  // set parameter description
  rcl_interfaces::msg::ParameterDescriptor period_desc;
  period_desc.description = "Period between published messages";

  // set allowed parameter range
  rcl_interfaces::msg::FloatingPointRange period_range;
  period_range.set__from_value(0.1).set__to_value(10.0).set__step(0.1);
  period_desc.floating_point_range = {period_range};

// declare parameter
#if ROS_DISTRO == foxy
  // ROS FOXY only supports to declare parameters with a default value
  this->declare_parameter(kPeriodParam, 1.0, period_desc);
#else
  // newer versions also allow to only specify the type
  this->declare_parameter(kPeriodParam, rclcpp::ParameterType::PARAMETER_DOUBLE, period_desc);
#endif
}

/**
 * @brief Loads ROS parameters used in the node.
 *
 */
void SampleNode::loadParameters() {
  // load parameter
#if ROS_DISTRO == foxy
  // ROS FOXY doesn't know ParameterUninitializedException
  period_ = this->get_parameter(kPeriodParam).as_double();
#else
  try {
    period_ = this->get_parameter(kPeriodParam).as_double();
  } catch (rclcpp::exceptions::ParameterUninitializedException&) {
    RCLCPP_FATAL(this->get_logger(), "Parameter '%s' is required", kPeriodParam.c_str());
    exit(EXIT_FAILURE);
  }
#endif
}

/**
 * @brief Sets up subscribers, publishers, and more.
 *
 */
void SampleNode::setup() {
  // create a callback for dynamic parameter configuration
  parameters_callback_ =
      this->add_on_set_parameters_callback(std::bind(&SampleNode::parametersCallback, this, std::placeholders::_1));

  // create a transform broadcaster, buffer, and listener
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // create a subscriber for handling incoming messages
  subscriber_ = this->create_subscription<sample_interfaces::msg::SampleMessage>(
      kInputTopic, 10, std::bind(&SampleNode::topicCallback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", subscriber_->get_topic_name());

  // create a publisher for publishing messages
  publisher_ = this->create_publisher<sample_interfaces::msg::SampleMessage>(kOutputTopic, 10);
  RCLCPP_INFO(this->get_logger(), "Publishing to '%s'", publisher_->get_topic_name());

  // create a service server for handling service calls
  service_server_ = this->create_service<sample_interfaces::srv::SampleService>(
      "service", std::bind(&SampleNode::serviceCallback, this, std::placeholders::_1, std::placeholders::_2));

  // create an action server for handling action goal requests
  action_server_ = rclcpp_action::create_server<sample_interfaces::action::SampleAction>(
      this, "action", std::bind(&SampleNode::actionHandleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&SampleNode::actionHandleCancel, this, std::placeholders::_1),
      std::bind(&SampleNode::actionHandleAccepted, this, std::placeholders::_1));
}

/**
 * @brief This callback is invoked when a parameter value has changed
 *
 * @param[in] parameters                                  input
 *
 * @return    rcl_interfaces::msg::SetParametersResult    output
 */
rcl_interfaces::msg::SetParametersResult SampleNode::parametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
  // update timer with newly configured period parameter value
  rcl_interfaces::msg::SetParametersResult result;
  for (const auto& param : parameters) {
    if (param.get_name() == "period") {
      period_ = param.as_double();
      publish_timer_ = this->create_wall_timer(std::chrono::duration<double>(period_),
                                               std::bind(&SampleNode::publishTimerCallback, this));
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
void SampleNode::topicCallback(sample_interfaces::msg::SampleMessage::ConstSharedPtr msg) {
  // echo received message
  RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->s.c_str());

  // lookup and echo a dynamic transform
  geometry_msgs::msg::TransformStamped tf;
  std::string to_frame = "base_link";
  std::string from_frame = "map";
  try {
    tf = tf_buffer_->lookupTransform(to_frame, from_frame, tf2::TimePointZero);
  } catch (const tf2::TransformException& ex) {
    RCLCPP_INFO(this->get_logger(), "Could not transform '%s' to '%s': '%s'", to_frame.c_str(), from_frame.c_str(),
                ex.what());
    return;
  }
  RCLCPP_INFO(this->get_logger(), "map -> base_link: [%.2f,%.2f,%.2f]", tf.transform.translation.x,
              tf.transform.translation.y, tf.transform.translation.z);
}

/**
 * @brief This callback is invoked every period seconds by the timer
 *
 */
void SampleNode::publishTimerCallback() {
  // skip callback if the published topic has no subscription
  if (publisher_->get_subscription_count() == 0) {
    return;
  }

  // create and publish a new message
  sample_interfaces::msg::SampleMessage::UniquePtr msg{std::make_unique<sample_interfaces::msg::SampleMessage>()};
  msg->i = count_;
  msg->s = "Hello ROS 2! (" + std::to_string(count_) + ")";
  RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", msg->s.c_str());
  publisher_->publish(std::move(msg));

  // create and broadcast a new dynamic transform
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = get_clock()->now();
  tf.header.frame_id = "map";
  tf.child_frame_id = "base_link";
  tf.transform.translation.x = count_ % 11;
  tf.transform.translation.y = count_ % 11;
  tf.transform.translation.z = count_ % 11;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, count_ % 37 * 10 / 180.0 * M_PI);
  tf.transform.rotation.x = q.x();
  tf.transform.rotation.y = q.y();
  tf.transform.rotation.z = q.z();
  tf.transform.rotation.w = q.w();
  tf_broadcaster_->sendTransform(tf);

  count_++;
}

/**
 * @brief This callback is invoked when the service is called
 *
 * @param[in] request   input1
 * @param[in] response  input2
 */
void SampleNode::serviceCallback(const sample_interfaces::srv::SampleService::Request::SharedPtr request,
                                 sample_interfaces::srv::SampleService::Response::SharedPtr response) {
  RCLCPP_INFO(this->get_logger(), "Received service request");

  // compute service response (sum of two integers)
  response->sum = request->a + request->b;
}

/**
 * @brief This callback is invoked when an action goal is requested
 *
 * @param[in] uuid                          input1
 * @param[in] goal                          input2
 *
 * @return    rclcpp_action::GoalResponse   output
 */
rclcpp_action::GoalResponse SampleNode::actionHandleGoal(
    const rclcpp_action::GoalUUID& uuid, sample_interfaces::action::SampleAction::Goal::ConstSharedPtr goal) {
  (void)
      uuid;  // https://stackoverflow.com/questions/7354786/what-does-void-variable-name-do-at-the-beginning-of-a-c-function
  (void)goal;
  RCLCPP_INFO(this->get_logger(), "Received action goal request");

  // accept action goal request
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

/**
 * @brief This callback is invoked when a running action is requested to cancel
 *
 * @param[in] goal_handle                     input
 *
 * @return    rclcpp_action::CancelResponse   output
 */
rclcpp_action::CancelResponse SampleNode::actionHandleCancel(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<sample_interfaces::action::SampleAction>> goal_handle) {
  (void)goal_handle;
  RCLCPP_INFO(this->get_logger(), "Received request to cancel action goal");

  // accept action cancel request
  return rclcpp_action::CancelResponse::ACCEPT;
}

/**
 * @brief This callback is invoked when an action goal request is accepted
 *
 * @param[in] goal_handle     input
 */
void SampleNode::actionHandleAccepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<sample_interfaces::action::SampleAction>> goal_handle) {
  // execute the action in a separate thread to avoid blocking
  std::thread{std::bind(&SampleNode::actionExecute, this, std::placeholders::_1), goal_handle}.detach();
}

/**
 * @brief Execution of action
 *
 * @param[in] goal_handle     input
 */
void SampleNode::actionExecute(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<sample_interfaces::action::SampleAction>> goal_handle) {
  RCLCPP_INFO(this->get_logger(), "Executing action goal");

  // define a sleeping rate between computing individual Fibonacci numbers
  rclcpp::Rate loop_rate(1);

  // create handy accessors for the action goal, feedback, and result
  const auto goal = goal_handle->get_goal();
  auto feedback = std::make_shared<sample_interfaces::action::SampleAction::Feedback>();
  auto result = std::make_shared<sample_interfaces::action::SampleAction::Result>();

  // initialize the Fibonacci sequence
  auto& partial_fibonacci = feedback->partial_fibonacci;
  partial_fibonacci.push_back(0);
  partial_fibonacci.push_back(1);

  // compute the Fibonacci sequence up to the requested order n
  for (int i = 1; i < goal->n && rclcpp::ok(); ++i) {
    // cancel, if requested
    if (goal_handle->is_canceling()) {
      result->fibonacci = feedback->partial_fibonacci;
      goal_handle->canceled(result);
      RCLCPP_INFO(this->get_logger(), "Action goal canceled");
      return;
    }

    // compute the next Fibonacci number
    partial_fibonacci.push_back(partial_fibonacci[i] + partial_fibonacci[i - 1]);

    // publish the current sequence as action feedback
    goal_handle->publish_feedback(feedback);
    RCLCPP_INFO(this->get_logger(), "Publishing action feedback");

    // sleep before computing the next Fibonacci number
    loop_rate.sleep();
  }

  // finish by publishing the action result
  if (rclcpp::ok()) {
    result->fibonacci = partial_fibonacci;
    goal_handle->succeed(result);
    RCLCPP_INFO(this->get_logger(), "Goal succeeded");
  }
}

/**
 * @brief Resets all unique or shared pointers to subcomponents, in particular
 * publisher/subscriber
 */
void SampleNode::cleanUp() {
  subscriber_.reset();
  publisher_.reset();
  service_server_.reset();
  action_server_.reset();
  tf_broadcaster_.reset();
  tf_listener_.reset();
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
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn SampleNode::on_configure(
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
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn SampleNode::on_activate(
    const rclcpp_lifecycle::State& state) {
  RCLCPP_INFO(get_logger(), "on_activate() is called from state %s.", state.label().c_str());

  publisher_->on_activate();
  // create a timer for repeatedly invoking a callback to publish messages
  publish_timer_ = this->create_wall_timer(std::chrono::duration<double>(period_),
                                           std::bind(&SampleNode::publishTimerCallback, this));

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
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn SampleNode::on_deactivate(
    const rclcpp_lifecycle::State& state) {
  RCLCPP_INFO(get_logger(), "on_deactivate() is called from state %s.", state.label().c_str());

  publish_timer_.reset();
  publisher_->on_deactivate();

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
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn SampleNode::on_cleanup(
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
rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn SampleNode::on_shutdown(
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

}  // namespace sample_package_cpp

RCLCPP_COMPONENTS_REGISTER_NODE(sample_package_cpp::SampleNode)
