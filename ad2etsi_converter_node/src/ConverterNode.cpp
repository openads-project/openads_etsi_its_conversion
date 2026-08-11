#include "ad2etsi_converter_node/ConverterNode.hpp"

#include <math.h>
#include <random>

#include <chrono>
#include <functional>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>

#include <thread>

#include "rclcpp_components/register_node_macro.hpp"

namespace ad2etsi {

/**
 * @brief Creates the sample node inheriting from the Node class.
 *
 */
ConverterNode::ConverterNode(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("ad2etsi_converter_node", options) {
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  int startup_state = lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  this->declareAndLoadParameter("startup_state", startup_state, "Initial lifecycle state", false, false, false);
  if (startup_state > lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
    this->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  if (startup_state > lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
    this->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
}

/**
 * @brief Declares and loads a ROS parameter
 *
 * @param name name
 * @param param parameter variable to load into
 * @param description description
 * @param add_to_auto_reconfigurable_params enable reconfiguration of parameter
 * @param is_required whether failure to load parameter will stop node
 * @param read_only set parameter to read-only
 * @param from_value parameter range minimum
 * @param to_value parameter range maximum
 * @param step_value parameter range step
 * @param additional_constraints additional constraints description
 */
template <typename T>
void ConverterNode::declareAndLoadParameter(const std::string& name, T& param, const std::string& description,
                                            const bool add_to_auto_reconfigurable_params, const bool is_required,
                                            const bool read_only, const std::optional<double>& from_value,
                                            const std::optional<double>& to_value,
                                            const std::optional<double>& step_value,
                                            const std::string& additional_constraints) {
  rcl_interfaces::msg::ParameterDescriptor param_desc;
  param_desc.description = description;
  param_desc.additional_constraints = additional_constraints;
  param_desc.read_only = read_only;

  auto type = rclcpp::ParameterValue(param).get_type();

  if (from_value.has_value() && to_value.has_value()) {
    if constexpr (std::is_integral_v<T>) {
      rcl_interfaces::msg::IntegerRange range;
      T step = static_cast<T>(step_value.has_value() ? step_value.value() : 0);
      range.set__from_value(static_cast<T>(from_value.value()))
          .set__to_value(static_cast<T>(to_value.value()))
          .set__step(step);
      param_desc.integer_range = {range};
    } else if constexpr (std::is_floating_point_v<T>) {
      rcl_interfaces::msg::FloatingPointRange range;
      T step = static_cast<T>(step_value.has_value() ? step_value.value() : 0.0);
      range.set__from_value(static_cast<T>(from_value.value()))
          .set__to_value(static_cast<T>(to_value.value()))
          .set__step(step);
      param_desc.floating_point_range = {range};
    } else {
      RCLCPP_WARN(this->get_logger(), "Parameter type does not support specifying a range");
    }
  }

  this->declare_parameter(name, type, param_desc);

  try {
    param = this->get_parameter(name).get_value<T>();
  } catch (rclcpp::exceptions::ParameterUninitializedException&) {
    if (is_required) {
      RCLCPP_FATAL_STREAM(this->get_logger(), "Missing required parameter '" << name << "', exiting");
      exit(EXIT_FAILURE);
    } else {
      std::stringstream ss;
      ss << "Missing parameter '" << name << "', using default value: ";
      if constexpr (is_vector_v<T>) {
        ss << "[";
        for (const auto& element : param) ss << element << (&element != &param.back() ? ", " : "]");
      } else {
        ss << param;
      }
      RCLCPP_WARN_STREAM(this->get_logger(), ss.str());
    }
  }

  if (add_to_auto_reconfigurable_params) {
    std::function<void(const rclcpp::Parameter&)> setter = [&param](const rclcpp::Parameter& p) {
      param = p.get_value<T>();
    };
    auto_reconfigurable_params_.push_back(std::make_tuple(name, setter));
  }
}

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
  ego_data_subscriber_ = this->create_subscription<perception_msgs::msg::EgoData>(
      kInputTopicEgoData, 10, std::bind(&ConverterNode::egoDataCallback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", ego_data_subscriber_->get_topic_name());
  cpm_subscriber_ = this->create_subscription<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>(
      kInputTopicCollectivePerceptionMessage, 10, std::bind(&ConverterNode::cpmCallback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", cpm_subscriber_->get_topic_name());
  object_list_subscriber_ = this->create_subscription<perception_msgs::msg::ObjectList>(
      kInputTopicObjectList, 10, std::bind(&ConverterNode::objectListCallback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(), "Subscribed to '%s'", object_list_subscriber_->get_topic_name());

  // create a publisher for publishing messages
  cam_publisher_ = this->create_publisher<etsi_its_cam_msgs::msg::CAM>(kOutputTopicCam, 10);
  ego_data_publisher_ = this->create_publisher<perception_msgs::msg::EgoData>(kOutputTopicEgoData, 10);
  cpm_publisher_ = this->create_publisher<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>(
      kOutputTopicCollectivePerceptionMessage, 10);
  object_list_publisher_ = this->create_publisher<perception_msgs::msg::ObjectList>(kOutputTopicObjectList, 10);

  // init object_list_station_id_ with a random value if not set via parameter
  if (object_list_station_id_ < 0) {
    std::random_device rd;
    std::mt19937 gen{rd()};
    std::uniform_int_distribution<uint32_t> dis{0, std::numeric_limits<uint32_t>::max()};
    object_list_station_id_ = dis(gen);
  }
}

/**
 * @brief Handles reconfiguration when a parameter value is changed
 *
 * @param parameters parameters
 * @return parameter change result
 */
rcl_interfaces::msg::SetParametersResult ConverterNode::parametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
  for (const auto& param : parameters) {
    if (param.get_name() == "ego_data.steering_ratio") {
      const double steering_ratio = param.as_double();
      if (!std::isfinite(steering_ratio) || (steering_ratio != -1.0 && steering_ratio <= 0.0)) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        result.reason = "ego_data.steering_ratio must be -1 (disabled) or greater than zero";
        return result;
      }
    }
  }

  for (const auto& param : parameters) {
    for (auto& auto_reconfigurable_param : auto_reconfigurable_params_) {
      if (param.get_name() == std::get<0>(auto_reconfigurable_param)) {
        std::get<1>(auto_reconfigurable_param)(param);
      }
    }
  }

  // mark parameter change successful
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  return result;
}

/**
 * @brief This callback is invoked when the subscriber receives a message
 *
 * @param[in] msg   input
 */
void ConverterNode::camCallback(etsi_its_cam_msgs::msg::CAM::ConstSharedPtr msg) {
  // convert the received message and publish the result
  perception_msgs::msg::EgoData::UniquePtr ego_data = std::make_unique<perception_msgs::msg::EgoData>();
  try {
    ad2etsi::cam2egodata(*msg, *ego_data, this->now().seconds(), *tf_buffer_.get(), ego_data_target_frame_id_,
                         ego_data_steering_ratio_);
    ego_data_publisher_->publish(std::move(ego_data));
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
  try {
    ad2etsi::egodata2cam(*msg, *cam, *tf_buffer_.get(), ego_data_utm_zone_, ego_data_is_northp_,
                         ego_data_steering_ratio_);
    cam_publisher_->publish(std::move(cam));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Error converting EgoData to CAM: %s", e.what());
  }
}

/**
 * @brief This callback is invoked when the subscriber receives a message
 *
 * @param[in] msg   input
 */
void ConverterNode::cpmCallback(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage::ConstSharedPtr msg) {
  // convert the received message and publish the result
  perception_msgs::msg::ObjectList::UniquePtr object_list = std::make_unique<perception_msgs::msg::ObjectList>();
  try {
    ad2etsi::cpm2objectlist(*msg, *object_list, *tf_buffer_.get(), object_list_target_frame_id_);
    object_list_publisher_->publish(std::move(object_list));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Error converting CPM to ObjectList: %s", e.what());
  }
}

/**
 * @brief This callback is invoked when the subscriber receives a message
 *
 * @param[in] msg   input
 */
void ConverterNode::objectListCallback(perception_msgs::msg::ObjectList::ConstSharedPtr msg) {
  // convert the received message and publish the result
  etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage::UniquePtr collective_perception_message =
      std::make_unique<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>();
  try {
    ad2etsi::objectlist2cpm(*msg, *collective_perception_message, *tf_buffer_.get(), object_list_station_type_,
                            object_list_station_id_, object_list_ref_pose_frame_id_, object_list_utm_zone_,
                            object_list_is_northp_);
    cpm_publisher_->publish(std::move(collective_perception_message));
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Error converting ObjectList to CPM: %s", e.what());
  }
}

/**
 * @brief Resets all unique or shared pointers to subcomponents, in particular
 * publisher/subscriber
 */
void ConverterNode::cleanUp() {
  cam_subscriber_.reset();
  ego_data_subscriber_.reset();
  cam_publisher_.reset();
  ego_data_publisher_.reset();
  parameters_callback_.reset();
  cpm_publisher_.reset();
  cpm_subscriber_.reset();
  object_list_publisher_.reset();
  object_list_subscriber_.reset();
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
  declareAndLoadParameter("ego_data.utm_zone", ego_data_utm_zone_,
                          "UTM zone of EgoData. Required for conversion from EgoData to CAM");
  declareAndLoadParameter("ego_data.is_northp", ego_data_is_northp_,
                          "Is EgoData in northern hemisphere? Required for conversion from EgoData to CAM");
  declareAndLoadParameter("ego_data.steering_ratio", ego_data_steering_ratio_,
                          "Ratio of steering-wheel angle to Ackermann steering angle", true, false, false, -1.0,
                          std::numeric_limits<double>::max(), std::nullopt,
                          "Set to -1 to disable steering-angle conversion; otherwise must be greater than zero");
  if (!std::isfinite(ego_data_steering_ratio_) ||
      (ego_data_steering_ratio_ != -1.0 && ego_data_steering_ratio_ <= 0.0)) {
    RCLCPP_ERROR(this->get_logger(), "Parameter 'ego_data.steering_ratio' must be -1 (disabled) or greater than zero");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::FAILURE;
  }
  declareAndLoadParameter("ego_data.target_frame_id", ego_data_target_frame_id_,
                          "Target frame for conversion from CAM to EgoData. Defaults to 'utm_32N'.");
  declareAndLoadParameter("object_list.utm_zone", object_list_utm_zone_,
                          "UTM zone of ObjectList. Required for conversion from ObjectList to CPM");
  declareAndLoadParameter("object_list.is_northp", object_list_is_northp_,
                          "Is ObjectList in northern hemisphere? Required for conversion from ObjectList to CPM");
  declareAndLoadParameter("object_list.station_id", object_list_station_id_,
                          "StationId of the instance publishing the ObjectList (uint32). Defaults to a random number.");
  declareAndLoadParameter(
      "object_list.station_type", object_list_station_type_,
      "StationType of the instance publishing the ObjectList (uint8); 1 (vehicle), 2 (RSU); Defaults to 1.");
  declareAndLoadParameter("object_list.ref_pose_frame_id", object_list_ref_pose_frame_id_,
                          "Reference frame for the pose of objects in the ObjectList. Empty string defaults to the "
                          "object-list's frame_id.");
  declareAndLoadParameter("object_list.target_frame_id", object_list_target_frame_id_,
                          "Target frame for conversion from CPM to ObjectList. Defaults to 'utm_32N'.");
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
  ego_data_publisher_->on_activate();
  cpm_publisher_->on_activate();
  object_list_publisher_->on_activate();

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
  ego_data_publisher_->on_deactivate();
  cpm_publisher_->on_deactivate();
  object_list_publisher_->on_deactivate();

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
