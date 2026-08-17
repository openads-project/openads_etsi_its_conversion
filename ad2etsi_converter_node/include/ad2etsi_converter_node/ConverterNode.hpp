#pragma once

#include <random>

#include <ad2etsi_converters/Converters.hpp>

#include <lifecycle_msgs/msg/transition.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

namespace ad2etsi {

template <typename C>
struct is_vector : std::false_type {};
template <typename T, typename A>
struct is_vector<std::vector<T, A>> : std::true_type {};
template <typename C>
inline constexpr bool is_vector_v = is_vector<C>::value;

class ConverterNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  explicit ConverterNode(const rclcpp::NodeOptions& options);

 protected:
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
  // constants
  const std::string kInputTopicCam = "~/cam_in";
  const std::string kOutputTopicCam = "~/cam_out";
  const std::string kInputTopicEgoData = "~/ego_data_in";
  const std::string kOutputTopicEgoData = "~/ego_data_out";
  const std::string kInputTopicCollectivePerceptionMessage = "~/cpm_in";
  const std::string kOutputTopicCollectivePerceptionMessage = "~/cpm_out";
  const std::string kInputTopicObjectList = "~/object_list_in";
  const std::string kOutputTopicObjectList = "~/object_list_out";

  template <typename T>
  void declareAndLoadParameter(const std::string& name, T& param, const std::string& description,
                               const bool add_to_auto_reconfigurable_params = true, const bool is_required = false,
                               const bool read_only = false, const std::optional<double>& from_value = std::nullopt,
                               const std::optional<double>& to_value = std::nullopt,
                               const std::optional<double>& step_value = std::nullopt,
                               const std::string& additional_constraints = "");

  void setup();
  void cleanUp();

  rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter>& parameters);

  void camCallback(etsi_its_cam_msgs::msg::CAM::ConstSharedPtr msg);
  void egoDataCallback(perception_msgs::msg::EgoData::ConstSharedPtr msg);
  void cpmCallback(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage::ConstSharedPtr msg);
  void objectListCallback(perception_msgs::msg::ObjectList::ConstSharedPtr msg);

  OnSetParametersCallbackHandle::SharedPtr parameters_callback_;
  std::vector<std::tuple<std::string, std::function<void(const rclcpp::Parameter&)>>> auto_reconfigurable_params_;

  rclcpp_lifecycle::LifecyclePublisher<etsi_its_cam_msgs::msg::CAM>::SharedPtr cam_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<perception_msgs::msg::EgoData>::SharedPtr ego_data_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>::SharedPtr
      cpm_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<perception_msgs::msg::ObjectList>::SharedPtr object_list_publisher_;

  rclcpp::Subscription<etsi_its_cam_msgs::msg::CAM>::SharedPtr cam_subscriber_;
  rclcpp::Subscription<perception_msgs::msg::EgoData>::SharedPtr ego_data_subscriber_;
  rclcpp::Subscription<perception_msgs::msg::ObjectList>::SharedPtr object_list_subscriber_;
  rclcpp::Subscription<etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage>::SharedPtr cpm_subscriber_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  uint8_t ego_data_utm_zone_ = 32;
  bool ego_data_is_northp_ = true;
  double ego_data_steering_ratio_ = -1.0;
  std::string ego_data_target_frame_id_ =
      "utm" + std::to_string(ego_data_utm_zone_) + (ego_data_is_northp_ ? "N" : "S");

  uint8_t object_list_utm_zone_ = 32;
  bool object_list_is_northp_ = true;
  int object_list_station_id_ = -1;                 // will be set to a random value if not set via parameter
  uint8_t object_list_station_type_ = 1;            // will be set via parameter, defaults to 1 (vehicle)
  std::string object_list_ref_pose_frame_id_ = "";  // empty string defaults to the object-list's frame_id
  std::string object_list_target_frame_id_ =
      "utm_" + std::to_string(object_list_utm_zone_) + (object_list_is_northp_ ? "N" : "S");
};

}  // namespace ad2etsi