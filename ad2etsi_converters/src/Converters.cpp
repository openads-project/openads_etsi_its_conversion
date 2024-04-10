#include <ad2etsi_converters/Converters.hpp>

#include <etsi_its_msgs_utils/cam_access.hpp>
#include <perception_msgs_utils/object_access.hpp>

/**
 * @brief Namespace for ad2etsi conversion functions
 *
 */
namespace ad2etsi {

void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data) {
  // TODO: Implement conversion
}

void egodata2cam(const perception_msgs::msg::EgoData &ego_data, etsi_its_cam_msgs::msg::CAM &cam, tf2_ros::TransformListener &tf_listener_, tf2_ros::Buffer &tf_buffer_) {
  // TODO: Implement conversion
  perception_msgs::msg::ObjectState state = ego_data.state;

  // Set ITS PDU Header
  int station_id = ego_data.vehicle_id;
  etsi_its_cam_msgs::access::setItsPduHeader(cam, station_id /*, protocol_version = 0*/);
  RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "Header done");

  // Set GenerationDeltaTime
  /*
  int unix_nanosecs = ego_data.header.stamp.nanosec;
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), unix_nanosecs);

  etsi_its_cam_msgs::access::setGenerationDeltaTime(cam, unix_nanosecs);
  RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "Delta Time done");
*/
  // Basic Container
  // Set StationType
  int station_type = perception_msgs::object_access::getClassWithHighestProbability(state).type;
  etsi_its_cam_msgs::access::setStationType(cam, station_type);
  RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "Station Type done");

  // Set ReferencePosition
  // Transform the frame to utm_32N
  geometry_msgs::msg::TransformStamped tf;
  geometry_msgs::msg::Point point = perception_msgs::object_access::getPosition(state);
  geometry_msgs::msg::PointStamped point_stamped, point_stamped_utm;
  point_stamped.point = point;
  point_stamped.header = ego_data.header;

  try {
      tf = tf_buffer_.lookupTransform("utm_32N", "map", tf2::TimePointZero);
      tf2::doTransform(point_stamped, point_stamped_utm, tf);
  } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Could not transform map to utm_32N: " << ex.what());
      return;
  }
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "X: " << perception_msgs::object_access::getX(state));
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Y: " << perception_msgs::object_access::getY(state));
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Z: " << perception_msgs::object_access::getZ(state));

  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "UTM E: " << point_stamped_utm.point.x);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "UTM N: " << point_stamped_utm.point.y);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "UTM Z: " << point_stamped_utm.point.z);

  int zone = 32;
  bool is_northp = true;
  etsi_its_cam_msgs::access::setFromUTMPosition(cam, point_stamped_utm, zone, is_northp);

  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "DG lat: " << cam.cam.cam_parameters.basic_container.reference_position.latitude.value);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "DG long: " << cam.cam.cam_parameters.basic_container.reference_position.longitude.value);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "DG alt: " << cam.cam.cam_parameters.basic_container.reference_position.altitude.altitude_value.value);

  RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "Reference Point done");

  // High Frequency Container -> heading, speed, driveDirection, vehicleLength etc.
  // Set Heading
  double heading_val = perception_msgs::object_access::getYaw(state);
  geometry_msgs::msg::Vector3 vel = perception_msgs::object_access::getVelocityXYZ(state);
  if (vel.x != 0 || vel.y != 0) {
    heading_val = std::atan2(vel.y, vel.x);
    // Limit to two pi
    heading_val = std::fmod(heading_val, 2 * M_PI);
    if (heading_val < 0) {
      heading_val += 2 * M_PI;
    }
  }
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), heading_val);

  etsi_its_cam_msgs::access::setHeading(cam, heading_val);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Heading: " << cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.heading.heading_value.value);
  RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "Heading done");

  // Set Speed
  double speed_val = std::sqrt(pow(vel.x, 2) + pow(vel.y, 2) + pow(vel.z, 2));
  etsi_its_cam_msgs::access::setSpeed(cam, speed_val);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Speed: " << cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.speed.speed_value.value);
  RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "Speed done");

  // Set VehicleDimensions -> vehicle has no dimention data -> what should be done?
  /*
  bool has_length = true;
  bool has_width = true;
  try {
  double vehicle_length = perception_msgs::object_access::getLength(state);
  }
  catch (const std::invalid_argument&) {
    RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Vehicle does not support length");
    has_length = false;
  }
  try {
  double vehicle_width = perception_msgs::object_access::getWidth(state);
  }
  catch (const std::invalid_argument&) {
    RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Vehicle does not support width");
    has_width = false;
  }
  if (has_length && has_width) {
    etsi_its_cam_msgs::access::setVehicleDimensions(cam, vehicle_length, vehicle_width);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Vehicle Length: " << cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.vehicle_length.vehicle_length_value.value);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Vehicle Width: " << cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.vehicle_width.value);
    RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "Vehicle Dims done");
  }
  else {

  }
*/
  // Set LongitudinalAcceleration and LateralAcceleration
  double lon_accel = perception_msgs::object_access::getAccLon(state);
  double lat_accel = perception_msgs::object_access::getAccLat(state);
  etsi_its_cam_msgs::access::setLongitudinalAcceleration(cam, lon_accel);
  etsi_its_cam_msgs::access::setLateralAcceleration(cam, lat_accel);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Longitudinal Acc: " << cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.longitudinal_acceleration.longitudinal_acceleration_value.value);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Lateral Acc: " << cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.lateral_acceleration.lateral_acceleration_value.value);
  RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "Long and Lat Acc done");

/*
  // Low Frequency Container -> optional: vehicleRole, exteriorLights, pathHistory
  // not present, first of all see if present, then implement
  // Set ExteriorLights
  std::vector<bool> exterior_lights = {false, false, false, false, false, false, false, false}; //TODO: Get from ego_data -> ask
  etsi_its_cam_msgs::access::setExteriorLights(cam, exterior_lights);
    RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "Exterior Lights done");

  // Special Container -> first of all: vehicle role 
  // TODO: Implement
*/
}

}  // namespace ad2etsi
