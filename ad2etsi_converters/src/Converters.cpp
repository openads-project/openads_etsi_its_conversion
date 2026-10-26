#include <ad2etsi_converters/Converters.hpp>

#include <algorithm>
#include <cmath>

#include <etsi_its_msgs_utils/cam_access.hpp>
#include <etsi_its_msgs_utils/cpm_ts_access.hpp>
#include <perception_msgs_utils/object_access.hpp>

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>

/**
 * @brief Namespace for ad2etsi conversion functions
 *
 */

namespace ad2etsi {

inline bool isSteeringConversionEnabled(const double steering_ratio) {
  if (steering_ratio == -1.0) return false;
  if (!std::isfinite(steering_ratio) || steering_ratio <= 0.0) {
    throw std::invalid_argument("Steering ratio must be -1 (disabled) or finite and greater than zero");
  }
  return true;
}

void cam2egodata(const etsi_its_cam_msgs::msg::CAM& cam, perception_msgs::msg::EgoData& ego_data,
                 uint64_t now_in_seconds, double steering_ratio) {
  const bool steering_conversion_enabled = isSteeringConversionEnabled(steering_ratio);

  // Set Header
  etsi_its_cam_msgs::msg::GenerationDeltaTime generation_delta_time =
      etsi_its_cam_msgs::access::getGenerationDeltaTime(cam);
  etsi_its_cam_msgs::msg::TimestampIts t_its_estimate;
  try {
    etsi_its_cam_msgs::access::setTimestampITS(
        t_its_estimate, now_in_seconds * 1000000000ul,
        etsi_its_msgs::getLeapSecondInsertionsSince2004(now_in_seconds));  //TODO: estimated t_its hardcoded as 0.01
  } catch (const std::invalid_argument& e) {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                       "C->E: Timestamp was invalid. Maybe clock has just been reset to 0?\n"
                           << e.what());
    throw(e);
  }
  const uint64_t unix_nanosecs_total = etsi_its_cam_msgs::access::getUnixNanosecondsFromGenerationDeltaTime(
      generation_delta_time, t_its_estimate, etsi_its_msgs::getLeapSecondInsertionsSince2004(now_in_seconds));
  const uint64_t unix_secs = unix_nanosecs_total / 1000000000ul;
  const uint64_t unix_nsecs = unix_nanosecs_total % 1000000000ul;
  ego_data.header.stamp.sec = unix_secs;
  ego_data.header.stamp.nanosec = unix_nsecs;

  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "C->E: Unix Nanosecs: " << ego_data.header.stamp.sec << "." << std::setfill('0') << std::setw(9)
                                              << ego_data.header.stamp.nanosec);

  // Set Vehicle ID
  const uint32_t vehicle_id = etsi_its_cam_msgs::access::getStationID(cam);
  ego_data.vehicle_id = vehicle_id;

  // Set State

  // Initialize State
  perception_msgs::object_access::initializeState(ego_data, 1);  //model_id for EgoData = 1
  ego_data.state.header.frame_id = ego_data.header.frame_id;

  // Set Header -> reverse engineer from the setter function
  ego_data.state.header.stamp.sec = unix_secs;
  ego_data.state.header.stamp.nanosec = unix_nsecs;

  // Set Sensor ID (TODO: no info in cam)
  ego_data.state.sensor_id.push_back(vehicle_id);

  // Set Classification
  // -> classification is taken as the highest probability classification (100% probability)
  // -> classification enum is considered to be the same as the CAM station type enum
  uint8_t classification = etsi_its_cam_msgs::access::getStationType(cam);
  try {
    classification = cam2egodataType.at(classification);
  } catch (const std::out_of_range& e) {
    RCLCPP_WARN_STREAM(
        rclcpp::get_logger("ad2etsi_converter_node"),
        "Received CAM message with type " << classification << " that cannot be converted. Using UNKNOWN.");
    classification = oc::UNKNOWN;
  }
  ego_data.state.classifications.emplace_back();
  ego_data.state.classifications[0].type = classification;
  ego_data.state.classifications[0].probability = 1.0;

  // Set Length, Width
  double length = etsi_its_cam_msgs::access::getVehicleLength(cam);
  double width = etsi_its_cam_msgs::access::getVehicleWidth(cam);
  ego_data.length = length;
  ego_data.width = width;

  // Set Position
  int zone;
  bool is_northp;
  geometry_msgs::msg::PointStamped point_stamped_utm = etsi_its_cam_msgs::access::getUTMPosition(cam, zone, is_northp);
  ego_data.header.frame_id = point_stamped_utm.header.frame_id;  // Should be utm_32N
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: UTM E: " << point_stamped_utm.point.x);
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: UTM N: " << point_stamped_utm.point.y);
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: UTM Z: " << point_stamped_utm.point.z);
  double latitude, longitude, grid_convergence, scale;
  try {
    GeographicLib::UTMUPS::Reverse(zone, is_northp, point_stamped_utm.point.x, point_stamped_utm.point.y, latitude,
                                   longitude, grid_convergence, scale);
  } catch (GeographicLib::GeographicErr& e) {
    throw std::invalid_argument(e.what());
  }
  const double heading_val = (90 - etsi_its_cam_msgs::access::getHeading(cam) + grid_convergence) * M_PI / 180.0;
  const double heading_std = etsi_its_cam_msgs::access::getHeadingConfidence(cam) * M_PI / 180.0;

  if (3 <= classification && classification <= 11) {
    // If the station type of the originating ITS-S is set to one out of the values 3 to 11
    // the reference point shall be the ground position of the centre of the front side of
    // the bounding box of the vehicle.
    // https://www.etsi.org/deliver/etsi_en/302600_302699/30263702/01.03.01_30/en_30263702v010301v.pdf
    tf2::Quaternion q;
    q.setRPY(0, 0, heading_val);
    tf2::Matrix3x3 m{q};
    tf2::Vector3 offset{-ego_data.length / 2.0, 0.0, ego_data.height / 2.0};
    offset = m * offset;
    point_stamped_utm.point.x += offset.x();
    point_stamped_utm.point.y += offset.y();
    point_stamped_utm.point.z += offset.z();
  }

  perception_msgs::object_access::setPosition(ego_data, point_stamped_utm.point);
  ego_data.state.reference_point.value = ego_data.state.reference_point.GEOMETRIC_CENTER;
  ego_data.state.reference_point.translation_to_geometric_center.x = 0;
  ego_data.state.reference_point.translation_to_geometric_center.y = 0;
  ego_data.state.reference_point.translation_to_geometric_center.z = 0;
  // Set Heading
  perception_msgs::object_access::setYaw(ego_data.state, heading_val);

  // Set Position variance
  std::array<double, 4> pos_covariance = etsi_its_cam_msgs::access::getWGSRefPosConfidence(cam);
  perception_msgs::object_access::setContinuousStateCovarianceAt(ego_data.state, perception_msgs::msg::EGO::X,
                                                                 perception_msgs::msg::EGO::X, pos_covariance[0]);
  perception_msgs::object_access::setContinuousStateCovarianceAt(ego_data.state, perception_msgs::msg::EGO::X,
                                                                 perception_msgs::msg::EGO::Y, pos_covariance[1]);
  perception_msgs::object_access::setContinuousStateCovarianceAt(ego_data.state, perception_msgs::msg::EGO::Y,
                                                                 perception_msgs::msg::EGO::X, pos_covariance[2]);
  perception_msgs::object_access::setContinuousStateCovarianceAt(ego_data.state, perception_msgs::msg::EGO::Y,
                                                                 perception_msgs::msg::EGO::Y, pos_covariance[3]);
  // Altitude is set, but its confidence is not converted
  perception_msgs::object_access::setContinuousStateCovarianceAt(
      ego_data.state, perception_msgs::msg::EGO::Z, perception_msgs::msg::EGO::Z,
      perception_msgs::object_access::CONTINUOUS_STATE_COVARIANCE_UNKNOWN);
  perception_msgs::object_access::setContinuousStateCovarianceAt(
      ego_data.state, perception_msgs::msg::EGO::YAW, perception_msgs::msg::EGO::YAW, heading_std * heading_std);

  // // Set Trajectory Past TODO: Check if this implementation is correct and comment it out / correct it
  // if (cam.cam.cam_parameters.low_frequency_container_is_present &&
  //     cam.cam.cam_parameters.low_frequency_container.choice == etsi_its_cam_msgs::LowFrequencyContainer::CHOICE_BASIC_VEHICLE_CONTAINER_LOW_FREQUENCY &&
  //     cam.cam.cam_parameters.low_frequency_container.basic_vehicle_container_low_frequency.path_history.array.size() > 0)
  // {
  //   const auto& path_history = cam.cam.cam_parameters.low_frequency_container.basic_vehicle_container_low_frequency.path_history;
  //   RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Past trajectory data for input CAM found");
  //   std::vector<etsi_its_cam_msgs::msg::ReferencePosition> path_positions;
  //   path_positions.reserve(path_history.array.size());
  //   ReferencePosition ref_pos_temp;
  //   ref_pos_temp.latitude.value = path_history.array[0].path_position.delta_latitude.value + latitude;
  //   ref_pos_temp.longitude.value = path_history.array[0].path_position.delta_longitude.value + longitude;
  //   ref_pos_temp.altitude.altitude_value.value = path_history.array[0].path_position.delta_altitude.value + altitude;
  //   path_positions.push_back(ref_pos_temp);

  //   for (size_t i = 0; i < path_history.array.size(); i++) {
  //     ref_pos_temp.latitude.value = path_history.array[i].path_position.delta_latitude.value + path_positions[i-1].latitude.value;
  //     ref_pos_temp.longitude.value = path_history.array[i].path_position.delta_longitude.value + path_positions[i-1].longitude.value;
  //     ref_pos_temp.altitude.altitude_value.value = path_history.array[i].path_position.delta_altitude.value + path_positions[i-1].altitude.altitude_value.value;
  //     path_positions.push_back(ref_pos_temp);
  //   }

  //   std::vector<perception_msgs::msg::ObjectState> trajectory_past;

  //   for(size_t i = 0; i < path_positions.size(); i++) {

  //     geometry_msgs::msg::PointStamped point_stamped_utm_path_temp  = etsi_its_cam_msgs::access::getUTMPosition(path_positions[i]);
  //     geometry_msgs::msg::PointStamped point_stamped_path_temp;

  //     perception_msgs::msg::ObjectState state;
  //     state.header.frame_id = ego_data.header.frame_id;
  //     state.header.stamp = rclcpp::Time(i==0 ? ego_data.header.stamp : trajectory_past.back().header.stamp) - rclcpp::Duration::from_nanoseconds(path_history.array[i].path_delta_time.value * 10000000ul); // from 10ms to ns
  //     perception_msgs::object_access::initializeState(state, 1); //model_id for EgoData
  //     perception_msgs::object_access::setPosition(state, point_stamped_path_temp.point);
  //     trajectory_past.push_back(state);
  //   }

  //   ego_data.trajectory_past = std::move(trajectory_past);

  // }
  // else {
  //   RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: No past trajectory data for input CAM");
  // }

  // Set Velocity
  double velocity_val = etsi_its_cam_msgs::access::getSpeed(cam);
  double velocity_std = etsi_its_cam_msgs::access::getSpeedConfidence(cam);
  perception_msgs::object_access::setVelLon(ego_data, velocity_val, false);
  perception_msgs::object_access::setContinuousStateCovarianceAt(ego_data.state, perception_msgs::msg::EGO::VEL_LON,
                                                                 perception_msgs::msg::EGO::VEL_LON,
                                                                 velocity_std * velocity_std);

  // Set Acceleration
  double lon_accel = etsi_its_cam_msgs::access::getLongitudinalAcceleration(cam);
  double lon_accel_std = etsi_its_cam_msgs::access::getLongitudinalAccelerationConfidence(cam);
  perception_msgs::object_access::setAccLon(ego_data, lon_accel, false);
  perception_msgs::object_access::setContinuousStateCovarianceAt(ego_data.state, perception_msgs::msg::EGO::ACC_LON,
                                                                 perception_msgs::msg::EGO::ACC_LON,
                                                                 lon_accel_std * lon_accel_std);

  try {
    double lat_accel = etsi_its_cam_msgs::access::getLateralAcceleration(cam);
    double lat_accel_std = etsi_its_cam_msgs::access::getLateralAccelerationConfidence(cam);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Lateral Acc: " << lat_accel);
    perception_msgs::object_access::setAccLat(ego_data, lat_accel, false);
    perception_msgs::object_access::setContinuousStateCovarianceAt(ego_data.state, perception_msgs::msg::EGO::ACC_LAT,
                                                                   perception_msgs::msg::EGO::ACC_LAT,
                                                                   lat_accel_std * lat_accel_std);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                        "C->E: Lateral Acc ego_data: " << perception_msgs::object_access::getAccLat(ego_data));
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Lat Acc done");
  } catch (std::invalid_argument& e) {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                       "C->E: Lateral Acceleration cannot be set: " << e.what());
  }

  // Set Yaw Rate
  const auto yaw_rate_deg = etsi_its_cam_msgs::access::getYawRate(cam);
  perception_msgs::object_access::setYawRate(ego_data, yaw_rate_deg * M_PI / 180.0, false);

  const auto yaw_rate_std_deg = etsi_its_cam_msgs::access::getYawRateConfidence(cam);
  const auto yaw_rate_std_rad = yaw_rate_std_deg * M_PI / 180.0;
  perception_msgs::object_access::setContinuousStateCovarianceAt(ego_data.state, perception_msgs::msg::EGO::YAW_RATE,
                                                                 perception_msgs::msg::EGO::YAW_RATE,
                                                                 yaw_rate_std_rad * yaw_rate_std_rad);

  // Set Ackermann Steering Angle
  const auto& basic_vehicle_hfc =
      cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency;
  if (steering_conversion_enabled && basic_vehicle_hfc.steering_wheel_angle_is_present) {
    const auto steering_wheel_angle_value = basic_vehicle_hfc.steering_wheel_angle.steering_wheel_angle_value.value;
    if (steering_wheel_angle_value != etsi_its_cam_msgs::msg::SteeringWheelAngleValue::UNAVAILABLE) {
      constexpr double kSteeringWheelAngleResolutionDeg = 1.5;
      const double steering_wheel_angle_rad =
          steering_wheel_angle_value * kSteeringWheelAngleResolutionDeg * M_PI / 180.0;
      perception_msgs::object_access::setSteeringAngleAck(ego_data, steering_wheel_angle_rad / steering_ratio);
    }
  }

  // Set the other variables -> see basic, high and low frequency containers in the CAM message
}

void cam2egodata(const etsi_its_cam_msgs::msg::CAM& cam, perception_msgs::msg::EgoData& ego_data,
                 uint64_t now_in_seconds, tf2_ros::Buffer& tf_buffer_, const std::string& target_frame,
                 double steering_ratio) {
  cam2egodata(cam, ego_data, now_in_seconds, steering_ratio);

  if (target_frame == ego_data.header.frame_id) {
    return;  // No need to transform if the target frame is the same as the current frame
  }
  perception_msgs::msg::EgoData tf_ego_data;
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_.lookupTransform(target_frame, ego_data.header.frame_id, ego_data.header.stamp,
                                    rclcpp::Duration::from_seconds(1.0));
    tf2::doTransform(ego_data, tf_ego_data, tf);
  } catch (const tf2::TransformException& ex) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Could not transform "
                                                                          << ego_data.header.frame_id << " to "
                                                                          << target_frame << ": " << ex.what());
    throw(ex);
  }

  ego_data = std::move(tf_ego_data);
}

void egodata2cam(const perception_msgs::msg::EgoData& ego_data_raw, etsi_its_cam_msgs::msg::CAM& cam,
                 tf2_ros::Buffer& tf_buffer_, int zone, bool is_northp, double steering_ratio) {
  const bool steering_conversion_enabled = isSteeringConversionEnabled(steering_ratio);

  geometry_msgs::msg::TransformStamped tf;
  // Pointer that either points to the provided ego_data_raw, if that is already in the correct frame, or to the transformed one.
  const perception_msgs::msg::EgoData* ego_data = &ego_data_raw;
  // The transformed version will optionally be managed by this unique pointer.
  std::unique_ptr<perception_msgs::msg::EgoData> ego_data_uptr;

  const std::string utm_frame = "utm_" + std::to_string(zone) + (is_northp ? "N" : "S");

  if (utm_frame != ego_data_raw.header.frame_id) {
    try {  // Map to UTM for the entire ego data
      tf = tf_buffer_.lookupTransform(utm_frame, ego_data_raw.header.frame_id, ego_data_raw.header.stamp,
                                      rclcpp::Duration::from_seconds(1.0));
      ego_data_uptr = std::make_unique<perception_msgs::msg::EgoData>();
      tf2::doTransform(ego_data_raw, *ego_data_uptr, tf);
      ego_data = ego_data_uptr.get();
    } catch (const tf2::TransformException& ex) {
      RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Could not transform "
                                                                            << ego_data_raw.header.frame_id << " to "
                                                                            << utm_frame << ": " << ex.what());
      throw(ex);
    }
  }

  const perception_msgs::msg::ObjectState& state = ego_data->state;

  // Set ITS PDU Header
  const uint64_t station_id = ego_data->vehicle_id;
  etsi_its_cam_msgs::access::setItsPduHeader(cam, station_id, 2);

  // Set GenerationDeltaTime
  const uint64_t unix_nanosecs = rclcpp::Time(ego_data->header.stamp).nanoseconds();
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "E->C: Unix Secs: " << (unix_nanosecs / 1000000000ul) << "." << std::setfill('0') << std::setw(9)
                                          << (unix_nanosecs % 1000000000ul));

  etsi_its_cam_msgs::access::setGenerationDeltaTime(
      cam, unix_nanosecs,
      etsi_its_msgs::getLeapSecondInsertionsSince2004(static_cast<uint64_t>(ego_data->header.stamp.sec)));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "E->C: Generation Delta Time: " << cam.cam.generation_delta_time.value);

  // Basic Container
  // Set StationType
  uint8_t station_type = perception_msgs::object_access::getClassWithHighestProbability(state).type;
  try {
    station_type = egodata2camType.at(station_type);
  } catch (const std::out_of_range& e) {
    RCLCPP_WARN_STREAM(
        rclcpp::get_logger("ad2etsi_converter_node"),
        "Received EgoData message with type " << station_type << " that cannot be converted. Using UNKNOWN.");
    station_type = st::UNKNOWN;
  }
  etsi_its_cam_msgs::access::setStationType(cam, station_type);

  // Set ReferencePosition
  const auto pose = perception_msgs::object_access::getPose(state);
  const auto centerposition = perception_msgs::object_access::getCenterPosition(state);
  geometry_msgs::msg::PointStamped point_stamped;
  point_stamped.point = centerposition;
  point_stamped.header = ego_data->header;

  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "E->C: X: " << perception_msgs::object_access::getX(state));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "E->C: Y: " << perception_msgs::object_access::getY(state));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "E->C: Z: " << perception_msgs::object_access::getZ(state));

  if (3 <= station_type && station_type <= 11) {
    // If the station type of the originating ITS-S is set to one out of the values 3 to 11
    // the reference point shall be the ground position of the centre of the front side of
    // the bounding box of the vehicle.
    // https://www.etsi.org/deliver/etsi_en/302600_302699/30263702/01.03.01_30/en_30263702v010301v.pdf
    tf2::Quaternion q;
    tf2::fromMsg(pose.orientation, q);
    tf2::Matrix3x3 m{q};
    tf2::Vector3 offset{ego_data->length / 2.0, 0.0, -ego_data->height / 2.0};
    offset = m * offset;
    point_stamped.point.x += offset.x();
    point_stamped.point.y += offset.y();
    point_stamped.point.z += offset.z();
  }

  // UTM yaw is relative to grid north, while CAM heading is relative to true north.
  // Correct the heading by the meridian convergence at the transmitted reference position.
  double latitude, longitude, grid_convergence, scale;
  try {
    GeographicLib::UTMUPS::Reverse(zone, is_northp, point_stamped.point.x, point_stamped.point.y, latitude, longitude,
                                   grid_convergence, scale);
  } catch (GeographicLib::GeographicErr& e) {
    throw std::invalid_argument(e.what());
  }

  etsi_its_cam_msgs::access::setFromUTMPosition(cam, point_stamped, zone, is_northp);
  std::array<double, 4> pos_covariance = {perception_msgs::object_access::getContinuousStateCovarianceAt(
                                              state, perception_msgs::msg::EGO::X, perception_msgs::msg::EGO::X),
                                          perception_msgs::object_access::getContinuousStateCovarianceAt(
                                              state, perception_msgs::msg::EGO::X, perception_msgs::msg::EGO::Y),
                                          perception_msgs::object_access::getContinuousStateCovarianceAt(
                                              state, perception_msgs::msg::EGO::Y, perception_msgs::msg::EGO::X),
                                          perception_msgs::object_access::getContinuousStateCovarianceAt(
                                              state, perception_msgs::msg::EGO::Y, perception_msgs::msg::EGO::Y)};
  // Omitted (INVALID) or UNKNOWN position variances cannot be converted to a confidence ellipse
  const auto is_valid_variance = [](const double var) {
    return std::isfinite(var) && var >= 0 &&
           var != perception_msgs::object_access::CONTINUOUS_STATE_COVARIANCE_UNKNOWN;
  };
  if (is_valid_variance(pos_covariance[0]) && is_valid_variance(pos_covariance[3])) {
    // The confidence ellipse requires a positive definite covariance, e.g. zero variance of ground truth is not
    constexpr double kMinPosVariance = 1e-6;  // [m^2], well below the 1 cm resolution of the confidence ellipse
    pos_covariance[0] += kMinPosVariance;
    pos_covariance[3] += kMinPosVariance;
    etsi_its_cam_msgs::access::setWGSRefPosConfidence(cam, pos_covariance);
  } else {
    auto& ellipse = cam.cam.cam_parameters.basic_container.reference_position.position_confidence_ellipse;
    ellipse.semi_major_confidence.value = ellipse.semi_major_confidence.UNAVAILABLE;
    ellipse.semi_minor_confidence.value = ellipse.semi_minor_confidence.UNAVAILABLE;
    ellipse.semi_major_orientation.value = ellipse.semi_major_orientation.UNAVAILABLE;
  }

  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "E->C: DG lat: " << etsi_its_cam_msgs::access::getLatitude(cam));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "E->C: DG long: " << etsi_its_cam_msgs::access::getLongitude(cam));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "E->C: DG alt: " << etsi_its_cam_msgs::access::getAltitude(cam));

  // High Frequency Container -> heading, speed, driveDirection, vehicleLength etc.
  int choice_hfc = 0;  //TODO: Hardcoded as basic vehicle
  switch (choice_hfc) {
    case 0:  //Basic Vehicle
    {
      // Set Heading
      // convert and crop heading to etsi range [0,360]
      double heading_val = 90 - perception_msgs::object_access::getYawInDeg(state) + grid_convergence;
      heading_val = std::fmod(heading_val, 360.0);
      if (heading_val < 0)
        heading_val += 360;  // If heading_val was negative, fmod will return negative value. Correct it to positive.
      double heading_var = perception_msgs::object_access::getContinuousStateCovarianceAt(
          state, perception_msgs::msg::EGO::YAW, perception_msgs::msg::EGO::YAW);
      if (heading_var < 0)
        heading_var = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
      etsi_its_cam_msgs::access::setHeading(cam, heading_val, std::sqrt(heading_var));
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                          "E->C: Heading cam: " << etsi_its_cam_msgs::access::getHeading(cam));

      // Set Speed
      double speed_val = perception_msgs::object_access::getVelocityMagnitude(state);
      double speed_cov = perception_msgs::object_access::getContinuousStateCovarianceAt(
          state, perception_msgs::msg::EGO::VEL_LON, perception_msgs::msg::EGO::VEL_LON);
      if (speed_cov < 0)
        speed_cov = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
      etsi_its_cam_msgs::access::setSpeed(cam, speed_val, std::sqrt(speed_cov));

      // Set Drive Direction //TODO: hardcoded as forward
      cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.drive_direction.value =
          cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.drive_direction
              .FORWARD;

      // Set VehicleDimensions
      double vehicle_length = ego_data->length;
      double vehicle_width = ego_data->width;
      etsi_its_cam_msgs::access::setVehicleDimensions(cam, vehicle_length, vehicle_width);

      // Set LongitudinalAcceleration and LateralAcceleration
      double lon_accel = perception_msgs::object_access::getAccLon(state);
      double lon_accel_std = perception_msgs::object_access::getContinuousStateCovarianceAt(
          state, perception_msgs::msg::EGO::ACC_LON, perception_msgs::msg::EGO::ACC_LON);
      double lat_accel = perception_msgs::object_access::getAccLat(state);
      double lat_accel_std = perception_msgs::object_access::getContinuousStateCovarianceAt(
          state, perception_msgs::msg::EGO::ACC_LAT, perception_msgs::msg::EGO::ACC_LAT);
      if (lon_accel_std < 0)
        lon_accel_std = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
      if (lat_accel_std < 0)
        lat_accel_std = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
      etsi_its_cam_msgs::access::setLongitudinalAcceleration(cam, lon_accel, std::sqrt(lon_accel_std));
      etsi_its_cam_msgs::access::setLateralAcceleration(cam, lat_accel, std::sqrt(lat_accel_std));
      // Set Curvature TODO

      // Set Curvature Calculation Mode TODO

      // Set Yaw Rate
      double yaw_rate = perception_msgs::object_access::getYawRate(state);
      double yaw_rate_var = perception_msgs::object_access::getContinuousStateCovarianceAt(
          state, perception_msgs::msg::EGO::YAW_RATE, perception_msgs::msg::EGO::YAW_RATE);
      if (yaw_rate_var < 0)
        yaw_rate_var = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
      etsi_its_cam_msgs::access::setYawRate(cam, yaw_rate * 180.0 / M_PI, std::sqrt(yaw_rate_var) * 180.0 / M_PI);

      // Set Acceleration Control (optional) TODO

      // Set Lane Position (optional) TODO

      // Set Steering Wheel Angle (optional)
      if (steering_conversion_enabled) {
        constexpr double kSteeringWheelAngleResolutionDeg = 1.5;
        const double steering_angle_ack = perception_msgs::object_access::getSteeringAngleAck(state);
        if (!std::isfinite(steering_angle_ack)) {
          throw std::invalid_argument("Ackermann steering angle must be finite");
        }
        const auto steering_wheel_angle_raw = static_cast<int16_t>(std::clamp(
            std::lround(steering_angle_ack * steering_ratio * 180.0 / M_PI / kSteeringWheelAngleResolutionDeg),
            static_cast<long>(etsi_its_cam_msgs::msg::SteeringWheelAngleValue::MIN),
            static_cast<long>(etsi_its_cam_msgs::msg::SteeringWheelAngleValue::UNAVAILABLE - 1)));
        auto& basic_vehicle_hfc =
            cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency;
        basic_vehicle_hfc.steering_wheel_angle.steering_wheel_angle_value.value = steering_wheel_angle_raw;
        basic_vehicle_hfc.steering_wheel_angle.steering_wheel_angle_confidence.value =
            etsi_its_cam_msgs::msg::SteeringWheelAngleConfidence::UNAVAILABLE;
        basic_vehicle_hfc.steering_wheel_angle_is_present = true;
      }

      // Set Vertical Acceleration (optional) TODO

      // Set Performance Class (optional) TODO

      // Set CEN DSRC Tolling Zone (optional) TODO

      break;
    }
    case 1:  //RSU Vehicle
      RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Vehicle is a RSU!");
      break;
  }

  // Low Frequency Container (optional): vehicleRole, exteriorLights, pathHistory
  // TODO: Define if the low frequency container shall be added
  cam.cam.cam_parameters.low_frequency_container_is_present = true;
  cam.cam.cam_parameters.low_frequency_container.choice =
      etsi_its_cam_msgs::LowFrequencyContainer::CHOICE_BASIC_VEHICLE_CONTAINER_LOW_FREQUENCY;

  // Set Vehicle Role TODO

  // Set ExteriorLights

  try {
    std::vector<bool> exterior_lights = {false, false, false, false,
                                         false, false, false, false};  //TODO: Get from ego_data
    etsi_its_cam_msgs::access::setExteriorLights(cam, exterior_lights);
  } catch (const std::invalid_argument& e) {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                       "E->C: Exterior Lights cannot be set: " << e.what());
    // Dont throw this error as it is not fatal
  }

  // // Set PathHistory TODO: Check if this implementation works and comment it out / correct it
  // if (ego_data->trajectory_past.size() > 0) {

  //   std::vector<ReferencePosition> past_reference_points;
  //   //PathHistory path_history;
  //   size_t max_iteration = std::min(ego_data->trajectory_past.size(), static_cast<size_t>(cam.cam.cam_parameters.low_frequency_container.basic_vehicle_container_low_frequency.path_history.MAX_SIZE)); //limit hardcoded as 40 as in the ETSI standard
  //   for (size_t i = 0; i < max_iteration; i++) {
  //     geometry_msgs::msg::PointStamped point_stamped;
  //     point_stamped.point = perception_msgs::object_access::getPosition(ego_data->trajectory_past[i]);
  //     point_stamped.header = ego_data->trajectory_past[i].header;

  //     past_reference_points.push_back(ReferencePosition{});
  //     etsi_its_cam_msgs::access::setFromUTMPosition(past_reference_points.back(), point_stamped, zone, is_northp);
  //   }

  //   std::vector<PathPoint> path_points_array;
  //   path_points_array.reserve(past_reference_points.size());
  //   path_points_array[0].path_position.delta_latitude.value = etsi_its_cam_msgs::access::getLatitude(cam) - past_reference_points[0].latitude.value;
  //   path_points_array[0].path_position.delta_longitude.value = etsi_its_cam_msgs::access::getLongitude(cam) - past_reference_points[0].longitude.value;
  //   path_points_array[0].path_position.delta_altitude.value = etsi_its_cam_msgs::access::getAltitude(cam) - past_reference_points[0].altitude.altitude_value.value;
  //   path_points_array[0].path_delta_time_is_present = true;
  //   path_points_array[0].path_delta_time.value = (rclcpp::Time(ego_data->header.stamp.sec) - rclcpp::Time(ego_data->trajectory_past[0].header.stamp)).nanoseconds()/10000000ul ; //in multiples of 10ms

  //   for (size_t i = 1; i < past_reference_points.size(); i++) {
  //     path_points_array[i].path_position.delta_latitude.value = past_reference_points[i-1].latitude.value - past_reference_points[i].latitude.value;
  //     path_points_array[i].path_position.delta_longitude.value = past_reference_points[i-1].longitude.value - past_reference_points[i].longitude.value;
  //     path_points_array[i].path_position.delta_altitude.value = past_reference_points[i-1].altitude.altitude_value.value - past_reference_points[i].altitude.altitude_value.value;
  //     path_points_array[i].path_delta_time_is_present = true;
  //     path_points_array[i].path_delta_time.value = (rclcpp::Time(ego_data->trajectory_past[i-1].header.stamp) - rclcpp::Time(ego_data->trajectory_past[i].header.stamp)).nanoseconds()/10000000ul ; //in multiples of 10ms
  //   }

  //   cam.cam.cam_parameters.low_frequency_container.basic_vehicle_container_low_frequency.path_history.array = std::move(path_points_array);

  // }
  // else {
  //   RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: No past trajectory data for input EgoData");
  // }

  // Special Container -> first of all: vehicle role? TODO
}

void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage& cpm,
                    perception_msgs::msg::ObjectList& object_list) {
  // get timestamp
  uint64_t unix_nanoseconds = etsi_its_cpm_ts_msgs::access::getUnixNanosecondsFromReferenceTime(
      etsi_its_cpm_ts_msgs::access::getReferenceTime(cpm));
  object_list.header.stamp.sec = unix_nanoseconds / 1000000000ul;
  object_list.header.stamp.nanosec = unix_nanoseconds % 1000000000ul;

  auto station_id = etsi_its_cpm_ts_msgs::access::getStationID(cpm);

  // get reference position
  geometry_msgs::msg::PointStamped reference_position = etsi_its_cpm_ts_msgs::access::getUTMPosition(cpm);
  object_list.header.frame_id = reference_position.header.frame_id;

  // get perceived object container and number of perceived objects
  etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer container =
      etsi_its_cpm_ts_msgs::access::getPerceivedObjectContainer(cpm);
  int number_of_perceived_objects = etsi_its_cpm_ts_msgs::access::getNumberOfPerceivedObjects(container);

  //write logger for number of perceived objects

  // loop through all perceived objects
  for (int i = 0; i < number_of_perceived_objects; i++) {
    perception_msgs::msg::Object& obj = object_list.objects.emplace_back();
    etsi_its_cpm_ts_msgs::msg::PerceivedObject cpm_obj = etsi_its_cpm_ts_msgs::access::getPerceivedObject(container, i);
    perception_msgs::object_access::initializeState(obj, perception_msgs::ISCACTR::MODEL_ID);
    obj.id = etsi_its_cpm_ts_msgs::access::getIdOfPerceivedObject(cpm_obj);

    geometry_msgs::msg::PointStamped utm_position =
        etsi_its_cpm_ts_msgs::access::getUTMPositionOfPerceivedObject(cpm, cpm_obj);
    obj.state.header.frame_id = utm_position.header.frame_id;
    obj.state.header.stamp = object_list.header.stamp;

    obj.state.sensor_id = {station_id};

    auto [x_std, y_std, z_std] = etsi_its_cpm_ts_msgs::access::getPositionConfidenceOfPerceivedObject(cpm_obj);

    perception_msgs::object_access::setPosition(obj, utm_position.point, false);
    perception_msgs::object_access::setContinuousStateCovarianceAt(obj.state, perception_msgs::msg::ISCACTR::X,
                                                                   perception_msgs::msg::ISCACTR::X, x_std * x_std);
    perception_msgs::object_access::setContinuousStateCovarianceAt(obj.state, perception_msgs::msg::ISCACTR::Y,
                                                                   perception_msgs::msg::ISCACTR::Y, y_std * y_std);
    perception_msgs::object_access::setContinuousStateCovarianceAt(obj.state, perception_msgs::msg::ISCACTR::Z,
                                                                   perception_msgs::msg::ISCACTR::Z, z_std * z_std);

    perception_msgs::object_access::setOrientation(
        obj, etsi_its_cpm_ts_msgs::access::getOrientationOfPerceivedObject(cpm_obj), false);
    auto yaw_std = etsi_its_cpm_ts_msgs::access::getYawConfidenceOfPerceivedObject(cpm_obj);
    perception_msgs::object_access::setContinuousStateCovarianceAt(
        obj.state, perception_msgs::msg::ISCACTR::YAW, perception_msgs::msg::ISCACTR::YAW, yaw_std * yaw_std);

    auto [vx_std, vy_std, vz_std] =
        etsi_its_cpm_ts_msgs::access::getCartesianVelocityConfidenceOfPerceivedObject(cpm_obj);
    perception_msgs::object_access::setVelocityXYZYawWithCovariance(
        obj, etsi_its_cpm_ts_msgs::access::getCartesianVelocityOfPerceivedObject(cpm_obj),
        etsi_its_cpm_ts_msgs::access::getYawOfPerceivedObject(cpm_obj), vx_std * vx_std, vy_std * vy_std, 0);

    auto [ax_std, ay_std, az_std] =
        etsi_its_cpm_ts_msgs::access::getCartesianAccelerationConfidenceOfPerceivedObject(cpm_obj);
    perception_msgs::object_access::setAccelerationXYZYawWithCovariance(
        obj, etsi_its_cpm_ts_msgs::access::getCartesianAccelerationOfPerceivedObject(cpm_obj),
        etsi_its_cpm_ts_msgs::access::getYawOfPerceivedObject(cpm_obj), ax_std * ax_std, ay_std * ay_std, 0);

    perception_msgs::object_access::setYawRate(obj, etsi_its_cpm_ts_msgs::access::getYawRateOfPerceivedObject(cpm_obj),
                                               false);
    auto yaw_rate_std = etsi_its_cpm_ts_msgs::access::getYawRateConfidenceOfPerceivedObject(cpm_obj);
    perception_msgs::object_access::setContinuousStateCovarianceAt(obj.state, perception_msgs::msg::ISCACTR::YAW_RATE,
                                                                   perception_msgs::msg::ISCACTR::YAW_RATE,
                                                                   yaw_rate_std * yaw_rate_std);

    geometry_msgs::msg::Vector3 dimensions = etsi_its_cpm_ts_msgs::access::getDimensionsOfPerceivedObject(cpm_obj);
    perception_msgs::object_access::setLength(obj, dimensions.x, false);
    perception_msgs::object_access::setWidth(obj, dimensions.y, false);
    perception_msgs::object_access::setHeight(obj, dimensions.z, false);
    auto [length_std, width_std, height_std] =
        etsi_its_cpm_ts_msgs::access::getDimensionsConfidenceOfPerceivedObject(cpm_obj);
    perception_msgs::object_access::setContinuousStateCovarianceAt(obj.state, perception_msgs::msg::ISCACTR::LENGTH,
                                                                   perception_msgs::msg::ISCACTR::LENGTH,
                                                                   length_std * length_std);
    perception_msgs::object_access::setContinuousStateCovarianceAt(
        obj.state, perception_msgs::msg::ISCACTR::WIDTH, perception_msgs::msg::ISCACTR::WIDTH, width_std * width_std);
    perception_msgs::object_access::setContinuousStateCovarianceAt(obj.state, perception_msgs::msg::ISCACTR::HEIGHT,
                                                                   perception_msgs::msg::ISCACTR::HEIGHT,
                                                                   height_std * height_std);
    // Classification
    if (cpm_obj.classification_is_present) {
      for (const auto& classification : cpm_obj.classification.array) {
        auto& pi_class = obj.state.classifications.emplace_back();
        switch (classification.object_class.choice) {
          case etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VEHICLE_SUB_CLASS:
            switch (classification.object_class.vehicle_sub_class.value) {
              case etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::PASSENGER_CAR:
                pi_class.type = perception_msgs::msg::ObjectClassification::CAR;
                break;
              case etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::LIGHT_TRUCK:
              case etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::HEAVY_TRUCK:
              case etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::TRAILER:
              case etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::SPECIAL_VEHICLE:
              case etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::TRAM:
              case etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::AGRICULTURAL:
                pi_class.type = perception_msgs::msg::ObjectClassification::UTILITY;
                break;
              case etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::BUS:
                pi_class.type = perception_msgs::msg::ObjectClassification::BUS;
                break;
              case etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::UNKNOWN:
              default:
                pi_class.type = perception_msgs::msg::ObjectClassification::UNKNOWN;
                break;
            }
            break;
          case etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VRU_SUB_CLASS:
            switch (classification.object_class.vru_sub_class.choice) {
              case etsi_its_cpm_ts_msgs::msg::VruProfileAndSubprofile::CHOICE_PEDESTRIAN:
                pi_class.type = perception_msgs::msg::ObjectClassification::PEDESTRIAN;
                break;
              case etsi_its_cpm_ts_msgs::msg::VruProfileAndSubprofile::CHOICE_BICYCLIST_AND_LIGHT_VRU_VEHICLE:
                switch (classification.object_class.vru_sub_class.bicyclist_and_light_vru_vehicle.value) {
                  case etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::WHEELCHAIR_USER:
                    pi_class.type = perception_msgs::msg::ObjectClassification::VRU;
                    break;
                  case etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::E_SCOOTER:
                  case etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::PERSONAL_TRANSPORTER:
                  case etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::ROLLERSKATER:
                    pi_class.type = perception_msgs::msg::ObjectClassification::MICRO;
                    break;
                  case etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::HORSE_AND_RIDER:
                    pi_class.type = perception_msgs::msg::ObjectClassification::ANIMAL;
                    break;
                  case etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::UNAVAILABLE:
                  case etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::BICYCLIST:
                  case etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::PEDELEC:
                  case etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::SPEED_PEDELEC:
                  default:
                    pi_class.type = perception_msgs::msg::ObjectClassification::BICYCLE;
                    break;
                }
                break;
              case etsi_its_cpm_ts_msgs::msg::VruProfileAndSubprofile::CHOICE_MOTORCYCLIST:
                pi_class.type = perception_msgs::msg::ObjectClassification::MOTORCYCLE;
                break;
              case etsi_its_cpm_ts_msgs::msg::VruProfileAndSubprofile::CHOICE_ANIMAL:
                pi_class.type = perception_msgs::msg::ObjectClassification::ANIMAL;
                break;
              default:
                pi_class.type = perception_msgs::msg::ObjectClassification::UNKNOWN;
                break;
            }
            break;
          case etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_OTHER_SUB_CLASS:
            pi_class.type = perception_msgs::msg::ObjectClassification::UNKNOWN;
            break;
          default:
            pi_class.type = perception_msgs::msg::ObjectClassification::UNKNOWN;
            break;
        }
        pi_class.probability = static_cast<double>(classification.confidence.value) / 100.0;
      }
    }
  }
}

void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage& cpm,
                    perception_msgs::msg::ObjectList& object_list, tf2_ros::Buffer& tf_buffer_,
                    const std::string& target_frame) {
  cpm2objectlist(cpm, object_list);
  if (target_frame == object_list.header.frame_id)
    return;  // No need to transform if the target frame is the same as the current frame
  try {
    object_list = tf_buffer_.transform(object_list, target_frame, tf2::durationFromSec(0.01));
  } catch (const tf2::TransformException& ex) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->O: Could not transform "
                                                                          << object_list.header.frame_id << " to "
                                                                          << target_frame << ": " << ex.what());
    throw(ex);
  }
}

void objectlist2cpm(const perception_msgs::msg::ObjectList& object_list_raw,
                    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage& collective_perception_message,
                    tf2_ros::Buffer& tf_buffer_, uint8_t station_type, uint32_t station_id,
                    std::string reference_pose_frame_id, int zone, bool is_northp) {
  // set header
  etsi_its_cpm_ts_msgs::access::setItsPduHeader(collective_perception_message, station_id, 2);

  const std::string utm_frame = "utm_" + std::to_string(zone) + (is_northp ? "N" : "S");

  perception_msgs::msg::ObjectList object_list = object_list_raw;
  if (utm_frame != object_list_raw.header.frame_id) {
    try {  // Transform to UTM for the entire object_list data
      object_list = tf_buffer_.transform(object_list_raw, utm_frame, tf2::durationFromSec(0.1));
    } catch (const tf2::TransformException& ex) {
      RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "O->C: Could not transform "
                                                                            << object_list_raw.header.frame_id << " to "
                                                                            << utm_frame << ": " << ex.what());
      throw(ex);
    }
  }

  // initialize reference pose; per default position is at origin of the frame, orientation is identity quaternion
  geometry_msgs::msg::PoseStamped reference_pose;
  if (!reference_pose_frame_id.empty()) {
    reference_pose.header.frame_id = reference_pose_frame_id;
  } else {
    reference_pose.header.frame_id = object_list_raw.header.frame_id;
  }
  reference_pose.header.stamp = object_list_raw.header.stamp;

  try {  // Transform reference pose to UTM
    reference_pose = tf_buffer_.transform(reference_pose, utm_frame, tf2::durationFromSec(0.1));
  } catch (const tf2::TransformException& ex) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "O->C: Could not transform "
                                                                          << reference_pose.header.frame_id << " to "
                                                                          << utm_frame << ": " << ex.what());
    throw(ex);
  }
  // Derive latitude and longitude from UTM coordinates
  double latitude, longitude, grid_convergence, scale;
  try {
    GeographicLib::UTMUPS::Reverse(zone, is_northp, reference_pose.pose.position.x, reference_pose.pose.position.y,
                                   latitude, longitude, grid_convergence, scale);
  } catch (GeographicLib::GeographicErr& e) {
    throw std::invalid_argument(e.what());
  }
  etsi_its_cpm_ts_msgs::access::setReferencePosition(collective_perception_message, latitude, longitude);

  etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer container;
  if (station_type ==
      etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_VEHICLE_CONTAINER) {
    container.container_id.value =
        etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_VEHICLE_CONTAINER;
    // Derive orientation angle
    const tf2::Quaternion quaternion(reference_pose.pose.orientation.x, reference_pose.pose.orientation.y,
                                     reference_pose.pose.orientation.z, reference_pose.pose.orientation.w);
    const double yaw_deg = tf2::getYaw(quaternion) * 180.0 / M_PI;
    double orientation_deg = std::fmod(90.0 - yaw_deg + grid_convergence, 360.0);
    if (orientation_deg < 0.0) orientation_deg += 360.0;
    auto& vehicle = container.container_data_originating_vehicle_container;
    vehicle.orientation_angle.value.value = static_cast<uint16_t>(std::lround(orientation_deg * 10.0)) %
                                            etsi_its_cpm_ts_msgs::msg::Wgs84AngleValue::DO_NOT_USE;
    vehicle.orientation_angle.confidence.value = etsi_its_cpm_ts_msgs::msg::Wgs84AngleConfidence::UNAVAILABLE;
  } else if (station_type ==
             etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_RSU_CONTAINER) {
    container.container_id.value =
        etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_RSU_CONTAINER;
    // mapReference is optional and left absent: this generator has no MAP cross-reference to provide
  } else {
    throw std::invalid_argument("Invalid station type for CPM container: " + std::to_string(station_type));
  }
  etsi_its_cpm_ts_msgs::access::addContainerToCPM(collective_perception_message, container);

  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "O->C: DG lat: " << etsi_its_cpm_ts_msgs::access::getLatitude(collective_perception_message));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "O->C: DG long: " << etsi_its_cpm_ts_msgs::access::getLongitude(collective_perception_message));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "O->C: DG alt: " << etsi_its_cpm_ts_msgs::access::getAltitude(collective_perception_message));

  // Set reference time
  const uint64_t unix_nanosecs = rclcpp::Time(object_list.header.stamp).nanoseconds();
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "O->C: Unix Secs: " << (unix_nanosecs / 1000000000ul) << "." << std::setfill('0') << std::setw(9)
                                          << (unix_nanosecs % 1000000000ul));

  etsi_its_cpm_ts_msgs::access::setReferenceTime(
      collective_perception_message, unix_nanosecs,
      etsi_its_msgs::getLeapSecondInsertionsSince2004(static_cast<uint64_t>(object_list.header.stamp.sec)));
  RCLCPP_DEBUG_STREAM(
      rclcpp::get_logger("ad2etsi_converter_node"),
      "O->C: Reference Time: " << etsi_its_cpm_ts_msgs::access::getReferenceTimeValue(collective_perception_message));

  etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer percieved_object_container;
  etsi_its_cpm_ts_msgs::access::initPerceivedObjectContainer(percieved_object_container, object_list.objects.size());

  for (auto i = 0ul; i < object_list.objects.size(); ++i) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject percieved_object;

    // init perceived object with mandatory fields (position and delta time)

    geometry_msgs::msg::PointStamped utm_position;
    utm_position.header.frame_id = object_list.header.frame_id;
    utm_position.point = perception_msgs::object_access::getPosition(object_list.objects[i].state);
    etsi_its_cpm_ts_msgs::access::initPerceivedObjectWithUTMPosition(collective_perception_message, percieved_object,
                                                                     utm_position, 0);
    double var_x = perception_msgs::object_access::getContinuousStateCovarianceAt(
        object_list.objects[i].state, perception_msgs::msg::ISCACTR::X, perception_msgs::msg::ISCACTR::X);
    double var_y = perception_msgs::object_access::getContinuousStateCovarianceAt(
        object_list.objects[i].state, perception_msgs::msg::ISCACTR::Y, perception_msgs::msg::ISCACTR::Y);
    double var_z = perception_msgs::object_access::getContinuousStateCovarianceAt(
        object_list.objects[i].state, perception_msgs::msg::ISCACTR::Z, perception_msgs::msg::ISCACTR::Z);
    if (!std::isfinite(var_x) || var_x < 0)
      var_x = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    if (!std::isfinite(var_y) || var_y < 0)
      var_y = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    if (!std::isfinite(var_z) || var_z < 0)
      var_z = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    etsi_its_cpm_ts_msgs::access::setUTMPositionOfPerceivedObject(collective_perception_message, percieved_object,
                                                                  utm_position, std::sqrt(var_x), std::sqrt(var_y),
                                                                  std::sqrt(var_z));

    // set id of object
    etsi_its_cpm_ts_msgs::access::setIdOfPerceivedObject(percieved_object, object_list.objects[i].id);

    // set yaw of object
    double yaw = perception_msgs::object_access::getYaw(object_list.objects[i].state);
    double var_yaw = perception_msgs::object_access::getContinuousStateCovarianceAt(
        object_list.objects[i].state, perception_msgs::msg::ISCACTR::YAW, perception_msgs::msg::ISCACTR::YAW);
    if (!std::isfinite(var_yaw) || var_yaw < 0)
      var_yaw = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    etsi_its_cpm_ts_msgs::access::setYawOfPerceivedObject(percieved_object, yaw, std::sqrt(var_yaw));

    // set velocity of object
    auto velocity = perception_msgs::object_access::getVelocityXYZ(object_list.objects[i].state);
    auto cov_velocity = perception_msgs::object_access::getVelocityXYZWithCovariance(object_list.objects[i].state);
    double var_vel_x = cov_velocity.covariance[0];
    double var_vel_y = cov_velocity.covariance[7];
    if (!std::isfinite(var_vel_x) || var_vel_x < 0)
      var_vel_x = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    if (!std::isfinite(var_vel_y) || var_vel_y < 0)
      var_vel_y = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    etsi_its_cpm_ts_msgs::access::setVelocityOfPerceivedObject(percieved_object, velocity, std::sqrt(var_vel_x),
                                                               std::sqrt(var_vel_y), 0);

    // set acceleration of object
    auto acceleration = perception_msgs::object_access::getAccelerationXYZ(object_list.objects[i].state);
    auto cov_acceleration =
        perception_msgs::object_access::getAccelerationXYZWithCovariance(object_list.objects[i].state);
    double var_acc_x = cov_acceleration.covariance[0];
    double var_acc_y = cov_acceleration.covariance[7];
    if (!std::isfinite(var_acc_x) || var_acc_x < 0)
      var_acc_x = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    if (!std::isfinite(var_acc_y) || var_acc_y < 0)
      var_acc_y = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    etsi_its_cpm_ts_msgs::access::setAccelerationOfPerceivedObject(percieved_object, acceleration, std::sqrt(var_acc_x),
                                                                   std::sqrt(var_acc_y), 0);

    // set yaw rate of object
    double yaw_rate = perception_msgs::object_access::getYawRate(object_list.objects[i].state);
    double var_yaw_rate = perception_msgs::object_access::getContinuousStateCovarianceAt(
        object_list.objects[i].state, perception_msgs::msg::ISCACTR::YAW_RATE, perception_msgs::msg::ISCACTR::YAW_RATE);
    if (!std::isfinite(var_yaw_rate) || var_yaw_rate < 0)
      var_yaw_rate = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    etsi_its_cpm_ts_msgs::access::setYawRateOfPerceivedObject(percieved_object, yaw_rate, std::sqrt(var_yaw_rate));

    // set dimensions of object
    geometry_msgs::msg::Vector3 dimensions;
    dimensions.x = perception_msgs::object_access::getLength(object_list.objects[i].state);
    dimensions.y = perception_msgs::object_access::getWidth(object_list.objects[i].state);
    dimensions.z = perception_msgs::object_access::getHeight(object_list.objects[i].state);
    double var_length = perception_msgs::object_access::getContinuousStateCovarianceAt(
        object_list.objects[i].state, perception_msgs::msg::ISCACTR::LENGTH, perception_msgs::msg::ISCACTR::LENGTH);
    double var_width = perception_msgs::object_access::getContinuousStateCovarianceAt(
        object_list.objects[i].state, perception_msgs::msg::ISCACTR::WIDTH, perception_msgs::msg::ISCACTR::WIDTH);
    double var_height = perception_msgs::object_access::getContinuousStateCovarianceAt(
        object_list.objects[i].state, perception_msgs::msg::ISCACTR::HEIGHT, perception_msgs::msg::ISCACTR::HEIGHT);
    if (!std::isfinite(var_length) || var_length < 0)
      var_length = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    if (!std::isfinite(var_width) || var_width < 0)
      var_width = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    if (!std::isfinite(var_height) || var_height < 0)
      var_height = std::numeric_limits<double>::infinity();  // If the covariance is negative, set it to infinity
    etsi_its_cpm_ts_msgs::access::setDimensionsOfPerceivedObject(percieved_object, dimensions, std::sqrt(var_length),
                                                                 std::sqrt(var_width), std::sqrt(var_height));

    // set class of object
    auto classes_copy = object_list.objects[i].state.classifications;
    if (classes_copy.empty()) {
      RCLCPP_INFO_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                         "O->C: Object with id " << object_list.objects[i].id << " has no classification.");
    }
    std::sort(
        classes_copy.begin(), classes_copy.end(),
        [](const perception_msgs::msg::ObjectClassification& a, const perception_msgs::msg::ObjectClassification& b) {
          return a.probability > b.probability;  // Sort by probability, descending
        });
    uint8_t counter{0};
    for (const auto& class_with_prob : classes_copy) {
      // Add maximum 8 most probable classes
      // and ignore classes with probability <1%
      if (counter >= 8u || class_with_prob.probability < 0.01) {
        break;
      }
      ++counter;

      auto& cpm_class = percieved_object.classification.array.emplace_back();

      switch (class_with_prob.type) {
        case perception_msgs::msg::ObjectClassification::UNCLASSIFIED:
        case perception_msgs::msg::ObjectClassification::UNKNOWN:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VEHICLE_SUB_CLASS;
          cpm_class.object_class.vehicle_sub_class.value = etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::UNKNOWN;
          break;
        case perception_msgs::msg::ObjectClassification::PEDESTRIAN:
        case perception_msgs::msg::ObjectClassification::VRU:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VRU_SUB_CLASS;
          cpm_class.object_class.vru_sub_class.choice =
              etsi_its_cpm_ts_msgs::msg::VruProfileAndSubprofile::CHOICE_PEDESTRIAN;
          cpm_class.object_class.vru_sub_class.pedestrian.value =
              etsi_its_cpm_ts_msgs::msg::VruSubProfilePedestrian::UNAVAILABLE;
          break;
        case perception_msgs::msg::ObjectClassification::BICYCLE:
        case perception_msgs::msg::ObjectClassification::BIKE_UNION:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VRU_SUB_CLASS;
          cpm_class.object_class.vru_sub_class.choice =
              etsi_its_cpm_ts_msgs::msg::VruProfileAndSubprofile::CHOICE_BICYCLIST_AND_LIGHT_VRU_VEHICLE;
          cpm_class.object_class.vru_sub_class.bicyclist_and_light_vru_vehicle.value =
              etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::UNAVAILABLE;
          break;
        case perception_msgs::msg::ObjectClassification::MOTORCYCLE:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VRU_SUB_CLASS;
          cpm_class.object_class.vru_sub_class.choice =
              etsi_its_cpm_ts_msgs::msg::VruProfileAndSubprofile::CHOICE_MOTORCYCLIST;
          cpm_class.object_class.vru_sub_class.motorcyclist.value =
              etsi_its_cpm_ts_msgs::msg::VruSubProfileMotorcyclist::UNAVAILABLE;
          break;
        case perception_msgs::msg::ObjectClassification::CAR:
        case perception_msgs::msg::ObjectClassification::CAR_UNION:
        case perception_msgs::msg::ObjectClassification::VAN:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VEHICLE_SUB_CLASS;
          cpm_class.object_class.vehicle_sub_class.value =
              etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::PASSENGER_CAR;
          break;
        case perception_msgs::msg::ObjectClassification::UTILITY:
        case perception_msgs::msg::ObjectClassification::TRUCK_UNION:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VEHICLE_SUB_CLASS;
          cpm_class.object_class.vehicle_sub_class.value =
              etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::HEAVY_TRUCK;
          break;
        case perception_msgs::msg::ObjectClassification::BUS:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VEHICLE_SUB_CLASS;
          cpm_class.object_class.vehicle_sub_class.value = etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::BUS;
          break;
        case perception_msgs::msg::ObjectClassification::ANIMAL:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VRU_SUB_CLASS;
          cpm_class.object_class.vru_sub_class.choice =
              etsi_its_cpm_ts_msgs::msg::VruProfileAndSubprofile::CHOICE_ANIMAL;
          cpm_class.object_class.vru_sub_class.animal.value =
              etsi_its_cpm_ts_msgs::msg::VruSubProfileAnimal::UNAVAILABLE;
          break;
        case perception_msgs::msg::ObjectClassification::ROAD_OBSTACLE:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_OTHER_SUB_CLASS;
          cpm_class.object_class.other_sub_class.value = etsi_its_cpm_ts_msgs::msg::OtherSubClass::UNKNOWN;
          break;
        case perception_msgs::msg::ObjectClassification::TRAIN:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VEHICLE_SUB_CLASS;
          cpm_class.object_class.vehicle_sub_class.value = etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::TRAM;
          break;
        case perception_msgs::msg::ObjectClassification::TRAILER:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VEHICLE_SUB_CLASS;
          cpm_class.object_class.vehicle_sub_class.value = etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::TRAILER;
          break;
        case perception_msgs::msg::ObjectClassification::MICRO:
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VRU_SUB_CLASS;
          cpm_class.object_class.vru_sub_class.choice =
              etsi_its_cpm_ts_msgs::msg::VruProfileAndSubprofile::CHOICE_BICYCLIST_AND_LIGHT_VRU_VEHICLE;
          cpm_class.object_class.vru_sub_class.bicyclist_and_light_vru_vehicle.value =
              etsi_its_cpm_ts_msgs::msg::VruSubProfileBicyclist::UNAVAILABLE;
          break;
        default:
          RCLCPP_WARN_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                             "O->C: Object with id " << object_list.objects[i].id
                                                     << " has unknown classification type: " << class_with_prob.type);
          cpm_class.object_class.choice = etsi_its_cpm_ts_msgs::msg::ObjectClass::CHOICE_VEHICLE_SUB_CLASS;
          cpm_class.object_class.vehicle_sub_class.value = etsi_its_cpm_ts_msgs::msg::TrafficParticipantType::UNKNOWN;
          break;
      }
      cpm_class.confidence.value =
          static_cast<uint8_t>(class_with_prob.probability * 100.0);  // convert to percentag  e
    }
    if (!percieved_object.classification.array.empty()) {
      percieved_object.classification_is_present = true;
    }

    // add object to container
    etsi_its_cpm_ts_msgs::access::addPerceivedObjectToContainer(percieved_object_container, percieved_object);
  }
  // add container to cpm
  etsi_its_cpm_ts_msgs::access::addContainerToCPM(collective_perception_message, percieved_object_container);
}

}  // namespace ad2etsi
