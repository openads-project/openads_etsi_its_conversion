#include <ad2etsi_converters/Converters.hpp>

#include <etsi_its_msgs_utils/cam_access.hpp>
#include <etsi_its_msgs_utils/cpm_ts_access.hpp>
#include <perception_msgs_utils/object_access.hpp>

/**
 * @brief Namespace for ad2etsi conversion functions
 *
 */

namespace ad2etsi {

void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data,
                 uint64_t now_in_seconds, int zone, bool is_northp) {
  // Set Header
  etsi_its_cam_msgs::msg::GenerationDeltaTime generation_delta_time =
      etsi_its_cam_msgs::access::getGenerationDeltaTime(cam);
  etsi_its_cam_msgs::msg::TimestampIts t_its_estimate;
  try {
    etsi_its_cam_msgs::access::setTimestampITS(
        t_its_estimate, now_in_seconds * 1000000000ul,
        etsi_its_msgs::getLeapSecondInsertionsSince2004(now_in_seconds));  //TODO: estimated t_its hardcoded as 0.01
  } catch (const std::invalid_argument &e) {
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
  } catch (const std::out_of_range &e) {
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
  geometry_msgs::msg::PointStamped point_stamped_utm = etsi_its_cam_msgs::access::getUTMPosition(cam, zone, is_northp);
  ego_data.header.frame_id = point_stamped_utm.header.frame_id;  // Should be utm_32N
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: UTM E: " << point_stamped_utm.point.x);
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: UTM N: " << point_stamped_utm.point.y);
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: UTM Z: " << point_stamped_utm.point.z);
  const double heading_val = (90 - etsi_its_cam_msgs::access::getHeading(cam)) * M_PI / 180.0;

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
  // Set Heading
  perception_msgs::object_access::setYaw(ego_data.state, heading_val);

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

  //     geometry_msgs::msg::PointStamped point_stamped_utm_path_temp  = etsi_its_cam_msgs::access::getUTMPosition(path_positions[i], zone, is_northp);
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
  perception_msgs::object_access::setVelLon(ego_data, velocity_val);

  // Set Acceleration
  double lon_accel = etsi_its_cam_msgs::access::getLongitudinalAcceleration(cam);
  perception_msgs::object_access::setAccLon(ego_data, lon_accel);

  try {
    double lat_accel = etsi_its_cam_msgs::access::getLateralAcceleration(cam);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Lateral Acc: " << lat_accel);
    perception_msgs::object_access::setAccLat(ego_data, lat_accel);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                        "C->E: Lateral Acc egodata: " << perception_msgs::object_access::getAccLat(ego_data));
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Lat Acc done");
  } catch (std::invalid_argument &e) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                        "C->E: Lateral Acceleration cannot be set: " << e.what());
  }

  // Set Yaw Rate
  const int16_t yaw_rate = cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency
                               .yaw_rate.yaw_rate_value.value;
  perception_msgs::object_access::setYawRate(ego_data, yaw_rate * 0.01);

  // Set the other variables -> see basic, high and low frequency containers in the CAM message
}

void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data,
                 uint64_t now_in_seconds, tf2_ros::Buffer &tf_buffer_, const std::string &target_frame, int zone,
                 bool is_northp) {
  cam2egodata(cam, ego_data, now_in_seconds, zone, is_northp);

  if (target_frame == ego_data.header.frame_id) {
    return;  // No need to transform if the target frame is the same as the current frame
  }
  perception_msgs::msg::EgoData tf_ego_data;
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_.lookupTransform(target_frame, ego_data.header.frame_id, ego_data.header.stamp,
                                    rclcpp::Duration::from_seconds(0.01));
    tf2::doTransform(ego_data, tf_ego_data, tf);
  } catch (const tf2::TransformException &ex) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Could not transform "
                                                                          << ego_data.header.frame_id << " to "
                                                                          << target_frame << ": " << ex.what());
    throw(ex);
  }

  ego_data = std::move(tf_ego_data);
}

void egodata2cam(const perception_msgs::msg::EgoData &ego_data_raw, etsi_its_cam_msgs::msg::CAM &cam,
                 tf2_ros::Buffer &tf_buffer_, int zone, bool is_northp) {
  geometry_msgs::msg::TransformStamped tf;
  // Pointer that either points to the provided ego_data_raw, if that is already in the correct frame, or to the transformed one.
  const perception_msgs::msg::EgoData *ego_data = &ego_data_raw;
  // The transformed version will optionally be managed by this unique pointer.
  std::unique_ptr<perception_msgs::msg::EgoData> ego_data_uptr;

  const std::string utm_frame = "utm_" + std::to_string(zone) + (is_northp ? "N" : "S");

  if (utm_frame != ego_data_raw.header.frame_id) {
    try {  // Map to UTM for the entire ego data
      tf = tf_buffer_.lookupTransform(utm_frame, ego_data_raw.header.frame_id, ego_data_raw.header.stamp,
                                      rclcpp::Duration::from_seconds(0.01));
      ego_data_uptr = std::make_unique<perception_msgs::msg::EgoData>();
      tf2::doTransform(ego_data_raw, *ego_data_uptr, tf);
      ego_data = ego_data_uptr.get();
    } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Could not transform "
                                                                            << ego_data_raw.header.frame_id << " to "
                                                                            << utm_frame << ": " << ex.what());
      throw(ex);
    }
  }

  const perception_msgs::msg::ObjectState &state = ego_data->state;

  // Set ITS PDU Header
  const uint64_t station_id = ego_data->vehicle_id;
  etsi_its_cam_msgs::access::setItsPduHeader(cam, station_id /*, protocol_version = 0*/);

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
  } catch (const std::out_of_range &e) {
    RCLCPP_WARN_STREAM(
        rclcpp::get_logger("ad2etsi_converter_node"),
        "Received EgoData message with type " << station_type << " that cannot be converted. Using UNKNOWN.");
    station_type = st::UNKNOWN;
  }
  etsi_its_cam_msgs::access::setStationType(cam, station_type);

  // Set ReferencePosition
  const geometry_msgs::msg::Pose pose = perception_msgs::object_access::getPose(state);
  geometry_msgs::msg::PointStamped point_stamped;
  point_stamped.point = pose.position;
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

  etsi_its_cam_msgs::access::setFromUTMPosition(cam, point_stamped, zone, is_northp);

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
      double heading_val = 90 - perception_msgs::object_access::getYawInDeg(state);
      heading_val = fmod(heading_val, 360.0);
      if (heading_val < 0)
        heading_val += 360;  // If heading_val was negative, fmod will return negative value. Correct it to positive.
      etsi_its_cam_msgs::access::setHeading(cam, heading_val);
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                          "E->C: Heading cam: " << etsi_its_cam_msgs::access::getHeading(cam));

      // Set Speed
      double speed_val = perception_msgs::object_access::getVelocityMagnitude(state);
      etsi_its_cam_msgs::access::setSpeed(cam, speed_val);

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
      double lat_accel = perception_msgs::object_access::getAccLat(state);
      etsi_its_cam_msgs::access::setLongitudinalAcceleration(cam, lon_accel);
      etsi_its_cam_msgs::access::setLateralAcceleration(cam, lat_accel);
      // Set Curvature TODO

      // Set Curvature Calculation Mode TODO

      // Set Yaw Rate
      double yaw_rate = perception_msgs::object_access::getYawRate(state);
      int yaw_rate_i = std::ceil(yaw_rate * 100);  // Ceil as the ETSI standard requires the value to be rounded up
      // Clip to min and max. Do this in the int domain as we don't want overflow before clipping.
      yaw_rate = std::max<int>(yaw_rate_i, cam.cam.cam_parameters.high_frequency_container
                                               .basic_vehicle_container_high_frequency.yaw_rate.yaw_rate_value.MIN);
      yaw_rate = std::min<int>(yaw_rate_i, cam.cam.cam_parameters.high_frequency_container
                                               .basic_vehicle_container_high_frequency.yaw_rate.yaw_rate_value.MAX);
      cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.yaw_rate.yaw_rate_value
          .value = static_cast<int16_t>(yaw_rate);

      // Set Acceleration Control (optional) TODO

      // Set Lane Position (optional) TODO

      // Set Steering Wheel Angle (optional) TODO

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
  } catch (const std::invalid_argument &e) {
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

void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                    perception_msgs::msg::ObjectList &object_list, tf2_ros::Buffer &tf_buffer_,
                    uint64_t now_in_seconds) {
  RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "CONVERTING CPM TO Objectlist");

  etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage cpm = collective_perception_message;

  // Set Header
  object_list.header.stamp.sec = now_in_seconds;
  object_list.header.stamp.nanosec = 0;
  object_list.header.frame_id = "utm_32N";

  // Set ObjectList

  int number_of_perceived_objects = getNumberOfPerceivedObjects(cpm);

  //loop through all perceived objects

  for (int i = 0; i < number_of_perceived_objects; i++) {
    perception_msgs::object_access::initializeState(object_list.objects[i], 16);  //16 for ISCACTR model

    etsi_its_cpm_ts_msgs::msg::PerceivedObject object_in_cpm = getPerceivedObject(cpm, i);

    // perception_msgs::access::setID(object_list.objects[i],
    //                                getIDOfObject(object_in_cpm));

    perception_msgs::object_access::setPose(object_list.objects[i], getPoseOfObject(object_in_cpm));

    perception_msgs::object_access::setVelocity(object_list.objects[i], getVelocityOfObject(object_in_cpm));

    perception_msgs::object_access::setAcceleration(object_list.objects[i], getAccelerationOfObject(object_in_cpm));

    perception_msgs::object_access::setYawRate(object_list.objects[i], getAngularVelocityZOfObject(object_in_cpm));
  }
}

void objectlist2cpm(const perception_msgs::msg::ObjectList &objectlist_raw,
                    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                    tf2_ros::Buffer &tf_buffer_, int zone, bool is_northp) {
  RCLCPP_INFO(rclcpp::get_logger("ad2etsi_converter_node"), "CONVERTING Objectlist TO CPM");

  // set header
  int station_id = 1;  // TODO: make configurable or random
  etsi_its_cpm_ts_msgs::access::setItsPduHeader(collective_perception_message, station_id /*, protocol_version = 0*/);

  // set reference position
  geometry_msgs::msg::TransformStamped tf;
  const perception_msgs::msg::ObjectList *objectlist = &objectlist_raw;
  std::unique_ptr<perception_msgs::msg::ObjectList> objectlist_uptr;

  geometry_msgs::msg::PointStamped reference_position;  // init reference position with zeros
  reference_position.header.frame_id = objectlist_raw.header.frame_id;

  const std::string utm_frame = "utm_" + std::to_string(zone) + (is_northp ? "N" : "S");

  if (utm_frame != objectlist_raw.header.frame_id) {
    try {  // Map to UTM for the entire objectlist data
      tf = tf_buffer_.lookupTransform(utm_frame, objectlist_raw.header.frame_id, objectlist_raw.header.stamp,
                                      rclcpp::Duration::from_seconds(0.01));
      objectlist_uptr = std::make_unique<perception_msgs::msg::ObjectList>();
      tf2::doTransform(objectlist_raw, *objectlist_uptr, tf);
      tf2::doTransform(reference_position, reference_position, tf);
      objectlist = objectlist_uptr.get();
    } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "O->C: Could not transform "
                                                                            << objectlist_raw.header.frame_id << " to "
                                                                            << utm_frame << ": " << ex.what());
      throw(ex);
    }
  }

  etsi_its_cpm_ts_msgs::access::setFromUTMPosition(collective_perception_message, reference_position, zone, is_northp);

  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "O->C: DG lat: " << etsi_its_cpm_ts_msgs::access::getLatitude(collective_perception_message));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "O->C: DG long: " << etsi_its_cpm_ts_msgs::access::getLongitude(collective_perception_message));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "O->C: DG alt: " << etsi_its_cpm_ts_msgs::access::getAltitude(collective_perception_message));

  // Set reference time
  const uint64_t unix_nanosecs = rclcpp::Time(objectlist->header.stamp).nanoseconds();
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"),
                      "O->C: Unix Secs: " << (unix_nanosecs / 1000000000ul) << "." << std::setfill('0') << std::setw(9)
                                          << (unix_nanosecs % 1000000000ul));

  etsi_its_cpm_ts_msgs::access::setReferenceTime(
      collective_perception_message, unix_nanosecs,
      etsi_its_msgs::getLeapSecondInsertionsSince2004(static_cast<uint64_t>(objectlist->header.stamp.sec)));
  RCLCPP_DEBUG_STREAM(
      rclcpp::get_logger("ad2etsi_converter_node"),
      "O->C: Reference Time: " << etsi_its_cpm_ts_msgs::access::getReferenceTimeValue(collective_perception_message));


  etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer percieved_object_container;
  etsi_its_cpm_ts_msgs::access::initPerceivedObjectContainer(percieved_object_container, objectlist->objects.size());

  for (int i = 0; i < objectlist->objects.size(); ++i) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject percieved_object;

    // init perceived object with mandatory fields (position and delta time)
    geometry_msgs::msg::Point position = perception_msgs::object_access::getPosition(objectlist->objects[i].state);
    etsi_its_cpm_ts_msgs::access::initPerceivedObject(percieved_object, position, 0);

    // set id of object
    etsi_its_cpm_ts_msgs::access::setIdOfPerceivedObject(percieved_object, objectlist->objects[i].id);

    // set velocity of object
    geometry_msgs::msg::Vector3 velocity = perception_msgs::object_access::getVelocity(objectlist->objects[i].state);
    etsi_its_cpm_ts_msgs::access::setVelocityOfPerceivedObject(percieved_object, velocity);

    // set acceleration of object
    geometry_msgs::msg::Vector3 acceleration =
        perception_msgs::object_access::getAcceleration(objectlist->objects[i].state);
    etsi_its_cpm_ts_msgs::access::setAccelerationOfPerceivedObject(percieved_object, acceleration);

    // set yaw of object
    double yaw = perception_msgs::object_access::getYaw(objectlist->objects[i].state);
    etsi_its_cpm_ts_msgs::access::setYawOfPerceivedObject(percieved_object, yaw);

    // set yaw rate of object
    double yaw_rate = perception_msgs::object_access::getYawRate(objectlist->objects[i].state);
    etsi_its_cpm_ts_msgs::access::setYawRateOfPerceivedObject(percieved_object, yaw_rate);

    // set dimensions of object
    geometry_msgs::msg::Vector3 dimensions;
    dimensions.x = perception_msgs::object_access::getLength(objectlist->objects[i].state);
    dimensions.y = perception_msgs::object_access::getWidth(objectlist->objects[i].state);
    dimensions.z = perception_msgs::object_access::getHeight(objectlist->objects[i].state);
    etsi_its_cpm_ts_msgs::access::setDimensionsOfPerceivedObject(percieved_object, dimensions);

    // add object to container
    etsi_its_cpm_ts_msgs::access::addPerceivedObjectToContainer(percieved_object_container, percieved_object);
  }
  // add container to cpm
  etsi_its_cpm_ts_msgs::access::addContainerToCPM(collective_perception_message, percieved_object_container);
}

void utmToWgs84(double utm_x, double utm_y, int zone, bool is_north, double &lat, double &lon) {
  using namespace GeographicLib;
  try {
    UTMUPS::Reverse(zone, is_north, utm_x, utm_y, lat, lon);
  } catch (const GeographicErr &e) {
    std::cerr << "Error: " << e.what() << std::endl;
  }
}

void setNumberOfPerceivedObjects(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                                 uint8_t number) {
  // Ensure the array has at least one element.
  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    // Assuming `WrappedCpmContainer` has a default constructor.
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }

  // Now it's safe to access the first element.
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.number_of_perceived_objects.value = number;
}

/**
   * @brief Set the ContainerID of the cpm_container
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the ContainerID
   */
void setContainerID(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                    const uint8_t container_id) {
  // Ensure the array has at least one element.
  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    // Assuming `WrappedCpmContainer` has a default constructor.
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  collective_perception_message.payload.cpm_containers.value.array[0].container_id.value = container_id;
}

/**
   * @brief Set the ObjectID
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the ObjectID
   */

void setObjectID(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                 int number_of_object, uint8_t value) {
  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  // if (collective_perception_message.payload.cpm_containers.value.array[0]
  // .container_data.perceived_object_container.perceived_objects.array.size() == 0) {
  etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array.push_back(newPerceivedObject);
  // }
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .object_id.value = value;
}

/**
   * @brief Set the Position of the Object
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Position of the Object
   */
inline void setPositionOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                                int number_of_object, geometry_msgs::msg::Point point) {
  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  if (collective_perception_message.payload.cpm_containers.value.array[0]
          .container_data.perceived_object_container.perceived_objects.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;
    collective_perception_message.payload.cpm_containers.value.array[0]
        .container_data.perceived_object_container.perceived_objects.array.push_back(newPerceivedObject);
  }

  int32_t x = point.x * 100;
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .position.x_coordinate.value.value = x;

  int32_t y = point.y * 100;
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .position.y_coordinate.value.value = y;

  int32_t z = point.z * 100;
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .position.z_coordinate.value.value = z;
}

/**
   * @brief Set the Velocity of the Object
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Velocity of the Object
   */
inline void setVelocityOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                                int number_of_object, geometry_msgs::msg::Vector3 velocity) {
  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  if (collective_perception_message.payload.cpm_containers.value.array[0]
          .container_data.perceived_object_container.perceived_objects.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;
    collective_perception_message.payload.cpm_containers.value.array[0]
        .container_data.perceived_object_container.perceived_objects.array.push_back(newPerceivedObject);
  }
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .velocity.cartesian_velocity.x_velocity.value.value = velocity.x;

  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .velocity.cartesian_velocity.y_velocity.value.value = velocity.y;

  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .velocity.cartesian_velocity.z_velocity.value.value = velocity.z;
}

/**
   * @brief Set the Acceleration of the Object
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Acceleration of the Object
   */
inline void setAccelerationOfObject(
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int number_of_object,
    geometry_msgs::msg::Vector3 acceleration) {
  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  if (collective_perception_message.payload.cpm_containers.value.array[0]
          .container_data.perceived_object_container.perceived_objects.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;
    collective_perception_message.payload.cpm_containers.value.array[0]
        .container_data.perceived_object_container.perceived_objects.array.push_back(newPerceivedObject);
  }
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .acceleration.cartesian_acceleration.x_acceleration.value.value = acceleration.x;

  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .acceleration.cartesian_acceleration.y_acceleration.value.value = acceleration.y;

  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .acceleration.cartesian_acceleration.z_acceleration.value.value = acceleration.z;
}

/**
   * @brief Set the Angular Velocity Z of the Object
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Angular Velocity Z of the Object
   */
inline void setAngularVelocityZOfObject(
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int number_of_object,
    double angular_velocity_z) {
  int16_t yaw = angular_velocity_z * 100;

  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  if (collective_perception_message.payload.cpm_containers.value.array[0]
          .container_data.perceived_object_container.perceived_objects.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;
    collective_perception_message.payload.cpm_containers.value.array[0]
        .container_data.perceived_object_container.perceived_objects.array.push_back(newPerceivedObject);
  }
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .z_angular_velocity.value.value = yaw;
}

/**
   * @brief Set the Width of the Object
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Width of the Object
   */
inline void setWidthOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                             int number_of_object, double width) {
  uint16_t width_val = width * 100;

  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  if (collective_perception_message.payload.cpm_containers.value.array[0]
          .container_data.perceived_object_container.perceived_objects.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;
    collective_perception_message.payload.cpm_containers.value.array[0]
        .container_data.perceived_object_container.perceived_objects.array.push_back(newPerceivedObject);
  }
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .object_dimension_x.value.value = width_val;
}

/**
   * @brief Set the Length of the Object
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Length of the Object
   */
inline void setLengthOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                              int number_of_object, double length) {
  uint16_t length_val = length * 100;
  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  if (collective_perception_message.payload.cpm_containers.value.array[0]
          .container_data.perceived_object_container.perceived_objects.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;
    collective_perception_message.payload.cpm_containers.value.array[0]
        .container_data.perceived_object_container.perceived_objects.array.push_back(newPerceivedObject);
  }
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .object_dimension_y.value.value = length_val;
}

/**
   * @brief Set the Height of the Object
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Height of the Object
   */
inline void setHeightOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                              int number_of_object, double height) {
  uint16_t height_val = height * 100;
  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  if (collective_perception_message.payload.cpm_containers.value.array[0]
          .container_data.perceived_object_container.perceived_objects.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;
    collective_perception_message.payload.cpm_containers.value.array[0]
        .container_data.perceived_object_container.perceived_objects.array.push_back(newPerceivedObject);
  }
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .object_dimension_z.value.value = height_val;
}

/**
   * @brief Set the Reference Position of the CollectivePerceptionMessage
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Reference Position
   */
inline void setReferencePosition(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                                 geometry_msgs::msg::Point point) {
  int32_t x = point.x * 10000000;
  int32_t y = point.y * 10000000;
  int32_t z = point.z * 10000000;

  collective_perception_message.payload.management_container.reference_position.latitude.value = x;
  collective_perception_message.payload.management_container.reference_position.longitude.value = y;
  collective_perception_message.payload.management_container.reference_position.altitude.altitude_value.value = z;
}

/**
   * @brief Set the Angle of the Originating Vehicle Container of the CollectivePerceptionMessage
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Angle of the Originating Vehicle Container of the CollectivePerceptionMessage
   */
inline void setReferencePitchAngle(
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, double pitch) {
  uint16_t pitch_val = pitch * 100;

  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.originating_vehicle_container.pitch_angle.value.value = pitch_val;
}

/**
   * @brief Set the MessageID of the CollectivePerceptionMessage
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the MessageID of the CollectivePerceptionMessage
   */
inline void setMessageID(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                         int message_id) {
  uint8_t message_id_val = message_id;

  collective_perception_message.header.message_id.value = message_id_val;
}

/**
   * @brief Set the StationID of the CollectivePerceptionMessage
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the StationID of the CollectivePerceptionMessage
   */
inline void setStationID(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                         int station_id) {
  uint8_t station_id_val = station_id;

  collective_perception_message.header.station_id.value = station_id_val;
}

/**
   * @brief Set the Z Angle of Object of the CollectivePerceptionMessage
   *
   * @param collective_perception_message CollectivePerceptionMessage to set the Z Angle of Object of the CollectivePerceptionMessage
   */
inline void setZAngleOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                              int number_of_object, double z_angle) {
  int16_t angle = z_angle * 100;

  if (collective_perception_message.payload.cpm_containers.value.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
    collective_perception_message.payload.cpm_containers.value.array.push_back(newContainer);
  }
  if (collective_perception_message.payload.cpm_containers.value.array[0]
          .container_data.perceived_object_container.perceived_objects.array.size() == 0) {
    etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;
    collective_perception_message.payload.cpm_containers.value.array[0]
        .container_data.perceived_object_container.perceived_objects.array.push_back(newPerceivedObject);
  }
  collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object]
      .angles.z_angle.value.value = angle;
}

inline int getNumberOfPerceivedObjects(
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message) {
  int number = collective_perception_message.payload.cpm_containers.value.array[0]
                   .container_data.perceived_object_container.number_of_perceived_objects.value;
  return number;
}

inline int getIDOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  int id = object.object_id.value;
  return id;
}

inline etsi_its_cpm_ts_msgs::msg::PerceivedObject getPerceivedObject(
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int number_of_object) {
  return collective_perception_message.payload.cpm_containers.value.array[0]
      .container_data.perceived_object_container.perceived_objects.array[number_of_object];
}

inline geometry_msgs::msg::Pose getPoseOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  geometry_msgs::msg::Pose pose;
  pose.position = getPositionOfObject(object);
  pose.orientation = getOrientationOfObject(object);
  return pose;
}

inline geometry_msgs::msg::Point getPositionOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  geometry_msgs::msg::Point point;
  point.x = getLatitudeOfObject(object);
  point.y = getLongitudeOfObject(object);
  point.z = getAltitudeOfObject(object);
  return point;
}

inline double getLatitudeOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  double latitude = object.position.x_coordinate.value.value / 100.0;
  return latitude;
}

inline double getLongitudeOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  double longitude = object.position.y_coordinate.value.value / 100.0;
  return longitude;
}

inline double getAltitudeOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  double altitude = object.position.z_coordinate.value.value / 100.0;
  return altitude;
}

inline geometry_msgs::msg::Quaternion getOrientationOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  geometry_msgs::msg::Quaternion q;

  double yaw = getYawOfObject(object);
  double pitch = getPitchOfObject(object);
  double roll = getRollOfObject(object);

  yaw = yaw * M_PI / 180;
  pitch = pitch * M_PI / 180;
  roll = roll * M_PI / 180;

  // Abbreviations for the various angular functions
  double cy = cos(yaw * 0.5);
  double sy = sin(yaw * 0.5);
  double cp = cos(pitch * 0.5);
  double sp = sin(pitch * 0.5);
  double cr = cos(roll * 0.5);
  double sr = sin(roll * 0.5);

  q.w = cy * cp * cr + sy * sp * sr;
  q.x = cy * cp * sr - sy * sp * cr;
  q.y = sy * cp * sr + cy * sp * cr;
  q.z = sy * cp * cr - cy * sp * sr;
  return q;
}

inline double getYawOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  double yaw = object.angles.z_angle.value.value / 100.0;
  return yaw;
}

inline double getPitchOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  double pitch = object.angles.y_angle.value.value / 100.0;
  return pitch;
}

inline double getRollOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  double roll = object.angles.x_angle.value.value / 100.0;
  return roll;
}

inline geometry_msgs::msg::Vector3 getVelocityOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  geometry_msgs::msg::Vector3 velocity;
  velocity.x = object.velocity.cartesian_velocity.x_velocity.value.value;
  velocity.y = object.velocity.cartesian_velocity.y_velocity.value.value;
  velocity.z = object.velocity.cartesian_velocity.z_velocity.value.value;
  return velocity;
}

inline geometry_msgs::msg::Vector3 getAccelerationOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object) {
  geometry_msgs::msg::Vector3 acceleration;
  acceleration.x = object.acceleration.cartesian_acceleration.x_acceleration.value.value;
  acceleration.y = object.acceleration.cartesian_acceleration.y_acceleration.value.value;
  acceleration.z = object.acceleration.cartesian_acceleration.z_acceleration.value.value;
  return acceleration;
}

}  // namespace ad2etsi
