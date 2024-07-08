#include <ad2etsi_converters/Converters.hpp>

#include <etsi_its_msgs_utils/cam_access.hpp>
#include <perception_msgs_utils/object_access.hpp>

/**
 * @brief Namespace for ad2etsi conversion functions
 *
 */
namespace ad2etsi {

void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data, tf2_ros::Buffer &tf_buffer_, uint64_t now_in_seconds) {
  RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "CONVERTING CAM TO EGO DATA");

  geometry_msgs::msg::TransformStamped tf;

  // Set Header
  GenerationDeltaTime generation_delta_time = etsi_its_cam_msgs::access::getGenerationDeltaTime(cam);
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Generation Delta Time: " << generation_delta_time.value);
  TimestampIts t_its_estimate;
  t_its_estimate.value = 6.442e11;
  //etsi_its_msgs::cdd_access::setTimestampITS(t_its_estimate, 0.01, etsi_its_msgs::getLeapSecondInsertionsSince2004(now_in_seconds)); //TODO: estimated t_its hardcoded as 0.01
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Estimate TS set to: " << t_its_estimate.value);
  uint64_t unix_nanosecs_total = etsi_its_cam_msgs::access::getUnixNanosecondsFromGenerationDeltaTime(generation_delta_time, t_its_estimate, etsi_its_msgs::getLeapSecondInsertionsSince2004(now_in_seconds));
  uint64_t unix_secs = unix_nanosecs_total / 1e9;
  uint64_t unix_nsecs = unix_nanosecs_total % (uint64_t)1e9;
  ego_data.header.stamp.sec = unix_secs;
  ego_data.header.stamp.nanosec = unix_nsecs;
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Unix Nanosecs: " << ego_data.header.stamp.sec*1e9 + ego_data.header.stamp.nanosec);
  RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Header done");

  // Set Vehicle ID
  uint32_t vehicle_id = etsi_its_cam_msgs::access::getStationID(cam);
  ego_data.vehicle_id = vehicle_id;
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Vehicle ID from CAM: " << vehicle_id);
  RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Vehicle ID done");


  // Set State

    // Initialize State
    perception_msgs::object_access::initializeState(ego_data, 1); //model_id for EgoData = 1
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: State initialized");

    // Set Header -> reverse engineer from the setter function
    ego_data.state.header.stamp.sec = unix_secs;
    ego_data.state.header.stamp.nanosec = unix_nsecs;
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: State Header done");

    // Set Sensor ID (TODO: no info in cam)

    // Set Classification 
    // -> classification is taken as the highest probability classification (100% probability)
    // -> classification enum is considered to be the same as the CAM station type enum
    uint8_t classification = etsi_its_cam_msgs::access::getStationType(cam);
    ego_data.state.classifications.push_back(perception_msgs::msg::ObjectClassification());
    ego_data.state.classifications[0].type = classification;
    ego_data.state.classifications[0].probability = 1.0;

    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Classification: " << ego_data.state.classifications[0].type);
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Classification done"); 

    // Set Reference Point (TODO: no info in cam)


    // Set Position
    double latitude = etsi_its_cam_msgs::access::getLatitude(cam);
    double longitude = etsi_its_cam_msgs::access::getLongitude(cam);
    double altitude = etsi_its_cam_msgs::access::getAltitude(cam);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: DG lat: " << latitude);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: DG long: " << longitude);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: DG alt: " << altitude);

    int zone = 32;
    bool is_northp = true;
    geometry_msgs::msg::PointStamped point_stamped_utm = etsi_its_cam_msgs::access::getUTMPosition(cam, zone, is_northp);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: UTM E: " << point_stamped_utm.point.x);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: UTM N: " << point_stamped_utm.point.y);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: UTM Z: " << point_stamped_utm.point.z);
/* 
    geometry_msgs::msg::TransformStamped tf;
    geometry_msgs::msg::PointStamped point_stamped;

    try {
        tf = tf_buffer_.lookupTransform("map", "utm_32N", ego_data.header.stamp, rclcpp::Duration::from_seconds(0.01));
        tf2::doTransform(point_stamped_utm, point_stamped, tf);
    } catch (const tf2::TransformException &ex) {
        RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Could not transform map to utm_32N: " << ex.what());
        return;
    } */

    ego_data.header.frame_id = "map";
    ego_data.state.header.frame_id = "map";
    perception_msgs::object_access::setPosition(ego_data, point_stamped_utm.point);

/*     RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: X: " << perception_msgs::object_access::getX(ego_data));
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Y: " << perception_msgs::object_access::getY(ego_data));
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Z: " << perception_msgs::object_access::getZ(ego_data)); */

    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Position done");

    // Set Trajectory Past
    PathHistory path_history = cam.cam.cam_parameters.low_frequency_container.basic_vehicle_container_low_frequency.path_history;
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Trajectory Past size: " << path_history.array.size());
    if (path_history.array.size() > 0) {
      RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Past trajectory data for input CAM found"); 
      std::vector<etsi_its_cam_msgs::msg::ReferencePosition> path_positions;
      path_positions.reserve(path_history.array.size());
      ReferencePosition ref_pos_temp;
      ref_pos_temp.latitude.value = path_history.array[0].path_position.delta_latitude.value + latitude;
      ref_pos_temp.longitude.value = path_history.array[0].path_position.delta_longitude.value + longitude;
      ref_pos_temp.altitude.altitude_value.value = path_history.array[0].path_position.delta_altitude.value + altitude;
      path_positions.push_back(ref_pos_temp);

      size_t max_iteration = 39 < path_history.array.size() ? 39 : path_history.array.size(); //limit hardcoded as 40 as in the ETSI standard

      for (size_t i = 0; i < max_iteration; i++) {
        ref_pos_temp.latitude.value = path_history.array[i].path_position.delta_latitude.value + path_positions[i-1].latitude.value;
        ref_pos_temp.longitude.value = path_history.array[i].path_position.delta_longitude.value + path_positions[i-1].longitude.value;
        ref_pos_temp.altitude.altitude_value.value = path_history.array[i].path_position.delta_altitude.value + path_positions[i-1].altitude.altitude_value.value;
        path_positions.push_back(ref_pos_temp);
      }

      std::vector<perception_msgs::msg::ObjectState> trajectory_past;

      for(size_t i = 0; i < path_positions.size(); i++) {

        geometry_msgs::msg::PointStamped point_stamped_utm_path_temp  = etsi_its_msgs::cdd_access::getUTMPosition(path_positions[i], zone, is_northp);
        geometry_msgs::msg::PointStamped point_stamped_path_temp;

        try { // TODO: Not tested if the transformation at the end affects the trajectory past in the egodata
            tf = tf_buffer_.lookupTransform("map", "utm_32N", tf2::TimePointZero);
            tf2::doTransform(point_stamped_utm_path_temp, point_stamped_path_temp, tf);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Could not transform map to utm_32N: " << ex.what());
            return;
        }

        perception_msgs::msg::ObjectState state;
        perception_msgs::object_access::initializeState(state, 1); //model_id for EgoData
        perception_msgs::object_access::setPosition(state, point_stamped_path_temp.point);
        trajectory_past.push_back(state);
      }
      
      for(size_t i = 0; i < trajectory_past.size(); i++) {
        ego_data.trajectory_past.push_back(trajectory_past[i]);
      }

      RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Trajectory Past done"); 
    }
    else {
      RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: No past trajectory data for input CAM"); 
    }

    // Set Heading
    double heading_val = etsi_its_cam_msgs::access::getHeading(cam);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Heading in cam: " << heading_val);
    
    perception_msgs::object_access::setYawInDeg(ego_data.state, 90 - heading_val);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Heading in egodata: " << 90 - perception_msgs::object_access::getYawInDeg(ego_data.state));
    
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Heading done");

    // Set Velocity
    double velocity_val = etsi_its_cam_msgs::access::getSpeed(cam);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Velocity Magnitude cam: " << velocity_val);

/*     geometry_msgs::msg::Vector3 velocity;
    double yaw = perception_msgs::object_access::getYaw(ego_data);
    velocity.x = velocity_val * cos(yaw);
    velocity.y = velocity_val * sin(yaw); 
    velocity.z = 0.0; */

    perception_msgs::object_access::setVelLon(ego_data, velocity_val);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Velocity X egodata: " << perception_msgs::object_access::getVelocity(ego_data).x);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Velocity Y egodata: " << perception_msgs::object_access::getVelocity(ego_data).y);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Velocity Z egodata: " << perception_msgs::object_access::getVelocity(ego_data).z);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Velocity Magnitude egodata: " << perception_msgs::object_access::getVelocityMagnitude(ego_data));

    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Velocity done");

    // Set Acceleration
    double lon_accel = etsi_its_cam_msgs::access::getLongitudinalAcceleration(cam);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Longitudinal Acc cam: " << lon_accel);
    perception_msgs::object_access::setAccLon(ego_data, lon_accel);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Longitudinal Acc egodata: " << perception_msgs::object_access::getAccLon(ego_data));
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Long Acc done");

    try {
      double lat_accel = etsi_its_cam_msgs::access::getLateralAcceleration(cam);
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Lateral Acc: " << lat_accel);
      perception_msgs::object_access::setAccLat(ego_data, lat_accel);
      RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Lateral Acc egodata: " << perception_msgs::object_access::getAccLat(ego_data));
      RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Lat Acc done");
    }
    catch (std::invalid_argument& e) {
      RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Lateral Acceleration cannot be set: " << e.what());
    }

    // Set Yaw Rate
    int16_t yaw_rate = cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.yaw_rate.yaw_rate_value.value;
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Yaw Rate cam: " << yaw_rate);
    perception_msgs::object_access::setYawRate(ego_data, yaw_rate);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Yaw Rate egodata: " << perception_msgs::object_access::getYawRate(ego_data));
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Yaw Rate done");

   // Set Length, Width (TODO: no length, width, height value for EgoData)
  double length = etsi_its_cam_msgs::access::getVehicleLength(cam);
  double width = etsi_its_cam_msgs::access::getVehicleWidth(cam);
  
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Length: " << length);
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Width: " << width);

  ego_data.length = length;
  ego_data.width = width;

  RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "Length and Width done"); 

  // Set Exterior Lights (TODO: no info in cam)

  // Set the other variables -> see basic, high and low frequency containers in the CAM message

  perception_msgs::msg::EgoData tf_ego_data;

  try {
      tf = tf_buffer_.lookupTransform("map", "utm_32N", ego_data.header.stamp, rclcpp::Duration::from_seconds(0.01));
      tf2::doTransform(ego_data, tf_ego_data, tf);
  } catch (const tf2::TransformException &ex) {
      RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Could not transform map to utm_32N: " << ex.what());
      return;
  }

  ego_data = tf_ego_data;

  RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "C->E: Transformation done");


}

void egodata2cam(const perception_msgs::msg::EgoData &ego_data_raw, etsi_its_cam_msgs::msg::CAM &cam, tf2_ros::Buffer &tf_buffer_) {

  geometry_msgs::msg::TransformStamped tf;
  perception_msgs::msg::EgoData ego_data;

  try { // Map to UTM for the entire ego data
    tf = tf_buffer_.lookupTransform("utm_32N", "map", ego_data_raw.header.stamp, rclcpp::Duration::from_seconds(0.01));
    tf2::doTransform(ego_data_raw, ego_data, tf);
  } catch (const tf2::TransformException &ex) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Could not transform map to utm_32N: " << ex.what());
    return;
  }

  const perception_msgs::msg::ObjectState &state = ego_data.state;

  // Set ITS PDU Header
  const uint64_t station_id = ego_data.vehicle_id;
  etsi_its_cam_msgs::access::setItsPduHeader(cam, station_id /*, protocol_version = 0*/);

  // Set GenerationDeltaTime
  const uint64_t unix_nanosecs = rclcpp::Time(ego_data.header.stamp).nanoseconds();
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Unix Secs: " << (unix_nanosecs/1000000000ul) << "." << std::setfill('0') << std::setw(9) << (unix_nanosecs%1000000000ul));

  etsi_its_cam_msgs::access::setGenerationDeltaTime(cam, unix_nanosecs, etsi_its_msgs::getLeapSecondInsertionsSince2004(static_cast<uint64_t>(ego_data.header.stamp.sec)));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Generation Delta Time: " << cam.cam.generation_delta_time.value);
  
  // Basic Container
  // Set StationType
  uint8_t station_type = perception_msgs::object_access::getClassWithHighestProbability(state).type;
  try{
    station_type = egodata2camType.at(station_type);
  } catch(const std::out_of_range &e) {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "Received EgoData message with type " << station_type << " that cannot be converted. Using UNKNOWN.");
    station_type = st::UNKNOWN;
  }
  etsi_its_cam_msgs::access::setStationType(cam, station_type);

  // Set ReferencePosition
  const geometry_msgs::msg::Pose pose = perception_msgs::object_access::getPose(state);
  geometry_msgs::msg::PointStamped point_stamped;
  point_stamped.point = pose.position;
  point_stamped.header = ego_data.header;

  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: X: " << perception_msgs::object_access::getX(state));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Y: " << perception_msgs::object_access::getY(state));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Z: " << perception_msgs::object_access::getZ(state));

  constexpr int zone = 32;
  constexpr bool is_northp = true;
  if(3 <= station_type && station_type <= 11)
  {
    // If the station type of the originating ITS-S is set to one out of the values 3 to 11
    // the reference point shall be the ground position of the centre of the front side of
    // the bounding box of the vehicle.
    // https://www.etsi.org/deliver/etsi_en/302600_302699/30263702/01.03.01_30/en_30263702v010301v.pdf
    tf2::Quaternion q;
    tf2::fromMsg(pose.orientation, q);
    tf2::Matrix3x3 m{q};
    tf2::Vector3 offset{ego_data.length/2.0, 0.0, -ego_data.height/2.0};
    offset = m * offset;
    point_stamped.point.x += offset.x();
    point_stamped.point.y += offset.y();
    point_stamped.point.z += offset.z();
  }

  etsi_its_cam_msgs::access::setFromUTMPosition(cam, point_stamped, zone, is_northp);

  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: DG lat: " << etsi_its_cam_msgs::access::getLatitude(cam));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: DG long: " << etsi_its_cam_msgs::access::getLongitude(cam));
  RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: DG alt: " << etsi_its_cam_msgs::access::getAltitude(cam));


  // High Frequency Container -> heading, speed, driveDirection, vehicleLength etc.
  int choice_hfc = 0; //TODO: Hardcoded as basic vehicle
  switch (choice_hfc)
  {
  case 0: //Basic Vehicle
  {
    // Set Heading
    // convert and crop heading to etsi range [0,360]
    double heading_val = 90 - perception_msgs::object_access::getYawInDeg(state);
    heading_val = fmod(heading_val, 360.0);
    if (heading_val < 0) heading_val += 360; // If heading_val was negative, fmod will return negative value. Correct it to positive.
    etsi_its_cam_msgs::access::setHeading(cam, heading_val);
    RCLCPP_DEBUG_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Heading cam: " << etsi_its_cam_msgs::access::getHeading(cam));

    // Set Speed
    double speed_val = perception_msgs::object_access::getVelocityMagnitude(state);
    etsi_its_cam_msgs::access::setSpeed(cam, speed_val);

    // Set Drive Direction //TODO: hardcoded as forward
    cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.drive_direction.value =
      cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.drive_direction.FORWARD; 

    // Set VehicleDimensions
    double vehicle_length = ego_data.length;
    double vehicle_width = ego_data.width;
    etsi_its_cam_msgs::access::setVehicleDimensions(cam, vehicle_length, vehicle_width);

    // Set LongitudinalAcceleration and LateralAcceleration
    double lon_accel = perception_msgs::object_access::getAccLon(state);
    double lat_accel = perception_msgs::object_access::getAccLat(state);
    etsi_its_cam_msgs::access::setLongitudinalAcceleration(cam, lon_accel);
    etsi_its_cam_msgs::access::setLateralAcceleration(cam, lat_accel);
    // Set Curvature TODO

    // Set Curvature Calculation Mode TODO

    // Set Yaw Rate TODO

    // Set Acceleration Control (optional) TODO

    // Set Lane Position (optional) TODO

    // Set Steering Wheel Angle (optional) TODO

    // Set Vertical Acceleration (optional) TODO

    // Set Performance Class (optional) TODO

    // Set CEN DSRC Tolling Zone (optional) TODO

    break;
  }
  case 1: //RSU Vehicle
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Vehicle is a RSU!");
    break;
  }

  // Low Frequency Container (optional): vehicleRole, exteriorLights, pathHistory
  // TODO: Define if the low frequency container shall be added
  cam.cam.cam_parameters.low_frequency_container_is_present = true;
  cam.cam.cam_parameters.low_frequency_container.choice = etsi_its_cam_msgs::LowFrequencyContainer::CHOICE_BASIC_VEHICLE_CONTAINER_LOW_FREQUENCY;

  // Set Vehicle Role TODO

  // Set ExteriorLights

  try {
    std::vector<bool> exterior_lights = {false, false, false, false, false, false, false, false}; //TODO: Get from ego_data
    etsi_its_cam_msgs::access::setExteriorLights(cam, exterior_lights);
  } catch (std::invalid_argument& e) {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: Exterior Lights cannot be set: " << e.what());
  }

  // Set PathHistory
  if (ego_data.trajectory_past.size() > 0) {

    std::vector<ReferencePosition> past_reference_points;
    //PathHistory path_history;
    size_t max_iteration = std::min(ego_data.trajectory_past.size(), static_cast<size_t>(cam.cam.cam_parameters.low_frequency_container.basic_vehicle_container_low_frequency.path_history.MAX_SIZE)); //limit hardcoded as 40 as in the ETSI standard
    for (size_t i = 0; i < max_iteration; i++) {
      geometry_msgs::msg::PointStamped point_stamped;
      point_stamped.point = perception_msgs::object_access::getPosition(ego_data.trajectory_past[i]);
      point_stamped.header = ego_data.trajectory_past[i].header;

      geometry_msgs::msg::PointStamped point_stamped_utm;
      tf.header.stamp = point_stamped.header.stamp; // Hack as doTransfrom will set the time of the tf, but we don't want to change it
      tf2::doTransform(point_stamped, point_stamped_utm, tf);

      ReferencePosition ref_pos_temp;
      etsi_its_msgs::cdd_access::setFromUTMPosition(ref_pos_temp, point_stamped_utm, zone, is_northp);
      past_reference_points.push_back(ref_pos_temp);
    }

    std::vector<PathPoint> path_points_array;
    path_points_array.reserve(past_reference_points.size());
    path_points_array[0].path_position.delta_latitude.value = etsi_its_cam_msgs::access::getLatitude(cam) - past_reference_points[0].latitude.value;
    path_points_array[0].path_position.delta_longitude.value = etsi_its_cam_msgs::access::getLongitude(cam) - past_reference_points[0].longitude.value;
    path_points_array[0].path_position.delta_altitude.value = etsi_its_cam_msgs::access::getAltitude(cam) - past_reference_points[0].altitude.altitude_value.value;

    for (size_t i = 1; i < past_reference_points.size(); i++) {
      path_points_array[i].path_position.delta_latitude.value = past_reference_points[i-1].latitude.value - past_reference_points[i].latitude.value;
      path_points_array[i].path_position.delta_longitude.value = past_reference_points[i-1].longitude.value - past_reference_points[i].longitude.value;
      path_points_array[i].path_position.delta_altitude.value = past_reference_points[i-1].altitude.altitude_value.value - past_reference_points[i].altitude.altitude_value.value;
    }

    cam.cam.cam_parameters.low_frequency_container.basic_vehicle_container_low_frequency.path_history.array = std::move(path_points_array);

  }
  else {
    RCLCPP_DEBUG(rclcpp::get_logger("ad2etsi_converter_node"), "E->C: No past trajectory data for input EgoData");
  }


  // Special Container -> first of all: vehicle role? TODO

}

}  // namespace ad2etsi
