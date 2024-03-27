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

void egodata2cam(const perception_msgs::msg::EgoData &ego_data, etsi_its_cam_msgs::msg::CAM &cam) {
  // TODO: Implement conversion

  //Set ITS PDU Header
  int station_id = ego_data.vehicle_id;
  etsi_its_cam_msgs::access::setItsPduHeader(cam, station_id /*, protocol_version = 0*/);

  //Set GenerationDeltaTime
  int unix_nanosecs = ego_data.header.stamp.nanosec;
  etsi_its_cam_msgs::access::setGenerationDeltaTime(cam, unix_nanosecs);

  //Basic Container
  //Set StationType
  int station_type = perception_msgs::object_access::getClassWithHighestProbability(ego_data.state).type;
  etsi_its_cam_msgs::access::setStationType(cam, station_type);

  //Set ReferencePosition
  double latitude = 0.0; //TODO: Get from ego_data -> ask
  double longitude = 0.0; //TODO: Get from ego_data -> ask
  double altitude = 0.0; //TODO: Get from ego_data -> ask
  //? state.reference_point
  etsi_its_cam_msgs::access::setReferencePosition(cam, latitude, longitude, altitude);

  //High Frequency Container -> heading, speed, driveDirection, vehicleLength etc.
  //Set Heading
  double heading_val = 0.0; //TODO: Get from ego_data -> ask
  etsi_its_cam_msgs::access::setHeading(cam, heading_val);

  //Set Speed
  double speed_val = 0.0; //TODO: Get from ego_data -> ask
  etsi_its_cam_msgs::access::setSpeed(cam, speed_val);

  //Set VehicleDimensions
  double vehicle_length = 0.0; //TODO: Get from ego_data -> ask
  double vehicle_width = 0.0; //TODO: Get from ego_data -> ask
  etsi_its_cam_msgs::access::setVehicleDimensions(cam, vehicle_length, vehicle_width);

  //Set LongitudinalAcceleration and LateralAcceleration
  double lon_accel = 0.0; //TODO: Get from ego_data -> ask
  double lat_accel = 0.0; //TODO: Get from ego_data -> ask
  etsi_its_cam_msgs::access::setLongitudinalAcceleration(cam, lon_accel);
  etsi_its_cam_msgs::access::setLateralAcceleration(cam, lat_accel);

  //Set FromUTMPosition
  geometry_msgs::msg::PointStamped utm_position; //TODO: Get from ego_data -> ask
  int zone = 0; //TODO: Get from ego_data -> ask
  bool is_northp = true; //TODO: Get from ego_data -> ask
  etsi_its_cam_msgs::access::setFromUTMPosition(cam, utm_position, zone, is_northp);

  //Low Frequency Container -> optional: vehicleRole, exteriorLights, pathHistory
  //Set ExteriorLights
  std::vector<bool> exterior_lights = {false, false, false, false, false, false, false, false}; //TODO: Get from ego_data -> ask
  etsi_its_cam_msgs::access::setExteriorLights(cam, exterior_lights);
  
  //Special Container -> first of all: vehicle role 
  //TODO: Implement

}

}  // namespace ad2etsi
