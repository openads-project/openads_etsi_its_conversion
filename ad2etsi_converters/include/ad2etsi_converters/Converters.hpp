#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <GeographicLib/Geodesic.hpp>
#include <GeographicLib/UTMUPS.hpp>
#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <etsi_its_cpm_ts_msgs/msg/collective_perception_message.hpp>
#include <etsi_its_cpm_ts_msgs/msg/wrapped_cpm_container.hpp>
#include <iostream>
#include <perception_msgs/msg/ego_data.hpp>
#include <perception_msgs/msg/object_list.hpp>
#include <tf2_perception_msgs/tf2_perception_msgs.hpp>
#include <vector>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <geometry_msgs/msg/quaternion.hpp>

namespace ad2etsi {

std::vector<etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer> array;

etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer newContainer;
etsi_its_cpm_ts_msgs::msg::PerceivedObject newPerceivedObject;

void utmToWgs84(double utm_x, double utm_y, int zone, bool is_north, double &lat, double &lon);

// Convert cam to egoData, which will be in utm_32N or another UTM zone specified by parameters
void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data,
                 uint64_t now_in_seconds, int zone = 32, bool is_northp = true);
// This overload wil additionally transform the result into the specified frame
void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data,
                 uint64_t now_in_seconds, tf2_ros::Buffer &tf_buffer_, const std::string &target_frame, int zone = 32,
                 bool is_northp = true);

void egodata2cam(const perception_msgs::msg::EgoData &ego_data, etsi_its_cam_msgs::msg::CAM &cam,
                 tf2_ros::Buffer &tf_buffer_, int zone = 32, bool is_northp = true);

void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                    perception_msgs::msg::ObjectList &object_list, uint64_t now_in_seconds, int zone = 32,
                    bool is_northp = true);
void objectlist2cpm(const perception_msgs::msg::ObjectList &object_list,
                    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                    tf2_ros::Buffer &tf_buffer_, int zone = 32, bool is_northp = true);

void setObjectID(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int i,
                 uint8_t object_id);

void setContainerID(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                    const uint8_t container_id);

void setNumberOfPerceivedObjects(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                                 uint8_t number_of_perceived_objects);

void setPositionOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int i,
                         geometry_msgs::msg::Point point);

void setVelocityOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int i,
                         geometry_msgs::msg::Vector3 velocity);

void setAccelerationOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                             int i, geometry_msgs::msg::Vector3 acceleration);

void setAngularVelocityZOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                                 int i, double angular_velocity_z);

void setWidthOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int i,
                      double width);

void setHeightOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int i,
                       double height);

void setLengthOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int i,
                       double length);

void setReferencePosition(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                          geometry_msgs::msg::Point point);

void setReferencePitchAngle(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                            double pitch);

void setMessageID(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                  int message_id);

void setStationID(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                  int station_id);

void setZAngleOfObject(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                       int number_of_object, double z_angle);

// void setSteeringWheelAngle(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
//                            int number_of_object, double steering_wheel_angle);

//setters

etsi_its_cpm_ts_msgs::msg::PerceivedObject getPerceivedObject(
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message, int number_of_object);

int getIDOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
int getNumberOfPerceivedObjects(etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message);

double getHightOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
double getWidthOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
double getLengthOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);

double getAngularVelocityZOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);

geometry_msgs::msg::Pose getPoseOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
geometry_msgs::msg::Point getPositionOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
double getAltitudeOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
double getLongitudeOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
double getLatitudeOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
geometry_msgs::msg::Quaternion getOrientationOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
double getYawOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
double getPitchOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
double getRollOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);

geometry_msgs::msg::Vector3 getAccelerationOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);
geometry_msgs::msg::Vector3 getVelocityOfObject(etsi_its_cpm_ts_msgs::msg::PerceivedObject &object);

geometry_msgs::msg::Pose getReferencePose(
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message);
geometry_msgs::msg::Point getReferencePosition(
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message);
geometry_msgs::msg::Quaternion getReferenceOrientation(
    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message);

using st = etsi_its_cam_msgs::msg::StationType;
using oc = perception_msgs::msg::ObjectClassification;

// Map from CAM StationType to perception_msgs ObjectClassification
const std::map<uint8_t, uint8_t> cam2egodataType{{st::UNKNOWN, oc::UNKNOWN},
                                                 {st::PEDESTRIAN, oc::PEDESTRIAN},
                                                 {st::CYCLIST, oc::BICYCLE},
                                                 {st::MOPED, oc::MOTORBIKE},
                                                 {st::MOTORCYCLE, oc::MOTORBIKE},
                                                 {st::PASSENGER_CAR, oc::CAR},
                                                 {st::BUS, oc::BUS},
                                                 {st::LIGHT_TRUCK, oc::VAN},
                                                 {st::HEAVY_TRUCK, oc::TRUCK},
                                                 {st::TRAILER, oc::TRAILER},
                                                 {st::SPECIAL_VEHICLES, oc::UNCLASSIFIED},
                                                 {st::TRAM, oc::TRAIN},
                                                 {st::ROAD_SIDE_UNIT, oc::UNCLASSIFIED}};

// Map from perception_msgs ObjectClassification to CAM StationType
const std::map<uint8_t, uint8_t> egodata2camType{{oc::UNCLASSIFIED, st::UNKNOWN},
                                                 {oc::PEDESTRIAN, st::PEDESTRIAN},
                                                 {oc::BICYCLE, st::CYCLIST},
                                                 {oc::MOTORBIKE, st::MOTORCYCLE},
                                                 {oc::CAR, st::PASSENGER_CAR},
                                                 {oc::TRUCK, st::HEAVY_TRUCK},
                                                 {oc::VAN, st::LIGHT_TRUCK},
                                                 {oc::BUS, st::BUS},
                                                 {oc::ANIMAL, st::UNKNOWN},
                                                 {oc::ROAD_OBSTACLE, st::UNKNOWN},
                                                 {oc::TRAIN, st::TRAM},
                                                 {oc::TRAILER, st::TRAILER},
                                                 {oc::CAR_UNION, st::PASSENGER_CAR},
                                                 {oc::TRUCK_UNION, st::HEAVY_TRUCK},
                                                 {oc::BIKE_UNION, st::CYCLIST},
                                                 {oc::UNKNOWN, st::UNKNOWN}};

}  // namespace ad2etsi