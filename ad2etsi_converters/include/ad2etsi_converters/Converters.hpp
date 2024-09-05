#pragma once

#include <iostream>
#include <vector>

#include <GeographicLib/Geodesic.hpp>
#include <GeographicLib/UTMUPS.hpp>

#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <etsi_its_cpm_ts_msgs/msg/collective_perception_message.hpp>
#include <perception_msgs/msg/ego_data.hpp>
#include <perception_msgs/msg/object_list.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_perception_msgs/tf2_perception_msgs.hpp>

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

void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &cpm,
                    perception_msgs::msg::ObjectList &object_list);

void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &cpm,
                    perception_msgs::msg::ObjectList &object_list, tf2_ros::Buffer &tf_buffer_,
                    const std::string &target_frame);

void objectlist2cpm(const perception_msgs::msg::ObjectList &object_list,
                    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                    tf2_ros::Buffer &tf_buffer_, int zone = 32, bool is_northp = true);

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