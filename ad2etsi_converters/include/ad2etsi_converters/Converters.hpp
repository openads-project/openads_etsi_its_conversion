#pragma once

#include <iostream>
#include <vector>

#include <GeographicLib/Geodesic.hpp>
#include <GeographicLib/UTMUPS.hpp>

#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <etsi_its_cpm_ts_msgs/msg/collective_perception_message.hpp>
#include <perception_msgs/msg/ego_data.hpp>
#include <perception_msgs/msg/object_list.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_perception_msgs/tf2_perception_msgs.hpp>

namespace ad2etsi {

// Convert cam to egoData, which will be in utm_32N or another UTM zone specified by parameters
void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data,
                 uint64_t now_in_seconds);
// This overload wil additionally transform the result into the specified frame
void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data,
                 uint64_t now_in_seconds, tf2_ros::Buffer &tf_buffer_, const std::string &target_frame);

void egodata2cam(const perception_msgs::msg::EgoData &ego_data, etsi_its_cam_msgs::msg::CAM &cam,
                 tf2_ros::Buffer &tf_buffer_, int zone = 32, bool is_northp = true);

void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &cpm,
                    perception_msgs::msg::ObjectList &object_list);

void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &cpm,
                    perception_msgs::msg::ObjectList &object_list, tf2_ros::Buffer &tf_buffer_,
                    const std::string &target_frame);

void objectlist2cpm(const perception_msgs::msg::ObjectList &object_list,
                    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage &collective_perception_message,
                    tf2_ros::Buffer &tf_buffer_, int zone = 32, bool is_northp = true, uint32_t station_id = 0);

using st = etsi_its_cam_msgs::msg::StationType;
using oc = perception_msgs::msg::ObjectClassification;

// Map from CAM StationType to perception_msgs ObjectClassification
// Following the perception_interfaces class taxonomy (ika-rwth-aachen/perception_interfaces#18),
// LIGHT_TRUCK/TRAILER/TRAM are mapped to their non-deprecated replacements CAR/UTILITY/UTILITY,
// and SPECIAL_VEHICLES is now covered by the broadened UTILITY class instead of UNCLASSIFIED.
const std::map<uint8_t, uint8_t> cam2egodataType{{st::UNKNOWN, oc::UNKNOWN},
                                                 {st::PEDESTRIAN, oc::PEDESTRIAN},
                                                 {st::CYCLIST, oc::BICYCLE},
                                                 {st::MOPED, oc::MOTORCYCLE},
                                                 {st::MOTORCYCLE, oc::MOTORCYCLE},
                                                 {st::PASSENGER_CAR, oc::CAR},
                                                 {st::BUS, oc::BUS},
                                                 {st::LIGHT_TRUCK, oc::CAR},
                                                 {st::HEAVY_TRUCK, oc::UTILITY},
                                                 {st::TRAILER, oc::UTILITY},
                                                 {st::SPECIAL_VEHICLES, oc::UTILITY},
                                                 {st::TRAM, oc::UTILITY},
                                                 {st::ROAD_SIDE_UNIT, oc::UNCLASSIFIED}};

// Map from perception_msgs ObjectClassification to CAM StationType
// Deprecated classes (VAN, TRAIN, TRAILER, CAR_UNION, TRUCK_UNION, BIKE_UNION) are kept here so
// that legacy/recorded EgoData messages still using them convert correctly; new conversions from
// ad2etsi should no longer produce those classes (see cam2egodataType above).
const std::map<uint8_t, uint8_t> egodata2camType{{oc::UNCLASSIFIED, st::UNKNOWN},
                                                 {oc::PEDESTRIAN, st::PEDESTRIAN},
                                                 {oc::BICYCLE, st::CYCLIST},
                                                 {oc::MOTORCYCLE, st::MOTORCYCLE},
                                                 {oc::CAR, st::PASSENGER_CAR},
                                                 {oc::UTILITY, st::HEAVY_TRUCK},
                                                 {oc::VAN, st::LIGHT_TRUCK},
                                                 {oc::BUS, st::BUS},
                                                 {oc::ANIMAL, st::UNKNOWN},
                                                 {oc::ROAD_OBSTACLE, st::UNKNOWN},
                                                 {oc::TRAIN, st::TRAM},
                                                 {oc::TRAILER, st::TRAILER},
                                                 {oc::VRU, st::UNKNOWN},
                                                 {oc::MICRO, st::UNKNOWN},
                                                 {oc::CAR_UNION, st::PASSENGER_CAR},
                                                 {oc::TRUCK_UNION, st::HEAVY_TRUCK},
                                                 {oc::BIKE_UNION, st::CYCLIST},
                                                 {oc::UNKNOWN, st::UNKNOWN}};

}  // namespace ad2etsi