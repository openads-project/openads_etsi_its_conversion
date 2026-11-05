// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <map>
#include <string>

#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <etsi_its_cam_msgs/msg/station_type.hpp>
#include <etsi_its_cpm_ts_msgs/msg/collective_perception_message.hpp>
#include <perception_msgs/msg/ego_data.hpp>
#include <perception_msgs/msg/object_classification.hpp>
#include <perception_msgs/msg/object_list.hpp>

#include <tf2_ros/buffer.h>

/**
 * @brief Conversions between OpenADS perception_msgs and ETSI ITS messages (etsi_its_msgs).
 *
 * Functions taking a tf2_ros::Buffer look up transforms at the time of the converted message and wait for them up to
 * the documented timeout. Waiting requires a buffer that is filled by a separate thread, e.g. by a
 * tf2_ros::TransformListener spinning its own thread; otherwise, a transform that is not yet available makes the lookup
 * fail immediately.
 */
namespace openads_etsi_its_conversion {

/**
 * @brief Converts a CAM into EgoData expressed in the UTM frame of the CAM's reference position.
 *
 * The resulting EgoData is expressed in the frame `utm_<zone><N|S>` (e.g. `utm_32N`) of the UTM zone that contains the
 * CAM's reference position. Its timestamp is reconstructed from the CAM's generationDeltaTime (the ITS timestamp modulo
 * 65.536 s) by placing it in the same 65.536 s period as @p now_in_seconds.
 *
 * The station ID becomes the vehicle ID and the sensor ID, the station type becomes a single classification with
 * probability 1 (see cam2egodataType). For vehicle station types, the position is moved from the CAM's reference point,
 * the ground position of the center of the vehicle's front side (ETSI EN 302 637-2), to the geometric center.
 *
 * @param cam CAM to convert.
 * @param ego_data Resulting EgoData; expected to be default-constructed.
 * @param now_in_seconds Current Unix time in whole seconds, used to resolve the generationDeltaTime of the CAM.
 * @param steering_ratio Ratio of steering-wheel angle to Ackermann steering angle. `-1` disables the conversion of
 *                       the steering-wheel angle; otherwise the value must be finite and greater than zero.
 * @throws std::invalid_argument If @p steering_ratio is invalid, @p now_in_seconds lies before 2004 (e.g. after a clock
 *                               reset) or the reference position cannot be converted to UTM.
 * @throws std::out_of_range If a confidence value of the CAM is outside its defined range.
 */
void cam2egodata(const etsi_its_cam_msgs::msg::CAM& cam,
                 perception_msgs::msg::EgoData& ego_data,
                 uint64_t now_in_seconds,
                 double steering_ratio = -1.0);

/**
 * @brief Converts a CAM into EgoData and transforms the result into @p target_frame.
 *
 * Same as cam2egodata(const etsi_its_cam_msgs::msg::CAM&, perception_msgs::msg::EgoData&, uint64_t, double), followed
 * by a transformation of the EgoData from its UTM frame into @p target_frame at the generation time of the CAM.
 *
 * @param cam CAM to convert.
 * @param ego_data Resulting EgoData; expected to be default-constructed.
 * @param now_in_seconds Current Unix time in whole seconds, used to resolve the generationDeltaTime of the CAM.
 * @param tf_buffer TF buffer that provides the transform from the UTM frame of the CAM's reference position (e.g.
 *                  `utm_32N`) to @p target_frame.
 * @param target_frame Frame the resulting EgoData is expressed in.
 * @param steering_ratio Ratio of steering-wheel angle to Ackermann steering angle. `-1` disables the conversion of
 *                       the steering-wheel angle; otherwise the value must be finite and greater than zero.
 * @throws std::invalid_argument If @p steering_ratio is invalid, @p now_in_seconds lies before 2004 (e.g. after a clock
 *                               reset) or the reference position cannot be converted to UTM.
 * @throws std::out_of_range If a confidence value of the CAM is outside its defined range.
 * @throws tf2::TransformException If the transform to @p target_frame is not available within 1 s.
 */
void cam2egodata(const etsi_its_cam_msgs::msg::CAM& cam,
                 perception_msgs::msg::EgoData& ego_data,
                 uint64_t now_in_seconds,
                 tf2_ros::Buffer& tf_buffer,
                 const std::string& target_frame,
                 double steering_ratio = -1.0);

/**
 * @brief Converts EgoData into a CAM.
 *
 * Unless it is already expressed in the UTM frame `utm_<zone><N|S>`, the EgoData is first transformed into that
 * frame at its timestamp, which also defines the generationDeltaTime of the CAM. The station ID is taken from the
 * vehicle ID, the station type from the classification with the highest probability (see egodata2camType). For
 * vehicle station types, the reference position is moved from the geometric center to the ground position of the
 * center of the vehicle's front side, as required by ETSI EN 302 637-2. The drive direction is always reported as
 * forward, and a low frequency container with all exterior lights off is always added.
 *
 * @param ego_data EgoData to convert.
 * @param cam Resulting CAM; expected to be default-constructed.
 * @param tf_buffer TF buffer that provides the transform from the frame of @p ego_data to the UTM frame.
 * @param zone UTM zone used for the conversion.
 * @param is_northp Whether the UTM zone is on the northern hemisphere.
 * @param steering_ratio Ratio of steering-wheel angle to Ackermann steering angle. `-1` disables the conversion of
 *                       the steering-wheel angle; otherwise the value must be finite and greater than zero.
 * @throws std::invalid_argument If @p steering_ratio is invalid, the Ackermann steering angle is not finite while the
 *                               steering conversion is enabled, the timestamp lies before 2004, the vehicle dimensions
 *                               are outside the range of the CAM (e.g. zero), the state model of @p ego_data is not
 *                               supported, or the position cannot be converted from UTM.
 * @throws tf2::TransformException If the transform to the UTM frame is not available within 1 s.
 */
void egodata2cam(const perception_msgs::msg::EgoData& ego_data,
                 etsi_its_cam_msgs::msg::CAM& cam,
                 tf2_ros::Buffer& tf_buffer,
                 int zone = 32,
                 bool is_northp = true,
                 double steering_ratio = -1.0);

/**
 * @brief Converts a CPM into an ObjectList expressed in the UTM frame of the CPM's reference position.
 *
 * The resulting ObjectList is expressed in the frame `utm_<zone><N|S>` (e.g. `utm_32N`) of the UTM zone that contains
 * the CPM's reference position; the list and all objects are stamped with the CPM's reference time. Each perceived
 * object of the CPM becomes an object with the ISCACTR state model, whose sensor ID is the station ID of the CPM.
 *
 * @param cpm CPM to convert.
 * @param object_list Resulting ObjectList; expected to be default-constructed.
 * @throws std::invalid_argument If the CPM does not contain a perceived object container, a perceived object lacks
 *                               information required for the conversion (e.g. its ID, angles, velocity or
 *                               acceleration), or a position cannot be converted to UTM.
 */
void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage& cpm,
                    perception_msgs::msg::ObjectList& object_list);

/**
 * @brief Converts a CPM into an ObjectList and transforms the result into @p target_frame.
 *
 * Same as cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage&,
 * perception_msgs::msg::ObjectList&), followed by a transformation of the ObjectList from its UTM frame into
 * @p target_frame at the reference time of the CPM.
 *
 * @param cpm CPM to convert.
 * @param object_list Resulting ObjectList; expected to be default-constructed.
 * @param tf_buffer TF buffer that provides the transform from the UTM frame of the CPM's reference position (e.g.
 *                  `utm_32N`) to @p target_frame.
 * @param target_frame Frame the resulting ObjectList is expressed in.
 * @throws std::invalid_argument If the CPM does not contain a perceived object container, a perceived object lacks
 *                               information required for the conversion (e.g. its ID, angles, velocity or
 *                               acceleration), or a position cannot be converted to UTM.
 * @throws tf2::TransformException If the transform to @p target_frame is not available within 0.01 s.
 */
void cpm2objectlist(const etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage& cpm,
                    perception_msgs::msg::ObjectList& object_list,
                    tf2_ros::Buffer& tf_buffer,
                    const std::string& target_frame);

/**
 * @brief Converts an ObjectList into a CPM.
 *
 * Unless it is already expressed in the UTM frame `utm_<zone><N|S>`, the ObjectList is first transformed into that
 * frame. The CPM's reference position is the origin of @p reference_pose_frame_id and its reference time is the stamp
 * of the ObjectList; all objects are reported with a measurement delta time of 0. Each object contributes its
 * position, ID (truncated to 16 bit), yaw, velocity, acceleration, yaw rate and dimensions, together with their
 * confidences, and up to eight classifications with a probability of at least 1 %.
 *
 * @param object_list ObjectList to convert.
 * @param collective_perception_message Resulting CPM; expected to be default-constructed.
 * @param tf_buffer TF buffer that provides the transforms from the frames of @p object_list and
 *                  @p reference_pose_frame_id to the UTM frame.
 * @param station_type Type of the originating station, given as the ID of the corresponding CPM container (not as an
 *                     ETSI StationType):
 *                     etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_VEHICLE_CONTAINER
 *                     (`1`, vehicle) or
 *                     etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_RSU_CONTAINER
 *                     (`2`, roadside unit).
 * @param station_id Station ID of the originating station.
 * @param reference_pose_frame_id Frame whose origin and orientation define the reference pose of the CPM; the
 *                                orientation is only used for originating vehicles. If empty, the frame of
 *                                @p object_list is used, which then must not be the UTM frame itself.
 * @param zone UTM zone used for the conversion; must be the standard UTM zone of the reference position.
 * @param is_northp Whether the UTM zone is on the northern hemisphere.
 * @throws std::invalid_argument If @p station_type is not supported, the stamp of @p object_list lies before 2004, the
 *                               state model of an object is not supported, or the reference position cannot be
 *                               converted from UTM or does not lie in @p zone.
 * @throws tf2::TransformException If a transform to the UTM frame is not available within 0.1 s.
 */
void objectlist2cpm(const perception_msgs::msg::ObjectList& object_list,
                    etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage& collective_perception_message,
                    tf2_ros::Buffer& tf_buffer,
                    uint8_t station_type,
                    uint32_t station_id,
                    std::string reference_pose_frame_id = "",
                    int zone = 32,
                    bool is_northp = true);

/** @brief Shorthand for the CAM station types. */
using st = etsi_its_cam_msgs::msg::StationType;
/** @brief Shorthand for the perception_msgs object classifications. */
using oc = perception_msgs::msg::ObjectClassification;

/**
 * @brief Maps CAM station types to perception_msgs object classifications, as used by cam2egodata().
 *
 * Station types missing from the map are converted to oc::UNKNOWN.
 */
const std::map<uint8_t, uint8_t> cam2egodataType{{st::UNKNOWN, oc::UNKNOWN},
                                                 {st::PEDESTRIAN, oc::PEDESTRIAN},
                                                 {st::CYCLIST, oc::BICYCLE},
                                                 {st::MOPED, oc::MOTORCYCLE},
                                                 {st::MOTORCYCLE, oc::MOTORCYCLE},
                                                 {st::PASSENGER_CAR, oc::CAR},
                                                 {st::BUS, oc::BUS},
                                                 {st::LIGHT_TRUCK, oc::UTILITY},
                                                 {st::HEAVY_TRUCK, oc::UTILITY},
                                                 {st::TRAILER, oc::UTILITY},
                                                 {st::SPECIAL_VEHICLES, oc::UTILITY},
                                                 {st::TRAM, oc::UTILITY},
                                                 {st::ROAD_SIDE_UNIT, oc::UNCLASSIFIED}};

/**
 * @brief Maps perception_msgs object classifications to CAM station types, as used by egodata2cam().
 *
 * Classifications missing from the map are converted to st::UNKNOWN.
 */
const std::map<uint8_t, uint8_t> egodata2camType{{oc::UNCLASSIFIED, st::UNKNOWN},
                                                 {oc::PEDESTRIAN, st::PEDESTRIAN},
                                                 {oc::BICYCLE, st::CYCLIST},
                                                 {oc::MOTORCYCLE, st::MOTORCYCLE},
                                                 {oc::CAR, st::PASSENGER_CAR},
                                                 {oc::UTILITY, st::HEAVY_TRUCK},
                                                 {oc::VAN, st::PASSENGER_CAR},
                                                 {oc::BUS, st::BUS},
                                                 {oc::ANIMAL, st::UNKNOWN},
                                                 {oc::ROAD_OBSTACLE, st::UNKNOWN},
                                                 {oc::TRAIN, st::TRAM},
                                                 {oc::TRAILER, st::TRAILER},
                                                 {oc::VRU, st::PEDESTRIAN},
                                                 {oc::MICRO, st::CYCLIST},
                                                 {oc::CAR_UNION, st::PASSENGER_CAR},
                                                 {oc::TRUCK_UNION, st::HEAVY_TRUCK},
                                                 {oc::BIKE_UNION, st::CYCLIST},
                                                 {oc::UNKNOWN, st::UNKNOWN}};

}  // namespace openads_etsi_its_conversion
