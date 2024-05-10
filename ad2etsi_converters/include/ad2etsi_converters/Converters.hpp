#pragma once

#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <perception_msgs/msg/ego_data.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_perception_msgs/tf2_perception_msgs.hpp>

namespace ad2etsi {

void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data, tf2_ros::Buffer& tf_buffer_, uint64_t now_in_seconds);

void egodata2cam(const perception_msgs::msg::EgoData &ego_data, etsi_its_cam_msgs::msg::CAM &cam, tf2_ros::Buffer& tf_buffer_);



}  // namespace ad2etsi