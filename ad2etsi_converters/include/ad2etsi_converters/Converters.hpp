#pragma once

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <perception_msgs/msg/ego_data.hpp>
#include <etsi_its_cam_msgs/msg/cam.hpp>

namespace ad2etsi {

perception_msgs::msg::EgoData cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam);

etsi_its_cam_msgs::msg::CAM egodata2cam(const perception_msgs::msg::EgoData &ego_data);



}  // namespace ad2etsi