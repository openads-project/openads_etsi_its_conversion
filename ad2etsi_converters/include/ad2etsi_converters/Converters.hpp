#pragma once

#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <perception_msgs/msg/ego_data.hpp>

namespace ad2etsi {

void cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data);

void egodata2cam(const perception_msgs::msg::EgoData &ego_data, etsi_its_cam_msgs::msg::CAM &cam);

}  // namespace ad2etsi