#pragma once

#include <tf2/convert.h>

#include <ad2etsi_converters/Converters.hpp>
#include <etsi_its_cam_msgs/msg/cam.hpp>
#include <perception_msgs/msg/ego_data.hpp>

namespace tf2 {

template <>
void convert(const perception_msgs::msg::EgoData &ego_data, etsi_its_cam_msgs::msg::CAM &cam) {
  ad2etsi::egodata2cam(ego_data, cam);
}

template <>
void convert(const etsi_its_cam_msgs::msg::CAM &cam, perception_msgs::msg::EgoData &ego_data) {
  ad2etsi::cam2egodata(cam, ego_data);
}

}  // namespace tf2