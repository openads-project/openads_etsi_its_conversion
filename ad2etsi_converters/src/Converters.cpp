#include <ad2etsi_converters/Converters.hpp>

/**
 * @brief Namespace for sample node
 *
 */
namespace ad2etsi {

perception_msgs::msg::EgoData cam2egodata(const etsi_its_cam_msgs::msg::CAM &cam) {
  perception_msgs::msg::EgoData ego_data;
  // TODO: Implement conversion
  return ego_data;
}

etsi_its_cam_msgs::msg::CAM egodata2cam(const perception_msgs::msg::EgoData &ego_data) {
  etsi_its_cam_msgs::msg::CAM cam;
  // TODO: Implement conversion
  return cam;
}

}  // namespace ad2etsi
