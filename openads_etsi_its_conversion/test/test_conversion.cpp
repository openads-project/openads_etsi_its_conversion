// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

#include <openads_etsi_its_conversion/conversion.hpp>
#include <perception_msgs_utils/object_access.hpp>

#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/clock.hpp>

namespace conv = openads_etsi_its_conversion;
namespace oa = perception_msgs::object_access;

namespace {

constexpr int32_t kStampSec = 1700000000;  // 2023-11-14, Unix time [s]
constexpr uint32_t kStampNanosec = 250000000;
constexpr double kMapOriginEasting = 294000.0;          // Aachen, UTM zone 32N
constexpr double kMapOriginNorthing = 5628000.0;        // Aachen, UTM zone 32N
constexpr double kPositionTolerance = 0.05;             // [m], ETSI resolutions are 1e-7 deg or 0.01 m
constexpr double kAngleTolerance = 0.2 * M_PI / 180.0;  // [rad], ETSI resolution is 0.1 deg
constexpr double kSpeedTolerance = 0.02;                // [m/s], ETSI resolution is 0.01 m/s

/**
 * @brief Test fixture providing a TF buffer with a static transform from `utm_32N` to `map`.
 */
class ConversionTest : public ::testing::Test {
 protected:
  /**
   * @brief Sets up the TF buffer.
   */
  void SetUp() override {
    // lookups with timeout require a buffer that is marked as filled by a dedicated thread
    tf_buffer_.setUsingDedicatedThread(true);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "utm_32N";
    tf.child_frame_id = "map";
    tf.transform.translation.x = kMapOriginEasting;
    tf.transform.translation.y = kMapOriginNorthing;
    tf.transform.rotation.w = 1.0;
    tf_buffer_.setTransform(tf, "test", true);
  }

  tf2_ros::Buffer tf_buffer_{std::make_shared<rclcpp::Clock>(RCL_ROS_TIME)};  // NOLINT
};

/**
 * @brief Creates EgoData of a passenger car in the `map` frame.
 *
 * @return EgoData.
 */
perception_msgs::msg::EgoData createEgoData() {
  perception_msgs::msg::EgoData ego_data;
  ego_data.header.frame_id = "map";
  ego_data.header.stamp.sec = kStampSec;
  ego_data.header.stamp.nanosec = kStampNanosec;
  ego_data.vehicle_id = 1234;
  ego_data.length = 4.5;
  ego_data.width = 1.8;
  oa::initializeState(ego_data, perception_msgs::msg::EGO::MODEL_ID);
  ego_data.state.header = ego_data.header;
  geometry_msgs::msg::Point position;
  position.x = 120.0;
  position.y = -35.0;
  oa::setPosition(ego_data, position);
  oa::setYaw(ego_data.state, 0.6);
  oa::setVelLon(ego_data, 8.5);
  oa::setSteeringAngleAck(ego_data, 0.05);
  auto& classification = ego_data.state.classifications.emplace_back();
  classification.type = perception_msgs::msg::ObjectClassification::CAR;
  classification.probability = 1.0;
  return ego_data;
}

/**
 * @brief Creates an ObjectList in the `map` frame with two classified objects.
 *
 * @return ObjectList.
 */
perception_msgs::msg::ObjectList createObjectList() {
  perception_msgs::msg::ObjectList object_list;
  object_list.header.frame_id = "map";
  object_list.header.stamp.sec = kStampSec;
  object_list.header.stamp.nanosec = kStampNanosec;
  for (int i = 0; i < 2; ++i) {
    auto& obj = object_list.objects.emplace_back();
    obj.id = 10 + i;
    oa::initializeState(obj, perception_msgs::msg::ISCACTR::MODEL_ID);
    obj.state.header = object_list.header;
    geometry_msgs::msg::Point position;
    position.x = 15.0 + 10.0 * i;
    position.y = 4.0 - 3.0 * i;
    oa::setPosition(obj, position);
    oa::setYaw(obj, 0.3 - 0.5 * i);
    oa::setVelLon(obj, 5.0 + i);
    oa::setLength(obj, 4.2);
    oa::setWidth(obj, 1.9);
    oa::setHeight(obj, 1.5);
    auto& classification = obj.state.classifications.emplace_back();
    classification.type =
        i == 0 ? perception_msgs::msg::ObjectClassification::CAR : perception_msgs::msg::ObjectClassification::PEDESTRIAN;
    classification.probability = 0.9;
  }
  return object_list;
}

}  // namespace

/**
 * @brief EgoData survives the conversion to a CAM and back within the resolution of the CAM.
 */
TEST_F(ConversionTest, EgoDataCamRoundTrip) {
  const auto ego_data = createEgoData();
  constexpr double kSteeringRatio = 15.0;

  etsi_its_cam_msgs::msg::CAM cam;
  conv::egodata2cam(ego_data, cam, tf_buffer_, 32, true, kSteeringRatio);
  EXPECT_EQ(cam.header.station_id.value, ego_data.vehicle_id);
  EXPECT_EQ(cam.cam.cam_parameters.basic_container.station_type.value, conv::st::PASSENGER_CAR);

  perception_msgs::msg::EgoData result;
  conv::cam2egodata(cam, result, kStampSec, tf_buffer_, "map", kSteeringRatio);
  EXPECT_EQ(result.header.frame_id, "map");
  EXPECT_EQ(result.header.stamp.sec, kStampSec);
  // generationDeltaTime has 1 ms resolution; the floating-point conversions may lose one more millisecond
  EXPECT_NEAR(result.header.stamp.nanosec, kStampNanosec, 2000000);
  EXPECT_EQ(result.vehicle_id, ego_data.vehicle_id);
  EXPECT_EQ(oa::getClassWithHighestProbability(result.state).type, perception_msgs::msg::ObjectClassification::CAR);
  EXPECT_NEAR(result.length, ego_data.length, 0.1);
  EXPECT_NEAR(result.width, ego_data.width, 0.1);
  EXPECT_NEAR(oa::getX(result), oa::getX(ego_data), kPositionTolerance);
  EXPECT_NEAR(oa::getY(result), oa::getY(ego_data), kPositionTolerance);
  EXPECT_NEAR(oa::getYaw(result), oa::getYaw(ego_data), kAngleTolerance);
  EXPECT_NEAR(oa::getVelLon(result), oa::getVelLon(ego_data), kSpeedTolerance);
  // steering-wheel angle resolution is 1.5 deg
  EXPECT_NEAR(oa::getSteeringAngleAck(result), oa::getSteeringAngleAck(ego_data), 1.5 * M_PI / 180.0 / kSteeringRatio);
}

/**
 * @brief Without a steering ratio, no steering-wheel angle is written to the CAM.
 */
TEST_F(ConversionTest, EgoDataCamWithoutSteering) {
  etsi_its_cam_msgs::msg::CAM cam;
  conv::egodata2cam(createEgoData(), cam, tf_buffer_);
  EXPECT_FALSE(
      cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency.steering_wheel_angle_is_present);
}

/**
 * @brief An ObjectList survives the conversion to a CPM and back within the resolution of the CPM.
 */
TEST_F(ConversionTest, ObjectListCpmRoundTrip) {
  const auto object_list = createObjectList();
  constexpr uint32_t kStationId = 42;

  etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage cpm;
  conv::objectlist2cpm(object_list, cpm, tf_buffer_,
                       etsi_its_cpm_ts_msgs::msg::WrappedCpmContainer::CHOICE_CONTAINER_DATA_ORIGINATING_VEHICLE_CONTAINER,
                       kStationId);
  EXPECT_EQ(cpm.header.station_id.value, kStationId);

  perception_msgs::msg::ObjectList result;
  conv::cpm2objectlist(cpm, result, tf_buffer_, "map");
  EXPECT_EQ(result.header.frame_id, "map");
  EXPECT_EQ(result.header.stamp.sec, kStampSec);
  ASSERT_EQ(result.objects.size(), object_list.objects.size());
  for (size_t i = 0; i < result.objects.size(); ++i) {
    const auto& expected = object_list.objects[i];
    const auto& actual = result.objects[i];
    EXPECT_EQ(actual.id, expected.id);
    ASSERT_FALSE(actual.state.sensor_id.empty());
    EXPECT_EQ(actual.state.sensor_id[0], kStationId);
    EXPECT_NEAR(oa::getX(actual), oa::getX(expected), kPositionTolerance);
    EXPECT_NEAR(oa::getY(actual), oa::getY(expected), kPositionTolerance);
    EXPECT_NEAR(oa::getYaw(actual), oa::getYaw(expected), kAngleTolerance);
    EXPECT_NEAR(oa::getVelocityMagnitude(actual), oa::getVelocityMagnitude(expected), kSpeedTolerance);
    EXPECT_NEAR(oa::getLength(actual), oa::getLength(expected), 0.1);
    EXPECT_NEAR(oa::getWidth(actual), oa::getWidth(expected), 0.1);
    EXPECT_NEAR(oa::getHeight(actual), oa::getHeight(expected), 0.1);
    const auto actual_class = oa::getClassWithHighestProbability(actual.state);
    EXPECT_EQ(actual_class.type, expected.state.classifications[0].type);
    EXPECT_NEAR(actual_class.probability, expected.state.classifications[0].probability, 0.01);
  }
}

/**
 * @brief An unsupported station type is rejected.
 */
TEST_F(ConversionTest, ObjectListCpmRejectsInvalidStationType) {
  etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage cpm;
  EXPECT_THROW(conv::objectlist2cpm(createObjectList(), cpm, tf_buffer_, conv::st::PASSENGER_CAR, 42), std::invalid_argument);
}

/**
 * @brief Steering ratios other than -1 must be finite and greater than zero.
 */
TEST_F(ConversionTest, InvalidSteeringRatioThrows) {
  const auto ego_data = createEgoData();
  for (const double steering_ratio : {0.0, -2.0, std::numeric_limits<double>::quiet_NaN()}) {
    etsi_its_cam_msgs::msg::CAM cam;
    EXPECT_THROW(conv::egodata2cam(ego_data, cam, tf_buffer_, 32, true, steering_ratio), std::invalid_argument)
        << "steering_ratio = " << steering_ratio;
  }
}

/**
 * @brief Input in a frame unknown to the TF buffer is rejected.
 */
TEST_F(ConversionTest, UnknownFrameThrows) {
  auto object_list = createObjectList();
  object_list.header.frame_id = "unknown";
  etsi_its_cpm_ts_msgs::msg::CollectivePerceptionMessage cpm;
  EXPECT_THROW(conv::objectlist2cpm(object_list, cpm, tf_buffer_, 1, 42), tf2::TransformException);
}
