# `openads_etsi_its_conversion`

Library for converting between OpenADS perception_msgs and ETSI ITS messages (etsi_its_msgs)

The `openads_etsi_its_conversion` library provides free functions in the namespace `openads_etsi_its_conversion` that convert between [perception_msgs](https://github.com/ika-rwth-aachen/perception_interfaces) and the ROS messages of [etsi_its_messages](https://github.com/ika-rwth-aachen/etsi_its_messages). All functions are declared and documented in [`conversion.hpp`](include/openads_etsi_its_conversion/conversion.hpp). The package provides no ROS node of its own. For the integration into your node and usage examples, see the [Quick Start](../README.md#-quick-start) of the repository.

### Supported Conversions

| OpenADS Message | ETSI ITS Message | OpenADS → ETSI ITS | ETSI ITS → OpenADS |
| --- | --- | --- | --- |
| [`perception_msgs/EgoData`](https://github.com/ika-rwth-aachen/perception_interfaces/blob/main/perception_msgs/msg/EgoData.msg) | [`etsi_its_cam_msgs/CAM`](https://github.com/ika-rwth-aachen/etsi_its_messages/blob/main/etsi_its_msgs/etsi_its_cam_msgs/msg/CAM.msg) | `egodata2cam` | `cam2egodata` |
| [`perception_msgs/ObjectList`](https://github.com/ika-rwth-aachen/perception_interfaces/blob/main/perception_msgs/msg/ObjectList.msg) | [`etsi_its_cpm_ts_msgs/CollectivePerceptionMessage`](https://github.com/ika-rwth-aachen/etsi_its_messages/blob/main/etsi_its_msgs/etsi_its_cpm_ts_msgs/msg/CollectivePerceptionMessage.msg) | `objectlist2cpm` | `cpm2objectlist` |

### Frames and Transforms

ETSI ITS messages carry geographic positions, which are converted to and from UTM coordinates in frames named `utm_<zone><N|S>`, e.g., `utm_32N`. Conversions to ETSI ITS messages transform the input into the given UTM zone, and conversions from ETSI ITS messages can transform the result from the UTM frame into a target frame. The required transforms between these UTM frames and the frames of your messages must therefore be available in the TF buffer, e.g., published by a [lanelet2_map_server](https://github.com/openads-project/lanelet2_map_server).

The functions wait for missing transforms only if the TF buffer is filled by a separate thread, e.g., by a `tf2_ros::TransformListener` spinning its own thread.

### Steering Angle

The CAM carries the steering-wheel angle, whereas `EgoData` carries the Ackermann steering angle. To convert between both, pass the ratio of steering-wheel angle to Ackermann steering angle as `steering_ratio` to `egodata2cam` and `cam2egodata`. With the default value `-1`, the steering angle is not converted.
