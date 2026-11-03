# openads_etsi_its_conversion

<p align="center">
  <a href="https://openads-project.github.io"><img src="https://img.shields.io/badge/OpenADS-45ccc6"/></a>
  <a href="https://www.ros.org"><img src="https://img.shields.io/badge/ROS 2-jazzy-22314e"/></a>
  <a href="https://github.com/openads-project/openads_etsi_its_conversion/releases/latest"><img src="https://img.shields.io/github/v/release/openads-project/openads_etsi_its_conversion"/></a>
  <a href="https://github.com/openads-project/openads_etsi_its_conversion/blob/main/LICENSE"><img src="https://img.shields.io/github/license/openads-project/openads_etsi_its_conversion"/></a>
  <br>
  <a href="https://github.com/openads-project/openads_etsi_its_conversion/actions/workflows/docker-ros.yml"><img src="https://github.com/openads-project/openads_etsi_its_conversion/actions/workflows/docker-ros.yml/badge.svg"/></a>
  <a href="https://github.com/openads-project/openads_etsi_its_conversion/actions/workflows/compose-oci.yml"><img src="https://github.com/openads-project/openads_etsi_its_conversion/actions/workflows/compose-oci.yml/badge.svg"/></a>
  <a href="https://github.com/openads-project/openads_etsi_its_conversion/actions/workflows/helm-oci.yml"><img src="https://github.com/openads-project/openads_etsi_its_conversion/actions/workflows/helm-oci.yml/badge.svg"/></a>
  <a href="https://openads-project.github.io/openads_etsi_its_conversion"><img src="https://github.com/openads-project/openads_etsi_its_conversion/actions/workflows/docs.yml/badge.svg"/></a>
  <a href="https://github.com/openads-project/openads_etsi_its_conversion/actions/workflows/consistency.yml"><img src="https://github.com/openads-project/openads_etsi_its_conversion/actions/workflows/consistency.yml/badge.svg"/></a>
</p>

**Conversion between OpenADS Perception Messages and ETSI ITS V2X Messages**

The [openads_etsi_its_conversion](./openads_etsi_its_conversion/README.md) library converts the internal message formats of OpenADS, defined in [perception_interfaces](https://github.com/ika-rwth-aachen/perception_interfaces), to and from ROS messages of standardized ETSI ITS V2X messages, defined in [etsi_its_messages](https://github.com/ika-rwth-aachen/etsi_its_messages). It currently supports `EgoData` ↔ CAM (Cooperative Awareness Message) and `ObjectList` ↔ CPM (Collective Perception Message), and is used by other OpenADS modules, e.g., to generate V2X messages from perception results.

<p align="center">
  <strong>🚀 <a href="#-quick-start">Quick Start</a></strong> • <strong>💻 <a href="#-development">Development</a></strong> • <strong>📝 <a href="#-documentation">Documentation</a></strong>
</p>


> [!IMPORTANT]
> This repository is part of [***OpenADS***](https://openads-project.github.io/), the *Open Automated Driving Systems* project. *OpenADS* and its modules have been initiated and are currently being maintained by the [**Institute for Automotive Engineering (ika) at RWTH Aachen University**](https://www.ika.rwth-aachen.de/de/).


## 🚀 Quick Start

1. Add the library as a dependency to the `package.xml` of your package.
    ```xml
    <depend>openads_etsi_its_conversion</depend>
    ```
1. Link your target against the library in the `CMakeLists.txt` of your package.
    ```cmake
    find_package(openads_etsi_its_conversion REQUIRED)
    target_link_libraries(<YOUR_TARGET> openads_etsi_its_conversion::openads_etsi_its_conversion)
    ```
1. Convert messages in your code, e.g., `EgoData` to a CAM. See the [package README](./openads_etsi_its_conversion/README.md) for all conversions and their requirements on frames and transforms.
    ```cpp
    #include <openads_etsi_its_conversion/conversion.hpp>

    etsi_its_cam_msgs::msg::CAM cam;
    openads_etsi_its_conversion::egodata2cam(ego_data, cam, *tf_buffer_);
    ```

## 💻 Development

### Set up Development Environment

1. Clone the repository.
    ```bash
    git clone https://github.com/openads-project/openads_etsi_its_conversion.git
    ```
1. Initialize the [`.openads-dev-environment`](https://github.com/openads-project/openads-dev-environment) submodule containing development environment configuration.
    ```bash
    cd openads_etsi_its_conversion
    git submodule update --init --recursive
    ```
1. Open the repository in [Visual Studio Code](https://code.visualstudio.com).
    ```bash
    code .
    ```
1. Install the recommended VS Code extensions.
    > *Ctrl+Shift+P / Extensions: Show Recommended Extensions / Install Workspace Recommended Extensions (Cloud Download Icon)*
1. Reopen the repository in a [Dev Container](https://code.visualstudio.com/docs/devcontainers/containers).
    > *Ctrl+Shift+P / Dev Containers: Rebuild and Reopen in Container*

### Build

> *Ctrl+Shift+B*

```bash
colcon build
```

### Run Tests

> *Ctrl+Shift+P / Tasks: Run Test Task*

```bash
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=1
colcon test
colcon test-result --verbose
```


## 📝 Documentation

Package and node interfaces are documented in the respective package READMEs listed below. Implementation details are found in the [Source Code Documentation](https://openads-project.github.io/openads_etsi_its_conversion).

| Package | Description |
| --- | --- |
| [openads_etsi_its_conversion](openads_etsi_its_conversion/README.md) | Library for converting between OpenADS perception_msgs and ETSI ITS messages (etsi_its_msgs) |

## ⚖️ Licensing

The source code in this repository is licensed under Apache-2.0, see [LICENSE](LICENSE). Container images provided by this repository may contain third-party software shipped with their own license terms.

## 🙏 Acknowledgements

Development and maintenance of this repository are supported by the following projects. We acknowledge the funding of the respective institutions.

| Project | Funding Institution | Grant Number |
| --- | --- | --- |
| TODO | TODO | TODO |

<p>
  <img src="https://www.drought.uni-freiburg.de/stressres/images/bmftr-logo/image" height=70>
  <img src="https://ec.europa.eu/regional_policy/images/information-sources/logo-download-center/eu_funded_en.jpg" height=70>
</p>

<sub><sup>Funded by the European Union. Views and opinions expressed are however those of the author(s) only and do not necessarily reflect those of the European Union or the European Climate, Infrastructure and Environment Executive Agency (CINEA). Neither the European Union nor CINEA can be held responsible for them.</sup></sub>
