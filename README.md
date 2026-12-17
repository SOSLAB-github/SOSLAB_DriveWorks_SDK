# SOSLAB LiDAR Plugin for NVIDIA DRIVEWORKS

## Table of Contents
1. [Getting Started](#getting-started)
2. [Environment and Dependencies](#environment-and-dependencies)
3. [Build](#build)
4. [Configuration](#configuration)
5. [Run](#run)
6. [Contact](#contact)
7. [License](#license)

---

## Getting Started

This plugin enables **SOSLAB LiDAR** sensor support in **NVIDIA DRIVEWORKS 7.0.3** on **NVIDIA DRIVE AGX Thor**.  
Supported LiDAR models:

- ML-X Series
- ML-A Series
- ML-U Series

The plugin is developed using NVIDIA's Custom Lidar Interface.  
For more information, refer to the official NVIDIA documentation:

🔗 [NVIDIA Custom Lidar Interface Documentation](https://developer.nvidia.com/docs/drive/driveworks/latest/nvsdk_dw_html/sensorplugins_lidarsensor.html)

### Directory Structure

- `src/`, `include/` : Source code
- `thirdparty/soslab_api/` : Sensor module of the SOSLAB SDK (packet parsing and LiDAR commands)
- `prebuild/` : Pre-built plugin library
    - Includes the build for NVIDIA DRIVE AGX Thor (aarch64)

---

## Environment and Dependencies

**System Environment:** Linux + NVIDIA DriveWorks SDK  
**Verified Environment:**
- NVIDIA DRIVE AGX Thor with DRIVE OS 7.0.3 (7.0.3.0-0010) and NVIDIA DriveWorks SDK 7.0.3
- Build: DRIVE OS 7.0.3 SDK Docker container on an x86 host (cross-compile for aarch64)

For detailed DRIVE OS installation instructions, refer to:  
🔗 [NVIDIA DRIVE OS Documentation](https://developer.nvidia.com/drive/documentation)

---

## Build

The SOSLAB plugin requires the **NVIDIA DriveWorks SDK** to be properly installed.

### 1. Verify DriveWorks SDK

Confirm that the DriveWorks SDK is installed or compiled.
Default installation path:
```
/usr/local/driveworks
```

### 2. Add Plugin to DriveWorks Samples

Copy (or link) your downloaded plugin to the DriveWorks sample folder:

```
cp -r [PATH_TO_YOUR_DOWNLOADED_PLUGIN]/SOSLAB_DriveWorks_SDK [PATH_TO_DRIVEWORKS_SAMPLE_FOLDER]/src/SOSLAB_DriveWorks_SDK
```

### 3. Update CMakeLists.txt

Append the following line to [PATH_TO_DRIVEWORKS_SAMPLE_FOLDER]/CMakeLists.txt to include the plugin module.

```
add_subdirectory(src/SOSLAB_DriveWorks_SDK)
```

### 4. Cross-compile for NVIDIA DRIVE AGX Thor

```
cd [PATH_TO_DRIVEWORKS_SAMPLE_FOLDER]
cmake -B build -DCMAKE_TOOLCHAIN_FILE=/usr/local/driveworks/samples/cmake/Toolchain-V5L.cmake -S ./
make -C build -j$(nproc) install
```

The plugin and samples are installed to `build/install/usr/local/driveworks/samples/bin/`.  
Copy the `install` folder to Thor.

---

## Configuration

Plugin parameters are passed with `--params=` (comma separated):

| Name | Required | Default | Description |
|---|---|---|---|
| `ip` | O | | LiDAR IP |
| `port` | O | | LiDAR TCP command port |
| `decoder-path` | O | | Path of `libSOSLAB_DriveWorks_plugin.so` |
| `model` | | `mlx` | LiDAR model: `mlx` (ML-X), `mla` (ML-A), `mlu` (ML-U) |
| `pcip` | | `0.0.0.0` | Local IP |
| `pcport` | | `0` | Local port |
| `lidarId1` .. `lidarId4` | | | Port ids (0..3) to merge into one frame (ML-A / ML-U multi-port) |
| `transform0` .. `transform3` | | identity | 3x4 row-major transform (meters) for `lidarId1` .. `lidarId4`, e.g. `{1 0 0 0 0 1 0 0 0 0 1 0}` |

> ⚠️ One UDP packet is split into several IP fragments. Use a network interface with **MTU 1500 or larger**.

---

## Run

To run the LiDAR example program, follow the steps below on Thor.

### Using Compiled Plugin

After building DriveWorks with the plugin, execute the following:

```
cd [PATH_TO_INSTALL]/usr/local/driveworks/samples/bin/

./sample_lidar_replay --protocol=lidar.custom --params=ip=192.168.1.10,port=2000,model=mlx,decoder-path=./libSOSLAB_DriveWorks_plugin.so
```

Set `model` to the connected LiDAR (`mlx`, `mla` or `mlu`).

### Using Prebuilt Plugin

If you are using the prebuilt library, move the file to the sample folder and then run:

```
cp [PLUGIN_PATH]/prebuild/aarch64/libSOSLAB_DriveWorks_plugin.so [PATH_TO_INSTALL]/usr/local/driveworks/samples/bin/

cd [PATH_TO_INSTALL]/usr/local/driveworks/samples/bin/

./sample_lidar_replay --protocol=lidar.custom --params=ip=192.168.1.10,port=2000,model=mlx,decoder-path=./libSOSLAB_DriveWorks_plugin.so
```

### Replay a Recording

To replay a DriveWorks recording, use the same `model` as in the recording:

```
./sample_lidar_replay --protocol=lidar.virtual --params=output-timestamp=host,file=./lidar.bin,model=mlx,decoder-path=./libSOSLAB_DriveWorks_plugin.so
```

---

## Contact

- For plugin-specific support, please use the **GitHub Issues** tab in this repository.
- For general SOSLAB product support, please contact **SOSLAB Customer Support**.

---

## License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.  
`thirdparty/soslab_api` is licensed under the BSD 3-Clause License — see [thirdparty/soslab_api/LICENSE](thirdparty/soslab_api/LICENSE).
