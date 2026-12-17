# soslab_api (partial copy for the DriveWorks plugin)

This SDK is based on [SOSLAB_SDK](https://github.com/SOSLAB-github/SOSLAB_SDK) and modified for NVIDIA DriveWorks.

A copy of the **Sensor module** of the SOSLAB SDK and the files it needs.
The DriveWorks plugin uses it to parse LiDAR packets and to build/parse commands.
Network, threads and file I/O come from DriveWorks and `SOSLABSocket`, so
`Netlink`, `LidarRuntime`, `FileIO`, `LidarImpl` and `Lidar` are **not** copied.