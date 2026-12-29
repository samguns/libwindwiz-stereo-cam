# libwindwiz-cam

[简体中文](#简体中文) | [English](#english)

## 简体中文

libwindwiz-cam 采用 [Apache 许可证 2.0](LICENSE)。第三方组件的许可条款见[第三方声明](THIRD_PARTY_NOTICES.md)。

libwindwiz-cam 是一套适用于 Windows 和 Linux 的 C++17 SDK。使用已标定的 WindWiz / FTDI 双目相机，你可以生成深度图和三维点云，也可以采集左右目图像、IMU 数据，以及支持彩色成像的机型提供的 RGB 图像。

| 目标 | 从这里开始 |
| --- | --- |
| 使用桌面查看器 | [windwiz-cam-viewer](#桌面查看器-windwiz-cam-viewer) |
| 获取第一张深度图 | [构建 SDK](#构建-sdk) → [连接相机](#连接相机) → [采集深度图](#采集第一张深度图) |
| 安装 OpenCV 和 GLFW，在没有相机时试用查看器 | [Windows](#windows-依赖) 或 [Ubuntu 和 Debian](#linux-依赖) |
| 将 SDK 集成到自己的项目 | [C++ 应用示例](#应用示例) |
| 排查数据流或深度图缺失的问题 | [连接相机](#连接相机)和[故障排查](#故障排查) |

## 构建 SDK

推荐构建包含双目深度计算、桌面查看器和所有采集示例。**计算深度需要 OpenCV 4。** 相机输出左右目图像，SDK 结合相机标定参数，使用 OpenCV 计算以米为单位的距离。

请在本 README 所在目录中执行命令。暂时没有相机也可以编译 SDK、运行单元测试并启动查看器的演示模式。

### 依赖

运行 CMake 前，请按操作系统完成 [Windows](#windows-依赖) 或 [Ubuntu 和 Debian](#linux-依赖) 的准备工作。

- 深度计算需要 OpenCV 4 的 `core`、`imgproc` 和 `calib3d` 模块。`ximgproc` 为可选模块。
- 查看器需要 OpenGL 和 GLFW 3.3 或更高版本。CMake 通过 Git 下载 Dear ImGui v1.91.6。离线构建时，请提前解压源码，并在配置 CMake 时添加 `-DFETCHCONTENT_SOURCE_DIR_IMGUI=/path/to/imgui`，将路径换成实际的源码目录。

#### Windows 依赖

**安装编译工具。** 打开 Visual Studio Installer，找到 Visual Studio 2022，点击 **修改**，勾选 **使用 C++ 的桌面开发**，确认包含 MSVC x64 工具和 Windows SDK。安装 CMake 3.21 或更高版本，重新打开 PowerShell，运行 `cmake --version` 确认能看到版本号。

**准备深度计算和查看器所需的库。** 以下步骤使用适用于 Visual Studio 2022 的 64 位 OpenCV 和 GLFW 预编译包。

**1. 创建目录并检查 Git。** 在本 README 所在目录打开 PowerShell。后续步骤请继续使用同一个窗口。

```powershell
$deps = Join-Path $HOME "windwiz-deps"
New-Item -ItemType Directory -Force -Path $deps | Out-Null
Write-Output $deps
git --version
```

复制命令输出的目录路径，接下来两次解压都要用到。如果系统找不到 Git，请安装 [Git for Windows](https://gitforwindows.org/)，在 SDK 目录重新打开 PowerShell 并重复第 1 步。首次配置时，CMake 会用 Git 下载 Dear ImGui。

**2. 解压 OpenCV。** 打开 [OpenCV 4.11.0 发布页](https://github.com/opencv/opencv/releases/tag/4.11.0)，在 **Assets** 中下载 `opencv-4.11.0-windows.exe`。运行该文件，在目标路径栏粘贴第 1 步的目录，点击 **Extract**。解压程序会自动创建 `opencv` 子目录。Python 包 `opencv-python` 不包含这里需要的 C++ 开发文件。

**3. 解压 GLFW。** 在 [GLFW 下载页](https://www.glfw.org/download.html)选择 GLFW 3.4 的 **64-bit Windows binaries**，也可以直接下载 [glfw-3.4.bin.WIN64.zip](https://github.com/glfw/glfw/releases/download/3.4/glfw-3.4.bin.WIN64.zip)。右键点击压缩包，选择 **全部解压缩**，将默认目标路径替换为第 1 步的目录。压缩包内已包含 `glfw-3.4.bin.WIN64` 文件夹。

**4. 检查文件。** 将以下命令粘贴到同一个 PowerShell 窗口。缺失的文件会标为 `MISSING`，后面会显示完整路径。

```powershell
$opencv = Join-Path $deps "opencv\build"
$glfw = Join-Path $deps "glfw-3.4.bin.WIN64"
$opencvBin = Join-Path $opencv "x64\vc16\bin"
@(
    "$opencv\OpenCVConfig.cmake"
    "$opencvBin\opencv_world4110.dll"
    "$glfw\include\GLFW\glfw3.h"
    "$glfw\lib-vc2022\glfw3.lib"
) | ForEach-Object {
    if (Test-Path -LiteralPath $_) { "OK  $_" } else { "MISSING  $_" }
}
```

确认四行都显示 `OK` 后再继续。如果在资源管理器中看到两层同名文件夹，请按实际路径修改上面的变量并重新检查。
`$opencv` 应指向包含 `OpenCVConfig.cmake` 的目录，`$glfw` 应指向同时包含 `include` 和 `lib-vc2022` 的目录。即使使用 VS 2022，这个 OpenCV 包中的目录名仍是 `vc16`。

保持窗口打开，继续[在 Windows 上构建](#在-windows-上构建)。

#### Linux 依赖

**安装编译工具。** 在 Ubuntu 或 Debian 上，进入 SDK 目录打开终端，安装支持 C++17 的编译器、CMake 和 Linux V4L2 头文件。

```bash
sudo apt update
sudo apt install build-essential cmake linux-libc-dev
cmake --version
```

SDK 要求 CMake 3.16 或更高版本。如果版本低于 3.20，请进入构建目录执行 `ctest --output-on-failure`，省略 `--test-dir` 参数。

**安装深度计算和查看器所需的库。** 安装开发包后检查版本。

```bash
sudo apt install git pkg-config libopencv-dev libglfw3-dev libgl1-mesa-dev
pkg-config --modversion opencv4
pkg-config --modversion glfw3
```

最后两条命令应分别输出 OpenCV 4.x 和 GLFW 3.3 或更高版本。CMake 会自动搜索系统软件包目录。首次下载 Dear ImGui 时请保持网络连接，然后继续[在 Linux 上构建](#在-linux-上构建)。

### 构建深度模块和查看器

CMake 默认关闭深度模块和查看器，以下命令会同时启用两者。如果机器没有图形桌面，只需计算深度，请保留 `-DWINDWIZ_CAM_BUILD_DEPTH=ON`，设置 `-DWINDWIZ_CAM_BUILD_VIEWER=OFF`，并跳过启动查看器的命令。此时仍需 OpenCV，可以省略 GLFW 和 Dear ImGui。

#### 在 Windows 上构建

请使用刚才检查 [Windows 依赖](#windows-依赖)的 PowerShell 窗口。CMake 从 `$opencv` 和 `$glfw` 读取库路径。运行程序时，Windows 通过 `PATH` 查找 OpenCV DLL。

```powershell
cmake -S . -B build-full -G "Visual Studio 17 2022" -A x64 -DWINDWIZ_CAM_BUILD_DEPTH=ON -DWINDWIZ_CAM_BUILD_VIEWER=ON "-DOpenCV_DIR=$opencv" "-DGLFW_ROOT=$glfw"
cmake --build build-full --config Release --parallel
$env:Path = "$opencvBin;$env:Path"
ctest --test-dir build-full -C Release --output-on-failure
.\build-full\bin\Release\windwiz-cam-viewer.exe --demo
```

以上 `PATH` 设置只在当前 PowerShell 会话中生效。如果使用默认目录，以后可在 SDK 根目录运行以下两条命令重新打开查看器。

```powershell
$env:Path = "$HOME\windwiz-deps\opencv\build\x64\vc16\bin;$env:Path"
.\build-full\bin\Release\windwiz-cam-viewer.exe --demo
```

#### 在 Linux 上构建

```bash
cmake -S . -B build-full -DCMAKE_BUILD_TYPE=Release -DWINDWIZ_CAM_BUILD_DEPTH=ON -DWINDWIZ_CAM_BUILD_VIEWER=ON
cmake --build build-full --parallel
ctest --test-dir build-full --output-on-failure
./build-full/bin/windwiz-cam-viewer --demo
```

#### 仅构建采集功能

如果由其他应用计算深度，可以将上述两个构建选项都设为 `OFF`，并跳过启动查看器的命令。这样构建的 SDK 不包含 `capture_depth` 和深度库。

## 连接相机

将相机连接到 USB 3.x 接口，关闭其他可能占用相机的应用。SDK 枚举设备时会检查原生视频格式并报告实际的 USB 产品 ID。只有已知型号才能访问厂商寄存器和 ROM。

| USB ID | 预期数据流 |
| --- | --- |
| `0403:602E` | 双目和 IMU。`rgb_node` 为空是正常现象。 |
| `0403:6030` | 双目和 IMU。系统识别到彩色接口时还可采集 RGB。 |

**Windows。** 允许桌面应用访问相机，所有视频接口都应保留 UVC 驱动。Media Foundation 需要分别识别双目灰度图、可用的 Bayer 彩色图以及承载 IMU 数据的 10 × 120 YUY2 视频源。SDK 按物理 USB 父设备对视频源分组。`0 Mbps` 表示速率未知。视频时间戳记录数据到达主机的时间，各数据流独立生成序号。

读取出厂身份信息和 ROM 标定参数、手动调整增益或曝光，都需要同一复合设备上的**独立 WinUSB 接口**。SDK 会自动查找 FTDI Superspeed Video Bridge。使用自定义驱动时，可将 `WINDWIZ_WINUSB_GUID` 设置为额外的接口 GUID，保留花括号。自动曝光取决于驱动支持。没有 WinUSB 时仍有可能采集原始数据。

**Linux。** 检查是否有权限访问用于 V4L2 采集的 `/dev/video*` 节点及用于厂商控制的 `/dev/bus/usb/` 设备。重新连接后节点编号可能变化，请以示例程序输出的路径为准。

## 桌面查看器 windwiz-cam-viewer

使用 `windwiz-cam-viewer` 可以直接查看双目图像、深度图和三维点云，无需编写代码。完成[构建](#构建深度模块和查看器)后，在 SDK 根目录运行对应平台的命令。Windows 用户请使用已设置 OpenCV 路径的 PowerShell 窗口。

```powershell
.\build-full\bin\Release\windwiz-cam-viewer.exe
```

```bash
./build-full/bin/windwiz-cam-viewer
```

**没有相机时**，在命令末尾加上 `--demo` 试用界面。**连接实机时**，使用上面的命令。如果无法从 ROM 读取标定参数，请加上 `--profile ./profile.json` 指定与相机匹配的标定文件。可用 `--lang zh` 或 `--lang en` 选择界面语言。

1. 打开 **双目模组**，在 **2D** 视图确认左右目图像都在刷新。
2. 打开 **深度与点云**，在 **2D** 视图检查深度图，切换到 **3D** 查看点云。可在 **深度控制** 中调整匹配参数。
3. 如需查看 IMU 数据，打开 **运动模组**。支持彩色采集的设备还会显示 **RGB 相机**。

**录制与回放。** 在 **录制与回放 (.wwc)** 面板点击 **录制**，完成后点击 **停止录制**。回放时输入保存的 `.wwc` 文件路径，点击 **加载回放**。快照和录像默认保存在当前工作目录。启动时可加上 `--out-dir ./captures` 指定已创建的输出目录。

## 采集第一张深度图

先关闭查看器，释放相机。将相机对准光照充足、纹理清晰的物体，例如桌上印有图案的纸盒。在 SDK 目录执行对应平台的命令。

```powershell
.\build-full\bin\Release\capture_depth.exe --out-prefix scene
```

```bash
./build-full/examples/capture_depth --out-prefix scene
```

检查输出中的标定来源、点数（`points`）和处理耗时（`latency_ms`）。如果无法读取相机 ROM，请在命令末尾加上 `--profile ./profile.json`，指定[与相机匹配的标定文件](#标定与设备识别)。检查当前目录中生成的三个文件。

- `scene_rect.pgm` 包含校正后的左右目图像。
- `scene_depth.pgm` 是 8 位深度预览图。物体越近，画面越亮。无效深度和距离达到或超过 5 米的区域显示为黑色。如需以米为单位的测量值，请读取[深度接口](include/windwiz_cam/depth.hpp)中的 `depth_m`。
- `scene_cloud.ply` 保存三维点云。

要在查看器中查看实时深度，请去掉 `--demo` 后重新运行查看器命令。需要时可加上 `--profile ./profile.json`。

## 采集双目图像

运行对应平台的命令。如需保留上次采集的文件，请更换输出文件名。

```powershell
.\build-full\bin\Release\capture_stereo.exe --frames 30 --pgm --out stereo.pgm
.\build-full\bin\Release\capture_all.exe
```

```bash
./build-full/examples/capture_stereo --frames 30 --pgm --out stereo.pgm
./build-full/examples/capture_all
```

**检查图像。** 使用支持 PGM 的查看器打开 `stereo.pgm`。默认帧率为 25 fps，每帧是 640 × 800 的灰度图，第 0–399 行为左目，第 400–799 行为右目。`--frames 30` 表示最多等待 30 帧，**只保存最后一帧**。如果 10 秒内收到至少一帧，即使未满 30 帧也会保存。去掉 `--pgm` 并使用 `--out stereo.raw`，可获得恰好 512,000 字节的无文件头 mono8 数据。PGM 文件会在这些数据前增加文件头。

**检查并发采集。** 成功时输出 `CONCURRENT_OK`。测试要求至少收到 5 帧双目图像和 50 个 IMU 样本。若检测到 RGB，还需要至少 5 帧彩色图像。测试会检查停止 RGB 后双目和 IMU 计数是否继续增长。仅支持双目和 IMU 的模组会输出 `stereo_imu_only`。

| 程序与参数示例 | 检查内容 |
| --- | --- |
| `capture_imu --samples 200` | 单独检查 IMU 采样 |
| `capture_rgb --width 960 --height 540 --frames 5 --format rgb24 --out color.ppm` | 检查支持 RGB 的模组输出的彩色图像 |
| `capture_depth --out-prefix scene` | 查看校正图、深度预览图和点云。需要深度模块和标定参数。 |

## 标定与设备识别

打开设备时，SDK 会尝试从 ROM 读取出厂标定参数。调用 `dev.calibration()` 前先检查 `dev.has_calibration()`。如果无法访问 ROM，可调用 `dev.load_profile("profile.json")` 加载匹配的标定文件，也可以给 `capture_stereo`、`capture_depth` 或查看器传入 `--profile ./profile.json`。

- `device_info::product_serial` 是出厂序列号。能读取该值时，标定文件的 `device_serial` 必须与之匹配。否则 SDK 会检查 USB 序列号（`device_info::serial`）。多台设备可能共用同一个 USB 序列号，此时请先核对实际相机。
- `cam0` 和 `cam1` 分别代表左目和右目。使用 `cam2` 标定参数前请检查 `has_rgb`。通过 `has_imu_extrinsic` 和 `has_timeshift_cam_imu` 分别判断 IMU 外参和各相机时间偏移是否可用。
- `T_cam0_imu` 将 IMU 坐标转换到未经校正的左目相机坐标系。时间偏移定义为 `timeshift_cam_imu = t_imu - t_cam`。如果匹配的标定文件缺少这些字段，SDK 会保留从 ROM 读到的相应值。
- `wwc::save_calibration_file` 将标定参数写入 JSON。更新已有文件时，会保留 `T_base_camera` 等其他字段。

## 应用示例

将包含深度模块的 SDK 安装到当前目录下的 `sdk` 文件夹中。

```powershell
cmake --install build-full --config Release --prefix "$PWD/sdk"
$env:Path = "$PWD\sdk\bin;$env:Path"
```

```bash
cmake --install build-full --prefix "$PWD/sdk"
export LD_LIBRARY_PATH="$PWD/sdk/lib:$PWD/sdk/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

在 SDK 源码目录下创建 `sample/CMakeLists.txt`，写入以下内容。

```cmake
cmake_minimum_required(VERSION 3.16)
project(camera_sample LANGUAGES CXX)
find_package(windwiz_cam CONFIG REQUIRED)
add_executable(camera_sample main.cpp)
target_compile_features(camera_sample PRIVATE cxx_std_17)
target_link_libraries(camera_sample PRIVATE wwc::windwiz_cam)
```

将以下代码保存为 `sample/main.cpp`。程序会列出双目视频源，并等待第一台相机输出图像，最长等待 5 秒。

```cpp
#include <windwiz_cam/windwiz_cam.hpp>
#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>

int main() {
    using namespace std::chrono_literals;
    try {
        wwc::context ctx;
        auto devices = ctx.query_devices();
        for (const auto& info : devices)
            std::cout << info.stereo_node << '\n';
        if (devices.empty()) {
            std::cerr << "No stereo camera found\n";
            return 1;
        }

        auto dev = ctx.open(devices.front());
        std::atomic<int> frames{0};
        auto stereo = dev.stereo();
        stereo.configure(wwc::stream_config{});
        stereo.start([&](const wwc::video_frame&) { ++frames; });

        const auto deadline = std::chrono::steady_clock::now() + 5s;
        while (frames.load() == 0 && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(10ms);
        stereo.stop();
        std::cout << "Stereo frames received: " << frames.load() << '\n';
        return frames.load() > 0 ? 0 : 2;
    } catch (const wwc::exception& e) {
        std::cerr << wwc::to_string(e.code()) << ": " << e.what() << '\n';
        return 1;
    }
}
```

继续使用安装时的终端，在 SDK 根目录中构建并运行示例。

```powershell
cmake -S sample -B sample/build -G "Visual Studio 17 2022" -A x64 "-DCMAKE_PREFIX_PATH=$PWD/sdk"
cmake --build sample/build --config Release
.\sample\build\Release\camera_sample.exe
```

```bash
cmake -S sample -B sample/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$PWD/sdk"
cmake --build sample/build
./sample/build/camera_sample
```

回调函数应尽快返回。`video_frame::data` 指向由 SDK 管理的内存。如果需要保留图像，请在回调返回前复制 `frame.bytes` 个字节，同时记录宽度、高度和行跨度。只复制帧结构体时，图像数据指针会被复制，但图像本身不会。可参考 [capture_stereo.cpp](examples/capture_stereo.cpp)。销毁回调引用的对象前，先停止传感器。

连接多台相机时，从 `query_devices()` 返回的列表中选择一个 `device_info`，传入 `ctx.open(info)`。需要计算深度时，链接 `wwc::windwiz_cam_depth` 并参考 [capture_depth.cpp](examples/capture_depth.cpp)。如需构建静态库，请在配置 SDK 时添加 `-DWINDWIZ_CAM_BUILD_SHARED=OFF`。

## 故障排查

| 现象 | 排查方法 |
| --- | --- |
| 找不到设备或收不到图像 | 关闭其他采集应用，检查权限，尝试直连 USB 3.x 接口。先运行 `capture_stereo`，再测试并发采集。 |
| `CONCURRENT_FAIL` | 查看各数据流的计数和增量，单独测试计数停滞的数据流，确认系统能识别所有预期的视频源。 |
| 可采集原始视频，但缺少标定参数 | 检查 Windows 上独立的 WinUSB 接口或 Linux 下的 USB 设备权限。尝试加载匹配的标定文件。 |
| `profile_mismatch` | 对照 `capture_stereo` 输出的出厂序列号检查标定文件。多台相机可能共用一个 USB 序列号。 |
| Windows 应用无法加载 DLL | 将安装后的 SDK `bin` 目录加入 `PATH`。使用深度模块时，还需添加对应版本的 OpenCV 运行库目录。 |
| 日志显示已采集，但找不到输出文件 | 确认目标目录存在且可写。双目示例默认写入 `/tmp/stereo.raw`，在 Windows 上请用 `--out` 明确指定路径。 |

### 在实机上验证出厂标定

启用只读 ROM 测试，可在不加载 JSON 文件的情况下验证出厂身份信息和双目标定参数。在 Windows 上完成深度模块构建后，运行以下命令。

```powershell
cmake -S . -B build-full -DWINDWIZ_CAM_TEST_HARDWARE_ROM=ON
cmake --build build-full --config Release --parallel
ctest --test-dir build-full -C Release -L hardware -V
```

该选项会保存在构建目录中。之后运行 CTest 时，可添加 `-LE hardware` 跳过硬件测试，或用 `-DWINDWIZ_CAM_TEST_HARDWARE_ROM=OFF` 重新配置。

### Docker 和参考资料

第一条命令构建并测试运行时镜像，第二条命令打开已挂载源码目录的开发终端。

```bash
docker compose build prod   # Build, test and stage the runtime image
docker compose run --rm dev # Open a development shell with the source mounted
```

如需实时采集，请在 [docker-compose.yml](docker-compose.yml) 中映射所需的主机设备。默认配置没有将相机设备映射到容器。

- [核心接口与数据类型](include/windwiz_cam/windwiz_cam.hpp)
- [测试](tests/)和[采集示例](examples/)

---

## English

libwindwiz-cam is licensed under the [Apache License, Version 2.0](LICENSE). See [third-party notices](THIRD_PARTY_NOTICES.md) for dependency licenses.

Use this C++17 SDK to compute depth maps and 3D point clouds from a calibrated
WindWiz / FTDI stereo camera on Windows or Linux. You can also capture the
left and right images, IMU samples and RGB where available.

| Goal | Start here |
| --- | --- |
| Use the desktop viewer | [windwiz-cam-viewer](#desktop-viewer-windwiz-cam-viewer) |
| Get your first depth map | [Build the SDK](#build-the-sdk), [connect the camera](#camera-setup), then [capture depth](#capture-your-first-depth-map) |
| Prepare OpenCV and GLFW and try the viewer without hardware | [Windows](#windows-dependencies) or [Ubuntu and Debian](#linux-dependencies) |
| Integrate the SDK | [Build a C++ application](#application-example) |
| Diagnose missing streams or depth | [Camera setup](#camera-setup) and [troubleshooting](#troubleshooting) |

## Build the SDK

The recommended build includes stereo depth, the desktop viewer and all
capture examples. **OpenCV 4 is required for depth.** The camera provides
left and right images. The SDK uses OpenCV and the camera calibration to
turn those images into distances in meters.

Run commands from the folder containing this README. You can build, run
the unit tests and open the viewer in demo mode before connecting a camera.

### Dependencies

Follow the instructions for [Windows](#windows-dependencies) or
[Ubuntu and Debian](#linux-dependencies) before running CMake.

- Depth requires OpenCV 4 with `core`, `imgproc` and `calib3d`. `ximgproc` is optional.
- The viewer needs OpenGL, GLFW 3.3+ and Git to fetch Dear ImGui v1.91.6.
  For offline builds, pass `-DFETCHCONTENT_SOURCE_DIR_IMGUI=/path/to/imgui`
  pointing to an extracted source tree.

#### Windows dependencies

**Required for every build.** In Visual Studio Installer, select Visual Studio
2022, choose **Modify**, and enable **Desktop development with C++**. Include
the MSVC x64 tools and a Windows SDK. Install CMake 3.21 or newer and check
that `cmake --version` works in a new PowerShell window.

**Libraries for depth and the viewer.** Use the following steps
to prepare the 64-bit OpenCV and GLFW packages for Visual Studio 2022.

**1. Prepare a folder and Git.** Open PowerShell in the folder containing
this README. Keep this window open for the remaining steps.

```powershell
$deps = Join-Path $HOME "windwiz-deps"
New-Item -ItemType Directory -Force -Path $deps | Out-Null
Write-Output $deps
git --version
```

Copy the folder path printed above for use in both extraction dialogs.
If PowerShell cannot find Git, install [Git for Windows](https://gitforwindows.org/),
reopen PowerShell in the SDK folder and repeat step 1. CMake uses Git to
download Dear ImGui during the first configuration.

**2. Extract OpenCV.** Open the [OpenCV 4.11.0 release](https://github.com/opencv/opencv/releases/tag/4.11.0).
Under **Assets**, download `opencv-4.11.0-windows.exe`. Run it, paste the
folder path from step 1 into the destination field and click **Extract**.
The extractor creates the `opencv` subfolder itself. The Python package
`opencv-python` does not provide the C++ development files used here.

**3. Extract GLFW.** On the [GLFW download page](https://www.glfw.org/download.html),
choose **64-bit Windows binaries** for GLFW 3.4. You can also download
[glfw-3.4.bin.WIN64.zip](https://github.com/glfw/glfw/releases/download/3.4/glfw-3.4.bin.WIN64.zip)
directly. Right-click the ZIP, choose **Extract All** and replace the
suggested destination with the same folder from step 1. The ZIP already
contains a folder named `glfw-3.4.bin.WIN64`.

**4. Check the files.** Paste this block into the same PowerShell window.
It prints the full path of any missing file.

```powershell
$opencv = Join-Path $deps "opencv\build"
$glfw = Join-Path $deps "glfw-3.4.bin.WIN64"
$opencvBin = Join-Path $opencv "x64\vc16\bin"
@(
    "$opencv\OpenCVConfig.cmake"
    "$opencvBin\opencv_world4110.dll"
    "$glfw\include\GLFW\glfw3.h"
    "$glfw\lib-vc2022\glfw3.lib"
) | ForEach-Object {
    if (Test-Path -LiteralPath $_) { "OK  $_" } else { "MISSING  $_" }
}
```

Continue when all four lines say `OK`. If a folder name appears twice in
File Explorer, adjust the variables above and repeat the check.
`$opencv` must point to the folder containing `OpenCVConfig.cmake`.
`$glfw` must point to the folder containing both `include` and `lib-vc2022`.
The `vc16` directory is expected in this OpenCV package even with VS 2022.

Keep this window open and continue to the [Windows full build](#windows-full-build).

#### Linux dependencies

**Required for every build.** On Ubuntu or Debian, open a terminal in the SDK
folder and install a C++17 compiler, CMake and the Linux V4L2 headers.

```bash
sudo apt update
sudo apt install build-essential cmake linux-libc-dev
cmake --version
```

The SDK requires CMake 3.16 or newer.
With CMake older than 3.20, run `ctest --output-on-failure` inside the
build directory instead of using `--test-dir`.

**Libraries for depth and the viewer.** Install the development
packages and verify their versions.

```bash
sudo apt install git pkg-config libopencv-dev libglfw3-dev libgl1-mesa-dev
pkg-config --modversion opencv4
pkg-config --modversion glfw3
```

The last two commands should print an OpenCV 4.x version and a GLFW version
of 3.3 or newer. CMake searches the system package directories automatically.
Keep the internet connection available for the first Dear ImGui download.
Continue to the [Linux full build](#linux-full-build).

### Build with depth and the viewer

CMake leaves depth and the viewer off unless you enable them. The commands
below enable both. For depth on a machine without a graphical desktop, keep
`-DWINDWIZ_CAM_BUILD_DEPTH=ON`, set `-DWINDWIZ_CAM_BUILD_VIEWER=OFF` and skip
the viewer launch. That build needs OpenCV but can skip GLFW and Dear ImGui.

#### Windows full build

Use the same PowerShell window where you checked the [Windows dependencies](#windows-dependencies).
CMake reads the library paths from `$opencv` and `$glfw`.
Windows uses `PATH` to find the OpenCV DLL when you run the programs.

```powershell
cmake -S . -B build-full -G "Visual Studio 17 2022" -A x64 -DWINDWIZ_CAM_BUILD_DEPTH=ON -DWINDWIZ_CAM_BUILD_VIEWER=ON "-DOpenCV_DIR=$opencv" "-DGLFW_ROOT=$glfw"
cmake --build build-full --config Release --parallel
$env:Path = "$opencvBin;$env:Path"
ctest --test-dir build-full -C Release --output-on-failure
.\build-full\bin\Release\windwiz-cam-viewer.exe --demo
```

The `PATH` change lasts for this PowerShell session. To reopen the viewer
later with the default folder layout, run these two lines from the SDK root.

```powershell
$env:Path = "$HOME\windwiz-deps\opencv\build\x64\vc16\bin;$env:Path"
.\build-full\bin\Release\windwiz-cam-viewer.exe --demo
```

#### Linux full build

```bash
cmake -S . -B build-full -DCMAKE_BUILD_TYPE=Release -DWINDWIZ_CAM_BUILD_DEPTH=ON -DWINDWIZ_CAM_BUILD_VIEWER=ON
cmake --build build-full --parallel
ctest --test-dir build-full --output-on-failure
./build-full/bin/windwiz-cam-viewer --demo
```

#### Capture only

If another application computes depth, you can build just the capture SDK.
Use the same commands above with both build options set to `OFF` and skip
the viewer launch. This omits `capture_depth` and the depth library.

## Camera setup

Connect the module to USB 3.x and close other camera applications.
Discovery checks native video formats and reports the actual USB product ID.
Vendor register and ROM access is limited to known products.

| USB ID | Expected streams |
| --- | --- |
| `0403:602E` | Stereo and IMU. An empty `rgb_node` is normal. |
| `0403:6030` | Stereo, IMU and RGB when the color interface is exposed. |

**Windows.** Allow desktop apps to access the camera. Keep the UVC driver on
each video interface. Media Foundation needs separate sources for monochrome
stereo, Bayer color where present, and the 10 × 120 YUY2 IMU feed. The SDK
groups sources by physical USB parent. A reported speed of `0 Mbps` means
unknown. Video timestamps reflect host arrival and sequence numbers are
generated independently for each stream.

For factory identity, ROM calibration, manual gain and manual exposure, the
same composite device needs a **separate WinUSB interface**. The SDK locates
the FTDI Superspeed Video Bridge automatically. For a custom driver, set
`WINDWIZ_WINUSB_GUID` to the additional interface GUID including braces.
Automatic exposure depends on driver support. Raw capture can work without
WinUSB.

**Linux.** Check access to the camera's `/dev/video*` nodes for V4L2 capture
and the corresponding `/dev/bus/usb/` device for vendor controls. Node
numbers can change after reconnecting. Use the paths printed by the examples.

## Desktop viewer windwiz-cam-viewer

Use `windwiz-cam-viewer` to inspect stereo images, depth maps and 3D point clouds without writing code. After [building the viewer](#build-with-depth-and-the-viewer), run the command for your platform from the SDK root. On Windows, use the PowerShell session with OpenCV on `PATH`.

```powershell
.\build-full\bin\Release\windwiz-cam-viewer.exe
```

```bash
./build-full/bin/windwiz-cam-viewer
```

**Without a camera**, append `--demo` to explore the interface. **For live capture**, use the command above. If the camera ROM is unavailable, append `--profile ./profile.json` with a matching calibration file. Use `--lang en` or `--lang zh` to select the interface language.

1. Turn on **Stereo Module** and check that both images update in the **2D** view.
2. Turn on **Depth & Cloud**. Inspect the depth map in **2D**, then switch to **3D** to see the point cloud. Use **Depth Controls** to adjust stereo matching.
3. Turn on **Motion Module** for IMU data. Devices with a color interface also show **RGB Camera**.

**Record and replay.** In **Record & Playback (.wwc)**, click **Record**, then **Stop Recording** when finished. Enter the saved `.wwc` file path and click **Load Playback** to replay it. Snapshots and recordings go to the working directory by default. Append `--out-dir ./captures` at launch to use an existing output folder.

## Capture your first depth map

Close the viewer so the capture program can open the camera. Aim at a
well-lit object with visible texture, such as a printed box on a desk.
Run the command for your platform from the SDK folder.

```powershell
.\build-full\bin\Release\capture_depth.exe --out-prefix scene
```

```bash
./build-full/examples/capture_depth --out-prefix scene
```

Check the reported calibration source, point count (`points`) and processing
time (`latency_ms`). If the camera ROM is unavailable, append
`--profile ./profile.json` using a [matching calibration file](#calibration-and-device-identity).
Look for three files in the current directory.

- `scene_rect.pgm` contains the rectified pair.
- `scene_depth.pgm` is an 8-bit preview. Near objects are brighter. Invalid
  values and distances of 5 m or more appear black. Use `depth_m` in the
  [depth API](include/windwiz_cam/depth.hpp) for measurements in meters.
- `scene_cloud.ply` contains the point cloud.

To explore live depth in the desktop viewer, rerun the viewer command
without `--demo`. Add `--profile ./profile.json` if needed.

## Capture a stereo pair

Run the commands for your platform. Choose a new output filename to keep a
previous capture.

```powershell
.\build-full\bin\Release\capture_stereo.exe --frames 30 --pgm --out stereo.pgm
.\build-full\bin\Release\capture_all.exe
```

```bash
./build-full/examples/capture_stereo --frames 30 --pgm --out stereo.pgm
./build-full/examples/capture_all
```

**Check the image.** Open `stereo.pgm` in a PGM viewer. At the default
25 fps, each 640 × 800 monochrome image contains the left eye in rows
0–399 and the right eye in rows 400–799. `--frames 30` waits for up to 30
frames and saves **only the last one**. After ten seconds the program can
still save a frame if it received at least one. Omit `--pgm` and use
`--out stereo.raw` for exactly 512,000 bytes of headerless mono8 data.
The PGM file adds a header to that payload.

**Check concurrency.** Look for `CONCURRENT_OK`. The test requires at least
five stereo frames, 50 IMU samples and five RGB frames if RGB was detected.
It checks that stereo and IMU counts keep increasing after RGB stops.
On a stereo/IMU module the log shows `stereo_imu_only`.

| Program and sample arguments | What to check |
| --- | --- |
| `capture_imu --samples 200` | IMU samples independently of the image streams |
| `capture_rgb --width 960 --height 540 --frames 5 --format rgb24 --out color.ppm` | Color image on an RGB-equipped module |
| `capture_depth --out-prefix scene` | Rectified stereo, depth preview and point cloud. Requires depth support and calibration. |

## Calibration and device identity

Opening a device attempts to read factory calibration from ROM. Check
`dev.has_calibration()` before calling `dev.calibration()`. If ROM access is
unavailable, load a matching file with `dev.load_profile("profile.json")` or
pass `--profile ./profile.json` to `capture_stereo`, `capture_depth` or the viewer.

- `device_info::product_serial` identifies the factory unit. When available,
  the profile's `device_serial` must match it. Otherwise the SDK checks the
  USB serial (`device_info::serial`), which may be shared by multiple units.
  Verify the physical camera before using a profile in that case.
- `cam0` and `cam1` are the left and right eyes. Check `has_rgb` before using
  `cam2` calibration. Check `has_imu_extrinsic` and `has_timeshift_cam_imu`
  for the IMU transform and each camera's timing offset.
- `T_cam0_imu` maps IMU coordinates into the unrectified left camera frame.
  The timing convention is `timeshift_cam_imu = t_imu - t_cam`. A matching
  profile that omits these fields retains available values from ROM.
- `wwc::save_calibration_file` writes calibration JSON. Updating an existing
  file preserves unrelated fields such as `T_base_camera`.

## Application example

Install the depth-enabled build into a local prefix.

```powershell
cmake --install build-full --config Release --prefix "$PWD/sdk"
$env:Path = "$PWD\sdk\bin;$env:Path"
```

```bash
cmake --install build-full --prefix "$PWD/sdk"
export LD_LIBRARY_PATH="$PWD/sdk/lib:$PWD/sdk/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

Create `sample/CMakeLists.txt` under the SDK source directory.

```cmake
cmake_minimum_required(VERSION 3.16)
project(camera_sample LANGUAGES CXX)
find_package(windwiz_cam CONFIG REQUIRED)
add_executable(camera_sample main.cpp)
target_compile_features(camera_sample PRIVATE cxx_std_17)
target_link_libraries(camera_sample PRIVATE wwc::windwiz_cam)
```

Save this as `sample/main.cpp`. It lists stereo sources and waits up to
five seconds for a frame from the first camera.

```cpp
#include <windwiz_cam/windwiz_cam.hpp>
#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>

int main() {
    using namespace std::chrono_literals;
    try {
        wwc::context ctx;
        auto devices = ctx.query_devices();
        for (const auto& info : devices)
            std::cout << info.stereo_node << '\n';
        if (devices.empty()) {
            std::cerr << "No stereo camera found\n";
            return 1;
        }

        auto dev = ctx.open(devices.front());
        std::atomic<int> frames{0};
        auto stereo = dev.stereo();
        stereo.configure(wwc::stream_config{});
        stereo.start([&](const wwc::video_frame&) { ++frames; });

        const auto deadline = std::chrono::steady_clock::now() + 5s;
        while (frames.load() == 0 && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(10ms);
        stereo.stop();
        std::cout << "Stereo frames received: " << frames.load() << '\n';
        return frames.load() > 0 ? 0 : 2;
    } catch (const wwc::exception& e) {
        std::cerr << wwc::to_string(e.code()) << ": " << e.what() << '\n';
        return 1;
    }
}
```

Build from the SDK root in the same shell used for installation.

```powershell
cmake -S sample -B sample/build -G "Visual Studio 17 2022" -A x64 "-DCMAKE_PREFIX_PATH=$PWD/sdk"
cmake --build sample/build --config Release
.\sample\build\Release\camera_sample.exe
```

```bash
cmake -S sample -B sample/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$PWD/sdk"
cmake --build sample/build
./sample/build/camera_sample
```

Keep callbacks short. Treat `video_frame::data` as borrowed memory. To keep
a frame, copy `frame.bytes` bytes before the callback returns and preserve
the dimensions and stride. Copying the frame struct alone copies the pointer.
See [capture_stereo.cpp](examples/capture_stereo.cpp) for an example.
Stop the sensor before destroying any state captured by the callback.

For multiple cameras, select a `device_info` from `query_devices()` and pass
it to `ctx.open(info)`. For depth, link `wwc::windwiz_cam_depth` and see
[capture_depth.cpp](examples/capture_depth.cpp). To build static libraries,
configure the SDK with `-DWINDWIZ_CAM_BUILD_SHARED=OFF`.

## Troubleshooting

| Symptom | Next check |
| --- | --- |
| No devices or no frames | Close other capture apps, check permissions and try a direct USB 3.x port. Run `capture_stereo` before testing concurrency. |
| `CONCURRENT_FAIL` | Inspect the counts and deltas. Test the stalled stream separately and check each expected source is visible. |
| Raw video works but calibration is missing | Check the separate WinUSB interface or Linux USB device permissions. Try a matching profile. |
| `profile_mismatch` | Compare the profile with the factory serial printed by `capture_stereo`. A generic USB serial can identify several cameras. |
| A Windows application cannot load a DLL | Add the installed SDK `bin` directory and, for depth, the matching OpenCV runtime directory to `PATH`. |
| No output file despite a capture log | Check the destination directory exists and is writable. Pass an explicit `--out` path on Windows because the stereo example defaults to `/tmp/stereo.raw`. |

### Test factory calibration on hardware

Opt in to the read-only ROM test to verify factory identity and stereo
calibration without a JSON profile. On Windows run the following after the
depth-enabled build.

```powershell
cmake -S . -B build-full -DWINDWIZ_CAM_TEST_HARDWARE_ROM=ON
cmake --build build-full --config Release --parallel
ctest --test-dir build-full -C Release -L hardware -V
```

The option stays enabled in that build directory. Use `-LE hardware` to
exclude hardware tests or reconfigure with `-DWINDWIZ_CAM_TEST_HARDWARE_ROM=OFF`.

### Docker and further reading

```bash
docker compose build prod   # Build, test and stage the runtime image
docker compose run --rm dev # Open a development shell with the source mounted
```

For live capture, map the required host devices in [docker-compose.yml](docker-compose.yml).
The default configuration does not pass camera devices through.

- [Core API and data types](include/windwiz_cam/windwiz_cam.hpp)
- [Tests](tests/) and [capture examples](examples/)
