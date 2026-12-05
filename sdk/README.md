# Experimental X4 USB preview diagnostic

This command reads H.264 preview packets from the Insta360 Camera SDK, decodes the two square fisheye tiles and runs NAPA on each tile. Use it for short bench measurements on Linux. The deployed x4tags service uses UVC.

## Build the live helper

Obtain and extract the official Linux **Camera SDK** bundle for your machine (x86-64 or aarch64). The prototype used version 2.2.4. Keep the extracted bundle in place. CMake links the helper to its shared library and records the library directory in the build executable's runtime search path. The SDK is supplied separately by Insta360. [Camera SDK and downloads](https://github.com/Insta360Develop/Desktop-CameraSDK-Cpp)

From a source checkout or extracted source distribution, in your Python environment, run:

```sh
python -m pip install '.[sdk]'
cmake -S sdk -B build/sdk -DCAMERA_SDK_ROOT=/absolute/path/to/extracted/CameraSDK
cmake --build build/sdk
(cd build/sdk && ctest --output-on-failure)
```

The build needs a Linux C++ compiler and CMake 3.16 or newer. The bundle root must contain `include/camera/camera.h` and `lib/libCameraSDK.so`. Replay only needs the Python package with its `sdk` extra.

## Capture and replay

For live use, connect one USB-accessible X4 in **Control with Android** mode, with H.264 preview. The current account needs access to the camera's USB node. Changing the camera out of webcam mode interrupts UVC capture.

```sh
x4tags-sdk-preview --live-helper build/sdk/x4-live-packets --seconds 15 --record bench.x4packets
x4tags-sdk-preview --replay bench.x4packets
x4tags-sdk-preview --replay bench.x4packets --correct-reorder
```

Recording is optional. It writes original packets to a new file and refuses to overwrite an existing one. A failed run can leave an incomplete file. Each packet has three little-endian signed 64-bit fields (payload length, SDK timestamp, host monotonic arrival in ns), then one Annex B access unit. Replay also accepts a research capture directory with `stream-0.bin` and headerless `video-timestamps.csv` rows of stream index, SDK timestamp, byte count and host arrival in microseconds.

Stock decoding is the default. The optional correction changes the reorder declaration for a byte-matched SPS, checks the PPS and accepts I/P slices. It stops on an unknown header or slice. Compare replay frame counts and decoded luma SHA-256 between modes. The replacement bytes were verified on X4 captures using the [X3 SPS correction](https://github.com/specialist-ai/insta360_driver/blob/22641e241c18857f345fbbf8643592194beefb7f/include/insta360_camera/sps_patch.h).

The helper queues at most eight waiting packets, caps each at 8 MiB, and fails if the pipe stalls. The Python command bounds capture and shutdown time. Live latency percentiles cover the host callback through completion of detection on both tiles, excluding decoder flush. Measuring camera-side or optical latency requires a separate timed stimulus.
