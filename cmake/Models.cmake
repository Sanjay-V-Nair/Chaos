# ONNX Runtime and the two pose models, downloaded into the build tree and pinned by SHA-256.
# The weights are never committed: their commercial licence is an open question (spec §5).
include(FetchContent)

FetchContent_Declare(onnxruntime
  URL https://github.com/microsoft/onnxruntime/releases/download/v1.32.0/onnxruntime-osx-arm64-1.32.0.tgz
  URL_HASH SHA256=8ddca23f532b9d4fbb279ba9b08dab6c0ac94fdc9aec2eb44a1db7049216c043
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SOURCE_SUBDIR do-not-build)
FetchContent_Declare(rtmpose_model
  URL https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/rtmpose-m_simcc-body7_pt-body7-halpe26_700e-256x192-4d3e73dd_20230605.zip
  URL_HASH SHA256=55b81170e236040b59fc792ad0a8315301ac4c079a3bdb1095d838aad3088d18
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SOURCE_SUBDIR do-not-build)
FetchContent_Declare(yolox_model
  URL https://download.openmmlab.com/mmpose/v1/projects/rtmposev1/onnx_sdk/yolox_m_8xb8-300e_humanart-c2c7a14a.zip
  URL_HASH SHA256=a000224fd8ba283202bc62d4a5fcdfe353adb9f468777dbac1ea2ada2093adde
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  SOURCE_SUBDIR do-not-build)
FetchContent_MakeAvailable(onnxruntime rtmpose_model yolox_model)

add_library(onnxruntime::onnxruntime SHARED IMPORTED GLOBAL)
set_target_properties(onnxruntime::onnxruntime PROPERTIES
  IMPORTED_LOCATION ${onnxruntime_SOURCE_DIR}/lib/libonnxruntime.1.32.0.dylib
  INTERFACE_INCLUDE_DIRECTORIES ${onnxruntime_SOURCE_DIR}/include)
set_property(TARGET onnxruntime::onnxruntime PROPERTY INTERFACE_SYSTEM_INCLUDE_DIRECTORIES ${onnxruntime_SOURCE_DIR}/include)

file(GLOB_RECURSE _rtm ${rtmpose_model_SOURCE_DIR}/end2end.onnx ${rtmpose_model_SOURCE_DIR}/*/end2end.onnx)
file(GLOB_RECURSE _yolox ${yolox_model_SOURCE_DIR}/end2end.onnx ${yolox_model_SOURCE_DIR}/*/end2end.onnx)
file(GLOB_RECURSE _demo ${yolox_model_SOURCE_DIR}/output_pytorch.jpg)
list(GET _rtm 0 CHAOS_RTMPOSE_ONNX)
list(GET _yolox 0 CHAOS_YOLOX_ONNX)
list(GET _demo 0 CHAOS_DEMO_IMAGE)  # 218×346, one skier, full body
