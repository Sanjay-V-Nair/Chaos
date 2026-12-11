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

# SAM 3D Body (per-frame 3D body, spec §8.3), ONNX export by AmmarkoV/SAM3DBody-cpp. About 6.5 GB on disk, so it is
# cached once per checkout in .models/ (git-ignored) instead of per build tree. SAM Licence: non-commercial use
# accepted by the owner on 2026-12-11.
set(_sam_url https://huggingface.co/AmmarkoV/SAM3DBody-cpp-onnx-models/resolve/main)
set(CHAOS_SAM3DB_CACHE ${PROJECT_SOURCE_DIR}/.models/sam3db)
set(CHAOS_SAM3DB_DIR ${CHAOS_SAM3DB_CACHE}/onnx)
function(_chaos_sam_fetch name sha)
  if(NOT EXISTS ${CHAOS_SAM3DB_CACHE}/${name})
    message(STATUS "Downloading SAM 3D Body ${name}")
    file(DOWNLOAD ${_sam_url}/${name}?download=true ${CHAOS_SAM3DB_CACHE}/${name}
         EXPECTED_HASH SHA256=${sha} SHOW_PROGRESS)
  endif()
endfunction()
_chaos_sam_fetch(SAM3DBody-cpp-onnx-models.zip cffaa7be5b75c12d98e8a812deac6af5f6cbe09302436978ecd407deae640c6a)
_chaos_sam_fetch(backbone_fp32.onnx 9be9d7247020f63cf038b3c1e5b87ba5d75c40b3ab1dc328244a7a0540e51f5b)
_chaos_sam_fetch(backbone_fp32.onnx.data f1ba0ccc5e0b4bb9a1e61521aa66e9be659dfef524630f5935cc2c6d899d1f9f)
_chaos_sam_fetch(decoder_fp16.onnx c37e6b7c7328c89d69e67900d734a98ec600ff66c5f0757a434a127b646bf167)
_chaos_sam_fetch(decoder_fp16.onnx.data ceee2cc6313dac633858b4580f072b431d196efcdd6e3edf1e795bbe9eab9418)
if(NOT EXISTS ${CHAOS_SAM3DB_DIR}/body_model.lbs)
  # Only the small files the engine uses; the bf16 (CUDA-only) graphs, their data, YOLO and correctives are skipped.
  file(ARCHIVE_EXTRACT INPUT ${CHAOS_SAM3DB_CACHE}/SAM3DBody-cpp-onnx-models.zip DESTINATION ${CHAOS_SAM3DB_CACHE}
       PATTERNS onnx/pipeline.gguf onnx/body_model.lbs onnx/keypoint_mapping.bin)
endif()
foreach(_f backbone_fp32.onnx backbone_fp32.onnx.data decoder_fp16.onnx decoder_fp16.onnx.data)
  file(COPY_FILE ${CHAOS_SAM3DB_CACHE}/${_f} ${CHAOS_SAM3DB_DIR}/${_f} ONLY_IF_DIFFERENT)
endforeach()
