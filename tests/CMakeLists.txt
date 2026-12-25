include(Catch)
add_executable(chaos_tests
  core/test_error.cpp
  core/test_file_io.cpp
  core/test_hash.cpp
  core/test_math.cpp
  core/test_log.cpp
  codec/test_container_write.cpp
  codec/test_container_read.cpp
  codec/test_quantize.cpp
  codec/test_error_metric.cpp
  codec/test_clip_codec.cpp
  codec/test_bvh.cpp
  codec/test_asf_amc.cpp
  rig/test_fbx_import.cpp
  rig/test_rig_mesh.cpp
  rig/test_texture_find.cpp
  command/test_command_stack.cpp)
target_link_libraries(chaos_tests PRIVATE chaos_core chaos_codec chaos_bvh chaos_rig_import chaos_command xxhash Catch2::Catch2WithMain)
target_compile_definitions(chaos_tests PRIVATE CHAOS_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/codec")

if(CHAOS_MEDIA)
  target_sources(chaos_tests PRIVATE
    media/test_ffmpeg_build.cpp
    media/synth_video.cpp
    media/test_video_decoder.cpp
    media/test_shot_cuts.cpp)
  target_sources(chaos_tests PRIVATE
    pose2d/test_preprocess.cpp
    pose2d/test_detections_io.cpp
    pose2d/test_subject_track.cpp
    solve/test_skeleton.cpp
    rig/test_hungarian.cpp
    rig/test_bone_map.cpp
    rig/test_retarget.cpp
    project/test_bake_rig.cpp
    solve/test_filter.cpp
    solve/synthetic_motion.cpp
    solve/test_learned_lift.cpp
    solve/test_rotations.cpp
    solve/test_contacts.cpp
    solve/test_foot_lock.cpp
    solve/test_solve_clip.cpp
    solve/test_camera.cpp
    solve/test_score.cpp
    solve/test_refine.cpp
    project/test_session.cpp
    project/test_project.cpp
    project/test_analyze.cpp
    project/test_score_session.cpp
    project/test_tune.cpp
    pose2d/test_pose_estimator.cpp
    body3d/test_gguf.cpp
    body3d/test_body_estimator.cpp)
  target_link_libraries(chaos_tests PRIVATE chaos_media chaos_pose2d chaos_solve chaos_rig chaos_project chaos_project_analyze chaos_body3d ffmpeg::avformat ffmpeg::avcodec ffmpeg::avutil)
  target_compile_definitions(chaos_tests PRIVATE
    CHAOS_YOLOX_ONNX="${CHAOS_YOLOX_ONNX}"
    CHAOS_RTMPOSE_ONNX="${CHAOS_RTMPOSE_ONNX}"
    CHAOS_DEMO_IMAGE="${CHAOS_DEMO_IMAGE}"
    CHAOS_SAM3DB_DIR="${CHAOS_SAM3DB_DIR}")
endif()

if(TARGET chaos_app_lib)
  target_sources(chaos_tests PRIVATE app/test_orbit_camera.cpp app/test_app_controller.cpp app/test_image_file.cpp app/test_mesh_renderer.cpp app/test_layout.cpp app/test_panels.cpp app/test_score_strip.cpp)
  target_link_libraries(chaos_tests PRIVATE chaos_app_lib)
endif()

catch_discover_tests(chaos_tests)

if(TARGET chaos_app AND CHAOS_MEDIA)
  # Headless bake of the demo image (one frame, one person), from a clean project folder.
  set(_bake_dir ${CMAKE_CURRENT_BINARY_DIR}/bake_demo_proj)
  set(_bake_out ${CMAKE_CURRENT_BINARY_DIR}/bake_demo.chaos)
  add_test(NAME bake_demo_clean COMMAND ${CMAKE_COMMAND} -E rm -rf ${_bake_dir} ${_bake_out})
  set_tests_properties(bake_demo_clean PROPERTIES FIXTURES_SETUP bake_demo)
  add_test(NAME bake_demo COMMAND chaos_app --bake ${CHAOS_DEMO_IMAGE} ${_bake_dir} ${_bake_out})
  set_tests_properties(bake_demo PROPERTIES FIXTURES_REQUIRED bake_demo PASS_REGULAR_EXPRESSION "frames: 1 joints: 22")
endif()

if(TARGET chaos_app)
  # Headless GPU probe: passes only if a Vulkan 1.3 device was created.
  add_test(NAME probe COMMAND chaos_app --probe)
  set_tests_properties(probe PROPERTIES PASS_REGULAR_EXPRESSION "device: .+")
endif()
