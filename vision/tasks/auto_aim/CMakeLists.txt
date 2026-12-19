cmake_minimum_required(VERSION 3.18)

add_subdirectory(planner/tinympc)

set(AUTO_AIM_SOURCES
    armor.cpp
    solver.cpp
    aimer.cpp
    target.cpp
    tracker.cpp
    voter.cpp
    shooter.cpp
    yolo.cpp
    yolos/yolo_trt.cpp
    tensorrt/frames.cpp
    tensorrt/preprocess.cpp
    tensorrt/trt_runner.cpp
    tensorrt/detection.cpp
    tensorrt/infantry_adapter.cpp
    tensorrt/gpu_letterbox.cu
    multithread/commandgener.cpp
    multithread/mt_detector.cpp
    planner/planner.cpp
)

if(SP_ENABLE_LEGACY_OPENVINO)
  find_package(OpenVINO REQUIRED COMPONENTS Runtime)
  list(APPEND AUTO_AIM_SOURCES
      classifier.cpp
      detector.cpp
      yolos/yolov5.cpp
      yolos/yolov8.cpp
      yolos/yolo11.cpp)
endif()

add_library(auto_aim OBJECT ${AUTO_AIM_SOURCES})

target_include_directories(auto_aim PUBLIC
  ${PROJECT_SOURCE_DIR}
  ${TENSORRT_INCLUDE_DIR}
  ${CUDAToolkit_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/tensorrt)

target_compile_options(auto_aim PRIVATE
  $<$<COMPILE_LANGUAGE:CXX>:-O3>
  $<$<COMPILE_LANGUAGE:CUDA>:-O3>)

target_link_libraries(auto_aim PUBLIC
  io
  tinympcstatic
  ${OpenCV_LIBS}
  fmt::fmt
  yaml-cpp
  CUDA::cudart
  ${TENSORRT_LIBRARY})

if(SP_ENABLE_LEGACY_OPENVINO)
  target_compile_definitions(auto_aim PUBLIC SP_ENABLE_LEGACY_OPENVINO=1)
  target_link_libraries(auto_aim PUBLIC openvino::runtime)
endif()
