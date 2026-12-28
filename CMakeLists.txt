cmake_minimum_required(VERSION 3.16)
project(CameraCalibrationTool LANGUAGES CXX)

option(BUILD_GUI "Build the Qt desktop application" ON)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc calib3d imgcodecs)
add_library(calibration_core
    src/calibration/calibration_utils.cpp
    src/calibration/corner_detector.cpp
    src/calibration/coverage_analyzer.cpp
    src/calibration/fisheye_calibrator.cpp
    src/calibration/image_io.cpp
    src/calibration/outlier_detector.cpp
    src/calibration/pinhole_calibrator.cpp
    src/calibration/result_exporter.cpp)
target_compile_features(calibration_core PUBLIC cxx_std_17)
target_include_directories(calibration_core PUBLIC src/calibration ${OpenCV_INCLUDE_DIRS})
target_link_libraries(calibration_core PUBLIC ${OpenCV_LIBS})

add_executable(fish src/cli/fisheye_main.cpp)
add_executable(pinhole_detect src/cli/pinhole_main.cpp)
add_executable(pinhole_experiment experiments/pinhole_experiment.cpp)
foreach(target fish pinhole_detect pinhole_experiment)
    target_link_libraries(${target} PRIVATE calibration_core)
endforeach()

if(BUILD_GUI)
    find_package(Qt6 REQUIRED COMPONENTS Widgets)
    add_library(calibration_window STATIC src/gui/window.cpp)
    target_include_directories(calibration_window PUBLIC src/gui)
    target_link_libraries(calibration_window PUBLIC calibration_core Qt6::Widgets)
    add_executable(calibrator src/gui/main.cpp)
    target_link_libraries(calibrator PRIVATE calibration_window)
endif()

include(CTest)
if(BUILD_TESTING)
    foreach(model pinhole fisheye)
        add_executable(${model}_test tests/${model}_test.cpp)
        target_link_libraries(${model}_test PRIVATE calibration_core)
    endforeach()
    add_test(NAME pinhole_calibration COMMAND pinhole_test)
    add_test(NAME fisheye_calibration COMMAND fisheye_test
        "${CMAKE_CURRENT_SOURCE_DIR}/examples/fisheye/extended_56/result.json")
    if(BUILD_GUI)
        add_executable(smoke tests/gui_smoke.cpp)
        target_link_libraries(smoke PRIVATE calibration_window)
        add_test(NAME gui_smoke COMMAND smoke)
        set_tests_properties(gui_smoke PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
    endif()
endif()
