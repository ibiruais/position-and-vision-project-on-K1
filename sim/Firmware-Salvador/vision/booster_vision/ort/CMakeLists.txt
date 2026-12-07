cmake_minimum_required(VERSION 3.22)

project(ort_detect LANGUAGES CXX)

find_package(OpenCV REQUIRED)

add_library(ort_detect
    impl.h
    impl.cpp
)

target_include_directories(ort_detect PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_PREFIX_PATH}/include
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(ort_detect PUBLIC
    vision_pub_sub
    loguru
    time
    real_time
    ${OpenCV_LIBS}
    ${CMAKE_PREFIX_PATH}/lib/libonnxruntime.so
    ${CMAKE_DL_LIBS}
)

set_target_properties(ort_detect PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(ort_detect PRIVATE cxx_std_20)

# Offline equivalence tool (see sim/tools/det_compare.py).
add_executable(ort_det_check det_check.cpp)
target_link_libraries(ort_det_check PRIVATE ort_detect real_time loguru ${OpenCV_LIBS})
target_compile_features(ort_det_check PRIVATE cxx_std_20)
