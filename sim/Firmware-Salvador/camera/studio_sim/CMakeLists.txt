cmake_minimum_required(VERSION 3.22)

project(camera_studio_sim)

add_library(${PROJECT_NAME} STATIC
    studio_sim_camera.cpp
    studio_sim_camera.h
)

target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(${PROJECT_NAME} PUBLIC
    camera_pub_sub
    sensor_pub_sub
    cam_pose
    fluxlog
    time
    ${CMAKE_DL_LIBS}
    rt
    pthread
)

target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_20)
