project(tfliteexecuter)

set(LIBS
    stdc++
    rt
    m
    pthread
)

add_library(${PROJECT_NAME} SHARED
    tfliteexecuter.cpp
    tfliteexecuter.h
)

target_include_directories(${PROJECT_NAME} PUBLIC 
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# `clog` is only used by cpuinfo's logging and is not shipped as a separate
# archive in the x86_64 TFLite build that comes with this repository
# (vision/tflite/x64).  Link it only when the sysroot actually has it.
if(TARGET clog)
  list(APPEND HYWK_TFLITE_EXTRA clog)
endif()

target_link_libraries(${PROJECT_NAME} PRIVATE
    tensorflow-lite
    XNNPACK
    ruy
    pthreadpool
    cpuinfo
    ${HYWK_TFLITE_EXTRA}
    farmhash
    flatbuffers
    fft2d_fftsg
    fft2d_fftsg2d
    ${LIBS}
    Boost::filesystem
    ${CMAKE_DL_LIBS}
)

set_target_properties(${PROJECT_NAME} PROPERTIES CXX_STANDARD 17)
