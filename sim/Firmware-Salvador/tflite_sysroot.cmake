# TensorFlow Lite and dependencies from the sysroot only.
#
# The repository ships a self-contained x86_64 TFLite build under
# vision/tflite/x64 (libtensorflow-lite.a, XNNPACK, a monolithic libruy.a,
# flatbuffers, farmhash, fft2d, cpuinfo, pthreadpool).  The ARM sysroot this
# file used to describe had ruy split into per-kernel archives; both layouts
# are supported below.

include_directories(
    ${CMAKE_PREFIX_PATH}/include/tensorflow
    ${CMAKE_PREFIX_PATH}/include/tensorflow/lite
)

function(hywk_optional_static_lib target file)
  # Create an IMPORTED static target only when the archive exists in the
  # sysroot.  Some TFLite builds fold a dependency into libtensorflow-lite.a.
  if(NOT TARGET ${target} AND EXISTS "${file}")
    add_library(${target} STATIC IMPORTED)
    set_target_properties(${target} PROPERTIES IMPORTED_LOCATION "${file}")
  endif()
endfunction()

hywk_optional_static_lib(XNNPACK      ${CMAKE_PREFIX_PATH}/lib/libXNNPACK.a)
hywk_optional_static_lib(tensorflow-lite ${CMAKE_PREFIX_PATH}/lib/libtensorflow-lite.a)
hywk_optional_static_lib(pthreadpool  ${CMAKE_PREFIX_PATH}/lib/libpthreadpool.a)
hywk_optional_static_lib(cpuinfo      ${CMAKE_PREFIX_PATH}/lib/libcpuinfo.a)
hywk_optional_static_lib(flatbuffers  ${CMAKE_PREFIX_PATH}/lib/libflatbuffers.a)
hywk_optional_static_lib(farmhash     ${CMAKE_PREFIX_PATH}/lib/libfarmhash.a)
hywk_optional_static_lib(fft2d_fftsg  ${CMAKE_PREFIX_PATH}/lib/libfft2d_fftsg.a)
hywk_optional_static_lib(fft2d_fftsg2d ${CMAKE_PREFIX_PATH}/lib/libfft2d_fftsg2d.a)
hywk_optional_static_lib(clog         ${CMAKE_PREFIX_PATH}/lib/libclog.a)

if(NOT TARGET ruy)
  add_library(ruy INTERFACE IMPORTED)
  if(EXISTS "${CMAKE_PREFIX_PATH}/lib/libruy.a")
    target_link_libraries(ruy INTERFACE ${CMAKE_PREFIX_PATH}/lib/libruy.a)
  else()
    target_link_libraries(ruy INTERFACE
      -Wl,--start-group
      ${CMAKE_PREFIX_PATH}/lib/libruy_allocator.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_apply_multiplier.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_block_map.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_blocking_counter.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_context.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_context_get_ctx.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_cpuinfo.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_ctx.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_denormal.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_frontend.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_have_built_path_for_avx.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_have_built_path_for_avx2_fma.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_have_built_path_for_avx512.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_kernel_arm.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_kernel_avx.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_kernel_avx2_fma.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_kernel_avx512.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_pack_arm.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_pack_avx.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_pack_avx2_fma.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_pack_avx512.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_prepacked_cache.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_prepare_packed_matrices.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_system_aligned_alloc.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_thread_pool.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_trmul.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_tune.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_wait.a
      ${CMAKE_PREFIX_PATH}/lib/libruy_profiler_instrumentation.a
      -Wl,--end-group
    )
  endif()
endif()
