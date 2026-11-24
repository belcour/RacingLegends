cmake_minimum_required(VERSION 3.20)
project(gpl-linux C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter)
add_compile_definitions(_GNU_SOURCE)

find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL3 REQUIRED IMPORTED_TARGET sdl3)
find_package(Vulkan REQUIRED)
find_program(GLSLC glslc REQUIRED)

# Core library: file system, asset formats, scene traversal.
add_library(gplcore STATIC
  src/core/fs.c
  src/assets/piff.c
  src/assets/bitmap.c
  src/assets/dat.c
  src/assets/obj3d.c
  src/assets/library.c
  src/scene/objdraw.c
  src/scene/trackdraw.c
  src/third_party/stb_impl.c
)
target_include_directories(gplcore PUBLIC src)
target_link_libraries(gplcore PUBLIC m)
set_source_files_properties(src/third_party/stb_impl.c PROPERTIES COMPILE_OPTIONS "-w")

# Shaders -> SPIR-V as C initializer lists, included by the renderer.
set(SHADER_OUT ${CMAKE_BINARY_DIR}/shaders)
file(MAKE_DIRECTORY ${SHADER_OUT})
set(SHADER_INCS)
set(SHADER_HEADERS ${CMAKE_SOURCE_DIR}/shaders/common.glsl ${CMAKE_SOURCE_DIR}/shaders/gbuffer.glsl
    ${CMAKE_SOURCE_DIR}/shaders/gbuffer_layout.h ${CMAKE_SOURCE_DIR}/shaders/sky.glsl)
foreach(sh geom.vert vis.frag forward.frag resolve.comp deferred.comp sky.comp fullscreen.vert composite.frag)
  add_custom_command(
    OUTPUT ${SHADER_OUT}/${sh}.inc
    COMMAND ${GLSLC} --target-env=vulkan1.3 -O -mfmt=c -I ${CMAKE_SOURCE_DIR}/shaders
            -o ${SHADER_OUT}/${sh}.inc ${CMAKE_SOURCE_DIR}/shaders/${sh}
    DEPENDS ${CMAKE_SOURCE_DIR}/shaders/${sh} ${SHADER_HEADERS}
    COMMENT "glslc ${sh}")
  list(APPEND SHADER_INCS ${SHADER_OUT}/${sh}.inc)
endforeach()
add_custom_target(shaders DEPENDS ${SHADER_INCS})

# Vulkan renderer.
add_library(gplrender STATIC src/render/vkr.c)
add_dependencies(gplrender shaders)
target_include_directories(gplrender PRIVATE ${SHADER_OUT} ${CMAKE_SOURCE_DIR}/shaders)
target_link_libraries(gplrender PUBLIC gplcore PkgConfig::SDL3 Vulkan::Vulkan)

add_executable(gpltool tools-src/gpltool.c)
target_link_libraries(gpltool PRIVATE gplcore)

add_executable(gplview tools-src/gplview.c)
target_link_libraries(gplview PRIVATE gplrender)

# Drive a car: Vulkan front end + the 32-bit simulation process (build/sim32/gplsim).
add_executable(gpldrive tools-src/gpldrive.c)
pkg_check_modules(SDL3_TTF REQUIRED IMPORTED_TARGET sdl3-ttf)
target_link_libraries(gpldrive PRIVATE gplrender PkgConfig::SDL3_TTF)
