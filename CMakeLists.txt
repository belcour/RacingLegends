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

# Clean, portable simulation (docs/SIM_DESIGN.md). No SDL/Vulkan; also built into the i386
# oracle harness (src/sim) for differential tests.
file(GLOB GPLRACE_SOURCES CONFIGURE_DEPENDS src/race/*.c)
add_library(gplrace STATIC ${GPLRACE_SOURCES})
target_link_libraries(gplrace PUBLIC gplcore)

# Sessions: network messages/transports (src/net) and the host/client of a race with remote
# cars and AI (src/game). Headless like gplrace.
file(GLOB GPLGAME_SOURCES CONFIGURE_DEPENDS src/net/*.c src/game/*.c)
add_library(gplgame STATIC ${GPLGAME_SOURCES})
target_link_libraries(gplgame PUBLIC gplrace)

# Tests: one executable per tests/**/test_*.c. Tests needing game data read GPL_DIR and exit
# with 77 (skipped) when it is not set.
enable_testing()
file(GLOB_RECURSE GPL_TESTS CONFIGURE_DEPENDS tests/test_*.c)
foreach(src ${GPL_TESTS})
  get_filename_component(name ${src} NAME_WE)
  add_executable(${name} ${src})
  target_include_directories(${name} PRIVATE tests)
  target_link_libraries(${name} PRIVATE gplgame)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES SKIP_RETURN_CODE 77)
endforeach()

# Shaders -> SPIR-V as C initializer lists, included by the renderer.
set(SHADER_OUT ${CMAKE_BINARY_DIR}/shaders)
file(MAKE_DIRECTORY ${SHADER_OUT})
set(SHADER_INCS)
set(SHADER_HEADERS ${CMAKE_SOURCE_DIR}/shaders/common.glsl ${CMAKE_SOURCE_DIR}/shaders/gbuffer.glsl
    ${CMAKE_SOURCE_DIR}/shaders/gbuffer_layout.h ${CMAKE_SOURCE_DIR}/shaders/sky.glsl
    ${CMAKE_SOURCE_DIR}/shaders/raytrace.glsl)
# glsl_shader(<output name> <source> [defines...]): one SPIR-V variant
function(glsl_shader name src)
  set(defs)
  foreach(d ${ARGN})
    list(APPEND defs -D${d})
  endforeach()
  add_custom_command(
    OUTPUT ${SHADER_OUT}/${name}.inc
    COMMAND ${GLSLC} --target-env=vulkan1.3 -O -mfmt=c -I ${CMAKE_SOURCE_DIR}/shaders ${defs}
            -o ${SHADER_OUT}/${name}.inc ${CMAKE_SOURCE_DIR}/shaders/${src}
    DEPENDS ${CMAKE_SOURCE_DIR}/shaders/${src} ${SHADER_HEADERS}
    COMMENT "glslc ${name}")
  set(SHADER_INCS ${SHADER_INCS} ${SHADER_OUT}/${name}.inc PARENT_SCOPE)
endfunction()
foreach(sh geom.vert vis.frag forward.frag resolve.comp deferred.comp sky.comp sky_dist.comp
           fullscreen.vert composite.frag)
  glsl_shader(${sh} ${sh})
endforeach()
# ray-traced lighting variants (VK_KHR_ray_query), used when the device supports them
glsl_shader(deferred_rt.comp deferred.comp USE_RT)
glsl_shader(forward_rt.frag forward.frag USE_RT)
add_custom_target(shaders DEPENDS ${SHADER_INCS})

# Vulkan renderer.
add_library(gplrender STATIC src/render/vkr.c)
add_dependencies(gplrender shaders)
target_include_directories(gplrender PRIVATE ${SHADER_OUT} ${CMAKE_SOURCE_DIR}/shaders)
target_link_libraries(gplrender PUBLIC gplcore PkgConfig::SDL3 Vulkan::Vulkan)

add_executable(gpltool tools-src/gpltool.c)
target_link_libraries(gpltool PRIVATE gplcore)

# Headless clean-simulation runner (flat plane, scripted driver).
add_executable(gplcar tools-src/gplcar.c)
target_link_libraries(gplcar PRIVATE gplrace)

add_executable(gplview tools-src/gplview.c)
target_link_libraries(gplview PRIVATE gplrender)

# Drive a car: Vulkan front end + the clean gplrace engine (--bootstrap: the 32-bit gplsim).
add_executable(gpldrive tools-src/gpldrive.c)
pkg_check_modules(SDL3_TTF REQUIRED IMPORTED_TARGET sdl3-ttf)
target_link_libraries(gpldrive PRIVATE gplrender gplgame PkgConfig::SDL3_TTF)
