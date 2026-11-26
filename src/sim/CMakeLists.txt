# 32-bit simulation layer (built by the top-level project as an external project).
cmake_minimum_required(VERSION 3.20)
project(gplsim C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_EXTENSIONS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

add_compile_options(-m32 -fno-strict-aliasing -fwrapv -fno-pie)
add_link_options(-m32 -no-pie)

# Translated decompiler output: permissive, warnings off (they are expected).
add_library(simgen STATIC gen/sim_gen.c gen/stubs.c)
target_compile_options(simgen PRIVATE -fpermissive -w -O1)
target_include_directories(simgen PRIVATE . gen)

add_library(simrt STATIC
  gmem.c
  psys.c
  gcall.c
  runtime.c
  ${ROOT}/src/core/fs.c
  ${ROOT}/src/assets/dat.c
)
target_include_directories(simrt PUBLIC . gen ${ROOT}/src)
target_compile_options(simrt PRIVATE -Wall -Wno-unused-parameter)

file(GLOB FIX_SOURCES fix/*.c)
add_library(simfix STATIC ${FIX_SOURCES} fix/empty.c)
target_compile_options(simfix PRIVATE -fpermissive -Wall -Wno-unused-parameter)
target_include_directories(simfix PRIVATE . gen ${ROOT}/src)

# Clean simulation (src/race), built 32-bit so the differential tests can call it next to the
# translated original (gplsim diff <name>).
file(GLOB RACE_SOURCES CONFIGURE_DEPENDS ${ROOT}/src/race/*.c)
add_library(simrace STATIC ${RACE_SOURCES})
target_include_directories(simrace PUBLIC ${ROOT}/src)
target_compile_options(simrace PRIVATE -Wall -Wextra -Wno-unused-parameter)

file(GLOB DIFF_SOURCES CONFIGURE_DEPENDS diff/*.c)
add_executable(gplsim main.c ${DIFF_SOURCES})
target_include_directories(gplsim PRIVATE . gen ${ROOT}/src)
target_link_libraries(gplsim PRIVATE -Wl,--start-group simgen simfix simrt simrace -Wl,--end-group m)
