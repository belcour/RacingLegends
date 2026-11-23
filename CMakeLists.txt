cmake_minimum_required(VERSION 3.20)
project(gpl-linux C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter)

add_library(gplcore STATIC
  src/core/fs.c
  src/assets/piff.c
  src/assets/bitmap.c
  src/assets/dat.c
)
target_include_directories(gplcore PUBLIC src)

add_executable(gpltool tools-src/gpltool.c)
target_link_libraries(gpltool PRIVATE gplcore m)
