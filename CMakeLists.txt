cmake_minimum_required(VERSION 3.15)
project(sprayer_section_control_hil CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(MSVC)
  add_compile_options(/O2 /W4 /EHsc)
else()
  add_compile_options(-O3 -Wall -Wextra)
endif()

include_directories(include)

add_executable(sprayer_bench src/bench_main.cpp)
add_executable(sprayer_tests tests/cpp/test_main.cpp)

# Mowing coverage and boundary-validation profile (independent of the
# sprayer profile above; see README's "Mowing coverage and
# boundary-validation profile" section).
add_executable(mow_bench src/mow_bench_main.cpp)
add_executable(mow_boundary_sweep src/mow_boundary_sweep_main.cpp)
add_executable(mow_tests tests/cpp/test_mowing_main.cpp)

# Sanitizer variant, Linux/GCC only. The numbers and clean sanitizer run
# committed under docs/ come from this build; MSVC has /fsanitize=address
# but no UBSan, so the option is gated rather than silently doing something
# different on Windows.
option(ENABLE_SANITIZERS "Build the check suite with ASan and UBSan" OFF)
if(ENABLE_SANITIZERS)
  if(MSVC)
    message(FATAL_ERROR "ENABLE_SANITIZERS is for the GCC/Clang build; see README")
  endif()
  add_executable(sprayer_tests_asan tests/cpp/test_main.cpp)
  target_compile_options(sprayer_tests_asan PRIVATE -fsanitize=address,undefined
                         -fno-omit-frame-pointer -g -O1)
  target_link_options(sprayer_tests_asan PRIVATE -fsanitize=address,undefined)

  add_executable(mow_tests_asan tests/cpp/test_mowing_main.cpp)
  target_compile_options(mow_tests_asan PRIVATE -fsanitize=address,undefined
                         -fno-omit-frame-pointer -g -O1)
  target_link_options(mow_tests_asan PRIVATE -fsanitize=address,undefined)
endif()
