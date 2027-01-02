cmake_minimum_required(VERSION 3.16)
project(drone_fts CXX)

# fts_core es el código del microcontrolador del FTS (IDAL B): sin dependencias, sin memoria dinámica, sin coma flotante
# ni excepciones. Se compila también con CMake puro, sin ROS, para medir la cobertura (DRONE_FTS_COVERAGE=ON).
# Lo demás es del companion (fts_monitor), de tierra (drone_fts_config) o de la simulación (fts_sim).

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(DRONE_FTS_COVERAGE "Instrumentar para cobertura" OFF)
set(WARNINGS -Wall -Wextra -Wpedantic -Werror -Wshadow)

find_package(ament_cmake QUIET)

add_library(fts_core STATIC src/crc.cpp src/crsf.cpp src/volume.cpp src/fts_logic.cpp src/status_frame.cpp)
target_include_directories(fts_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(fts_core PRIVATE ${WARNINGS} -Wconversion -Wsign-conversion -Wdouble-promotion -fno-exceptions -fno-rtti)
if(DRONE_FTS_COVERAGE)
  target_compile_options(fts_core PRIVATE --coverage -O0)
  target_link_options(fts_core PUBLIC --coverage)
endif()

add_library(fts_assessment STATIC src/assessment.cpp)
target_link_libraries(fts_assessment PUBLIC fts_core)
target_compile_options(fts_assessment PRIVATE ${WARNINGS} -Wconversion)

add_executable(fts_sim tools/fts_sim.cpp)
target_link_libraries(fts_sim fts_core)
target_compile_options(fts_sim PRIVATE ${WARNINGS})

if(ament_cmake_FOUND)
  find_package(rclcpp REQUIRED)
  find_package(drone_interfaces REQUIRED)
  find_package(drone_core REQUIRED)

  add_executable(drone_fts_config tools/fts_config.cpp)
  target_link_libraries(drone_fts_config fts_core drone_core::drone_core)
  target_compile_options(drone_fts_config PRIVATE ${WARNINGS})

  add_executable(fts_monitor src/fts_monitor_node.cpp)
  target_link_libraries(fts_monitor fts_assessment rclcpp::rclcpp ${drone_interfaces_TARGETS})
  target_compile_options(fts_monitor PRIVATE ${WARNINGS})

  install(TARGETS fts_sim drone_fts_config fts_monitor DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(drone_fts_test test/drone_fts_test.cpp)
    target_link_libraries(drone_fts_test fts_assessment)
    # El volumen que escribe drone_core lo lee el FTS: misma interfaz, código distinto
    ament_add_gtest(volume_match_test test/volume_match_test.cpp
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/..)
    target_link_libraries(volume_match_test fts_core drone_core::drone_core)
  endif()
  ament_package()
else()
  find_package(GTest REQUIRED)
  enable_testing()
  add_executable(drone_fts_test test/drone_fts_test.cpp)
  target_link_libraries(drone_fts_test fts_assessment GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(drone_fts_test)
endif()
