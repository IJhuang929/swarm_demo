cmake_minimum_required(VERSION 3.8)
project(formation_cbf_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
find_package(OsqpEigen REQUIRED)

add_library(${PROJECT_NAME}
  src/laplacian_consensus.cpp
  src/cbf_qp_solver.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen OsqpEigen::OsqpEigen)

# Stage-0 standalone verification executable: reads a CSV of
# (t, leader_x, leader_y, leader_z) and prints follower setpoints +
# pairwise min-distance, no ROS involved at all.
add_executable(stage0_replay_test test/stage0_replay_test.cpp)
target_link_libraries(stage0_replay_test ${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} stage0_replay_test
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 OsqpEigen)

ament_package()
