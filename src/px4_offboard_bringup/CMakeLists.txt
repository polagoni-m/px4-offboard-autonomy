cmake_minimum_required(VERSION 3.16)
project(px4_offboard_bringup NONE)

find_package(ament_cmake REQUIRED)

# test/ is installed so the SITL smoke test can also run from an installed
# workspace (e.g. inside the Docker image) via `launch_test`.
install(DIRECTORY launch config worlds test DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_xmllint REQUIRED)
  ament_xmllint()

  # Headless SITL integration test (takeoff -> hover -> land). Needs a PX4
  # SITL build and the XRCE-DDS agent; it skips itself if they are missing.
  # Excluded from the default `colcon test` run with the "sitl" label filter
  # in CI's unit-test job; run explicitly with:
  #   colcon test --packages-select px4_offboard_bringup --ctest-args -L sitl
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_sitl_hover.py
    TARGET test_sitl_hover
    TIMEOUT 300
    LABELS sitl
  )
endif()

ament_package()
