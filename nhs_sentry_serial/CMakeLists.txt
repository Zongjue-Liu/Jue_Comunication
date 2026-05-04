  #声明Cmake的最低版本和包名，project即包名
  cmake_minimum_required(VERSION 3.8)
  project(nhs_sentry_serial)

  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
  endif()

  #找依赖，和package.xml里的一样，缺哪个就报错，缺了就安装，安装了就编译成功
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_geometry_msgs REQUIRED)
  find_package(ament_index_python REQUIRED)
  find_package(serial_driver REQUIRED)

  include_directories(include)

  #把这几个cpp编译成可执行节点，名字叫nhs_sentry_serial_node，src/main.cpp是入口文件，其他是功能文件
  add_executable(nhs_sentry_serial_node
    src/main.cpp
    src/protocol.cpp
    src/serial_port.cpp
    src/nhs_sentry_serial_node.cpp
  )

  #把依赖链接到这个节点上，编译时会自动找到这些库
  ament_target_dependencies(nhs_sentry_serial_node
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    tf2
    tf2_geometry_msgs
    serial_driver
  )

  #设置这个节点的头文件路径，编译时会自动找到这些路径
  target_include_directories(nhs_sentry_serial_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  #安装可执行节点，这样才能“ros2 run nhs_sentry_serial nhs_sentry_serial_node”
  install(TARGETS
    nhs_sentry_serial_node
    DESTINATION lib/${PROJECT_NAME}
  )

  #安装launch文件和config文件，这样才能“ros2 launch nhs_sentry_serial xxx.launch.py”
  install(DIRECTORY
    launch
    config
    DESTINATION share/${PROJECT_NAME}
  )

  ament_package()
