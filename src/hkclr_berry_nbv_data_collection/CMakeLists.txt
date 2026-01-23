cmake_minimum_required(VERSION 3.8)
project(hkclr_berry_nbv_data_collection)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(ament_cmake_pytest REQUIRED)



generate_parameter_module(teleop_parameters
 ${PROJECT_NAME}/teleop_param.yaml
)
install(DIRECTORY
  launch
  config

  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  test/joystick_testnode.py
  DESTINATION lib/${PROJECT_NAME}
)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
ament_python_install_package(modules)
ament_python_install_package(${PROJECT_NAME})

ament_package()
