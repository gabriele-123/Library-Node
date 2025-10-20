cmake_minimum_required(VERSION 3.5)
project(ros2_library_interfaces)

# Trova i pacchetti necessari
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)  
find_package(geometry_msgs REQUIRED)
 
# Genera le interfacce
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/Float32cust.srv"
  "srv/Stringcust.srv"
  "srv/Vector3cust.srv"
  "msg/MovementExchange.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

# Installazione della cartella srv per far si che i file .srv siano visibili
install(
  DIRECTORY srv
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
