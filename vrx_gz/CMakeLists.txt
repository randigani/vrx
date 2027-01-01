cmake_minimum_required(VERSION 3.10.2 FATAL_ERROR)

project(vrx_gz)

include(CheckCXXCompilerFlag)
CHECK_CXX_COMPILER_FLAG("-std=c++17" COMPILER_SUPPORTS_CXX17)
if(COMPILER_SUPPORTS_CXX17)
    add_compile_options(-std=c++17)
else()
    message(FATAL_ERROR "The compiler ${CMAKE_CXX_COMPILER} has no C++17 support. Please use a different C++ compiler.")
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

find_package(gz-sim REQUIRED)

find_package(gz-common REQUIRED COMPONENTS graphics)
find_package(gz-fuel_tools REQUIRED)
find_package(gz-math REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS loader register)
find_package(gz-rendering REQUIRED)
find_package(gz-sensors REQUIRED)
find_package(gz-utils REQUIRED)
find_package(sdformat REQUIRED)

find_package(std_msgs REQUIRED)

find_package(Eigen3 REQUIRED)

#============================================================================
# Hooks
ament_environment_hooks("hooks/resource_paths.dsv.in")
ament_environment_hooks("hooks/resource_paths.sh")

#============================================================================

# Waves
add_library(Waves SHARED
  src/Wavefield.cc
)
target_link_libraries(Waves PUBLIC
  gz-common::gz-common
  gz-sim::core
  gz-math::gz-math
  Eigen3::Eigen
)
install(
  TARGETS Waves
  DESTINATION lib)

# Buoyancy
add_library(PolyhedraBuoyancyDrag SHARED
  src/PolyhedraBuoyancyDrag.cc
  src/PolyhedronVolume.cc
  src/ShapeVolume.cc
)
target_link_libraries(PolyhedraBuoyancyDrag PUBLIC
  gz-common::gz-common
  gz-sim::core
  gz-math::gz-math
  Waves
)
install(
  TARGETS PolyhedraBuoyancyDrag
  DESTINATION lib)


# Base scoring plugin
add_library(ScoringPlugin SHARED
  src/ScoringPlugin.cc
)
target_link_libraries(ScoringPlugin PUBLIC
  gz-common::gz-common
  gz-sim::core
  gz-math::gz-math
)
install(
  TARGETS ScoringPlugin
  DESTINATION lib)

# Stationkeeping scoring plugin
add_library(StationkeepingScoringPlugin SHARED
  src/StationkeepingScoringPlugin.cc
  src/WaypointMarkers.cc
)
target_link_libraries(StationkeepingScoringPlugin PUBLIC
  gz-common::gz-common
  gz-sim::core
  gz-math::gz-math
  ScoringPlugin
)
install(
  TARGETS StationkeepingScoringPlugin
  DESTINATION lib)

# Wayfinding scoring plugin
add_library(WayfindingScoringPlugin SHARED
  src/WayfindingScoringPlugin.cc
  src/WaypointMarkers
)
target_link_libraries(WayfindingScoringPlugin PUBLIC
  gz-common::gz-common
  gz-sim::core
  gz-math::gz-math
  ScoringPlugin
)
install(
  TARGETS WayfindingScoringPlugin
  DESTINATION lib)

# Acoustic perception scoring plugin
add_library(AcousticPerceptionScoringPlugin SHARED
  src/AcousticPerceptionScoringPlugin.cc
  src/WaypointMarkers
)
target_link_libraries(AcousticPerceptionScoringPlugin PUBLIC
  gz-common::gz-common
  gz-sim::core
  gz-math::gz-math
  ScoringPlugin
)
install(
  TARGETS AcousticPerceptionScoringPlugin
  DESTINATION lib)

# AcousticTracking scoring plugin
add_library(AcousticTrackingScoringPlugin SHARED
  src/AcousticTrackingScoringPlugin.cc
  src/WaypointMarkers
)
target_link_libraries(AcousticTrackingScoringPlugin PUBLIC
  gz-common::gz-common
  gz-sim::core
  gz-math::gz-math
  ScoringPlugin
)
install(
  TARGETS AcousticTrackingScoringPlugin
  DESTINATION lib)

# Plugins
list(APPEND VRX_GZ_PLUGINS
  AcousticPingerPlugin
  BallShooterPlugin
  LightBuoyPlugin
  RandomLightBuoyPlugin
  FieldLightBuoyPlugin
  NavigationScoringPlugin
  GymkhanaScoringPlugin
  PerceptionScoringPlugin
  PlacardPlugin
  PublisherPlugin
  ScanDockScoringPlugin
  SimpleHydrodynamics
  Surface
  USVWind
  WaveVisual
  WildlifeScoringPlugin
)

foreach(PLUGIN ${VRX_GZ_PLUGINS})
  add_library(${PLUGIN} SHARED src/${PLUGIN}.cc)
  target_link_libraries(${PLUGIN} PUBLIC
    gz-sim::core
    gz-plugin::gz-plugin
    gz-rendering::gz-rendering
    gz-sensors::gz-sensors
    gz-utils::gz-utils
    ScoringPlugin
    Waves
    Eigen3::Eigen
  )
endforeach()

install(
  TARGETS ${VRX_GZ_PLUGINS}
  DESTINATION lib)

ament_python_install_package(
  vrx_gz
  PACKAGE_DIR src/vrx_gz
)

#============================================================================
# Resources
install(DIRECTORY
  config
  launch
  models
  worlds
  DESTINATION share/${PROJECT_NAME})

ament_package()
