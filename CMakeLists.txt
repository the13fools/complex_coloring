cmake_minimum_required(VERSION 3.24)
project(HCSSiM_StarterKit C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)
endif()

set(CMAKE_EXPORT_NO_PACKAGE_REGISTRY ON)
set(CMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY ON)
set(CMAKE_FIND_PACKAGE_NO_SYSTEM_PACKAGE_REGISTRY ON)
set(EIGEN_BUILD_PKGCONFIG OFF)
set(EIGEN_LEAVE_TEST_IN_ALL_TARGET OFF)
set(EIGEN_BUILD_TESTING OFF)


include(FetchContent)

# --- Eigen3 ---
FetchContent_Declare(
    eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG        3.4.0
)
FetchContent_MakeAvailable(eigen)

# --- Polyscope ---
FetchContent_Declare(
    polyscope
    GIT_REPOSITORY https://github.com/nmwsharp/polyscope.git
    GIT_TAG        master
)
FetchContent_MakeAvailable(polyscope)

# --- TinyAD ---
FetchContent_Declare(
    tinyad
    GIT_REPOSITORY https://github.com/patr-schm/TinyAD.git
    GIT_TAG        main
)
FetchContent_MakeAvailable(tinyad)

# Core Helper Library
add_library(core_helpers INTERFACE)
target_include_directories(core_helpers INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/core)
target_link_libraries(core_helpers INTERFACE Eigen3::Eigen polyscope TinyAD)

# Include all tutorials
add_subdirectory(tutorials/101_InnerProduct)
add_subdirectory(tutorials/102_Graph_Visualization)
add_subdirectory(tutorials/103_TinyAD_Optimization)
add_subdirectory(tutorials/104_ContinuousGraphColoring)
