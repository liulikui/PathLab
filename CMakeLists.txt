cmake_minimum_required(VERSION 3.16)
include(cmake/revision.cmake)
project(PathLab VERSION 1.0.${pathlab_revision} LANGUAGES C CXX)
configure_file(cmake/version.h.in generated/pathlab/version.h @ONLY)

include(GNUInstallDirs)
include(CTest)
option(PATHLAB_BUILD_DEMO "Build the local demonstration worker" ON)
option(PATHLAB_BUILD_LAB "Build and install the interactive examples and test launcher" ON)

add_library(pathlab src/grid.cpp src/search.cpp src/incremental.cpp src/cpd.cpp src/contraction.cpp
    src/subgoal.cpp src/multi_agent.cpp src/navmesh.cpp src/hierarchy.cpp src/rts.cpp src/c_api.cpp src/memory.cpp)
add_library(PathLab::pathlab ALIAS pathlab)
target_compile_features(pathlab PUBLIC cxx_std_17)
target_include_directories(pathlab PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/generated>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
set_target_properties(pathlab PROPERTIES CXX_EXTENSIONS OFF WINDOWS_EXPORT_ALL_SYMBOLS ON)

if(PATHLAB_BUILD_DEMO)
    add_executable(pathlab_demo tools/demo.cpp tools/demo_main.cpp)
    target_link_libraries(pathlab_demo PRIVATE PathLab::pathlab)
endif()

if(PATHLAB_BUILD_LAB OR BUILD_TESTING)
    add_subdirectory(examples)
endif()

if(BUILD_TESTING)
    add_test(NAME pathlab_cpp COMMAND pathlab_lab --cpp-tests)
    add_test(NAME pathlab_c COMMAND pathlab_lab --c-tests)
endif()

if(PATHLAB_BUILD_LAB)
    install(TARGETS pathlab_lab RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

include(CMakePackageConfigHelpers)
write_basic_package_version_file(PathLabConfigVersion.cmake COMPATIBILITY SameMajorVersion)
install(TARGETS pathlab EXPORT PathLabTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/generated/pathlab/version.h" DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/pathlab)
install(FILES LICENSE DESTINATION ${CMAKE_INSTALL_DATAROOTDIR}/licenses/PathLab)
install(EXPORT PathLabTargets FILE PathLabConfig.cmake NAMESPACE PathLab::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/PathLab)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/PathLabConfigVersion.cmake"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/PathLab)
