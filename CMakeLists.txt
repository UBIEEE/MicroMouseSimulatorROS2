cmake_minimum_required(VERSION 3.25)

if("${CMAKE_SOURCE_DIR}" STREQUAL "${CMAKE_BINARY_DIR}")
    message(FATAL_ERROR "In-source builds are not allowed, use a build directory (e.g. cmake --preset release).")
endif()

project(micromouse-simulator LANGUAGES C CXX)

if(APPLE)
    enable_language(OBJC) # GLFW and nativefiledialog-extended
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(MMS_BUILD_SIMULATOR "Build the simulator (requires ROS 2)" ON)
option(MMS_BUILD_TESTS "Build the tests" ON)

### Third-party libraries ###

# Downloaded at configure time, at fixed versions. To use a local copy instead (e.g. to build offline), set
# FETCHCONTENT_SOURCE_DIR_<NAME> to its path, e.g. -DFETCHCONTENT_SOURCE_DIR_IMGUI=/path/to/imgui.
include(FetchContent)
if(POLICY CMP0168)
    cmake_policy(SET CMP0168 NEW) # Download directly instead of through a sub-build (faster), on CMake 3.30+.
endif()

# Fetch a library (the arguments after the name are FetchContent_Declare's), and include its CMakeLists.txt if it has
# one. Its targets are only built when something uses them, and its headers don't produce warnings.
function(mms_fetch NAME)
    FetchContent_Declare(${NAME} ${ARGN} SYSTEM)
    FetchContent_MakeAvailable(${NAME})

    if(EXISTS "${${NAME}_SOURCE_DIR}/CMakeLists.txt")
        set_property(DIRECTORY "${${NAME}_SOURCE_DIR}" PROPERTY EXCLUDE_FROM_ALL TRUE)
    endif()
    set(${NAME}_SOURCE_DIR "${${NAME}_SOURCE_DIR}" PARENT_SCOPE)
endfunction()

# Third-party libraries are built in, statically. Let option() in their CMakeLists.txt see this.
set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
set(BUILD_SHARED_LIBS OFF)

function(mms_set_warnings TARGET)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${TARGET} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

### yaml-cpp ###

set(YAML_CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
set(YAML_CPP_BUILD_CONTRIB OFF CACHE BOOL "" FORCE)
set(YAML_CPP_INSTALL OFF CACHE BOOL "" FORCE)
set(YAML_CPP_FORMAT_SOURCE OFF CACHE BOOL "" FORCE)
set(YAML_BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
mms_fetch(yaml-cpp
    GIT_REPOSITORY https://github.com/jbeder/yaml-cpp.git
    GIT_TAG        yaml-cpp-0.9.0
    GIT_SHALLOW    TRUE
)

### Core: maze, configuration and simulation (no ROS or GUI) ###

add_library(mms-core STATIC
    src/core/config.cpp
    src/core/maze.cpp
    src/core/simulator.cpp
)
target_include_directories(mms-core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(mms-core PRIVATE yaml-cpp::yaml-cpp)
mms_set_warnings(mms-core)

### Simulator ###

if(MMS_BUILD_SIMULATOR)
    find_package(rclcpp REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(sensor_msgs REQUIRED)

    find_package(OpenGL REQUIRED)

    # Command-line options
    mms_fetch(cppoptionparser
        GIT_REPOSITORY https://github.com/petelilley/cppoptionparser.git
        GIT_TAG        67eee20ea1ca2cd91de10c813f2470b8a53d20ea # No release tags yet
    )

    # GLFW
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    mms_fetch(glfw
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG        3.5.1
        GIT_SHALLOW    TRUE
    )

    # Native file dialogs. On Linux, use the XDG desktop portal (D-Bus) instead of GTK by default.
    set(NFD_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(NFD_INSTALL OFF CACHE BOOL "" FORCE)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        set(NFD_PORTAL ON CACHE BOOL "Use xdg-desktop-portal instead of GTK")
    endif()
    mms_fetch(nfd
        GIT_REPOSITORY https://github.com/btzy/nativefiledialog-extended.git
        GIT_TAG        v1.4.1
        GIT_SHALLOW    TRUE
    )

    # Dear ImGui (docking branch), with the GLFW and OpenGL 3 backends.
    # A commit on the docking branch after v1.93.1-docking, for its macOS performance fixes to the GLFW backend
    # (ocornut/imgui#9646). It's downloaded as an archive, since cloning the whole repository for one commit is slow.
    set(IMGUI_COMMIT a3ba4366f29501e47f6e8096c244179eb66ff317)
    mms_fetch(imgui
        URL      https://github.com/ocornut/imgui/archive/${IMGUI_COMMIT}.tar.gz
        URL_HASH SHA256=581bdc3776bc2b13e3fefb8be8c756d03b45e1572018b4db70f3f4290f5539db
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    set(IMGUI_DIR "${imgui_SOURCE_DIR}")
    add_library(imgui STATIC
        "${IMGUI_DIR}/imgui.cpp"
        "${IMGUI_DIR}/imgui_draw.cpp"
        "${IMGUI_DIR}/imgui_tables.cpp"
        "${IMGUI_DIR}/imgui_widgets.cpp"
        "${IMGUI_DIR}/backends/imgui_impl_glfw.cpp"
        "${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp"
    )
    target_include_directories(imgui SYSTEM PUBLIC "${IMGUI_DIR}" "${IMGUI_DIR}/backends")
    target_compile_definitions(imgui PUBLIC IMGUI_DISABLE_OBSOLETE_FUNCTIONS)
    target_link_libraries(imgui PUBLIC glfw OpenGL::GL)

    # The GUI's font, embedded in the executable.
    include(cmake/EmbedFile.cmake)
    set(GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
    mms_embed_file("${IMGUI_DIR}/misc/fonts/Roboto-Medium.ttf" "${GENERATED_DIR}/Roboto_Medium_ttf.h" Roboto_Medium_ttf)

    add_executable(micromouse_simulator
        src/main.cpp
        src/ros/ros-bridge.cpp
        src/gui/app.cpp
        src/gui/errors-page.cpp
        src/gui/file-dialog.cpp
        src/gui/maze-page.cpp
        src/gui/new-maze-modal.cpp
        src/gui/readings-page.cpp
        src/gui/simulator-gui.cpp
    )
    target_include_directories(micromouse_simulator PRIVATE "${GENERATED_DIR}")
    target_link_libraries(micromouse_simulator PRIVATE
        mms-core
        imgui
        nfd
        OptionParser
        ${rclcpp_TARGETS}
        ${std_msgs_TARGETS}
        ${geometry_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
    )
    mms_set_warnings(micromouse_simulator)

    # Installation. Keep the path to the ROS libraries in the installed executable, which CMake removes by default.
    include(GNUInstallDirs)
    set_target_properties(micromouse_simulator PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
    install(TARGETS micromouse_simulator RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
    install(FILES config/example.yaml DESTINATION "${CMAKE_INSTALL_DATADIR}/micromouse_simulator")
endif()

### Tests ###

if(MMS_BUILD_TESTS)
    enable_testing()

    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
    mms_fetch(googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG        v1.18.0
        GIT_SHALLOW    TRUE
    )

    add_subdirectory(tests)
endif()
