cmake_minimum_required(VERSION 3.20)
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

# Work around WinLibs/MinGW ld bug when GCC's realpath contains spaces behind C:/tools/mingw64.
if(WIN32 AND EXISTS "C:/tools/mingw64/x86_64-w64-mingw32/lib")
    string(APPEND CMAKE_C_FLAGS_INIT " -B C:/tools/mingw64/x86_64-w64-mingw32/lib")
    string(APPEND CMAKE_CXX_FLAGS_INIT " -B C:/tools/mingw64/x86_64-w64-mingw32/lib")
endif()

project(DtProjectScenarios C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(BUILD_FULL_VIEWERS "Build 3D OBJ viewers requiring Assimp, Bullet, and TinyXML2" OFF)

# Optimization Flags & static MinGW runtime linking
if(MSVC)
    add_compile_options($<$<NOT:$<CONFIG:Debug>>:/O2> /arch:AVX2 /fp:fast)
else()
    add_compile_options(-O3 -march=native -ffast-math)
    if(WIN32 AND MINGW)
        add_link_options(-static -static-libgcc -static-libstdc++)
    endif()
endif()

include(FetchContent)

# Fetch Eigen (header-only)
FetchContent_Declare(
  Eigen3
  GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
  GIT_TAG        3.4.0
  SOURCE_SUBDIR  non_existent_subdir
)
FetchContent_MakeAvailable(Eigen3)
if(NOT TARGET Eigen3::Eigen)
    add_library(Eigen3::Eigen INTERFACE IMPORTED)
    target_include_directories(Eigen3::Eigen INTERFACE ${eigen3_SOURCE_DIR})
endif()

if(BUILD_FULL_VIEWERS)
# Fetch TinyXML2
FetchContent_Declare(
    tinyxml2
    GIT_REPOSITORY https://github.com/leethomason/tinyxml2.git
    GIT_TAG        9.0.0
    SOURCE_SUBDIR  non_existent_subdir
)
FetchContent_MakeAvailable(tinyxml2)
if(NOT TARGET tinyxml2)
    add_library(tinyxml2 STATIC
        ${tinyxml2_SOURCE_DIR}/tinyxml2.cpp
        ${tinyxml2_SOURCE_DIR}/tinyxml2.h
    )
    target_include_directories(tinyxml2 PUBLIC ${tinyxml2_SOURCE_DIR})
endif()
endif()

# Fetch GLM (header-only)
FetchContent_Declare(
    glm
    GIT_REPOSITORY https://github.com/g-truc/glm.git
    GIT_TAG        0.9.9.8
    SOURCE_SUBDIR  non_existent_subdir
)
FetchContent_MakeAvailable(glm)

# Fetch GLFW
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG        3.3.8
)
FetchContent_MakeAvailable(glfw)

# Fetch Glad
FetchContent_Declare(
    glad
    GIT_REPOSITORY https://github.com/Dav1dde/glad.git
    GIT_TAG        v2.0.4
    SOURCE_SUBDIR  non_existent_subdir
)
FetchContent_MakeAvailable(glad)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
set(GLAD_OUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/glad_gen")
file(MAKE_DIRECTORY ${GLAD_OUT_DIR})
set(GLAD_SOURCES 
    "${GLAD_OUT_DIR}/src/gl.c"
    "${GLAD_OUT_DIR}/include/glad/gl.h"
)
add_custom_command(
    OUTPUT ${GLAD_SOURCES}
    COMMAND ${Python3_EXECUTABLE} -m glad --out-path ${GLAD_OUT_DIR} --api gl:core=3.3 --reproducible c
    WORKING_DIRECTORY ${glad_SOURCE_DIR}
)
add_library(glad STATIC ${GLAD_SOURCES})
target_include_directories(glad PUBLIC "${GLAD_OUT_DIR}/include")

if(BUILD_FULL_VIEWERS)
# Fetch Assimp
set(ASSIMP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_ASSIMP_TOOLS OFF CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_SAMPLES OFF CACHE BOOL "" FORCE)
set(ASSIMP_INSTALL OFF CACHE BOOL "" FORCE)
set(ASSIMP_WARNINGS_AS_ERRORS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    assimp
    GIT_REPOSITORY https://github.com/assimp/assimp.git
    GIT_TAG        v5.2.5
)
FetchContent_MakeAvailable(assimp)

# Fetch Bullet Physics
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(BUILD_BULLET2_DEMOS OFF CACHE BOOL "" FORCE)
set(BUILD_CPU_DEMOS OFF CACHE BOOL "" FORCE)
set(BUILD_EXTRAS OFF CACHE BOOL "" FORCE)
set(BUILD_UNIT_TESTS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    bullet
    GIT_REPOSITORY https://github.com/bulletphysics/bullet3.git
    GIT_TAG        3.24
)
FetchContent_MakeAvailable(bullet)
endif()

# Fetch Dear ImGui
FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.90
)
FetchContent_MakeAvailable(imgui)

add_library(imgui_lib STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(imgui_lib PUBLIC 
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(imgui_lib PUBLIC glfw glad)

if(BUILD_FULL_VIEWERS)
# Mars Stewart Simulation Executable
add_executable(MarsStewartSimulation
    src/scenarios_precombined.cpp
    src/BulletSimulation.cpp
    src/DockingSimulation.cpp
    src/DockingPhysicsEngine.cpp
    src/ScenarioLoader.cpp
    src/Scenario.cpp
)

target_include_directories(MarsStewartSimulation PRIVATE
    include
    ${eigen3_SOURCE_DIR}
    ${glm_SOURCE_DIR}
    ${assimp_SOURCE_DIR}/include
    ${bullet_SOURCE_DIR}/src
)

target_link_libraries(MarsStewartSimulation PRIVATE
    Eigen3::Eigen
    tinyxml2
    glfw
    glad
    assimp::assimp
    imgui_lib
    BulletDynamics
    BulletCollision
    LinearMath
)

if(WIN32)
    target_link_libraries(MarsStewartSimulation PRIVATE winmm)
endif()

# Main Executable
add_executable(DtProjectScenarios
    src/leg_joint_viewer.cpp
    src/ScenarioLoader.cpp
    src/DockingSimulation.cpp
    src/DockingPhysicsEngine.cpp
    src/Scenario.cpp
)

target_include_directories(DtProjectScenarios PRIVATE
    include
    ${eigen3_SOURCE_DIR}
    ${glm_SOURCE_DIR}
    ${assimp_SOURCE_DIR}/include
)

target_link_libraries(DtProjectScenarios PRIVATE
    Eigen3::Eigen
    tinyxml2
    glfw
    glad
    assimp::assimp
    imgui_lib
)

if(WIN32)
    target_link_libraries(DtProjectScenarios PRIVATE winmm ws2_32)
endif()
endif()

# Hardware Emulator Standalone Target
add_executable(HardwareEmulator
    src/HardwareEmulator.cpp
)

target_include_directories(HardwareEmulator PRIVATE
    include
    ${eigen3_SOURCE_DIR}
    ${glm_SOURCE_DIR}
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)

target_link_libraries(HardwareEmulator PRIVATE
    Eigen3::Eigen
    imgui_lib
)

if(WIN32)
    target_link_libraries(HardwareEmulator PRIVATE winmm ws2_32)
endif()

# Simple Hardware Emulator Standalone Target
add_executable(SimpleHardwareEmulator
    src/SimpleHardwareEmulator.cpp
)

target_include_directories(SimpleHardwareEmulator PRIVATE
    include
    ${eigen3_SOURCE_DIR}
    ${glm_SOURCE_DIR}
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)

target_link_libraries(SimpleHardwareEmulator PRIVATE
    Eigen3::Eigen
    imgui_lib
)

if(WIN32)
    target_link_libraries(SimpleHardwareEmulator PRIVATE winmm ws2_32)
endif()

# Kinematics Validation Test Target
add_executable(KinematicsValidationTest
    src/KinematicsValidationTest.cpp
)

target_include_directories(KinematicsValidationTest PRIVATE
    include
    ${eigen3_SOURCE_DIR}
    ${glm_SOURCE_DIR}
)

target_link_libraries(KinematicsValidationTest PRIVATE
    Eigen3::Eigen
)

# Overdamped Actuator Validation Test Target
add_executable(OverdampingValidationTest
    src/OverdampingValidationTest.cpp
)

target_include_directories(OverdampingValidationTest PRIVATE
    include
)

# No external library deps — pure C++ math only

