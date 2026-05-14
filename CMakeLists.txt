# CMakeList.txt: 顶层 CMake 项目文件，在此处执行全局配置
# 并包含子项目。
#
cmake_minimum_required (VERSION 3.10)

# 保持使用 FindBoost，避免 CMP0167 警告（新 CMake 中 FindBoost 已移除）
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 OLD)
endif()

# 如果支持，请为 MSVC 编译器启用热重载。
if (POLICY CMP0141)
  cmake_policy(SET CMP0141 NEW)
  set(CMAKE_MSVC_DEBUG_INFORMATION_FORMAT "$<IF:$<AND:$<C_COMPILER_ID:MSVC>,$<CXX_COMPILER_ID:MSVC>>,$<$<CONFIG:Debug,RelWithDebInfo>:EditAndContinue>,$<$<CONFIG:Debug,RelWithDebInfo>:ProgramDatabase>>")
endif()

project ("PHT_G1")

# 全局 C++ 与 Qt 元对象
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

if(MSVC)
    set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} /Z7")
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /Z7")
    add_compile_definitions(NOMINMAX)
    add_compile_definitions(
        QT_NO_DEBUG_OUTPUT
        QT_NO_WARNING_OUTPUT
        QT_NO_INFO_OUTPUT
    )
endif()

# Qt：追加 CMAKE_PREFIX_PATH，避免覆盖 IDE/工具链已有前缀
set(QT_ROOT "C:/Qt/5.15.2/msvc2019_64")
list(APPEND CMAKE_PREFIX_PATH "${QT_ROOT}")
find_package(Qt5 5.15.2 COMPONENTS Core Gui Widgets OpenGL REQUIRED)

set(LIBS_ROOT "D:/lib")

# Boost
set(BOOST_ROOT "${LIBS_ROOT}/boost_1_78_0")
set(BOOST_INCLUDEDIR "${BOOST_ROOT}/boost")
set(BOOST_LIBRARYDIR "${BOOST_ROOT}/lib64-msvc-14.1")
set(BOOST_LIBRARIES "${BOOST_ROOT}/lib64-msvc-14.1")

set(Boost_NO_SYSTEM_PATHS ON)
set(Boost_USE_STATIC_LIBS OFF)
set(Boost_USE_MULTITHREADED ON)
set(Boost_USE_STATIC_RUNTIME OFF)

find_package(Boost 1.78.0 REQUIRED system)
if(Boost_FOUND)
    message(STATUS "Boost include dir: ${Boost_INCLUDE_DIRS}")
    message(STATUS "Boost library dir: ${Boost_LIBRARY_DIRS}")
    include_directories(${Boost_INCLUDE_DIRS})
    link_directories(${Boost_LIBRARY_DIRS})
    link_directories(${BOOST_LIBRARIES})
else()
    message(FATAL_ERROR "Boost not found!")
endif()

# CGAL（强制使用 D:/lib 下的 CGAL，避免环境变量 CGAL_DIR 覆盖）
set(CGAL_DIR "${LIBS_ROOT}/CGAL-5.3" CACHE PATH "CGAL 根目录" FORCE)
find_package(CGAL 5.3 REQUIRED COMPONENTS Core)
include(${CGAL_USE_FILE})
include_directories(${CGAL_DIR}/include)

# Eigen（头文件库）
set(EIGEN3_DIR "${LIBS_ROOT}/eigen-3.4.0")
include_directories(${EIGEN3_DIR})

# 包含子项目。
add_subdirectory ("PHT_G1")
