# CMakeList.txt: PHT_G1 的 CMake 项目，在此处包括源代码并定义
# 项目特定的逻辑。
#

add_executable(PHT_G1
    "main.cpp"
    "AppStyle.h"
    "AppStyle.cpp"
    "MainWindow.h"
    "MainWindow.cpp"
    "MeshViewport.h"
    "MeshViewport.cpp"
    "ObjLoader.h"
    "BarycentricParameterizationRequest.h"
    "CgalMeshToObjMesh.h"
    "CgalMeshToObjMesh.cpp"
    "BarycentricParameterization.h"
    "BarycentricParameterization.cpp"
    "ParameterizationDialog.h"
    "ParameterizationDialog.cpp"
    "BezierRepresentationRequest.h"
    "BezierRepresentationDialog.h"
    "BezierRepresentationDialog.cpp"
    "BezierSurfaceFit.h"
    "BezierSurfaceFit.cpp"
    "DemoBezierG0.h"
    "DemoBezierG0.cpp"
    "DemoBezierG1.h"
    "DemoBezierG1.cpp"
    "DemoBezierG1LinearBeta.h"
    "DemoBezierG1LinearBeta.cpp"
    "DemoBezierG1ThreePatchConst.h"
    "DemoBezierG1ThreePatchConst.cpp"
    "DemoBezierG1FourPatchConst.h"
    "DemoBezierG1FourPatchConst.cpp"
)

if(CMAKE_VERSION VERSION_GREATER 3.12)
  set_property(TARGET PHT_G1 PROPERTY CXX_STANDARD 20)
endif()

if(MSVC)
  target_compile_options(PHT_G1 PRIVATE /utf-8)
endif()

get_filename_component(_PHT_G1_CGAL_INC "${CGAL_DIR}/include" ABSOLUTE)
get_filename_component(_PHT_G1_EIGEN_INC "${EIGEN3_DIR}" ABSOLUTE)

target_include_directories(PHT_G1 PUBLIC
    "${_PHT_G1_CGAL_INC}"
    ${CGAL_INCLUDE_DIRS}
    "${_PHT_G1_EIGEN_INC}"
)

target_link_libraries(PHT_G1
    Qt5::Core
    Qt5::Gui
    Qt5::Widgets
    Qt5::OpenGL
    CGAL::CGAL
    CGAL::CGAL_Core
    ${Boost_LIBRARIES}
    opengl32.lib
    glu32.lib
)

if(WIN32 AND MSVC)
    set_property(TARGET PHT_G1 PROPERTY VS_DEBUGGER_SYMBOL_PATH "${QT_ROOT}/lib")
    set_property(TARGET PHT_G1 PROPERTY VS_DEBUGGER_ENVIRONMENT
        "QT_LOGGING_RULES=*.debug=false;*.info=false;*.warning=false")

    add_custom_command(TARGET PHT_G1 POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${QT_ROOT}/bin/Qt5Core.dll"
            $<TARGET_FILE_DIR:PHT_G1>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${QT_ROOT}/bin/Qt5Gui.dll"
            $<TARGET_FILE_DIR:PHT_G1>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${QT_ROOT}/bin/Qt5Widgets.dll"
            $<TARGET_FILE_DIR:PHT_G1>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${QT_ROOT}/bin/Qt5OpenGL.dll"
            $<TARGET_FILE_DIR:PHT_G1>
        COMMAND ${CMAKE_COMMAND} -E make_directory
            $<TARGET_FILE_DIR:PHT_G1>/platforms
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${QT_ROOT}/plugins/platforms/qwindows.dll"
            $<TARGET_FILE_DIR:PHT_G1>/platforms/
    )

    if(EXISTS "${CGAL_DIR}/auxiliary/gmp/lib/gmp-10.dll")
        add_custom_command(TARGET PHT_G1 POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${CGAL_DIR}/auxiliary/gmp/lib/gmp-10.dll"
                $<TARGET_FILE_DIR:PHT_G1>
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${CGAL_DIR}/auxiliary/gmp/lib/mpfr-6.dll"
                $<TARGET_FILE_DIR:PHT_G1>
        )
    endif()

    target_compile_definitions(PHT_G1 PRIVATE
        _SCL_SECURE_NO_WARNINGS
        BOOST_ALL_NO_LIB
        CGAL_DO_NOT_USE_BOOST_AUTO_LINK
        QT_NO_DEBUG_OUTPUT
        QT_NO_WARNING_OUTPUT
        QT_NO_INFO_OUTPUT
    )

    set_target_properties(PHT_G1 PROPERTIES
        VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
    )
endif()
