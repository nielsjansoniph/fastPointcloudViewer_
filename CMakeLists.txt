cmake_minimum_required(VERSION 3.14)
project(fpcv VERSION 0.1.0 LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(PCL REQUIRED COMPONENTS common io)
find_package(OpenCV REQUIRED COMPONENTS core videoio)
find_package(Threads REQUIRED)

if(WIN32)
    # Windows: dependencies via vcpkg
    find_package(glad REQUIRED)
    find_package(glfw3 CONFIG REQUIRED)
    find_package(imgui CONFIG REQUIRED)
    find_package(nfd CONFIG REQUIRED)
    find_package(E57Format CONFIG REQUIRED)   # vcpkg port libe57format
    set(FPCV_GUI_LIBS
        glad::glad glfw imgui::imgui nfd::nfd E57Format)
else()
    # Linux (e.g. Ubuntu 22.04): PCL, OpenCV, glm from apt;
    # GLFW, glad, Dear ImGui, nativefiledialog-extended and libE57Format are fetched
    # here; libE57Format needs Xerces-C (apt: libxerces-c-dev).
    include(FetchContent)

    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLAD_PROFILE "core" CACHE STRING "" FORCE)
    set(GLAD_API "gl=3.3" CACHE STRING "" FORCE)
    set(NFD_PORTAL ON CACHE BOOL "Use xdg-desktop-portal instead of GTK" FORCE)
    set(E57_BUILD_TEST OFF CACHE BOOL "" FORCE)
    set(E57_BUILD_SHARED OFF CACHE BOOL "" FORCE)
    set(E57_ENABLE_DIAGNOSTIC_OUTPUT OFF CACHE BOOL "" FORCE)

    FetchContent_Declare(glfw  GIT_REPOSITORY https://github.com/glfw/glfw.git GIT_TAG 3.4)
    FetchContent_Declare(glad  GIT_REPOSITORY https://github.com/Dav1dde/glad.git GIT_TAG v0.1.36)
    FetchContent_Declare(nfd   GIT_REPOSITORY https://github.com/btzy/nativefiledialog-extended.git GIT_TAG v1.2.1)
    FetchContent_Declare(imgui GIT_REPOSITORY https://github.com/ocornut/imgui.git GIT_TAG v1.91.5)
    FetchContent_Declare(e57   GIT_REPOSITORY https://github.com/asmaloney/libE57Format.git GIT_TAG v3.5.0)
    FetchContent_MakeAvailable(glfw glad nfd e57)

    FetchContent_GetProperties(imgui)
    if(NOT imgui_POPULATED)
        FetchContent_Populate(imgui)
    endif()
    add_library(imgui STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp)
    target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
    target_link_libraries(imgui PUBLIC glfw)

    find_package(OpenGL REQUIRED)
    set(FPCV_GUI_LIBS glad glfw imgui nfd E57Format OpenGL::GL ${CMAKE_DL_LIBS})
endif()

add_executable(fpcv
    src/main.cpp
    src/Viewer.cpp
    src/PointShaders.cpp
    src/CameraPath.cpp
    src/Axes.cpp
    src/Camera.cpp
    src/Cloud.cpp
    src/CloudLoader.cpp
    src/Shader.cpp
    src/VAO.cpp
    src/VBO.cpp
)

target_include_directories(fpcv PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src ${PCL_INCLUDE_DIRS})
# Shaders and the records/ folder are located via the source directory, so the
# program can be started from any working directory.
target_compile_definitions(fpcv PRIVATE ${PCL_DEFINITIONS}
    FPCV_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

target_link_libraries(fpcv
    ${FPCV_GUI_LIBS}
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    Threads::Threads
)

set(CPACK_PROJECT_NAME ${PROJECT_NAME})
set(CPACK_PROJECT_VERSION ${PROJECT_VERSION})
include(CPack)
