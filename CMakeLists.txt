cmake_minimum_required(VERSION 3.20)

project(PhysicsSandbox LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

file(GLOB_RECURSE BOX2D_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/box2d/*.cpp"
)

add_library(box2d STATIC ${BOX2D_SOURCES})
target_include_directories(box2d
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

add_executable(PhysicsSandbox
    src/main.cpp
    src/draw.cpp
    src/core/glfw_context.cpp
    src/core/window.cpp
    src/core/input.cpp
    src/glad.c
)
target_include_directories(PhysicsSandbox PRIVATE include src)
target_link_libraries(PhysicsSandbox PRIVATE box2d)

if(WIN32)
    if(NOT MINGW)
        message(FATAL_ERROR "The bundled GLFW library is for MinGW; configure with a MinGW toolchain.")
    endif()

    set(GLFW_DLL "${CMAKE_CURRENT_SOURCE_DIR}/glfw3.dll")
    set(GLFW_IMPLIB "${CMAKE_CURRENT_SOURCE_DIR}/lib/libglfw3dll.a")
    if(NOT EXISTS "${GLFW_DLL}" OR NOT EXISTS "${GLFW_IMPLIB}")
        message(FATAL_ERROR "The bundled GLFW DLL and MinGW import library are required on Windows.")
    endif()

    add_library(glfw SHARED IMPORTED)
    set_target_properties(glfw PROPERTIES
        IMPORTED_IMPLIB "${GLFW_IMPLIB}"
        IMPORTED_LOCATION "${GLFW_DLL}"
    )
    target_link_libraries(PhysicsSandbox PRIVATE glfw opengl32 gdi32)
    add_custom_command(TARGET PhysicsSandbox POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${GLFW_DLL}" "$<TARGET_FILE_DIR:PhysicsSandbox>"
    )
else()
    find_package(glfw3 3.3 CONFIG QUIET)
    if(TARGET glfw)
        set(GLFW_TARGET glfw)
    elseif(TARGET glfw3::glfw)
        set(GLFW_TARGET glfw3::glfw)
    else()
        find_package(PkgConfig REQUIRED)
        pkg_check_modules(GLFW3 REQUIRED IMPORTED_TARGET glfw3)
        set(GLFW_TARGET PkgConfig::GLFW3)
    endif()

    find_package(OpenGL REQUIRED)
    target_link_libraries(PhysicsSandbox PRIVATE ${GLFW_TARGET} OpenGL::GL ${CMAKE_DL_LIBS})
endif()

if(MSVC)
    target_compile_options(PhysicsSandbox PRIVATE /W4)
else()
    target_compile_options(PhysicsSandbox PRIVATE -Wall -Wextra)
endif()