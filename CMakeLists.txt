cmake_minimum_required(VERSION 3.16)
project(IceOverlay LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Static MSVC runtime: win.xpl must not depend on the VC++ redistributable being installed.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

# X-Plane 11 macOS plugins run as x86_64 (native on Intel, Rosetta on Apple Silicon).
# std::filesystem requires macOS 10.15+.
if(APPLE)
    if(NOT CMAKE_OSX_ARCHITECTURES)
        set(CMAKE_OSX_ARCHITECTURES "x86_64" CACHE STRING "Target macOS architecture" FORCE)
    endif()
    if(NOT CMAKE_OSX_DEPLOYMENT_TARGET)
        set(CMAKE_OSX_DEPLOYMENT_TARGET "10.15" CACHE STRING "Minimum macOS deployment target" FORCE)
    endif()
endif()

# Path to X-Plane Plugin SDK (XPSDK303 / XPSDK401)
set(XPSDK_DIR "" CACHE PATH "Path to X-Plane Plugin SDK root (contains CHeaders/ and Libraries/)")
option(ICE_TESTS_ONLY "Build only the unit tests (no X-Plane SDK needed)" OFF)
if(NOT XPSDK_DIR AND NOT ICE_TESTS_ONLY)
    message(FATAL_ERROR "Pass -DXPSDK_DIR=/path/to/SDK (download from developer.x-plane.com/sdk/plugin-sdk-downloads/)")
endif()

# ---- Unit tests (pure C++17, no XPLM) ----
enable_testing()
add_executable(ice_tests
    tests/test_core.cpp
    src/acf_parser.cpp
    src/obj8_builder.cpp
    src/ice_logic.cpp
    src/profile_loader.cpp
)
target_include_directories(ice_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
if(MSVC)
    target_compile_options(ice_tests PRIVATE /utf-8 /W3)
    target_compile_definitions(ice_tests PRIVATE NOMINMAX)
endif()
add_test(NAME ice_core COMMAND ice_tests)

# ---- Dear ImGui (vendored, no network needed) ----
add_library(ice_imgui STATIC
    third_party/imgui/imgui.cpp
    third_party/imgui/imgui_draw.cpp
    third_party/imgui/imgui_tables.cpp
    third_party/imgui/imgui_widgets.cpp
)
target_include_directories(ice_imgui PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui")
target_compile_definitions(ice_imgui PUBLIC IMGUI_DISABLE_DEMO_WINDOWS IMGUI_DISABLE_DEBUG_TOOLS
                                            IMGUI_DISABLE_WIN32_FUNCTIONS IMGUI_DISABLE_DEFAULT_SHELL_FUNCTIONS)
set_target_properties(ice_imgui PROPERTIES POSITION_INDEPENDENT_CODE ON)
# every plugin that bundles ImGui must keep its copy private
if(NOT MSVC)
    target_compile_options(ice_imgui PRIVATE -fvisibility=hidden)
endif()

add_executable(ice_ui_tests tests/test_ui.cpp src/ui/panels.cpp)
target_include_directories(ice_ui_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(ice_ui_tests PRIVATE ice_imgui)
if(MSVC)
    target_compile_options(ice_ui_tests PRIVATE /utf-8 /W3)
    target_compile_definitions(ice_ui_tests PRIVATE NOMINMAX)
endif()
add_test(NAME ice_ui COMMAND ice_ui_tests)

if(ICE_TESTS_ONLY)
    return()
endif()

add_library(IceOverlay SHARED
    src/acf_parser.cpp
    src/obj8_builder.cpp
    src/ice_logic.cpp
    src/profile_loader.cpp
    src/main.cpp
    src/ui/panels.cpp
    src/ui/ice_ui.cpp
)
target_link_libraries(IceOverlay PRIVATE ice_imgui)

target_include_directories(IceOverlay PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${XPSDK_DIR}/CHeaders/XPLM"
    "${XPSDK_DIR}/CHeaders/Widgets"
)

target_compile_definitions(IceOverlay PRIVATE
    XPLM200=1
    XPLM210=1
    XPLM300=1
    XPLM301=1
    XPLM303=1
)

if(MSVC)
    target_compile_options(IceOverlay PRIVATE /utf-8 /W3)
endif()

if(WIN32)
    target_compile_definitions(IceOverlay PRIVATE IBM=1 NOMINMAX _CRT_SECURE_NO_WARNINGS)
    target_link_libraries(IceOverlay PRIVATE "${XPSDK_DIR}/Libraries/Win/XPLM_64.lib" opengl32)
    set_target_properties(IceOverlay PROPERTIES
        OUTPUT_NAME "win"
        PREFIX ""
        SUFFIX ".xpl"
    )
elseif(APPLE)
    target_compile_definitions(IceOverlay PRIVATE APL=1)
    # X-Plane resolves XPLM and OpenGL symbols at runtime, so no -framework OpenGL is linked.
    target_compile_definitions(IceOverlay PRIVATE GL_SILENCE_DEPRECATION)
    target_compile_options(IceOverlay PRIVATE -fvisibility=hidden)
    target_link_options(IceOverlay PRIVATE -undefined dynamic_lookup)
    set_target_properties(IceOverlay PROPERTIES
        OUTPUT_NAME "mac"
        PREFIX ""
        SUFFIX ".xpl"
    )
else()
    target_compile_definitions(IceOverlay PRIVATE LIN=1)
    target_compile_options(IceOverlay PRIVATE -fvisibility=hidden)
    # Only the GL headers are required to build; the symbols are already loaded by X-Plane,
    # so a missing libGL at link time is not an error.
    set(OpenGL_GL_PREFERENCE LEGACY)
    find_package(OpenGL QUIET)
    if(OPENGL_FOUND)
        target_link_libraries(IceOverlay PRIVATE ${OPENGL_gl_LIBRARY})
    endif()
    set_target_properties(IceOverlay PROPERTIES
        OUTPUT_NAME "lin"
        PREFIX ""
        SUFFIX ".xpl"
    )
endif()
