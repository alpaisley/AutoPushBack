cmake_minimum_required(VERSION 3.16)
project(AutoPushback)

set(CMAKE_CXX_STANDARD 17)

# ── SDK paths (matching your knobradio setup) ──────────────────────────────
set(XPLANE_SDK "C:/Dev/XPlaneSDK" CACHE PATH "X-Plane SDK root")

set(SDK_INCLUDE
    "${XPLANE_SDK}/CHeaders/XPLM"
    "${XPLANE_SDK}/CHeaders/Widgets"
    "${XPLANE_SDK}/CHeaders/Wrappers"
)

if(WIN32)
    set(SDK_LIBS
        "${XPLANE_SDK}/Libraries/Win/XPLM_64.lib"
        "${XPLANE_SDK}/Libraries/Win/XPWidgets_64.lib"
    )
    set(PLUGIN_EXT "xpl")
elseif(APPLE)
    set(SDK_LIBS
        "${XPLANE_SDK}/Libraries/Mac/XPLM.framework"
        "${XPLANE_SDK}/Libraries/Mac/XPWidgets.framework"
    )
    set(PLUGIN_EXT "xpl")
else()
    set(SDK_LIBS "")
    set(PLUGIN_EXT "xpl")
endif()

# ── Target ────────────────────────────────────────────────────────────────
add_library(AutoPushback SHARED
    src/AutoPushback.cpp
)

target_include_directories(AutoPushback PRIVATE ${SDK_INCLUDE})
target_link_libraries(AutoPushback PRIVATE ${SDK_LIBS})

# FAT plugin: output into win_x64/AutoPushback.xpl
set_target_properties(AutoPushback PROPERTIES
    PREFIX      ""
    SUFFIX      ".xpl"
    OUTPUT_NAME "AutoPushback"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_SOURCE_DIR}/win_x64"
    LIBRARY_OUTPUT_DIRECTORY_RELEASE "${CMAKE_SOURCE_DIR}/win_x64"
)

target_compile_definitions(AutoPushback PRIVATE
    XPLM200 XPLM210 XPLM300 XPLM301 XPLM400
    IBM=1         # Windows
    _CRT_SECURE_NO_WARNINGS
)

# Suppress C4244 (double→float narrowing) coming from SDK headers
if(MSVC)
    target_compile_options(AutoPushback PRIVATE /W3 /wd4244)
endif()
