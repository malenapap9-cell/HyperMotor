cmake_minimum_required(VERSION 3.20)
project(HyperMotor VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Core simulation, geometry, optimizer, blueprints, and I/O library
add_library(hypermotor_core STATIC
    src/core/units.cpp
    src/core/propellant.cpp
    src/core/nozzle.cpp
    src/core/edt.cpp
    src/core/motor.cpp
    src/grains/grains.cpp
    src/optimizer/optimizer.cpp
    src/viz/svg_blueprints.cpp
    src/viz/png_renderer.cpp
    src/viz/html_report.cpp
    src/io/io.cpp
)

target_include_directories(hypermotor_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb
)

if(MINGW OR CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(hypermotor_core PRIVATE
        -Wall -Wextra -Wno-unused-parameter
        $<$<CONFIG:Release>:-O3 -DNDEBUG>
    )
endif()

# Headless CLI & Batch Optimizer
add_executable(hypermotor_cli
    src/cli/main_cli.cpp
)
target_link_libraries(hypermotor_cli PRIVATE hypermotor_core)
if(MINGW)
    target_link_options(hypermotor_cli PRIVATE -static -static-libgcc -static-libstdc++)
endif()

# Automated Test Suite
add_executable(hypermotor_tests
    tests/test_all.cpp
)
target_link_libraries(hypermotor_tests PRIVATE hypermotor_core)
if(MINGW)
    target_link_options(hypermotor_tests PRIVATE -static -static-libgcc -static-libstdc++)
endif()

# Dear ImGui + ImPlot + DirectX 11 Desktop Studio GUI
add_library(imgui_implot STATIC
    third_party/imgui/imgui.cpp
    third_party/imgui/imgui_draw.cpp
    third_party/imgui/imgui_tables.cpp
    third_party/imgui/imgui_widgets.cpp
    third_party/imgui/imgui_impl_win32.cpp
    third_party/imgui/imgui_impl_dx11.cpp
    third_party/imgui/imgui_stdlib.cpp
    third_party/implot/implot.cpp
    third_party/implot/implot_items.cpp
)
target_include_directories(imgui_implot PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/implot
)
target_compile_definitions(imgui_implot PRIVATE IMPLOT_NO_FORCE_INLINE)
set_source_files_properties(third_party/implot/implot_items.cpp PROPERTIES COMPILE_OPTIONS "-O0")
if(MINGW OR CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(imgui_implot PRIVATE
        $<$<CONFIG:Release>:-O2 -DNDEBUG>
    )
endif()

if(WIN32)
    add_executable(HyperMotor WIN32
        src/gui/main_gui.cpp
        src/gui/studio_app.cpp
    )
    target_link_libraries(HyperMotor PRIVATE
        hypermotor_core
        imgui_implot
        d3d11
        dxgi
        d3dcompiler_47
        dwmapi
        gdi32
        imm32
        comdlg32
        shell32
        ole32
        uuid
    )
    if(MINGW)
        target_link_options(HyperMotor PRIVATE -static -static-libgcc -static-libstdc++)
    endif()
endif()
