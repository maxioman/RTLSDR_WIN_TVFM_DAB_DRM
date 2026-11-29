cmake_minimum_required(VERSION 3.16)
project(RtlSdrTvSpectrum LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Source files
set(SOURCES
    src/main.cpp
    src/sdr/RtlTcpClient.cpp
    src/sdr/RtlUsbDevice.cpp
    src/sdr/TestSignalGenerator.cpp
    src/dsp/Fft.cpp
    src/dsp/SpectrumEngine.cpp
    src/dsp/SpectrumSweepEngine.cpp
    src/dsp/AnalogTvDemod.cpp
    src/dsp/AmFmDemod.cpp
    src/dsp/DabDemod.cpp
    src/dsp/DrmDemod.cpp
    src/dsp/drm/DrmTables.cpp
    src/dsp/drm/DrmFec.cpp
    src/dsp/drm/DrmChannels.cpp
    src/audio/AudioOutput.cpp
    src/ui/MainWindow.cpp

    # Dear ImGui Core
    vendor/imgui/imgui.cpp
    vendor/imgui/imgui_draw.cpp
    vendor/imgui/imgui_tables.cpp
    vendor/imgui/imgui_widgets.cpp
    vendor/imgui/backends/imgui_impl_glfw.cpp
    vendor/imgui/backends/imgui_impl_opengl3.cpp

    # ImPlot
    vendor/implot/implot.cpp
    vendor/implot/implot_items.cpp
)

add_executable(RtlSdrTvSpectrum ${SOURCES})

target_include_directories(RtlSdrTvSpectrum PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/vendor/imgui
    ${CMAKE_CURRENT_SOURCE_DIR}/vendor/imgui/backends
    ${CMAKE_CURRENT_SOURCE_DIR}/vendor/implot
    ${CMAKE_CURRENT_SOURCE_DIR}/vendor/stb
)

target_compile_definitions(RtlSdrTvSpectrum PRIVATE _USE_MATH_DEFINES)

# Vendored Fraunhofer FDK-AAC (supports DRM xHE-AAC/USAC & DRM HE-AAC via TT_DRM, plus AAC encoder for self-test)
set(HAVE_FDK_AAC OFF)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/vendor/fdk-aac/CMakeLists.txt")
    set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
    set(BUILD_PROGRAMS OFF CACHE BOOL "" FORCE)
    set(FDK_AAC_INSTALL_CMAKE_CONFIG_MODULE OFF CACHE BOOL "" FORCE)
    set(FDK_AAC_INSTALL_PKGCONFIG_MODULE OFF CACHE BOOL "" FORCE)
    add_subdirectory(vendor/fdk-aac EXCLUDE_FROM_ALL)
    set(HAVE_FDK_AAC ON)
    message(STATUS "Vendored FDK-AAC enabled: native DRM xHE-AAC / HE-AAC audio decoding active")
endif()

find_package(Threads REQUIRED)
target_link_libraries(RtlSdrTvSpectrum PRIVATE Threads::Threads)
if(HAVE_FDK_AAC)
    target_link_libraries(RtlSdrTvSpectrum PRIVATE fdk-aac)
    target_compile_definitions(RtlSdrTvSpectrum PRIVATE HAVE_FDK_AAC=1)
endif()

# Check for compile-time librtlsdr (Windows also supports runtime rtlsdr.dll loading!)
find_package(PkgConfig QUIET)
if(PKG_CONFIG_FOUND)
    pkg_check_modules(RTLSDR librtlsdr)
    if(RTLSDR_FOUND)
        target_include_directories(RtlSdrTvSpectrum PRIVATE ${RTLSDR_INCLUDE_DIRS})
        target_link_directories(RtlSdrTvSpectrum PRIVATE ${RTLSDR_LIBRARY_DIRS})
        target_link_libraries(RtlSdrTvSpectrum PRIVATE ${RTLSDR_LIBRARIES})
        target_compile_definitions(RtlSdrTvSpectrum PRIVATE HAVE_LIBRTLSDR=1)
        message(STATUS "Found librtlsdr via pkg-config: enabling direct USB dongle support")
    endif()
endif()

# Platform specific configurations
if(WIN32)
    target_compile_definitions(RtlSdrTvSpectrum PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)

    # Use vendored GLFW if available, otherwise find_package
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/vendor/glfw/CMakeLists.txt")
        set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
        add_subdirectory(vendor/glfw)
    else()
        find_package(glfw3 REQUIRED)
    endif()

    find_package(OpenGL REQUIRED)

    target_link_libraries(RtlSdrTvSpectrum PRIVATE
        glfw
        OpenGL::GL
        ws2_32
        winmm
        gdi32
    )

    if(MINGW)
        # Fully static GCC/C++/winpthread runtime so the .exe runs standalone on any Windows PC
        target_link_options(RtlSdrTvSpectrum PRIVATE -static)
    endif()

    # Copy test_pattern.bmp and bundled x64 RTL-SDR Blog USB DLLs next to the output executable
    add_custom_command(TARGET RtlSdrTvSpectrum POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/test_pattern.bmp"
            "$<TARGET_FILE_DIR:RtlSdrTvSpectrum>/test_pattern.bmp"
    )
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/vendor/rtlsdr-win64/rtlsdr.dll")
        foreach(_dll rtlsdr.dll msvcr100.dll pthreadVC2.dll)
            add_custom_command(TARGET RtlSdrTvSpectrum POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "${CMAKE_CURRENT_SOURCE_DIR}/vendor/rtlsdr-win64/${_dll}"
                    "$<TARGET_FILE_DIR:RtlSdrTvSpectrum>/${_dll}"
            )
        endforeach()
    endif()
elseif(APPLE)
    find_package(OpenGL REQUIRED)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/vendor/glfw/CMakeLists.txt")
        set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        add_subdirectory(vendor/glfw)
    else()
        find_package(glfw3 REQUIRED)
    endif()

    target_link_libraries(RtlSdrTvSpectrum PRIVATE
        glfw
        OpenGL::GL
        "-framework Cocoa"
        "-framework IOKit"
        "-framework CoreVideo"
        "-framework AudioToolbox"
    )
elseif(UNIX AND NOT APPLE)
    find_package(OpenGL REQUIRED)
    find_package(glfw3 QUIET)
    if(glfw3_FOUND)
        target_link_libraries(RtlSdrTvSpectrum PRIVATE glfw)
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/vendor/glfw/CMakeLists.txt")
        set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        add_subdirectory(vendor/glfw)
        target_link_libraries(RtlSdrTvSpectrum PRIVATE glfw)
    else()
        target_link_libraries(RtlSdrTvSpectrum PRIVATE glfw GL dl m)
    endif()
    target_link_libraries(RtlSdrTvSpectrum PRIVATE OpenGL::GL m dl)
endif()

# Optional headless DSP self-test target
option(BUILD_DSP_TESTS "Build headless DSP verification tests" ON)
if(BUILD_DSP_TESTS)
    add_executable(dsp_selftest
        tests/dsp_selftest.cpp
        src/sdr/TestSignalGenerator.cpp
        src/dsp/Fft.cpp
        src/dsp/SpectrumEngine.cpp
        src/dsp/SpectrumSweepEngine.cpp
        src/dsp/AnalogTvDemod.cpp
        src/dsp/AmFmDemod.cpp
        src/dsp/DabDemod.cpp
        src/dsp/DrmDemod.cpp
        src/dsp/drm/DrmTables.cpp
        src/dsp/drm/DrmFec.cpp
        src/dsp/drm/DrmChannels.cpp
        src/audio/AudioOutput.cpp
    )
    target_include_directories(dsp_selftest PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_CURRENT_SOURCE_DIR}/vendor/stb
    )
    target_compile_definitions(dsp_selftest PRIVATE _USE_MATH_DEFINES)
    target_link_libraries(dsp_selftest PRIVATE Threads::Threads)
    if(HAVE_FDK_AAC)
        target_link_libraries(dsp_selftest PRIVATE fdk-aac)
        target_compile_definitions(dsp_selftest PRIVATE HAVE_FDK_AAC=1)
    endif()
    if(WIN32)
        target_compile_definitions(dsp_selftest PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
        target_link_libraries(dsp_selftest PRIVATE winmm)
        if(MINGW)
            target_link_options(dsp_selftest PRIVATE -static)
        endif()
    endif()
endif()
