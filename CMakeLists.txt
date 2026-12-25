cmake_minimum_required(VERSION 3.15)
project(fm811_capture LANGUAGES CXX)

set(TYCam_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../camport4" CACHE PATH "Camport4 SDK")
find_package(TYCam CONFIG REQUIRED)

add_executable(fm811_capture camera/capture.cpp)
target_compile_features(fm811_capture PRIVATE cxx_std_17)
target_include_directories(fm811_capture PRIVATE ${TYCam_INCLUDE_DIRS})
target_link_libraries(fm811_capture PRIVATE ${TYCam_LIBS})
add_custom_command(TARGET fm811_capture POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "$<TARGET_FILE:tycam>" "$<TARGET_FILE:tyimgproc>" "$<TARGET_FILE_DIR:fm811_capture>")
