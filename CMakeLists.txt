cmake_minimum_required (VERSION 3.16.3 FATAL_ERROR)

project(madelink  C)
set(CMAKE_C_STANDARD 11)

set(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake_modules)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_C_FLAGS_DEBUG "-O0 -g")
set(CMAKE_C_FLAGS_RELEASE "-O3")

# Add subdirectories
add_subdirectory(shared)
add_subdirectory(master)
add_subdirectory(node)

# --- Feature toggles ---
option(MDL_STATE_STRINGS "Enable human-readable state names." ON)
option(MDL_ERROR_STRINGS "Enable human-readable error strings." ON)

option(MDL_HANDLER_ALTERNATE_ENABLE "Enable alternate madelink handler." OFF)

# Pass compile-time defines
if(MDL_STATE_STRINGS)
    target_compile_definitions(${PROJECT_NAME}_shared PUBLIC MDL_STATE_STRINGS)
endif()

if(MDL_ERROR_STRINGS)
    target_compile_definitions(${PROJECT_NAME}_shared PUBLIC MDL_ERROR_STRINGS)
endif()

if(MDL_HANDLER_ALTERNATE_ENABLE)
    target_compile_definitions(${PROJECT_NAME}_shared PUBLIC MDL_HANDLER_ALTERNATE_ENABLE)
endif()

# Add host test executables.
message(STATUS "System processor: ${CMAKE_SYSTEM_PROCESSOR}")
if("${CMAKE_SYSTEM_PROCESSOR}" STREQUAL "x86_64")
    include(CTest)
    if(BUILD_TESTING)
        add_library(unity STATIC /opt/unity/src/unity.c)
        target_include_directories(unity PUBLIC /opt/unity/src)
        if("${CMAKE_BUILD_TYPE}" STREQUAL "Debug")
            include(CodeCoverage)
            SETUP_TARGET_FOR_COVERAGE_LCOV(
                NAME coverage
                EXECUTABLE ctest -C ${CMAKE_CURRENT_SOURCE_DIR}/CTestTestfile.cmake
            )
        endif()
        add_subdirectory(test)
    endif()
endif()