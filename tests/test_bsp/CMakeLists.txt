cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../../components)

# Keep this BSP bring-up app focused on main/bsp/platform_abstraction; the
# application/HMI components are not used here and have their own sdkconfig.
set(COMPONENTS main bsp platform_abstraction)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(test_bsp)
