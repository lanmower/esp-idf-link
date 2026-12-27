cmake_minimum_required(VERSION 3.16)

# Builds against this repository's link-esp component and its Asio copy. In another
# project, add link-esp (and espressif/asio) to the project's components instead.
set(EXTRA_COMPONENT_DIRS
    ${CMAKE_CURRENT_LIST_DIR}/../..
    ${CMAKE_CURRENT_LIST_DIR}/../../../espressif__asio)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(link_minimal)
