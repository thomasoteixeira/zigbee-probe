cmake_minimum_required(VERSION 3.16.0)
# versao do app (esp_app_desc_t.version) = arquivo VERSION do repo: a sonda le
# a versao do outro slot por aqui (v0.9.3)
file(READ "${CMAKE_CURRENT_LIST_DIR}/../VERSION" PROJECT_VER)
string(STRIP "${PROJECT_VER}" PROJECT_VER)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(zigrouter)
