
cmake_minimum_required(VERSION 3.20)

project(project_moon LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Предупреждения компилятора
if(MSVC)
    add_compile_options(/W4 /WX /permissive- /sdl)
else()
    add_compile_options(-Wall -Wextra -Werror -Wpedantic)
endif()

# Debug
if(MSVC)
    string(APPEND CMAKE_CXX_FLAGS_DEBUG " /Od /RTC1")
else()
    string(APPEND CMAKE_CXX_FLAGS_DEBUG " -O0 -g")
endif()

# Release
if(MSVC)
    string(APPEND CMAKE_CXX_FLAGS_RELEASE " /O2")
else()
    string(APPEND CMAKE_CXX_FLAGS_RELEASE " -O3")
endif()

# Исполняемый файл
add_executable(app
    src/main.cpp
    src/simulation/imitation.cpp
    src/simulation/imitation.h
)

# Путь к заголовочным файлам модели
target_include_directories(app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/simulation
)
