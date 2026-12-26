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

# Qt
find_package(Qt6 6.11 REQUIRED COMPONENTS Widgets)

qt_standard_project_setup()

# Исполняемый файл
qt_add_executable(app
    src/main.cpp

    # Simulation
    src/simulation/imitation.h
    src/simulation/imitation.cpp

    # Controller
    src/controller/controller.h
    src/controller/controller.cpp

    # UI
    src/ui/mainwindow.h
    src/ui/mainwindow.cpp
    src/ui/mainwindow.ui
)

target_include_directories(app PRIVATE
    src/simulation
    src/controller
    src/ui
)

target_link_libraries(app PRIVATE
    Qt6::Widgets
)

# Копирование конфигураций в папку сборки
file(COPY configs DESTINATION ${CMAKE_BINARY_DIR})

if(WIN32)
    set_target_properties(app PROPERTIES
        WIN32_EXECUTABLE TRUE
    )
endif()