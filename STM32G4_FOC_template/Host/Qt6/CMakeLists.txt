cmake_minimum_required(VERSION 3.21)

project(OdriverHost VERSION 0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets Quick SerialPort Charts)

qt_add_executable(OdriverHost
    main.cpp
    protocol/serialprotocol.hpp
    protocol/serialprotocol.cpp
    transport/serialtransport.hpp
    transport/serialtransport.cpp
    model/devicemodel.hpp
    model/devicemodel.cpp
    qml/HostController.hpp
    qml/HostController.cpp
    qml/Main.qml
)

target_link_libraries(OdriverHost PRIVATE
    Qt6::Widgets
    Qt6::Quick
    Qt6::SerialPort
    Qt6::Charts
)

target_include_directories(OdriverHost PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

qt_add_resources(OdriverHost "qml"
    PREFIX "/"
    FILES
        qml/Main.qml
)

# Keep the console subsystem during bring-up so Qt and QML startup errors are visible.
# Switch to WIN32_EXECUTABLE TRUE only for a packaged release build.
