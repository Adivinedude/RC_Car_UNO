cmake_minimum_required(VERSION 3.14)

# 1. Define all of your implementation (.cpp) files
set(SOURCES
    AutoPilot.cpp
    Calibrated_Drive.cpp
    Command_Handler.cpp
    FixedPointReal.cpp
    IR_Handler.cpp
    LocationTracker.cpp
    MapData.cpp
    MotorCalculator.cpp
    PathFinder.cpp
    PollingScheduler.cpp
    PWMRamp.cpp
    RANSAC.cpp
    RayCaster.cpp
    Serial_Handler.cpp
    Servo_Driver.cpp
    UltraSonic_Handler.cpp
    useful_functions.cpp
    USScan.cpp
    WaypointGenerator.cpp
)

# 2. Define all of your header (.h) files
set(HEADERS
    AutoPilot.h
    Calibrated_Drive.h
    Calibration_Data.h
    Command_Handler.h
    FixedPointReal.h
    Fixed_fifo.h
    IR_Handler.h
    LocationTracker.h
    MapData.h
    MotorCalculator.h
    PathFinder.h
    PollingScheduler.h
    PWMRamp.h
    RANSAC.h
    RayCaster.h
    Serial_Handler.h
    Servo_Driver.h
    TB6612.h
    UltraSonic_Handler.h
    useful_functions.h
    USScan.h
    WaypointGenerator.h
)

# 3. Create the library using all source files
add_library(src_lib ${SOURCES} ${HEADERS})

# 4. Expose this directory so the test project can find these headers
target_include_directories(src_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
