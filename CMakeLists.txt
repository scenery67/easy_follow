cmake_minimum_required(VERSION 3.15)
project(EasyFollow)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# OpenCV 찾기
find_package(OpenCV REQUIRED)

# OpenCV 정보 출력
message(STATUS "OpenCV library status:")
message(STATUS "    version: ${OpenCV_VERSION}")
message(STATUS "    libraries: ${OpenCV_LIBS}")
message(STATUS "    include path: ${OpenCV_INCLUDE_DIRS}")

# 실행 파일
add_executable(${PROJECT_NAME}
    src/main.cpp
    src/ScreenCapture.cpp
    src/KeyboardController.cpp
    src/ImageRecognizer.cpp
    src/PathFinder.cpp
    src/MovementController.cpp
)

# OpenCV 링크
target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS})
target_include_directories(${PROJECT_NAME} PRIVATE ${OpenCV_INCLUDE_DIRS})

# Windows에서 콘솔 창 표시
if(WIN32)
    set_target_properties(${PROJECT_NAME} PROPERTIES
        WIN32_EXECUTABLE FALSE
    )
endif()

