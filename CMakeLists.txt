cmake_minimum_required(VERSION 3.16)
project(rd4_to_gltf VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(RD4_BUILD_TESTS "Build the tests" ON)

add_library(rd4gltf STATIC
  src/Bake.cpp
  src/Chunk.cpp
  src/Compact.cpp
  src/Converter.cpp
  src/Deformer.cpp
  src/Fog.cpp
  src/FreeForm.cpp
  src/GltfWriter.cpp
  src/Image.cpp
  src/Jpeg.cpp
  src/MaxBoolean.cpp
  src/MaxConverter.cpp
  src/MaxFile.cpp
  src/MaxGeometry.cpp
  src/MaxNurbs.cpp
  src/Model.cpp
  src/MaxPrimitives.cpp
  src/MaxScene.cpp
  src/MaxShapes.cpp
  src/Mesh.cpp
  src/Noise.cpp
  src/Picture.cpp
  src/Png.cpp
  src/Primitives.cpp
  src/Scene.cpp
  src/Shader.cpp
  src/Text.cpp
)
target_include_directories(rd4gltf PUBLIC src)
if(MSVC)
  target_compile_options(rd4gltf PRIVATE /W4)
else()
  target_compile_options(rd4gltf PRIVATE -Wall -Wextra -Wshadow)
endif()

add_executable(rd4-to-gltf src/main.cpp)
target_link_libraries(rd4-to-gltf PRIVATE rd4gltf)
install(TARGETS rd4-to-gltf)

if(RD4_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
