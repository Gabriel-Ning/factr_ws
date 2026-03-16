cmake_minimum_required(VERSION 3.16)
project(franka_server)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)

# ─── Dependencies ─────────────────────────────────────────────────────────────
find_package(Franka REQUIRED)       # libfranka
find_package(Protobuf REQUIRED)     # protobuf

# ZMQ: use pkg-config (works with conda-installed zeromq)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED libzmq)

# cppzmq: header-only C++ wrapper for ZMQ
find_path(CPPZMQ_INCLUDE_DIR zmq.hpp
    HINTS ${CMAKE_PREFIX_PATH}/include ENV CONDA_PREFIX
    PATH_SUFFIXES include
)

# ─── Protobuf Codegen ────────────────────────────────────────────────────────
set(PROTO_FILE ${CMAKE_CURRENT_SOURCE_DIR}/proto/teleop.proto)
set(PROTO_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/proto_gen)
file(MAKE_DIRECTORY ${PROTO_GEN_DIR})

protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${PROTO_FILE})

# ─── Target ──────────────────────────────────────────────────────────────────
add_executable(franka_server
    src/franka_server.cpp
    ${PROTO_SRCS}
)

target_include_directories(franka_server PRIVATE
    ${PROTO_GEN_DIR}
    ${CMAKE_CURRENT_BINARY_DIR}
    ${ZMQ_INCLUDE_DIRS}
    ${CPPZMQ_INCLUDE_DIR}
)

target_link_libraries(franka_server PRIVATE
    Franka::Franka
    protobuf::libprotobuf
    ${ZMQ_LIBRARIES}
    pthread
)

install(TARGETS franka_server DESTINATION bin)
