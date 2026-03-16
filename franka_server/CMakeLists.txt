cmake_minimum_required(VERSION 3.16)
project(franka_server)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)

# ─── Dependencies ─────────────────────────────────────────────────────────────
find_package(Franka REQUIRED)       # libfranka
find_package(Protobuf REQUIRED)     # protobuf

# Header-only ZMQ (cppzmq) - we expect it to be in system paths or we manually include
# If cppzmq is not found as a package, we can just find ZMQ library
find_package(PkgConfig)
if(PKG_CONFIG_FOUND)
    pkg_check_modules(ZMQ libzmq)
endif()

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
)

# If using cppzmq header-only, just make sure zmq is linked
target_link_libraries(franka_server PRIVATE
    Franka::Franka
    protobuf::libprotobuf
    zmq
    pthread
)

install(TARGETS franka_server DESTINATION bin)
