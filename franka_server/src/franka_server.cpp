/**
 * franka_server.cpp
 *
 * Standalone C++ server for Franka FR3 teleoperation via ZMQ and Protobuf.
 *
 * - Subscribes to LeaderCommand (ZMQ SUB) for target joint positions.
 * - Publishes FollowerState (ZMQ PUB) with positions, velocities, external
 * torques, and EE pose.
 * - Runs a 1kHz real-time joint impedance control loop.
 * - Safety: Reverts to damping/position holding if commands are lost.
 */

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>
#include <zmq.hpp>

#include "teleop.pb.h"

using namespace factr_teleop;

// --- Constants ---
constexpr double K_GAIN = 600.0;
constexpr double D_GAIN = 50.0;
constexpr double CMD_TIMEOUT_SECONDS = 0.5;

// --- Global State ---
std::atomic<bool> g_running{true};
void signal_handler(int) { g_running = false; }

struct SharedData {
  std::mutex mutex;
  std::array<double, 7> target_q;
  std::chrono::steady_clock::time_point last_cmd_time;
  bool has_cmd = false;
};

// --- Main ---
int main(int argc, char **argv) {
  if (argc < 2) {
    std::cerr << "Usage: " << argv[0]
              << " <robot-ip> [factr-ip] [cmd-port] [state-port]" << std::endl;
    return -1;
  }

  std::string robot_ip = argv[1];
  std::string factr_ip =
      (argc > 2) ? argv[2] : "172.16.0.2"; // Default FACTR IP
  std::string cmd_port = (argc > 3) ? argv[3] : "5555";
  std::string state_port = (argc > 4) ? argv[4] : "5556";

  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  SharedData shared_data;

  // --- ZMQ Setup ---
  zmq::context_t context(1);

  // SUB Socket for LeaderCommand
  // Subscribes to Leader's PUB bind port
  zmq::socket_t sub_socket(context, zmq::socket_type::sub);
  sub_socket.set(zmq::sockopt::conflate, 1);
  std::string sub_addr = "tcp://" + factr_ip + ":" + cmd_port;
  try {
    sub_socket.connect(sub_addr);
    sub_socket.set(zmq::sockopt::subscribe, "");
    std::cout << "[ZMQ] SUB connected to " << sub_addr << std::endl;
  } catch (const zmq::error_t &e) {
    std::cerr << "[ZMQ] Failed to connect: " << e.what() << std::endl;
    return -1;
  }

  // PUB Socket for FollowerState
  // Binds so FACTR and Recorders can connect
  zmq::socket_t pub_socket(context, zmq::socket_type::pub);
  pub_socket.set(zmq::sockopt::conflate, 1);
  std::string pub_addr = "tcp://*:" + state_port;
  try {
    pub_socket.bind(pub_addr);
    std::cout << "[ZMQ] PUB bound to " << pub_addr << std::endl;
  } catch (const zmq::error_t &e) {
    std::cerr << "[ZMQ] Failed to bind: " << e.what() << std::endl;
    return -1;
  }

  // --- Networking Thread ---
  std::thread network_thread([&]() {
    LeaderCommand proto_cmd;
    while (g_running) {
      zmq::message_t msg;
      auto res = sub_socket.recv(msg, zmq::recv_flags::none);
      if (res && proto_cmd.ParseFromArray(msg.data(), msg.size())) {
        if (proto_cmd.joint_positions_size() == 7) {
          std::lock_guard<std::mutex> lock(shared_data.mutex);
          for (int i = 0; i < 7; ++i) {
            shared_data.target_q[i] = proto_cmd.joint_positions(i);
          }
          shared_data.last_cmd_time = std::chrono::steady_clock::now();
          shared_data.has_cmd = true;
        }
      }
    }
  });

  // --- Robot Control Loop ---
  try {
    std::cout << "[Franka] Connecting to " << robot_ip << "..." << std::endl;
    franka::Robot robot(robot_ip);
    robot.setCollisionBehavior({{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
                               {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
                               {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0}},
                               {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0}},
                               {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
                               {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
                               {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0}},
                               {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0}});
    robot.setJointImpedance({{3000, 3000, 3000, 2500, 2500, 2000, 2000}});

    franka::Model model = robot.loadModel();
    franka::RobotState initial_state = robot.readOnce();

    std::array<double, 7> last_q_target = initial_state.q;

    auto control_callback = [&](const franka::RobotState &state,
                                franka::Duration period) -> franka::Torques {
      // 1. Get target position
      std::array<double, 7> q_d;
      bool active = false;
      {
        std::lock_guard<std::mutex> lock(shared_data.mutex);
        if (shared_data.has_cmd) {
          auto now = std::chrono::steady_clock::now();
          double dt =
              std::chrono::duration<double>(now - shared_data.last_cmd_time)
                  .count();
          if (dt < CMD_TIMEOUT_SECONDS) {
            q_d = shared_data.target_q;
            active = true;
          }
        }
      }

      if (!active) {
        // If inactive, hold current target
        q_d = last_q_target;
      } else {
        last_q_target = q_d;
      }

      // 2. Compute Control Law (Joint Impedance)
      std::array<double, 7> tau_d;
      for (int i = 0; i < 7; ++i) {
        tau_d[i] = K_GAIN * (q_d[i] - state.q[i]) - D_GAIN * state.dq[i];
      }

      // 3. Publish state (every tick or downsampled)
      // For simplicity, every tick
      FollowerState proto_state;
      for (int i = 0; i < 7; ++i) {
        proto_state.add_tau_ext(state.tau_ext_hat_filtered[i]);
        proto_state.add_joint_positions(state.q[i]);
        proto_state.add_joint_velocities(state.dq[i]);
      }
      for (int i = 0; i < 16; ++i) {
        proto_state.add_ee_pose(state.O_T_EE[i]);
      }
      proto_state.set_timestamp_us(
          std::chrono::duration_cast<std::chrono::microseconds>(
              std::chrono::system_clock::now().time_since_epoch())
              .count());

      std::string serialized;
      proto_state.SerializeToString(&serialized);
      zmq::message_t msg(serialized.data(), serialized.size());
      pub_socket.send(msg, zmq::send_flags::dontwait);

      if (!g_running) {
        return franka::MotionFinished(
            franka::Torques(std::array<double, 7>{0, 0, 0, 0, 0, 0, 0}));
      }

      return tau_d;
    };

    std::cout << "[Franka] Starting control loop. Press Ctrl+C to stop."
              << std::endl;
    robot.control(control_callback);

  } catch (const franka::Exception &e) {
    std::cerr << "[Franka] Error: " << e.what() << std::endl;
  }

  g_running = false;
  if (network_thread.joinable()) {
    network_thread.join();
  }

  return 0;
}
