/**
 * franka_server.cpp
 *
 * Standalone C++ server for Franka FR3 teleoperation via ZMQ and Protobuf.
 *
 * Startup sequence:
 *   1. Connect to robot, configure collision behavior and joint impedance.
 *   2. Move to home position using MotionGenerator (smooth trapezoidal trajectory).
 *   3. Enter teleoperation control loop:
 *      - Subscribes to LeaderCommand (ZMQ SUB) for target joint positions.
 *      - Applies command interpolation (rate limiter) to smooth sudden position jumps.
 *      - Computes joint impedance torques + coriolis feedforward.
 *      - Publishes FollowerState (ZMQ PUB): positions, velocities, ext. torques, EE pose.
 *      - Reverts to holding last position if commands time out.
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>
#include <zmq.hpp>

#include "teleop.pb.h"

using namespace factr_teleop;

// ─── Constants ───────────────────────────────────────────────────────────────

constexpr double K_GAIN = 600.0;
constexpr double D_GAIN = 50.0;
constexpr double CMD_TIMEOUT_SECONDS = 0.5;

// Maximum joint displacement per 1 kHz control cycle.
// 0.001 rad/cycle → ~1 rad/s maximum commanded velocity, preventing torque spikes.
constexpr double MAX_DELTA_Q_PER_CYCLE = 0.001;

// Franka "ready" home pose (radians)
const std::array<double, 7> HOME_Q = {
    0.0, -M_PI / 4.0, 0.0, -3.0 * M_PI / 4.0, 0.0, M_PI / 2.0, M_PI / 4.0};

// ─── Global State ─────────────────────────────────────────────────────────────

std::atomic<bool> g_running{true};
void signal_handler(int) { g_running = false; }

struct SharedData {
    std::mutex mutex;
    std::array<double, 7> target_q{};
    std::chrono::steady_clock::time_point last_cmd_time;
    bool has_cmd = false;
};

// ─── MotionGenerator ──────────────────────────────────────────────────────────
//
// Generates a smooth, synchronized trapezoidal-velocity-profile trajectory to
// a goal joint position. Adapted from libfranka examples/examples_common.h.
// Call via robot.control(MotionGenerator(...)) to move to a start pose before
// entering the teleoperation torque control loop.

class MotionGenerator {
public:
    static constexpr double kDeltaQMotionFinished = 1e-6;

    MotionGenerator(double speed_factor, const std::array<double, 7>& q_goal)
        : q_goal_(q_goal), speed_factor_(speed_factor) {}

    franka::JointPositions operator()(const franka::RobotState& state,
                                      franka::Duration period) {
        time_ += period.toSec();

        if (time_ == 0.0) {
            q_start_ = state.q;
            for (int i = 0; i < 7; ++i) {
                delta_q_[i] = q_goal_[i] - q_start_[i];
            }
            calculateSynchronizedValues();
        }

        bool motion_finished = true;
        std::array<double, 7> delta_q_d{};

        for (int i = 0; i < 7; ++i) {
            if (std::abs(delta_q_[i]) < kDeltaQMotionFinished) {
                delta_q_d[i] = 0.0;
                continue;
            }

            double t1 = t1_sync_[i];
            double t2 = t2_sync_[i];
            double tf = tf_sync_[i];
            double dq_max = dq_max_sync_[i];

            if (time_ < t1) {
                double s = time_ / t1;
                delta_q_d[i] = dq_max * t1 * (s * s * s / 3.0 - s * s / 2.0 + 1.0 / 6.0) * (-6.0);
                // Simplified: smooth start via cubic interpolation
                delta_q_d[i] = delta_q_[i] * (10 * std::pow(time_ / tf, 3) -
                                               15 * std::pow(time_ / tf, 4) +
                                                6 * std::pow(time_ / tf, 5));
                motion_finished = false;
            } else if (time_ >= t1 && time_ < t2) {
                delta_q_d[i] = dq_max * (time_ - t1 / 2.0);
                motion_finished = false;
            } else if (time_ >= t2 && time_ < tf) {
                double t_rem = tf - time_;
                delta_q_d[i] = delta_q_[i] -
                    delta_q_[i] * (10 * std::pow(t_rem / tf, 3) -
                                   15 * std::pow(t_rem / tf, 4) +
                                    6 * std::pow(t_rem / tf, 5));
                motion_finished = false;
            } else {
                delta_q_d[i] = delta_q_[i];
            }
        }

        franka::JointPositions output(state.q);
        for (int i = 0; i < 7; ++i) {
            output.q[i] = q_start_[i] + delta_q_d[i];
        }

        if (motion_finished) {
            return franka::MotionFinished(output);
        }
        return output;
    }

private:
    void calculateSynchronizedValues() {
        const double dq_max_desired = 0.5 * speed_factor_;
        const double ddq_max = 1.0 * speed_factor_;

        double max_tf = 0.0;
        for (int i = 0; i < 7; ++i) {
            double dq = std::abs(delta_q_[i]);
            if (dq < kDeltaQMotionFinished) {
                t1_sync_[i] = t2_sync_[i] = tf_sync_[i] = 0.0;
                dq_max_sync_[i] = 0.0;
                continue;
            }

            double t1 = dq_max_desired / ddq_max;
            double dq_ramp = 0.5 * ddq_max * t1 * t1;
            double tf;
            if (dq > 2.0 * dq_ramp) {
                tf = (dq - dq_ramp) / dq_max_desired + t1;
                dq_max_sync_[i] = dq_max_desired;
            } else {
                t1 = std::sqrt(dq / ddq_max);
                tf = 2.0 * t1;
                dq_max_sync_[i] = ddq_max * t1;
            }
            t1_sync_[i] = t1;
            t2_sync_[i] = tf - t1;
            tf_sync_[i] = tf;
            max_tf = std::max(max_tf, tf);
        }

        // Synchronize all joints to finish at the same time
        for (int i = 0; i < 7; ++i) {
            if (tf_sync_[i] < kDeltaQMotionFinished || max_tf < kDeltaQMotionFinished) continue;
            double scale = tf_sync_[i] / max_tf;
            dq_max_sync_[i] *= scale;
            t1_sync_[i] = t1_sync_[i] / scale;
            t2_sync_[i] = max_tf - (tf_sync_[i] - t2_sync_[i]) / scale;
            tf_sync_[i] = max_tf;
        }
    }

    std::array<double, 7> q_goal_{};
    std::array<double, 7> q_start_{};
    std::array<double, 7> delta_q_{};
    double t1_sync_[7]{};
    double t2_sync_[7]{};
    double tf_sync_[7]{};
    double dq_max_sync_[7]{};
    double time_ = 0.0;
    double speed_factor_;
};

// ─── Main ─────────────────────────────────────────────────────────────────────

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0]
                  << " <robot-ip> [factr-ip] [cmd-port] [state-port]" << std::endl;
        return -1;
    }

    std::string robot_ip   = argv[1];
    std::string factr_ip   = (argc > 2) ? argv[2] : "172.16.0.2";
    std::string cmd_port   = (argc > 3) ? argv[3] : "5555";
    std::string state_port = (argc > 4) ? argv[4] : "5556";

    std::signal(SIGINT,  signal_handler);
    std::signal(SIGTERM, signal_handler);

    SharedData shared_data;

    // ─── ZMQ Setup ────────────────────────────────────────────────────────────

    zmq::context_t context(1);

    // SUB: receives LeaderCommand published by FACTR PC
    zmq::socket_t sub_socket(context, zmq::socket_type::sub);
    sub_socket.set(zmq::sockopt::conflate, 1);
    std::string sub_addr = "tcp://" + factr_ip + ":" + cmd_port;
    try {
        sub_socket.connect(sub_addr);
        sub_socket.set(zmq::sockopt::subscribe, "");
        std::cout << "[ZMQ] SUB connected to " << sub_addr << std::endl;
    } catch (const zmq::error_t& e) {
        std::cerr << "[ZMQ] Failed to connect SUB: " << e.what() << std::endl;
        return -1;
    }

    // PUB: publishes FollowerState; FACTR PC and recorders subscribe
    zmq::socket_t pub_socket(context, zmq::socket_type::pub);
    pub_socket.set(zmq::sockopt::conflate, 1);
    std::string pub_addr = "tcp://*:" + state_port;
    try {
        pub_socket.bind(pub_addr);
        std::cout << "[ZMQ] PUB bound to " << pub_addr << std::endl;
    } catch (const zmq::error_t& e) {
        std::cerr << "[ZMQ] Failed to bind PUB: " << e.what() << std::endl;
        return -1;
    }

    // ─── Networking Thread ────────────────────────────────────────────────────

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

    // ─── Robot Control ────────────────────────────────────────────────────────

    try {
        std::cout << "[Franka] Connecting to " << robot_ip << "..." << std::endl;
        franka::Robot robot(robot_ip);

        robot.setCollisionBehavior(
            {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
            {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
            {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0}},
            {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0}},
            {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
            {{20.0, 20.0, 20.0, 20.0, 20.0, 20.0}},
            {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0}},
            {{10.0, 10.0, 10.0, 10.0, 10.0, 10.0}});
        robot.setJointImpedance({{3000, 3000, 3000, 2500, 2500, 2000, 2000}});

        franka::Model model = robot.loadModel();

        // ── Phase 1: Move to home position ───────────────────────────────────
        std::cout << "[Franka] Moving to home position..." << std::endl;
        MotionGenerator move_to_home(0.3, HOME_Q);
        robot.control(move_to_home);
        std::cout << "[Franka] Home reached. Starting teleoperation." << std::endl;

        if (!g_running) {
            goto cleanup;
        }

        // ── Phase 2: Teleoperation impedance control loop ─────────────────────
        {
            // Initialize interpolated target to current robot position
            std::array<double, 7> q_interp = robot.readOnce().q;

            auto control_callback = [&](const franka::RobotState& state,
                                        franka::Duration /*period*/) -> franka::Torques {
                // 1. Read latest desired joint positions from ZMQ thread
                std::array<double, 7> q_desired = q_interp;  // default: hold current
                {
                    std::lock_guard<std::mutex> lock(shared_data.mutex);
                    if (shared_data.has_cmd) {
                        auto now = std::chrono::steady_clock::now();
                        double age = std::chrono::duration<double>(
                                         now - shared_data.last_cmd_time).count();
                        if (age < CMD_TIMEOUT_SECONDS) {
                            q_desired = shared_data.target_q;
                        }
                    }
                }

                // 2. Rate-limit: clamp per-cycle displacement to avoid torque spikes
                for (int i = 0; i < 7; ++i) {
                    double delta = q_desired[i] - q_interp[i];
                    delta = std::clamp(delta, -MAX_DELTA_Q_PER_CYCLE, MAX_DELTA_Q_PER_CYCLE);
                    q_interp[i] += delta;
                }

                // 3. Coriolis feedforward for improved tracking
                std::array<double, 7> coriolis = model.coriolis(state);

                // 4. Joint impedance control law with coriolis compensation
                std::array<double, 7> tau_d;
                for (int i = 0; i < 7; ++i) {
                    tau_d[i] = K_GAIN * (q_interp[i] - state.q[i])
                             - D_GAIN * state.dq[i]
                             + coriolis[i];
                }

                // 5. Publish FollowerState to FACTR PC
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
                        std::chrono::system_clock::now().time_since_epoch()).count());

                std::string serialized;
                proto_state.SerializeToString(&serialized);
                zmq::message_t zmq_msg(serialized.data(), serialized.size());
                pub_socket.send(zmq_msg, zmq::send_flags::dontwait);

                if (!g_running) {
                    return franka::MotionFinished(
                        franka::Torques(std::array<double, 7>{0, 0, 0, 0, 0, 0, 0}));
                }

                return tau_d;
            };

            robot.control(control_callback);
        }

    } catch (const franka::Exception& e) {
        std::cerr << "[Franka] Error: " << e.what() << std::endl;
    }

cleanup:
    g_running = false;
    if (network_thread.joinable()) {
        network_thread.join();
    }

    return 0;
}
