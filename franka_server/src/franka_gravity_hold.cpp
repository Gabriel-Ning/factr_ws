/**
 * franka_gravity_hold.cpp
 *
 * Validation test for the joint impedance control law.
 *
 * Startup sequence:
 *   1. Connect to robot, set default collision behavior.
 *   2. Move to the "ready" home position.
 *   3. Enter a pure gravity + damping hold:
 *      - No stiffness term — q_d tracks state.q every tick, so error = 0 always.
 *      - tau  = -D*dq + coriolis
 *      - tau  = limitRate(kMaxTorqueRate, tau, tau_J_d)
 *      - Robot can be moved freely and holds wherever it is released.
 *   4. Ctrl+C exits cleanly.
 *
 * Usage:
 *   franka_gravity_hold <robot-ip>
 *
 * Expected behaviour:
 *   - Robot floats in place — fully back-drivable at any pose.
 *   - Damping damps out any oscillation after you push it.
 *   - No spring-back to any fixed position.
 */

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <thread>

#include <franka/exception.h>
#include <franka/model.h>
#include <franka/rate_limiting.h>
#include <franka/robot.h>

#include "examples_common.h"

// ─── Gains ───────────────────────────────────────────────────────────────────
// Zero stiffness — robot tracks its own current position every tick (K=0).
// Damping only: damps velocity so the arm settles smoothly after being pushed.
const std::array<double, 7> D_GAINS = {5.0, 5.0, 5.0, 5.0, 3.0, 3.0, 2.0};

// Home pose — same as franka_server
const std::array<double, 7> HOME_Q = {
    0.0, -M_PI / 4.0, 0.0, -3.0 * M_PI / 4.0, 0.0, M_PI / 2.0, M_PI / 4.0};

// ─── Signal handling ─────────────────────────────────────────────────────────
std::atomic<bool> g_running{true};
void signal_handler(int) {
    g_running = false;
    std::cout << "\n[Hold] Interrupt received, stopping..." << std::endl;
}

// ─── Main ─────────────────────────────────────────────────────────────────────
int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: " << argv[0] << " <robot-ip>" << std::endl;
        return -1;
    }

    std::signal(SIGINT,  signal_handler);
    std::signal(SIGTERM, signal_handler);

    try {
        std::cout << "[Hold] Connecting to " << argv[1] << "..." << std::endl;
        franka::Robot robot(argv[1]);

        // Use same collision thresholds as joint_impedance_control example
        robot.setCollisionBehavior(
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}});

        franka::Model model = robot.loadModel();

        // ── Phase 1: Move to home ─────────────────────────────────────────────
        std::cout << "[Hold] Moving to home position (speed=0.3)..." << std::endl;
        MotionGenerator move_to_home(0.3, HOME_Q);
        robot.control(move_to_home);
        std::cout << "[Hold] Home reached." << std::endl;

        if (!g_running) return 0;

        // ── Phase 2: Gravity + damping hold (zero stiffness) ─────────────────
        std::cout << "[Hold] Entering gravity hold — move me anywhere, I'll stay there." << std::endl;
        std::cout << "       Ctrl+C to exit." << std::endl;

        // Print thread: shows current q + commanded tau at 2 Hz
        struct PrintData {
            std::mutex mtx;
            bool ready = false;
            std::array<double, 7> q{}, tau{};
        } pd;

        std::thread print_thread([&pd]() {
            while (g_running) {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                std::lock_guard<std::mutex> lk(pd.mtx);
                if (!pd.ready) continue;
                std::cout << "[Hold]  q (rad): [";
                for (int i = 0; i < 7; ++i) {
                    std::cout << pd.q[i];
                    if (i < 6) std::cout << ", ";
                }
                std::cout << "]  tau_cmd: [";
                for (int i = 0; i < 7; ++i) {
                    std::cout << pd.tau[i];
                    if (i < 6) std::cout << ", ";
                }
                std::cout << "]" << std::endl;
            }
        });

        auto control_cb = [&](const franka::RobotState& state,
                               franka::Duration /*dt*/) -> franka::Torques {
            std::array<double, 7> coriolis = model.coriolis(state);

            // Zero stiffness: q_d = state.q every tick → K*(q_d-q) = 0
            // Pure damping + coriolis compensation → floats at any pose
            std::array<double, 7> tau_d;
            for (int i = 0; i < 7; ++i) {
                tau_d[i] = -D_GAINS[i] * state.dq[i] + coriolis[i];
            }

            // Hardware torque-rate limiter
            tau_d = franka::limitRate(franka::kMaxTorqueRate, tau_d, state.tau_J_d);

            // Feed print thread (non-blocking try_lock — never stall the RT loop)
            if (pd.mtx.try_lock()) {
                pd.q   = state.q;
                pd.tau = tau_d;
                pd.ready = true;
                pd.mtx.unlock();
            }

            if (!g_running) {
                // Safe exit: gravity + coriolis hold
                std::array<double, 7> gravity = model.gravity(state);
                std::array<double, 7> tau_safe;
                for (int i = 0; i < 7; ++i) tau_safe[i] = coriolis[i] + gravity[i];
                return franka::MotionFinished(franka::Torques(tau_safe));
            }

            return tau_d;
        };

        robot.control(control_cb);
        std::cout << "[Hold] Control loop exited." << std::endl;

        g_running = false;
        if (print_thread.joinable()) print_thread.join();

    } catch (const franka::Exception& e) {
        std::cerr << "[Hold] Franka exception: " << e.what() << std::endl;
        g_running = false;
        return 1;
    }

    std::cout << "[Hold] Done." << std::endl;
    return 0;
}
