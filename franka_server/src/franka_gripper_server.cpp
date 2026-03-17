/**
 * franka_gripper_server.cpp
 *
 * Standalone C++ server for Franka gripper control via ZMQ and Protobuf.
 *
 * Receives GripperCommand messages (width, speed, force) from the FACTR PC
 * and moves the Franka gripper to the commanded position.
 *
 * The gripper runs a background thread that processes the latest command
 * while a polling loop watches for new ZMQ messages and signals.
 *
 * Usage:
 *   franka_gripper_server <robot-ip> [factr-ip] [gripper-cmd-port]
 *
 * Example:
 *   franka_gripper_server 192.168.1.100 127.0.0.1 5558
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include <franka/exception.h>
#include <franka/gripper.h>
#include <zmq.hpp>

#include "teleop.pb.h"

using namespace factr_teleop;

// ─── Constants ───────────────────────────────────────────────────────────────

// Max gripper width [m] — matches Franka Hand hardware maximum.
// Per-finger joint travel is [0, 0.04 m], giving a total fingertip gap of [0, 0.08 m].
constexpr double GRIPPER_MAX_WIDTH = 0.08;

// Default motion parameters (overridden per-command if provided)
constexpr double DEFAULT_SPEED = 0.05;   // [m/s]
constexpr double DEFAULT_FORCE = 10.0;   // [N]

// Width tolerance: if new command is within this of the current width, skip move
constexpr double WIDTH_DEADBAND = 0.002; // [m]

// How long to wait between gripper move attempts [ms]
constexpr int MOVE_POLL_MS = 50;

// ─── Global State ─────────────────────────────────────────────────────────────

std::atomic<bool> g_running{true};
void signal_handler(int)
{
    g_running = false;
    std::cout << "\n[Gripper] Interrupt received, shutting down..." << std::endl;
}

struct GripperCmd
{
    double width = 0.0;
    double speed = DEFAULT_SPEED;
    double force = DEFAULT_FORCE;
    bool fresh = false;   // true = new command not yet executed
};

// ─── Main ─────────────────────────────────────────────────────────────────────

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: " << argv[0]
                  << " <robot-ip> [factr-ip] [gripper-cmd-port] [gripper-state-port]" << std::endl;
        std::cerr << "  robot-ip          : IP of the Franka robot" << std::endl;
        std::cerr << "  factr-ip          : IP of the FACTR PC sending commands (default: 127.0.0.1)" << std::endl;
        std::cerr << "  gripper-cmd-port  : ZMQ port for GripperCommand SUB (default: 5558)" << std::endl;
        std::cerr << "  gripper-state-port: ZMQ port for GripperState PUB  (default: 5559)" << std::endl;
        return -1;
    }

    std::string robot_ip   = argv[1];
    std::string factr_ip   = (argc > 2) ? argv[2] : "127.0.0.1";
    std::string cmd_port   = (argc > 3) ? argv[3] : "5558";
    std::string state_port = (argc > 4) ? argv[4] : "5559";

    std::signal(SIGINT,  signal_handler);
    std::signal(SIGTERM, signal_handler);

    // ─── ZMQ Setup ────────────────────────────────────────────────────────────

    zmq::context_t context(1);

    // SUB: receives GripperCommand from FACTR PC / viewer
    zmq::socket_t sub_socket(context, zmq::socket_type::sub);
    sub_socket.set(zmq::sockopt::conflate, 1);           // keep only latest command
    sub_socket.set(zmq::sockopt::rcvtimeo, 100);         // 100 ms timeout for Ctrl+C responsiveness

    std::string sub_addr = "tcp://" + factr_ip + ":" + cmd_port;
    try
    {
        sub_socket.connect(sub_addr);
        sub_socket.set(zmq::sockopt::subscribe, "");
        std::cout << "[Gripper] SUB connected to " << sub_addr << std::endl;
    }
    catch (const zmq::error_t &e)
    {
        std::cerr << "[Gripper] Failed to connect SUB: " << e.what() << std::endl;
        return -1;
    }

    // PUB: publishes GripperState so viewer / recorder can track real gripper position
    zmq::socket_t pub_socket(context, zmq::socket_type::pub);
    pub_socket.set(zmq::sockopt::conflate, 1);
    std::string pub_addr = "tcp://*:" + state_port;
    try
    {
        pub_socket.bind(pub_addr);
        std::cout << "[Gripper] State PUB bound to " << pub_addr << std::endl;
    }
    catch (const zmq::error_t &e)
    {
        std::cerr << "[Gripper] Failed to bind state PUB: " << e.what() << std::endl;
        return -1;
    }

    // ─── Gripper Connection & Homing ─────────────────────────────────────────

    franka::Gripper gripper(robot_ip);
    std::cout << "[Gripper] Connected to gripper at " << robot_ip << std::endl;

    std::cout << "[Gripper] Homing..." << std::endl;
    gripper.homing();

    franka::GripperState gs = gripper.readOnce();
    std::cout << "[Gripper] Homing done. max_width=" << gs.max_width
              << " m, current width=" << gs.width << " m" << std::endl;

    // Open gripper to max commanded width on startup
    gripper.move(GRIPPER_MAX_WIDTH, DEFAULT_SPEED);
    std::cout << "[Gripper] Ready. Waiting for GripperCommand on port " << cmd_port << "..." << std::endl;

    // ─── Gripper Execution Thread ─────────────────────────────────────────────
    // The Franka gripper's move/grasp calls are blocking; run them in a
    // dedicated thread so ZMQ receiving is never blocked.

    std::mutex cmd_mutex;
    GripperCmd pending_cmd;
    double current_width = gs.width;

    std::thread gripper_thread([&]()
    {
        while (g_running)
        {
            GripperCmd cmd;
            {
                std::lock_guard<std::mutex> lock(cmd_mutex);
                if (!pending_cmd.fresh)
                {
                    // nothing new — sleep and retry
                }
                else
                {
                    cmd = pending_cmd;
                    pending_cmd.fresh = false;
                }
            }

            if (cmd.fresh)
            {
                // Skip if within deadband of current position
                if (std::abs(cmd.width - current_width) < WIDTH_DEADBAND)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(MOVE_POLL_MS));
                    continue;
                }

                try
                {
                    double target = std::max(0.0, std::min(cmd.width, GRIPPER_MAX_WIDTH));
                    double speed  = (cmd.speed > 0.0) ? cmd.speed : DEFAULT_SPEED;

                    // Always use move() for position tracking — grasp() is for
                    // object detection with force hold, not open-loop control.
                    gripper.move(target, speed);

                    franka::GripperState gs = gripper.readOnce();
                    current_width = gs.width;
                    std::cout << "[Gripper] Moved to " << current_width
                              << " m (target=" << target << " m)" << std::endl;

                    // Publish updated state immediately after move completes
                    GripperState state_msg;
                    state_msg.set_width(gs.width);
                    state_msg.set_max_width(gs.max_width);
                    state_msg.set_is_grasped(gs.is_grasped);
                    state_msg.set_timestamp_us(
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::system_clock::now().time_since_epoch()).count());
                    std::string serialized;
                    state_msg.SerializeToString(&serialized);
                    pub_socket.send(zmq::message_t(serialized.data(), serialized.size()),
                                    zmq::send_flags::dontwait);
                }
                catch (const franka::Exception &e)
                {
                    std::cerr << "[Gripper] Move error: " << e.what() << std::endl;
                    // Try to stop and recover
                    try { gripper.stop(); } catch (...) {}
                }
            }
            else
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(MOVE_POLL_MS));
            }
        }
    });

    // ─── Background state publisher (10 Hz) ──────────────────────────────────
    // Publishes GripperState even when no move is happening, so the viewer
    // always has an up-to-date position on connect.
    std::thread state_pub_thread([&]()
    {
        while (g_running)
        {
            try
            {
                franka::GripperState gs = gripper.readOnce();
                GripperState state_msg;
                state_msg.set_width(gs.width);
                state_msg.set_max_width(gs.max_width);
                state_msg.set_is_grasped(gs.is_grasped);
                state_msg.set_timestamp_us(
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::system_clock::now().time_since_epoch()).count());
                std::string serialized;
                state_msg.SerializeToString(&serialized);
                pub_socket.send(zmq::message_t(serialized.data(), serialized.size()),
                                zmq::send_flags::dontwait);
            }
            catch (...) {}
            std::this_thread::sleep_for(std::chrono::milliseconds(100));  // 10 Hz
        }
    });

    // ─── ZMQ Receive Loop ─────────────────────────────────────────────────────

    GripperCommand proto_cmd;
    uint64_t cmd_count = 0;

    while (g_running)
    {
        try
        {
            zmq::message_t msg;
            auto res = sub_socket.recv(msg, zmq::recv_flags::none);
            if (!res) continue;  // timeout — recheck g_running

            if (proto_cmd.ParseFromArray(msg.data(), msg.size()))
            {
                double w = proto_cmd.width();
                double s = (proto_cmd.speed() > 0.0) ? proto_cmd.speed() : DEFAULT_SPEED;
                double f = (proto_cmd.force() > 0.0) ? proto_cmd.force() : DEFAULT_FORCE;

                {
                    std::lock_guard<std::mutex> lock(cmd_mutex);
                    pending_cmd.width = w;
                    pending_cmd.speed = s;
                    pending_cmd.force = f;
                    pending_cmd.fresh = true;
                }

                ++cmd_count;
                if (cmd_count % 50 == 1)  // print every ~50 cmds to avoid spam
                {
                    std::cout << "[Gripper] cmd #" << cmd_count
                              << "  width=" << w << " m"
                              << "  speed=" << s << " m/s"
                              << "  force=" << f << " N" << std::endl;
                }
            }
        }
        catch (const zmq::error_t &)
        {
            break;  // socket closed on shutdown
        }
    }

    // ─── Cleanup ──────────────────────────────────────────────────────────────

    g_running = false;
    sub_socket.close();
    pub_socket.close();

    if (state_pub_thread.joinable())
        state_pub_thread.join();
    if (gripper_thread.joinable())
        gripper_thread.join();

    // Open gripper on exit so the hand doesn't stay clamped
    try
    {
        gripper.move(GRIPPER_MAX_WIDTH, DEFAULT_SPEED);
        std::cout << "[Gripper] Opened on shutdown." << std::endl;
    }
    catch (...) {}

    std::cout << "[Gripper] Shutdown complete." << std::endl;
    return 0;
}
