/**
 * franka_gripper_server.cpp
 *
 * Standalone C++ server for Franka gripper control via ZMQ and Protobuf.
 *
 * Two ZMQ sockets:
 *
 *   REP  (gripper-cmd-port,   default 5558)
 *        Service interface — blocks until a GripperAction arrives, executes
 *        the OPEN or CLOSE move synchronously, then replies with a serialised
 *        GripperState.  One request → one blocking gripper move → one reply.
 *
 *   PUB  (gripper-state-port, default 5559)
 *        Broadcasts GripperState at ~10 Hz so any viewer / recorder always
 *        has an up-to-date position without needing to issue a command.
 *
 * Usage:
 *   franka_gripper_server <robot-ip> [factr-ip] [gripper-cmd-port] [gripper-state-port]
 *
 * Example:
 *   franka_gripper_server 192.168.1.100 127.0.0.1 5558 5559
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>

#include <franka/exception.h>
#include <franka/gripper.h>
#include <zmq.hpp>

#include "teleop.pb.h"

using namespace factr_teleop;

// ─── Constants ───────────────────────────────────────────────────────────────

// Max gripper width [m] — Franka Hand hardware maximum (2 × 0.04 m per finger).
constexpr double GRIPPER_MAX_WIDTH = 0.08;

constexpr double DEFAULT_SPEED = 0.05;  // [m/s]
constexpr double DEFAULT_FORCE = 10.0;  // [N]  (used for grasp on CLOSE)

// ─── Global State ─────────────────────────────────────────────────────────────

std::atomic<bool> g_running{true};
void signal_handler(int)
{
    g_running = false;
    std::cout << "\n[Gripper] Interrupt received, shutting down..." << std::endl;
}

// ─── Helpers ──────────────────────────────────────────────────────────────────

// Build and serialise a GripperState protobuf from a hardware snapshot.
static std::string make_state_msg(const franka::GripperState &gs)
{
    GripperState msg;
    msg.set_width(gs.width);
    msg.set_max_width(gs.max_width);
    msg.set_is_grasped(gs.is_grasped);
    msg.set_timestamp_us(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    std::string out;
    msg.SerializeToString(&out);
    return out;
}

// ─── Main ─────────────────────────────────────────────────────────────────────

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::cerr << "Usage: " << argv[0]
                  << " <robot-ip> [factr-ip] [gripper-cmd-port] [gripper-state-port]\n"
                  << "  robot-ip           : IP of the Franka robot\n"
                  << "  factr-ip           : IP of the FACTR PC sending commands (default: 127.0.0.1)\n"
                  << "  gripper-cmd-port   : ZMQ REP port for GripperAction service (default: 5558)\n"
                  << "  gripper-state-port : ZMQ PUB port for GripperState broadcast (default: 5559)\n";
        return -1;
    }

    const std::string robot_ip   = argv[1];
    const std::string factr_ip   = (argc > 2) ? argv[2] : "127.0.0.1";
    const std::string cmd_port   = (argc > 3) ? argv[3] : "5558";
    const std::string state_port = (argc > 4) ? argv[4] : "5559";

    std::signal(SIGINT,  signal_handler);
    std::signal(SIGTERM, signal_handler);

    // ─── ZMQ Setup ────────────────────────────────────────────────────────────

    zmq::context_t context(1);

    // REP: service socket — receives GripperAction, replies with GripperState.
    // Bound on the robot PC; the client (teleop / GUI) connects to it.
    zmq::socket_t rep_socket(context, zmq::socket_type::rep);
    rep_socket.set(zmq::sockopt::rcvtimeo, 100);  // 100 ms poll so Ctrl+C works
    const std::string rep_addr = "tcp://*:" + cmd_port;
    try
    {
        rep_socket.bind(rep_addr);
        std::cout << "[Gripper] REP service bound to " << rep_addr << std::endl;
    }
    catch (const zmq::error_t &e)
    {
        std::cerr << "[Gripper] Failed to bind REP: " << e.what() << std::endl;
        return -1;
    }

    // PUB: broadcasts GripperState at 10 Hz — no request needed.
    zmq::socket_t pub_socket(context, zmq::socket_type::pub);
    pub_socket.set(zmq::sockopt::conflate, 1);
    const std::string pub_addr = "tcp://*:" + state_port;
    try
    {
        pub_socket.bind(pub_addr);
        std::cout << "[Gripper] State PUB bound to " << pub_addr << std::endl;
    }
    catch (const zmq::error_t &e)
    {
        std::cerr << "[Gripper] Failed to bind PUB: " << e.what() << std::endl;
        return -1;
    }

    // ─── Gripper Connection & Homing ─────────────────────────────────────────

    franka::Gripper gripper(robot_ip);
    std::cout << "[Gripper] Connected to gripper at " << robot_ip << std::endl;

    std::cout << "[Gripper] Homing..." << std::endl;
    gripper.homing();

    {
        franka::GripperState gs = gripper.readOnce();
        std::cout << "[Gripper] Homing done. max_width=" << gs.max_width
                  << " m, current width=" << gs.width << " m" << std::endl;
    }

    // Start open.
    gripper.move(GRIPPER_MAX_WIDTH, DEFAULT_SPEED);
    std::cout << "[Gripper] Ready.\n"
              << "  REP service (OPEN/CLOSE) on port " << cmd_port << "\n"
              << "  State PUB              on port " << state_port << std::endl;

    // ─── Background State Publisher (10 Hz) ───────────────────────────────────

    std::thread state_pub_thread([&]()
    {
        while (g_running)
        {
            try
            {
                franka::GripperState gs = gripper.readOnce();
                std::string serialized  = make_state_msg(gs);
                pub_socket.send(zmq::message_t(serialized.data(), serialized.size()),
                                zmq::send_flags::dontwait);
            }
            catch (...) {}
            std::this_thread::sleep_for(std::chrono::milliseconds(100));  // 10 Hz
        }
    });

    // ─── REP Service Loop ─────────────────────────────────────────────────────
    // Each iteration: wait for a GripperAction request → execute move → reply.
    // The move is blocking (Franka SDK), which is fine because the REP pattern
    // guarantees the client waits for the reply before sending a new request.

    GripperAction action;
    uint64_t cmd_count = 0;

    while (g_running)
    {
        // --- receive request ---
        zmq::message_t req_msg;
        auto res = rep_socket.recv(req_msg, zmq::recv_flags::none);
        if (!res)
            continue;  // rcvtimeo hit — loop back to check g_running

        if (!action.ParseFromArray(req_msg.data(), req_msg.size()))
        {
            std::cerr << "[Gripper] Failed to parse GripperAction — ignoring." << std::endl;
            // REP *must* reply before it can receive again; send current state as NAK.
            franka::GripperState gs = gripper.readOnce();
            std::string reply       = make_state_msg(gs);
            rep_socket.send(zmq::message_t(reply.data(), reply.size()), zmq::send_flags::none);
            continue;
        }

        ++cmd_count;
        const bool is_open = (action.command() == GripperAction::OPEN);
        std::cout << "[Gripper] #" << cmd_count
                  << "  command=" << (is_open ? "OPEN" : "CLOSE") << std::endl;

        // --- execute move ---
        try
        {
            if (is_open)
                gripper.move(GRIPPER_MAX_WIDTH, DEFAULT_SPEED);
            else
                gripper.move(0.0, DEFAULT_SPEED);
        }
        catch (const franka::Exception &e)
        {
            std::cerr << "[Gripper] Move error: " << e.what() << std::endl;
            try { gripper.stop(); } catch (...) {}
        }

        // --- reply with updated state ---
        franka::GripperState gs = gripper.readOnce();
        std::cout << "[Gripper] Done. width=" << gs.width << " m" << std::endl;

        std::string reply = make_state_msg(gs);
        rep_socket.send(zmq::message_t(reply.data(), reply.size()), zmq::send_flags::none);
    }

    // ─── Cleanup ──────────────────────────────────────────────────────────────

    g_running = false;
    rep_socket.close();
    pub_socket.close();

    if (state_pub_thread.joinable())
        state_pub_thread.join();

    // Open gripper on exit so the hand doesn't stay clamped.
    try
    {
        gripper.move(GRIPPER_MAX_WIDTH, DEFAULT_SPEED);
        std::cout << "[Gripper] Opened on shutdown." << std::endl;
    }
    catch (...) {}

    std::cout << "[Gripper] Shutdown complete." << std::endl;
    return 0;
}
