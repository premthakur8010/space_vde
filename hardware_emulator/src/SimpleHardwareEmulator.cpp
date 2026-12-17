#define GLM_ENABLE_EXPERIMENTAL
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#undef APIENTRY
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
#include <windows.h>
#include <mmsystem.h>
#pragma comment(lib, "winmm.lib")
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>
using SOCKET = int;
#define INVALID_SOCKET (-1)
#define SOCKET_ERROR (-1)
#define closesocket close
#endif

#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include <iostream>
#include <chrono>
#include <thread>
#include <atomic>
#include <random>
#include <cmath>
#include <array>
#include <vector>
#include <string>
#include <iomanip>
#include <mutex>
#include <fstream>
#include <ctime>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/quaternion.hpp>
#include <Eigen/Dense>

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

#include "UdpPackets.h"

// Exit flag
std::atomic<bool> g_exitEmulator{false};
std::string g_targetIp = "127.0.0.1";

// Constant variables
static const int RECV_PORT = 5006;
static const int SEND_PORT = 5005;
static const double Y_HOME = 0.0250;            // benchtop home height (m) corresponding to relPosX = -0.550m
static const double Y_CONTACT_PLANE = 0.0687;   // contact plane at y = 0.0687m corresponding to relPosX = 0.0m
static const double SIM_APPROACH_STROKE = 0.550;// space_vde pre-contact approach stroke (m)
static const double MAX_PENETRATION_M = 0.015;  // max benchtop penetration clamp above Y_CONTACT_PLANE (m)
static const double MAX_LATERAL_M = 0.050;      // max benchtop lateral sway clamp (m)
static const double MAX_TILT_DEG = 10.0;        // max benchtop orientation clamp (deg)

// Stewart Platform Anchor Coordinates
const glm::vec3 g_pBase[6] = {
    glm::vec3(-0.104173f, -0.210399f, -0.122648f),
    glm::vec3(-0.170219f, -0.210304f, -0.00765771f),
    glm::vec3(-0.0686583f, -0.210623f, 0.176443f),
    glm::vec3(0.06398f, -0.210373f, 0.176316f),
    glm::vec3(0.17266f, -0.210262f, -0.00366677f),
    glm::vec3(0.106214f, -0.210014f, -0.118504f)
};

const glm::vec3 g_pTopHome[6] = {
    glm::vec3(-0.0350125f, -0.0735405f, -0.0933154f),
    glm::vec3(-0.112709f, -0.0735241f, 0.0411949f),
    glm::vec3(-0.0776842f, -0.0735274f, 0.102011f),
    glm::vec3(0.0775125f, -0.0735148f, 0.102005f),
    glm::vec3(0.11276f, -0.0735572f, 0.0413958f),
    glm::vec3(0.0350263f, -0.0735401f, -0.0932022f)
};

// Hexagonal Load Cell Sensor Positions in Platform Body Frame (radius = 0.15m)
// Swapped Y and Z coordinates so Y is the vertical axis matching the physical platform coordinate system
const glm::vec3 g_sensorPositionsBody[6] = {
    glm::vec3(0.15f * cosf(0.0f * glm::pi<float>() / 3.0f), 0.0f, 0.15f * sinf(0.0f * glm::pi<float>() / 3.0f)),
    glm::vec3(0.15f * cosf(1.0f * glm::pi<float>() / 3.0f), 0.0f, 0.15f * sinf(1.0f * glm::pi<float>() / 3.0f)),
    glm::vec3(0.15f * cosf(2.0f * glm::pi<float>() / 3.0f), 0.0f, 0.15f * sinf(2.0f * glm::pi<float>() / 3.0f)),
    glm::vec3(0.15f * cosf(3.0f * glm::pi<float>() / 3.0f), 0.0f, 0.15f * sinf(3.0f * glm::pi<float>() / 3.0f)),
    glm::vec3(0.15f * cosf(4.0f * glm::pi<float>() / 3.0f), 0.0f, 0.15f * sinf(4.0f * glm::pi<float>() / 3.0f)),
    glm::vec3(0.15f * cosf(5.0f * glm::pi<float>() / 3.0f), 0.0f, 0.15f * sinf(5.0f * glm::pi<float>() / 3.0f))
};

// 6-DOF Pose structure — uses double precision (dvec3) so the FK Newton-Raphson
// Jacobian finite-difference perturbations (epsilon=1e-5) are never rounded away
// by float's limited ~7 significant digits. Using float caused rotation columns
// to become numerically zero once Roll/Pitch accumulated any value, making the
// 6x6 Jacobian singular and the solver diverge to \u00b1270\u00b0+ within seconds.
struct Pose {
    glm::dvec3 p; // Position (m) in benchtop frame: X=lateral, Y=vertical height, Z=lateral
    glm::dvec3 r; // Rotation (roll, pitch, yaw in degrees)
};

// Map canonical space_vde Simulation Frame command into benchtop Stewart platform Pose
Pose simCommandToBenchtopPose(const HardwareCommandPacket& cmdPkt) {
    Pose target{};
    double targetY_emu = Y_HOME;
    if (cmdPkt.relPosX <= 0.0) {
        const double progress = std::clamp((cmdPkt.relPosX + SIM_APPROACH_STROKE) / SIM_APPROACH_STROKE, 0.0, 1.0);
        targetY_emu = Y_HOME + progress * (Y_CONTACT_PLANE - Y_HOME);
    } else {
        targetY_emu = Y_CONTACT_PLANE + std::min(cmdPkt.relPosX, MAX_PENETRATION_M);
    }
    const double targetX_emu = std::clamp(cmdPkt.relPosY, -MAX_LATERAL_M, MAX_LATERAL_M);
    const double targetZ_emu = std::clamp(cmdPkt.relPosZ, -MAX_LATERAL_M, MAX_LATERAL_M);
    target.p = glm::dvec3(targetX_emu, targetY_emu, targetZ_emu);

    glm::dquat qIn(cmdPkt.relQuatW, cmdPkt.relQuatX, cmdPkt.relQuatY, cmdPkt.relQuatZ);
    const double qNorm = glm::length(qIn);
    if (qNorm > 1e-9) {
        qIn /= qNorm;
    } else {
        qIn = glm::dquat(1.0, 0.0, 0.0, 0.0);
    }
    glm::dvec3 eulerDeg = glm::degrees(glm::eulerAngles(qIn));
    eulerDeg.x = std::clamp(eulerDeg.x, -MAX_TILT_DEG, MAX_TILT_DEG);
    eulerDeg.y = std::clamp(eulerDeg.y, -MAX_TILT_DEG, MAX_TILT_DEG);
    eulerDeg.z = std::clamp(eulerDeg.z, -MAX_TILT_DEG, MAX_TILT_DEG);
    target.r = eulerDeg;
    return target;
}

// Convert FK-solved benchtop Pose back into canonical space_vde Simulation Frame
void benchtopPoseToSimTelemetry(const Pose& benchtopPose, HardwareTelemetryPacket& telPkt) {
    if (benchtopPose.p.y <= Y_CONTACT_PLANE) {
        const double progress = (benchtopPose.p.y - Y_HOME) / (Y_CONTACT_PLANE - Y_HOME);
        telPkt.measPosX = -SIM_APPROACH_STROKE + progress * SIM_APPROACH_STROKE;
    } else {
        telPkt.measPosX = benchtopPose.p.y - Y_CONTACT_PLANE;
    }
    telPkt.measPosY = benchtopPose.p.x;
    telPkt.measPosZ = benchtopPose.p.z;

    const glm::dquat qOut = glm::normalize(glm::dquat(glm::radians(benchtopPose.r)));
    telPkt.measQuatW = qOut.w;
    telPkt.measQuatX = qOut.x;
    telPkt.measQuatY = qOut.y;
    telPkt.measQuatZ = qOut.z;
}

// State representation
struct LegState {
    double l;      // Current leg length (m)
    double l_dot;  // Leg velocity (m/s)
    double l_target; // Target leg length (m)
};

// Thread-safe Diagnostic Snapshot structure
struct StateSnapshot {
    uint64_t ticks = 0;
    double simTime = 0.0;
    Pose currentPose{};
    Pose targetPose{};
    std::array<double, 6> legLengths{};
    std::array<double, 6> legTargets{};
    std::array<double, 6> legVelocities{};
    uint64_t packetsSent = 0;
    uint64_t packetsReceived = 0;
    bool watchdogWarningActive = false;
    double loopFrequencyHz = 500.0;
    bool isConnected = false;
    uint8_t contactActive = 0;
    double fy = 0.0;
    double maxPenetration = 0.0;
};

std::mutex g_snapshotMutex;
StateSnapshot g_snapshot;

// CSV Pose Logger globals
std::atomic<bool> g_csvLoggingEnabled{false};
std::mutex g_csvMutex;
std::ofstream g_poseCsv;
std::string g_poseCsvFilename;

void updateSnapshot(const StateSnapshot& snap) {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    g_snapshot = snap;
}

StateSnapshot getSnapshot() {
    std::lock_guard<std::mutex> lock(g_snapshotMutex);
    return g_snapshot;
}

// Inverse kinematics: computes 6 leg lengths given a pose
std::array<double, 6> computeLegLengthsForPose(const Pose& pose) {
    std::array<double, 6> lengths;
    glm::dmat4 T = glm::translate(glm::dmat4(1.0), pose.p) *
                   glm::toMat4(glm::dquat(glm::radians(pose.r)));
    for (int i = 0; i < 6; ++i) {
        glm::dvec3 top = glm::dvec3(T * glm::dvec4(g_pTopHome[i], 1.0));
        lengths[i] = glm::length(top - glm::dvec3(g_pBase[i]));
    }
    return lengths;
}

// Forward kinematics: solves for 6-DOF pose given 6 leg lengths using Newton-Raphson
Pose solveForwardKinematics(const std::array<double, 6>& targetLengths, const Pose& seedPose) {
    Pose guess = seedPose;
    const double epsilon = 1e-5;
    const int maxIterations = 10; // Reduced: overdamped system converges in 3-5 iters
    const double tolerance = 1e-6;

    for (int iter = 0; iter < maxIterations; ++iter) {
        std::array<double, 6> currLengths = computeLegLengthsForPose(guess);
        
        // Compute residual vector
        Eigen::Matrix<double, 6, 1> F_residual;
        double normF = 0.0;
        for (int i = 0; i < 6; ++i) {
            F_residual(i) = currLengths[i] - targetLengths[i];
            normF += F_residual(i) * F_residual(i);
        }
        normF = std::sqrt(normF);

        // Check convergence
        if (normF < tolerance) {
            break;
        }

        // Compute 6x6 numerical Jacobian using Finite Differences
        Eigen::Matrix<double, 6, 6> J;
        for (int j = 0; j < 6; ++j) {
            Pose perturbedPlus = guess;
            Pose perturbedMinus = guess;
            
            if (j < 3) {
                perturbedPlus.p[j] += epsilon;
                perturbedMinus.p[j] -= epsilon;
            } else {
                perturbedPlus.r[j - 3] += epsilon;
                perturbedMinus.r[j - 3] -= epsilon;
            }

            std::array<double, 6> lenPlus = computeLegLengthsForPose(perturbedPlus);
            std::array<double, 6> lenMinus = computeLegLengthsForPose(perturbedMinus);

            for (int i = 0; i < 6; ++i) {
                J(i, j) = (lenPlus[i] - lenMinus[i]) / (2.0 * epsilon);
            }
        }

        // Solve J * delta_x = -F_residual
        Eigen::Matrix<double, 6, 1> delta = J.colPivHouseholderQr().solve(-F_residual);

        // Check if solver failed
        if (!delta.allFinite()) {
            break;
        }

        // Update pose guess
        guess.p.x += delta(0);
        guess.p.y += delta(1);
        guess.p.z += delta(2);
        guess.r.x += delta(3);
        guess.r.y += delta(4);
        guess.r.z += delta(5);
    }

    // Check if the final solution converged within tolerance
    std::array<double, 6> finalLengths = computeLegLengthsForPose(guess);
    double finalNorm = 0.0;
    for (int i = 0; i < 6; ++i) {
        double diff = finalLengths[i] - targetLengths[i];
        finalNorm += diff * diff;
    }
    finalNorm = std::sqrt(finalNorm);
    if (finalNorm > 1e-4) {
        return seedPose;
    }

    // Divergence guard: if the FK result is physically impossible for this platform
    // (position >1m from origin, or rotation >90deg on any axis), the solver failed.
    // Return the seed pose unchanged rather than propagating garbage that compounds
    // each tick and blows up to ±270°+ within a few seconds.
    const bool positionDiverged =
        std::abs(guess.p.x) > 1.0 || std::abs(guess.p.z) > 1.0 ||
        guess.p.y < 0.0 || guess.p.y > 0.5;
    const bool rotationDiverged =
        std::abs(guess.r.x) > 90.0 || std::abs(guess.r.y) > 90.0 ||
        std::abs(guess.r.z) > 90.0;
    if (positionDiverged || rotationDiverged) {
        return seedPose; // Keep last known-good pose
    }

    return guess;
}

// Background simulation & socket thread (runs at rigid 500 Hz)
void simulationThreadMain() {
#ifdef _WIN32
    timeBeginPeriod(1);
    HANDLE process = GetCurrentProcess();
    SetPriorityClass(process, HIGH_PRIORITY_CLASS);
    HANDLE threadHandle = GetCurrentThread();
    SetThreadPriority(threadHandle, THREAD_PRIORITY_TIME_CRITICAL);
#endif

    // Initialize Socket
#ifdef _WIN32
    WSADATA wsaData;
    int wsaResult = WSAStartup(MAKEWORD(2, 2), &wsaData);
    if (wsaResult != 0) {
        std::cerr << "[SOCKET] Background WSAStartup failed\n";
        return;
    }
    SOCKET udpSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#else
    SOCKET udpSocket = socket(AF_INET, SOCK_DGRAM, 0);
#endif
    if (udpSocket == INVALID_SOCKET) {
        std::cerr << "[SOCKET] Socket creation failed\n";
#ifdef _WIN32
        WSACleanup();
#endif
        return;
    }

    // Enable SO_REUSEADDR
    int reuse = 1;
    setsockopt(udpSocket, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    // Enable non-blocking
#ifdef _WIN32
    u_long nonBlocking = 1;
    ioctlsocket(udpSocket, FIONBIO, &nonBlocking);
#else
    int flags = fcntl(udpSocket, F_GETFL, 0);
    fcntl(udpSocket, F_SETFL, flags | O_NONBLOCK);
#endif

    // Bind to RX Port
    sockaddr_in localAddr{};
    localAddr.sin_family = AF_INET;
    localAddr.sin_port = htons(RECV_PORT);
    localAddr.sin_addr.s_addr = INADDR_ANY;
    if (bind(udpSocket, reinterpret_cast<sockaddr*>(&localAddr), sizeof(localAddr)) == SOCKET_ERROR) {
        std::cerr << "[SOCKET] Bind to port " << RECV_PORT << " failed\n";
        closesocket(udpSocket);
#ifdef _WIN32
        WSACleanup();
#endif
        return;
    } else {
        std::cout << "[SOCKET] Bound RX to port " << RECV_PORT << "\n";
    }

    // Setup TX -- send feedback to target IP at SEND_PORT
    sockaddr_in targetAddr{};
    targetAddr.sin_family = AF_INET;
    targetAddr.sin_port = htons(SEND_PORT);
    inet_pton(AF_INET, g_targetIp.c_str(), &targetAddr.sin_addr);

    // Motor parameters (zeta = 1.25, omega_n = 250.0: Overdamped system)
    const double zeta = 1.25;
    const double omega_n = 250.0;
    const double dt = 0.002; // 500 Hz

    // Pose states
    Pose currentPose;
    currentPose.p = glm::dvec3(0.0, 0.025, 0.0); // flat home pose (Y is vertical, 0.025m height)
    currentPose.r = glm::dvec3(0.0, 0.0, 0.0);
    Pose lastPose = currentPose;

    // Buffer for delay (4-deep queue for 8ms response lag)
    std::vector<Pose> commandBuffer(4, currentPose);
    Pose lastReceivedTarget = currentPose;

    std::array<double, 6> homeLegLengths = computeLegLengthsForPose(currentPose);
    std::array<LegState, 6> legs;
    for (int i = 0; i < 6; ++i) {
        legs[i].l = homeLegLengths[i];
        legs[i].l_dot = 0.0;
        legs[i].l_target = homeLegLengths[i];
    }

    uint64_t ticks = 0;
    uint64_t packetsSent = 0;
    uint64_t packetsReceived = 0;

    auto lastCommandTime = std::chrono::steady_clock::now();
    bool watchdogWarningActive = false;
    bool hasReceivedFirstCommand = false;
    bool holdModeActive = false;

    // Self-animating demo trajectory state
    double demoPhase = 0.0;  // drives all oscillations

    using Clock = std::chrono::steady_clock;
    auto nextTick = Clock::now();
    const auto tickInterval = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(dt));
    auto startWallTime = Clock::now();
    auto lastFreqCheckTime = Clock::now();
    uint64_t ticksAtLastCheck = 0;
    double currentFrequencyHz = 500.0;

    while (!g_exitEmulator.load()) {
        ticks++;
        lastPose = currentPose;

        // Loop Frequency tracking
        auto nowTime = Clock::now();
        double elapsedSec = std::chrono::duration<double>(nowTime - lastFreqCheckTime).count();
        if (elapsedSec >= 1.0) {
            currentFrequencyHz = static_cast<double>(ticks - ticksAtLastCheck) / elapsedSec;
            ticksAtLastCheck = ticks;
            lastFreqCheckTime = nowTime;
        }

        // Receive Master HIL Command Packets (drain buffer)
        HardwareCommandPacket cmdPkt{};
        sockaddr_in senderAddr{};
#ifdef _WIN32
        int senderLen = sizeof(senderAddr);
#else
        socklen_t senderLen = sizeof(senderAddr);
#endif
        bool packetReceivedThisTick = false;

        while (true) {
            HardwareCommandPacket tempPkt{};
            int bytesRead = recvfrom(udpSocket, reinterpret_cast<char*>(&tempPkt), sizeof(tempPkt),
                                     0, reinterpret_cast<sockaddr*>(&senderAddr), &senderLen);
            if (bytesRead == static_cast<int>(sizeof(HardwareCommandPacket)) &&
                tempPkt.magic == VDE_HIL_MAGIC &&
                tempPkt.version == VDE_HIL_VERSION) {
                cmdPkt = tempPkt;
                packetReceivedThisTick = true;
            } else if (bytesRead <= 0) {
                break;
            }
        }

        demoPhase += dt;

        if (packetReceivedThisTick) {
            packetsReceived++;
            lastCommandTime = Clock::now();
            hasReceivedFirstCommand = true;
            watchdogWarningActive = false;

            if (cmdPkt.commandMode == static_cast<uint8_t>(HardwareCommandMode::STOP_HOLD)) {
                holdModeActive = true;
                lastReceivedTarget = currentPose;
                std::fill(commandBuffer.begin(), commandBuffer.end(), currentPose);
            } else if (cmdPkt.commandMode == static_cast<uint8_t>(HardwareCommandMode::RESET_HOME)) {
                holdModeActive = false;
                currentPose.p = glm::dvec3(0.0, Y_HOME, 0.0);
                currentPose.r = glm::dvec3(0.0, 0.0, 0.0);
                lastPose = currentPose;
                lastReceivedTarget = currentPose;
                std::fill(commandBuffer.begin(), commandBuffer.end(), currentPose);
                homeLegLengths = computeLegLengthsForPose(currentPose);
                for (int i = 0; i < 6; ++i) {
                    legs[i].l = homeLegLengths[i];
                    legs[i].l_dot = 0.0;
                    legs[i].l_target = homeLegLengths[i];
                }
            } else {
                holdModeActive = false;
                lastReceivedTarget = simCommandToBenchtopPose(cmdPkt);
            }
        } else {
            // Only flag watchdog if a DT has previously connected in TRACK_POSE mode and gone silent
            auto timeSinceLastCommand = Clock::now() - lastCommandTime;
            if (hasReceivedFirstCommand) {
                if (!holdModeActive && timeSinceLastCommand > std::chrono::milliseconds(100)) {
                    watchdogWarningActive = true;
                }
                // If watchdog is active or we just didn't get a packet this tick,
                // we hold the last received target pose.
            } else {
                // If we have never received any command (not connected yet),
                // we stay constant at the home pose.
                lastReceivedTarget.p = glm::dvec3(0.0, Y_HOME, 0.0);
                lastReceivedTarget.r = glm::dvec3(0.0, 0.0, 0.0);
            }
        }

        // Manage command buffer queue for delay
        commandBuffer.erase(commandBuffer.begin());
        commandBuffer.push_back(lastReceivedTarget);

        Pose targetPose = commandBuffer[0];

        // Leg targets
        std::array<double, 6> targetLengths = computeLegLengthsForPose(targetPose);
        for (int i = 0; i < 6; ++i) {
            legs[i].l_target = targetLengths[i];
        }

        // 2nd order ODE overdamped motor physics
        std::array<double, 6> currLengths;
        for (int i = 0; i < 6; ++i) {
            double l_ddot = -2.0 * zeta * omega_n * legs[i].l_dot - (omega_n * omega_n) * (legs[i].l - legs[i].l_target);
            legs[i].l_dot += l_ddot * dt;
            legs[i].l += legs[i].l_dot * dt;

            // Leg limits clamp
            if (legs[i].l < 0.15) {
                legs[i].l = 0.15;
                legs[i].l_dot = 0.0;
            } else if (legs[i].l > 0.258) {
                legs[i].l = 0.258;
                legs[i].l_dot = 0.0;
            }
            currLengths[i] = legs[i].l;
        }

        // Forward Kinematics -- run every 10 ticks (50 Hz) instead of every tick.
        // ODE + UDP still run at full 500 Hz. FK only needed for display/telemetry pose.
        if (ticks % 10 == 0) {
            currentPose = solveForwardKinematics(currLengths, currentPose);
        }

        // Contact detection using the 6 hexagonal corners of the platform
        glm::dmat4 rotationMatrix = glm::toMat4(glm::dquat(glm::radians(currentPose.r)));
        uint8_t contactActive = 0;
        double fy_val = 0.0;
        double max_penetration = 0.0;
        for (int i = 0; i < 6; ++i) {
            glm::dvec3 r_i = glm::dvec3(rotationMatrix * glm::dvec4(g_sensorPositionsBody[i], 1.0));
            glm::dvec3 p_sensor_world = currentPose.p + r_i;
            double penetration = p_sensor_world.y - 0.0687; // contact plane at Y = 0.0687m
            if (penetration > 0.0) {
                contactActive = 1;
                fy_val += 5000.0 * penetration; // Sum normal forces
                if (penetration > max_penetration) {
                    max_penetration = penetration;
                }
            }
        }

        // Pack and Send Master HIL Telemetry (225B)
        HardwareTelemetryPacket telPkt{};
        telPkt.magic    = VDE_HIL_MAGIC;
        telPkt.version  = VDE_HIL_VERSION;
        telPkt.sequence = ticks;
        telPkt.timeS    = std::chrono::duration<double>(Clock::now() - startWallTime).count();

        benchtopPoseToSimTelemetry(currentPose, telPkt);

        for (int i = 0; i < 6; ++i) {
            telPkt.legLengths[i] = legs[i].l;
        }
        telPkt.gspTorqueX = 0.0;
        telPkt.gspTorqueY = 0.0;
        telPkt.gspTorqueZ = 0.0;
        telPkt.gspForceX  = -fy_val;
        telPkt.gspForceY  = 0.0;
        telPkt.gspForceZ  = 0.0;
        telPkt.fspTorqueX = 0.0;
        telPkt.fspTorqueY = 0.0;
        telPkt.fspTorqueZ = 0.0;
        telPkt.fspForceX  = 0.0;
        telPkt.fspForceY  = 0.0;
        telPkt.fspForceZ  = 0.0;
        telPkt.contactActive = contactActive;

        sendto(udpSocket, reinterpret_cast<const char*>(&telPkt), sizeof(telPkt), 0,
               reinterpret_cast<const sockaddr*>(&targetAddr), sizeof(targetAddr));
        packetsSent++;

        // Diagnostic snapshot -- update at 100 Hz (every 5 ticks).
        // The render thread reads this at ~60 Hz, so 100 Hz is more than enough.
        // Throttling this reduces mutex contention with the ImGui render thread
        // which is the main cause of the loop dropping below 500 Hz.
        if (ticks % 5 == 0) {
            StateSnapshot snap;
            snap.ticks = ticks;
            snap.simTime = telPkt.timeS;
            snap.currentPose = currentPose;
            snap.targetPose = targetPose;
            for (int i = 0; i < 6; ++i) {
                snap.legLengths[i] = legs[i].l;
                snap.legTargets[i] = legs[i].l_target;
                snap.legVelocities[i] = legs[i].l_dot;
            }
            snap.packetsSent = packetsSent;
            snap.packetsReceived = packetsReceived;
            snap.watchdogWarningActive = watchdogWarningActive;
            snap.loopFrequencyHz = currentFrequencyHz;
            snap.isConnected = hasReceivedFirstCommand && !watchdogWarningActive;
            snap.contactActive = contactActive;
            snap.fy = fy_val;
            snap.maxPenetration = max_penetration;

            updateSnapshot(snap);
        }

        // CSV Pose Logging — write at 50 Hz (every 10 ticks of the 500 Hz loop)
        if (g_csvLoggingEnabled.load() && (ticks % 10 == 0)) {
            std::lock_guard<std::mutex> csvLock(g_csvMutex);
            if (g_poseCsv.is_open()) {
                g_poseCsv << std::fixed << std::setprecision(6)
                          << telPkt.timeS            << ','
                          << currentPose.p.x         << ','
                          << currentPose.p.y         << ','
                          << currentPose.p.z         << ','
                          << currentPose.r.x         << ','
                          << currentPose.r.y         << ','
                          << currentPose.r.z         << ','
                          << legs[0].l               << ','
                          << legs[1].l               << ','
                          << legs[2].l               << ','
                          << legs[3].l               << ','
                          << legs[4].l               << ','
                          << legs[5].l               << ','
                          << fy_val                  << ','
                          << static_cast<int>(contactActive) << '\n';
                g_poseCsv.flush();
            }
        }

        // Timing precision loop
        // Bug #6: Simplified: sleep for exactly (remaining - spinThreshold) when
        // enough margin exists, then spin the final 300 µs for high precision.
        const auto now = Clock::now();
        if (nextTick < now) nextTick = now;
        nextTick += tickInterval;

        const auto spinThreshold = std::chrono::microseconds(300);
        while (true) {
            const auto current = Clock::now();
            if (current >= nextTick) break;
            const auto remaining = nextTick - current;
            if (remaining > spinThreshold) {
                std::this_thread::sleep_for(remaining - spinThreshold);
            } else {
                std::atomic_thread_fence(std::memory_order_seq_cst);
            }
        }
    }

    // Close CSV logger cleanly on shutdown
    {
        std::lock_guard<std::mutex> csvLock(g_csvMutex);
        if (g_poseCsv.is_open()) {
            g_poseCsv.close();
            std::cout << "[CSV] Pose log closed: " << g_poseCsvFilename << "\n";
        }
    }

    closesocket(udpSocket);
#ifdef _WIN32
    WSACleanup();
    timeEndPeriod(1);
#endif
}

int main(int argc, char* argv[]) {
    if (argc > 1) {
        g_targetIp = argv[1];
        std::cout << "[EMULATOR] Target IP set from command line: " << g_targetIp << "\n";
    }
    std::cout << "[EMULATOR] Starting Simple Hardware Emulator simulation thread...\n";
    std::thread simThread(simulationThreadMain);

    if (!glfwInit()) {
        g_exitEmulator.store(true);
        if (simThread.joinable()) simThread.join();
        return -1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);

    GLFWwindow* window = glfwCreateWindow(1280, 720, "Stewart Simple Hardware Emulator - Clean Dashboard", nullptr, nullptr);
    if (!window) {
        glfwTerminate();
        g_exitEmulator.store(true);
        if (simThread.joinable()) simThread.join();
        return -1;
    }

    glfwMakeContextCurrent(window);
    gladLoadGL(glfwGetProcAddress);
    glfwSwapInterval(1); // V-Sync

    ImGui::CreateContext();
    ImGui::StyleColorsDark();

    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 10.0f;
    style.FrameRounding = 5.0f;
    style.WindowBorderSize = 1.0f;
    style.FramePadding = ImVec2(6, 4);
    style.ItemSpacing = ImVec2(8, 8);
    style.Colors[ImGuiCol_WindowBg] = ImVec4(0.08f, 0.09f, 0.12f, 0.95f);
    style.Colors[ImGuiCol_Border] = ImVec4(0.18f, 0.22f, 0.30f, 0.60f);
    style.Colors[ImGuiCol_Header] = ImVec4(0.12f, 0.18f, 0.28f, 0.80f);
    style.Colors[ImGuiCol_Button] = ImVec4(0.14f, 0.20f, 0.35f, 0.85f);
    style.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.20f, 0.30f, 0.50f, 1.00f);
    style.Colors[ImGuiCol_PlotHistogram] = ImVec4(0.20f, 0.60f, 0.90f, 1.00f);

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    while (!glfwWindowShouldClose(window) && !g_exitEmulator.load()) {
        glfwPollEvents();

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        StateSnapshot snap = getSnapshot();

        // 1. Clean Header
        ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(1260, 80), ImGuiCond_Always);
        ImGui::Begin("Header", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar);
        ImGui::Columns(4, "HeaderCols", false);
        ImGui::SetColumnWidth(0, 360);
        ImGui::SetColumnWidth(1, 260);
        ImGui::SetColumnWidth(2, 340);
        ImGui::SetColumnWidth(3, 300);

        ImGui::TextColored(ImVec4(0.30f, 0.70f, 1.00f, 1.00f), "STEWART PLATFORM: SIMPLE EMULATOR");
        ImGui::Text("Time: %.3f s | Ticks: %llu", snap.simTime, snap.ticks);
        
        ImGui::NextColumn();
        ImGui::Text("Frequency:");
        ImGui::TextColored(ImVec4(0.10f, 0.85f, 0.30f, 1.00f), "%.1f Hz", snap.loopFrequencyHz);
        
        ImGui::NextColumn();
        ImGui::Text("Connection:");
        if (snap.watchdogWarningActive) {
            ImGui::TextColored(ImVec4(1.00f, 0.25f, 0.25f, 1.00f), "WATCHDOG ACTIVE (>100ms lag)");
        } else if (snap.isConnected) {
            ImGui::TextColored(ImVec4(0.10f, 0.85f, 0.30f, 1.00f), "CONNECTED TO DIGITAL TWIN");
        } else {
            ImGui::TextColored(ImVec4(0.60f, 0.90f, 0.60f, 1.00f), "SELF-ANIMATING DEMO");
        }

        ImGui::NextColumn();
        ImGui::Text("Ports:");
        ImGui::Text("RX: %d | TX: %d", RECV_PORT, SEND_PORT);

        ImGui::End();

        // 2. Main content panels
        ImGui::SetNextWindowPos(ImVec2(10, 100), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(1260, 610), ImGuiCond_Always);
        ImGui::Begin("Content", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove);

        float panelWidth = 406.0f;
        float spacingX = 10.0f;

        // Left Panel: Info and Connection details
        ImGui::BeginChild("NetPanel", ImVec2(panelWidth, 590), true);
        ImGui::TextColored(ImVec4(0.30f, 0.70f, 1.00f, 1.00f), "NETWORK STATS");
        ImGui::Separator();
        ImGui::Spacing();
        ImGui::Text("Packets Sent:     %llu", snap.packetsSent);
        ImGui::Text("Packets Received: %llu", snap.packetsReceived);
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();

        ImGui::TextColored(ImVec4(0.30f, 0.70f, 1.00f, 1.00f), "CONTACT STATE");
        ImGui::Separator();
        ImGui::Spacing();
        if (snap.contactActive) {
            ImGui::TextColored(ImVec4(1.00f, 0.25f, 0.25f, 1.00f), "CONTACT ACTIVE");
            ImGui::Text("Penetration Y: %.4f m", snap.maxPenetration);
            ImGui::Text("Normal Force:  %.2f N", snap.fy);
        } else {
            ImGui::TextColored(ImVec4(0.60f, 0.60f, 0.60f, 1.00f), "NO CONTACT (Free motion)");
        }
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();

        ImGui::TextWrapped("This simplified hardware emulator models the core physical movements of the Stewart Platform.\n\nIt utilizes a 2nd-order overdamped system (zeta = 1.25, omega_n = 250.0 rad/s) simulating structural and motor damping.");

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.30f, 0.70f, 1.00f, 1.00f), "POSE CSV LOGGER");
        ImGui::Separator();
        ImGui::Spacing();

        if (g_csvLoggingEnabled.load()) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.85f, 0.15f, 0.20f, 1.00f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1.00f, 0.25f, 0.30f, 1.00f));
            if (ImGui::Button("STOP LOGGING", ImVec2(-1, 36))) {
                g_csvLoggingEnabled.store(false);
                std::lock_guard<std::mutex> csvLock(g_csvMutex);
                if (g_poseCsv.is_open()) g_poseCsv.close();
            }
            ImGui::PopStyleColor(2);
            ImGui::TextColored(ImVec4(0.10f, 0.85f, 0.30f, 1.00f), "Logging: %s", g_poseCsvFilename.c_str());
            ImGui::TextColored(ImVec4(0.60f, 0.60f, 0.60f, 1.00f), "50 Hz | X/Y/Z | RPY | Legs | Fy");
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.50f, 0.20f, 1.00f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.15f, 0.70f, 0.30f, 1.00f));
            if (ImGui::Button("START LOGGING", ImVec2(-1, 36))) {
                std::time_t t = std::time(nullptr);
                char buf[64];
                std::strftime(buf, sizeof(buf), "pose_log_%Y%m%d_%H%M%S.csv", std::localtime(&t));
                g_poseCsvFilename = buf;
                std::lock_guard<std::mutex> csvLock(g_csvMutex);
                g_poseCsv.open(g_poseCsvFilename);
                if (g_poseCsv.is_open()) {
                    g_poseCsv << "time_s,pos_x_m,pos_y_m,pos_z_m,roll_deg,pitch_deg,yaw_deg,"
                                 "leg1_m,leg2_m,leg3_m,leg4_m,leg5_m,leg6_m,"
                                 "fy_N,contact_active\n";
                    g_csvLoggingEnabled.store(true);
                }
            }
            ImGui::PopStyleColor(2);
            if (!g_poseCsvFilename.empty()) {
                ImGui::TextColored(ImVec4(0.50f, 0.50f, 0.50f, 1.00f), "Last: %s", g_poseCsvFilename.c_str());
            } else {
                ImGui::TextColored(ImVec4(0.50f, 0.50f, 0.50f, 1.00f), "Press to begin recording.");
            }
        }

        ImGui::EndChild();

        ImGui::SameLine(0, spacingX);

        // Center Panel: Pose tracking actual vs target
        ImGui::BeginChild("PosePanel", ImVec2(panelWidth, 590), true);
        ImGui::TextColored(ImVec4(0.30f, 0.70f, 1.00f, 1.00f), "6-DOF POSE COMPARISON");
        ImGui::Separator();
        ImGui::Spacing();

        ImGui::Columns(3, "PoseGrid", false);
        ImGui::SetColumnWidth(0, 80);
        ImGui::SetColumnWidth(1, 160);
        ImGui::SetColumnWidth(2, 160);

        ImGui::Text("Axis"); ImGui::NextColumn();
        ImGui::Text("Actual Pose"); ImGui::NextColumn();
        ImGui::Text("Target Pose"); ImGui::NextColumn();
        ImGui::Separator();

        auto showRow = [](const char* name, double act, double tgt, const char* unit) {
            ImGui::Text("%s", name); ImGui::NextColumn();
            ImGui::Text("%+.5f %s", act, unit); ImGui::NextColumn();
            ImGui::Text("%+.5f %s", tgt, unit); ImGui::NextColumn();
        };

        showRow("X", snap.currentPose.p.x, snap.targetPose.p.x, "m");
        showRow("Y", snap.currentPose.p.y, snap.targetPose.p.y, "m");
        showRow("Z", snap.currentPose.p.z, snap.targetPose.p.z, "m");
        showRow("Roll", snap.currentPose.r.x, snap.targetPose.r.x, "deg");
        showRow("Pitch", snap.currentPose.r.y, snap.targetPose.r.y, "deg");
        showRow("Yaw", snap.currentPose.r.z, snap.targetPose.r.z, "deg");

        ImGui::EndChild();

        ImGui::SameLine(0, spacingX);

        // Right Panel: Actuators progress
        ImGui::BeginChild("ActuatorsPanel", ImVec2(panelWidth, 590), true);
        ImGui::TextColored(ImVec4(0.30f, 0.70f, 1.00f, 1.00f), "ACTUATOR TELESCOPIC LENGTHS");
        ImGui::Separator();
        ImGui::Spacing();

        for (int i = 0; i < 6; ++i) {
            char label[64];
            sprintf(label, "Actuator %d: %.4f m", i + 1, snap.legLengths[i]);
            float fraction = static_cast<float>((snap.legLengths[i] - 0.15) / (0.258 - 0.15));
            ImGui::ProgressBar(fraction, ImVec2(-1, 28), label);
            ImGui::Spacing();
        }
        ImGui::EndChild();

        ImGui::End();

        // Render OpenGL frame
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.10f, 0.12f, 0.16f, 1.00f);
        glClear(GL_COLOR_BUFFER_BIT);

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    g_exitEmulator.store(true);
    if (simThread.joinable()) {
        simThread.join();
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    std::cout << "[EMULATOR] Simple Hardware Emulator exited cleanly.\n";
    return 0;
}
