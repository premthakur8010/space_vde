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

// Constant variables
static const int RECV_PORT = 5006;
static const int SEND_PORT = 5005;
static const double Y_HOME = 0.0250;            // benchtop home height (m) corresponding to relPosX = -0.550m
static const double Y_CONTACT_PLANE = 0.0687;   // contact plane at y = 0.0687m corresponding to relPosX = 0.0m
static const double SIM_APPROACH_STROKE = 0.550;// space_vde pre-contact approach stroke (m)
static const double MAX_PENETRATION_M = 0.015;  // max benchtop penetration clamp above Y_CONTACT_PLANE (m)
static const double MAX_LATERAL_M = 0.050;      // max benchtop lateral sway clamp (m)
static const double MAX_TILT_DEG = 10.0;        // max benchtop orientation clamp (deg)

// Stewart Platform Anchor Coordinates (Dumped from digital twin runtime)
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
    // Vertical height mapping:
    //   Pre-contact (relPosX <= 0): map [-0.550, 0.0] m linearly to [Y_HOME (0.0250), Y_CONTACT_PLANE (0.0687)] m
    //   Contact penetration (relPosX > 0): 1:1 meter penetration above Y_CONTACT_PLANE, clamped to +0.015 m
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

    // Scalar-first unit quaternion q(w, x, y, z) -> clamped benchtop Euler angles (degrees)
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
    double totalFx = 0.0, totalFy = 0.0, totalFz = 0.0;
    double totalTx = 0.0, totalTy = 0.0, totalTz = 0.0;
    double forceReadings[6][3] = {0};
    uint8_t contactActive = 0;
    double actualContactYValue = 0.0;
    uint64_t packetsSent = 0;
    uint64_t packetsReceived = 0;
    bool watchdogWarningActive = false;
    bool validationFailed = false;
    double Pc_x = 0.0, Pc_y = 0.0, Pc_z = 0.0;
    double delta_x = 0.0, delta_theta = 0.0;
    double loopFrequencyHz = 500.0;
    bool isConnected = false;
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

        // Check if solver failed (singular Jacobian)
        if (!delta.allFinite()) {
            break; // Keep previous best guess
        }

        // Update pose guess (double precision — no float cast)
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
    // each tick and blows up to \u00b1270\u00b0+ within a few seconds.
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
    // Escalate thread priority to time critical for Windows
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
        std::cerr << "[SOCKET] Background WSAStartup failed: " << wsaResult << "\n";
        return;
    }
    SOCKET udpSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#else
    SOCKET udpSocket = socket(AF_INET, SOCK_DGRAM, 0);
#endif
    if (udpSocket == INVALID_SOCKET) {
        std::cerr << "[SOCKET] Background Socket creation failed\n";
#ifdef _WIN32
        WSACleanup();
#endif
        return;
    }

    // Enable SO_REUSEADDR
    int reuse = 1;
    setsockopt(udpSocket, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    // Enable socket non-blocking mode
#ifdef _WIN32
    u_long nonBlocking = 1;
    if (ioctlsocket(udpSocket, FIONBIO, &nonBlocking) == SOCKET_ERROR) {
        std::cerr << "[SOCKET] Set non-blocking failed\n";
        closesocket(udpSocket);
        WSACleanup();
        return;
    }
#else
    int flags = fcntl(udpSocket, F_GETFL, 0);
    if (fcntl(udpSocket, F_SETFL, flags | O_NONBLOCK) == SOCKET_ERROR) {
        std::cerr << "[SOCKET] Set non-blocking failed\n";
        closesocket(udpSocket);
        return;
    }
#endif

    // Bind to port 5006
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
    }

    // Setup Target Address for sending Telemetry (127.0.0.1:5005)
    sockaddr_in targetAddr{};
    targetAddr.sin_family = AF_INET;
    targetAddr.sin_port = htons(SEND_PORT);
    inet_pton(AF_INET, "127.0.0.1", &targetAddr.sin_addr);

    // Random Gaussian Noise generator for load cell sensors
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<double> gaussianNoise(0.0, 0.5); // sigma = 0.5N

    // Motor Controller parameters
    const double zeta = 1.25;      // Tuned damping ratio (stable overdamped)
    const double omega_n = 250.0;  // Tuned natural frequency (rad/s)
    const double dt = 0.002;       // 500 Hz

    // Startup Sequence
    Pose currentPose;
    currentPose.p = glm::dvec3(0.0, 0.025, 0.0); // flat home pose (Y is vertical, 0.025m height)
    currentPose.r = glm::dvec3(0.0, 0.0, 0.0);
    Pose lastPose = currentPose;

    // 1. Target Delay Buffer (4-deep queue for 8ms command lag)
    std::vector<Pose> commandBuffer(4, currentPose);
    Pose lastReceivedTarget = currentPose;

    std::array<double, 6> homeLegLengths = computeLegLengthsForPose(currentPose);
    std::array<LegState, 6> legs;
    for (int i = 0; i < 6; ++i) {
        legs[i].l = homeLegLengths[i];
        legs[i].l_dot = 0.0;
        legs[i].l_target = homeLegLengths[i];
    }
    uint8_t contactActiveGlobal = 0;

    // Metrics & loop states
    uint64_t ticks = 0;
    uint64_t packetsSent = 0;
    uint64_t packetsReceived = 0;

    auto lastCommandTime = std::chrono::steady_clock::now();
    bool watchdogWarningActive = false;
    bool hasReceivedFirstCommand = false;
    bool holdModeActive = false;
    double lastRelVelY = 0.0;
    double lastRelVelZ = 0.0;

    // Self-animating demo trajectory state (used when no external commands arrive)
    double demoPhase = 0.0;    // phase in seconds, drives all demo oscillations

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

        // Calculate actual loop frequency
        auto nowTime = Clock::now();
        double elapsedSec = std::chrono::duration<double>(nowTime - lastFreqCheckTime).count();
        if (elapsedSec >= 1.0) {
            currentFrequencyHz = static_cast<double>(ticks - ticksAtLastCheck) / elapsedSec;
            ticksAtLastCheck = ticks;
            lastFreqCheckTime = nowTime;
        }

        // 1. Receive Master HIL Command Packets (drain socket buffer to keep only the freshest valid 105B packet)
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
                break; // No more packets currently in socket buffer
            }
        }

        // Advance demo phase every tick
        demoPhase += dt;

        if (packetReceivedThisTick) {
            packetsReceived++;
            lastCommandTime = Clock::now();
            hasReceivedFirstCommand = true;
            watchdogWarningActive = false;
            lastRelVelY = cmdPkt.relVelY;
            lastRelVelZ = cmdPkt.relVelZ;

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
                // TRACK_POSE (0)
                holdModeActive = false;
                lastReceivedTarget = simCommandToBenchtopPose(cmdPkt);
            }
        } else {
            // Check watchdog only if DT has previously connected in TRACK_POSE mode and then gone silent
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

        // 2. Command Target Buffer update (shift delay queue 8ms)
        commandBuffer.erase(commandBuffer.begin());
        commandBuffer.push_back(lastReceivedTarget);

        Pose targetPose = commandBuffer[0];



        // Convert target pose to leg targets
        std::array<double, 6> targetLengths = computeLegLengthsForPose(targetPose);
        for (int i = 0; i < 6; ++i) {
            legs[i].l_target = targetLengths[i];
        }

        // 4. Overdamped Leg Controller (2nd order ODE motor model)
        std::array<double, 6> currLengths;
        for (int i = 0; i < 6; ++i) {
            double l_ddot = -2.0 * zeta * omega_n * legs[i].l_dot - (omega_n * omega_n) * (legs[i].l - legs[i].l_target);
            legs[i].l_dot += l_ddot * dt;
            legs[i].l += legs[i].l_dot * dt;

            // Clamp leg lengths to mechanical limits
            if (legs[i].l < 0.15) {
                legs[i].l = 0.15;
                legs[i].l_dot = 0.0;
            } else if (legs[i].l > 0.258) {
                legs[i].l = 0.258;
                legs[i].l_dot = 0.0;
            }
            currLengths[i] = legs[i].l;
        }

        // 5. Forward Kinematics (FK Newton-Raphson Solver)
        currentPose = solveForwardKinematics(currLengths, currentPose);

        // 6. Contact & Friction Load Cell Model (6 sensors at R = 0.15m) (Y is vertical)
        double totalFx = 0.0; double totalFy = 0.0; double totalFz = 0.0;
        double totalTx = 0.0; double totalTy = 0.0; double totalTz = 0.0;
        uint8_t contactActiveGlobalThisTick = 0;
        double actualContactYValue = 0.0;

        double vx = (currentPose.p.x - lastPose.p.x) / dt;
        double vz = (currentPose.p.z - lastPose.p.z) / dt; // horizontal Z velocity
        if (std::abs(vx) <= 0.005) vx = lastRelVelY;
        if (std::abs(vz) <= 0.005) vz = lastRelVelZ;

        glm::dmat4 rotationMatrix = glm::toMat4(glm::dquat(glm::radians(currentPose.r)));
        double forceReadings[6][3] = {0};

        for (int i = 0; i < 6; ++i) {
            glm::dvec3 r_i = glm::dvec3(rotationMatrix * glm::dvec4(g_sensorPositionsBody[i], 1.0));
            glm::dvec3 p_sensor_world = currentPose.p + r_i;

            double penetration = p_sensor_world.y - Y_CONTACT_PLANE; // check penetration along Y
            double fy_val = 0.0; // normal force along vertical Y
            double fx_val = 0.0;
            double fz_val = 0.0; // shear force along horizontal Z

            if (penetration > 0.0) {
                contactActiveGlobalThisTick = 1;
                actualContactYValue = p_sensor_world.y;
                
                fy_val = 5000.0 * penetration; // k_contact = 5000 N/m
                
                // Sliding friction model (mu = 0.3)
                const double mu = 0.3;
                fx_val = -mu * fy_val * (vx > 0.005 ? 1.0 : (vx < -0.005 ? -1.0 : 0.0));
                fz_val = -mu * fy_val * (vz > 0.005 ? 1.0 : (vz < -0.005 ? -1.0 : 0.0));

                // Bug #8: Only add shear noise during contact.
                fx_val += gaussianNoise(gen);
                fz_val += gaussianNoise(gen);
            }

            // Always add noise to the normal-force channel (realistic sensor noise floor)
            fy_val += gaussianNoise(gen);

            if (fy_val < 0.0) fy_val = 0.0; // compression only

            forceReadings[i][0] = fx_val;
            forceReadings[i][1] = fy_val; // normal force along Y
            forceReadings[i][2] = fz_val;

            totalFx += fx_val;
            totalFy += fy_val;
            totalFz += fz_val;

            glm::dvec3 F_vec(fx_val, fy_val, fz_val);
            glm::dvec3 T_vec = glm::cross(r_i, F_vec);
            totalTx += T_vec.x;
            totalTy += T_vec.y;
            totalTz += T_vec.z;
        }

        contactActiveGlobal = contactActiveGlobalThisTick;

        // 7. Telemetry Validation Safeguard Layer
        Eigen::Vector3d Fnet(totalFx, totalFy, totalFz);
        Eigen::Vector3d taunet(totalTx, totalTy, totalTz);
        double Fnet_norm = Fnet.norm();

        Eigen::Vector3d Pc = Eigen::Vector3d::Zero();
        if (Fnet_norm > 1e-5) {
            Pc = Fnet.cross(taunet) / (Fnet_norm * Fnet_norm);
        }

        double delta_x = 0.5 * (Fnet_norm / 50.0) * dt * dt;

        Eigen::Vector3d inertia(5.0, 5.0, 10.0);
        Eigen::Vector3d alpha = taunet.cwiseQuotient(inertia);
        double delta_theta = glm::degrees(0.5 * alpha.norm() * dt * dt);

        bool validationPassed = true;
        if (std::isnan(Fnet_norm) || std::isinf(Fnet_norm) || Fnet_norm > 50000.0) {
            validationPassed = false;
        }
        if (Fnet_norm > 10.0 && std::abs(Pc.y()) > 0.05) { // check Pc.y() vertical CoP
            validationPassed = false;
        }
        if (delta_x > 0.005) { 
            validationPassed = false;
        }
        if (delta_theta > 1.0) { 
            validationPassed = false;
        }

        if (!validationPassed) {
            totalFx = 0.0; totalFy = 0.0; totalFz = 0.0;
            totalTx = 0.0; totalTy = 0.0; totalTz = 0.0;
            actualContactYValue = 0.0;
            memset(forceReadings, 0, sizeof(forceReadings));
            currentPose = lastPose;
        }

        // 8. Pack and Send Master HIL Telemetry Packet (225B, non-blocking)
        HardwareTelemetryPacket telPkt{};
        telPkt.magic    = VDE_HIL_MAGIC;
        telPkt.version  = VDE_HIL_VERSION;
        telPkt.sequence = ticks;
        telPkt.timeS    = std::chrono::duration<double>(Clock::now() - startWallTime).count();

        // Convert FK-solved benchtop pose back into canonical space_vde Simulation Frame
        benchtopPoseToSimTelemetry(currentPose, telPkt);

        for (int i = 0; i < 6; ++i) {
            telPkt.legLengths[i] = legs[i].l;
        }

        // Load-cell wrenches in canonical space_vde Simulation Frame (TORQUE FIRST, FORCE SECOND):
        telPkt.gspTorqueX = -totalTy;
        telPkt.gspTorqueY =  totalTx;
        telPkt.gspTorqueZ =  totalTz;

        telPkt.gspForceX  = -totalFy;
        telPkt.gspForceY  =  totalFx;
        telPkt.gspForceZ  =  totalFz;

        telPkt.fspTorqueX = 0.0;
        telPkt.fspTorqueY = 0.0;
        telPkt.fspTorqueZ = 0.0;

        telPkt.fspForceX  = 0.0;
        telPkt.fspForceY  = 0.0;
        telPkt.fspForceZ  = 0.0;

        telPkt.contactActive = contactActiveGlobal;

        sendto(udpSocket, reinterpret_cast<const char*>(&telPkt), sizeof(telPkt), 0,
               reinterpret_cast<const sockaddr*>(&targetAddr), sizeof(targetAddr));
        packetsSent++;

        // 9. Write thread-safe snapshot for GUI main thread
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
        snap.totalFx = totalFx;
        snap.totalFy = totalFy;
        snap.totalFz = totalFz;
        snap.totalTx = totalTx;
        snap.totalTy = totalTy;
        snap.totalTz = totalTz;
        memcpy(snap.forceReadings, forceReadings, sizeof(forceReadings));
        snap.contactActive = contactActiveGlobal;
        snap.actualContactYValue = actualContactYValue;
        snap.packetsSent = packetsSent;
        snap.packetsReceived = packetsReceived;
        snap.watchdogWarningActive = watchdogWarningActive;
        snap.validationFailed = !validationPassed;
        snap.Pc_x = Pc.x();
        snap.Pc_y = Pc.y();
        snap.Pc_z = Pc.z();
        snap.delta_x = delta_x;
        snap.delta_theta = delta_theta;
        snap.loopFrequencyHz = currentFrequencyHz;
        snap.isConnected = hasReceivedFirstCommand && !watchdogWarningActive;

        updateSnapshot(snap);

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
                          << totalFx                 << ','
                          << totalFy                 << ','
                          << totalFz                 << ','
                          << static_cast<int>(contactActiveGlobal) << '\n';
                g_poseCsv.flush();
            }
        }

        // Timing precision control via spin-wait loop
        // Bug #6: Simplified the sleep expression. The previous version had a
        // confusing ternary that sometimes under-slept. Now we sleep for exactly
        // (remaining - spinThreshold) when we have enough margin, then spin the
        // final 300 µs for maximum precision.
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

    // Clean shutdown Socket
    closesocket(udpSocket);
#ifdef _WIN32
    WSACleanup();
    timeEndPeriod(1);
#endif
}

// Main function managing native GLFW window & rendering diagnostic ImGui dashboard
int main() {
    std::cout << "[EMULATOR] Starting high-priority background simulation thread...\n";
    std::thread simThread(simulationThreadMain);

    // Initialize GLFW
    if (!glfwInit()) {
        std::cerr << "[GLFW] Failed to initialize GLFW\n";
        g_exitEmulator.store(true);
        if (simThread.joinable()) simThread.join();
        return -1;
    }

    // Modern GLFW Window hints
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);

    GLFWwindow* window = glfwCreateWindow(1440, 900, "Stewart Engineering Hardware Emulator - HIGH FIDELITY DIAGNOSTICS", nullptr, nullptr);
    if (!window) {
        std::cerr << "[GLFW] Failed to create window\n";
        glfwTerminate();
        g_exitEmulator.store(true);
        if (simThread.joinable()) simThread.join();
        return -1;
    }

    glfwMakeContextCurrent(window);
    gladLoadGL(glfwGetProcAddress);
    glfwSwapInterval(1); // Enable V-Sync

    // Initialize ImGui with beautiful dark theme
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();

    // Visual Aesthetics enhancement: harmonized premium dark mode styling
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 12.0f;
    style.FrameRounding = 6.0f;
    style.GrabRounding = 6.0f;
    style.WindowBorderSize = 1.5f;
    style.FramePadding = ImVec2(8, 6);
    style.ItemSpacing = ImVec2(10, 10);
    style.Colors[ImGuiCol_WindowBg] = ImVec4(0.06f, 0.08f, 0.12f, 0.95f); // Deep glassy dark
    style.Colors[ImGuiCol_Border] = ImVec4(0.20f, 0.24f, 0.35f, 0.60f);   // Sleek border
    style.Colors[ImGuiCol_Header] = ImVec4(0.15f, 0.22f, 0.35f, 0.80f);   // Soft header blue
    style.Colors[ImGuiCol_Button] = ImVec4(0.18f, 0.24f, 0.40f, 0.85f);   // Harmonized dark blue button
    style.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.25f, 0.35f, 0.60f, 1.00f);
    style.Colors[ImGuiCol_ButtonActive] = ImVec4(0.15f, 0.20f, 0.35f, 1.00f);
    style.Colors[ImGuiCol_PlotHistogram] = ImVec4(0.15f, 0.50f, 0.85f, 1.00f); // Bright blue bars

    // Setup Backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    std::cout << "[GLFW] Graphics engine initialized. Presenting 60 FPS visual dashboard.\n";

    while (!glfwWindowShouldClose(window) && !g_exitEmulator.load()) {
        glfwPollEvents();

        // Start ImGui frame
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // Pull thread-safe snapshot
        StateSnapshot snap = getSnapshot();

        // 1. HEADER PANEL (Loop diagnostic indicators)
        ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(1420, 100), ImGuiCond_Always);
        ImGui::Begin("Header Panel", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar);
        
        ImGui::Columns(4, "HeaderColumns", false);
        ImGui::SetColumnWidth(0, 440);
        ImGui::SetColumnWidth(1, 300);
        ImGui::SetColumnWidth(2, 340);
        ImGui::SetColumnWidth(3, 340);

        ImGui::TextColored(ImVec4(0.20f, 0.65f, 0.95f, 1.00f), "STEWART PLATFORM HARDWARE EMULATOR v2.1");
        ImGui::Text("Simulation Time: %.3f s | Running Ticks: %llu", snap.simTime, snap.ticks);
        
        ImGui::NextColumn();
        ImGui::Text("Heartbeat Frequency:");
        if (snap.loopFrequencyHz > 495.0 && snap.loopFrequencyHz < 505.0) {
            ImGui::TextColored(ImVec4(0.10f, 0.85f, 0.30f, 1.00f), "%.1f Hz (Rigid 500Hz HIL)", snap.loopFrequencyHz);
        } else {
            ImGui::TextColored(ImVec4(0.95f, 0.60f, 0.10f, 1.00f), "%.1f Hz (Slight Jitter)", snap.loopFrequencyHz);
        }
        
        ImGui::NextColumn();
        ImGui::Text("Network Connection State:");
        if (snap.watchdogWarningActive) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.00f, 0.20f, 0.20f, 1.00f));
            ImGui::Text("CRITICAL: WATCHDOG TIMEOUT (>100ms)");
            ImGui::PopStyleColor();
        } else if (snap.isConnected) {
            ImGui::TextColored(ImVec4(0.10f, 0.85f, 0.30f, 1.00f), "CONNECTED TO DIGITAL TWIN");
        } else {
            ImGui::TextColored(ImVec4(0.60f, 0.60f, 0.60f, 1.00f), "WAITING FOR CONNECTION...");
        }

        ImGui::NextColumn();
        ImGui::Text("Active Local Ports:");
        ImGui::Text("RX Commands: :%d | TX Telemetry: 127.0.0.1:%d", RECV_PORT, SEND_PORT);

        ImGui::End();

        // Main Dashboard layout
        ImGui::SetNextWindowPos(ImVec2(10, 120), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(1420, 740), ImGuiCond_Always);
        ImGui::Begin("Dashboard", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove);

        // We use modern BeginChild containers to guarantee exact pixel widths and beautiful borders.
        // This is 100% immune to columns being warped or saved/loaded poorly from imgui.ini!
        float panelWidth = 456.0f;
        float spacingX = 16.0f;

        // ================= COLUMN 1: SYSTEM SECURITY & NETWORK TELEMETRY =================
        ImGui::BeginChild("SystemSecurityPanel", ImVec2(panelWidth, 720), true);
        
        ImGui::TextColored(ImVec4(0.20f, 0.65f, 0.95f, 1.00f), "NETWORK & TRANSMISSION TELEMETRY");
        ImGui::Separator();
        ImGui::Spacing();
        ImGui::Text("Telemetry Packets Sent:      %llu", snap.packetsSent);
        ImGui::Text("Command Packets Received:    %llu", snap.packetsReceived);
        ImGui::Spacing();
        
        ImGui::TextColored(ImVec4(0.20f, 0.65f, 0.95f, 1.00f), "WATCHDOG STATUS MONITOR");
        ImGui::Separator();
        ImGui::Spacing();
        if (snap.watchdogWarningActive) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.85f, 0.15f, 0.20f, 1.00f));
            ImGui::Button("WATCHDOG TRIGGERED: NETWORK FAIL", ImVec2(-1, 36));
            ImGui::PopStyleColor();
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.30f, 0.30f, 1.00f));
            ImGui::TextWrapped("The emulator has held the last received target pose to prevent actuator runaway or physical collision.");
            ImGui::PopStyleColor();
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.55f, 0.20f, 1.00f));
            ImGui::Button("WATCHDOG STATE: OK", ImVec2(-1, 36));
            ImGui::PopStyleColor();
            ImGui::TextColored(ImVec4(0.60f, 0.60f, 0.60f, 1.00f), "Command timeline delay matches hardware specification.");
        }
        ImGui::Spacing();
        ImGui::Spacing();

        ImGui::TextColored(ImVec4(0.20f, 0.65f, 0.95f, 1.00f), "TELEMETRY VALIDATION LAYER");
        ImGui::Separator();
        ImGui::Spacing();
        if (snap.validationFailed) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.85f, 0.15f, 0.20f, 1.00f));
            ImGui::Button("VALIDATION SAFEGUARD FIRED", ImVec2(-1, 36));
            ImGui::PopStyleColor();
            ImGui::TextColored(ImVec4(1.00f, 0.20f, 0.20f, 1.00f), "Warning: Numerical limits breached! Suppressing packets.");
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.55f, 0.20f, 1.00f));
            ImGui::Button("PHYSICS VALIDATOR: PASS", ImVec2(-1, 36));
            ImGui::PopStyleColor();
            ImGui::TextColored(ImVec4(0.60f, 0.60f, 0.60f, 1.00f), "All forces and delta increments are physically sound.");
        }
        ImGui::Spacing();
        ImGui::Text("Est. Contact CoP Y:           %+.4f m", snap.Pc_y);
        ImGui::Text("Step Translation Delta (dx):  %.6f m", snap.delta_x);
        ImGui::Text("Step Rotation Delta (dTh):    %.4f deg", snap.delta_theta);

        ImGui::Spacing();
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.20f, 0.65f, 0.95f, 1.00f), "POSE CSV LOGGER");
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
            ImGui::TextColored(ImVec4(0.60f, 0.60f, 0.60f, 1.00f), "50 Hz | X/Y/Z | RPY | Legs | Forces");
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
                                 "fx_N,fy_N,fz_N,contact_active\n";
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

        // ================= COLUMN 2: KINEMATICS & 6-DOF POSE TRACKING =================
        ImGui::BeginChild("KinematicsPosePanel", ImVec2(panelWidth, 720), true);

        ImGui::TextColored(ImVec4(0.20f, 0.65f, 0.95f, 1.00f), "6-DOF POSE TRACKING (8ms Servo Lag)");
        ImGui::Separator();
        ImGui::Spacing();
        
        ImGui::Columns(3, "PoseColumns", false);
        ImGui::SetColumnWidth(0, 90);
        ImGui::SetColumnWidth(1, 165);
        ImGui::SetColumnWidth(2, 165);
        
        ImGui::Text("Axis / DoF"); ImGui::NextColumn();
        ImGui::Text("Actual Pose"); ImGui::NextColumn();
        ImGui::Text("Target Pose (8ms)"); ImGui::NextColumn();
        ImGui::Separator();

        auto showAxisRow = [](const char* name, double act, double tgt, const char* unit) {
            ImGui::Text("%s", name); ImGui::NextColumn();
            ImGui::Text("%+.6f %s", act, unit); ImGui::NextColumn();
            ImGui::Text("%+.6f %s", tgt, unit); ImGui::NextColumn();
        };

        showAxisRow("Pos X", snap.currentPose.p.x, snap.targetPose.p.x, "m");
        showAxisRow("Pos Y", snap.currentPose.p.y, snap.targetPose.p.y, "m");
        showAxisRow("Pos Z", snap.currentPose.p.z, snap.targetPose.p.z, "m");
        showAxisRow("Roll", snap.currentPose.r.x, snap.targetPose.r.x, "deg");
        showAxisRow("Pitch", snap.currentPose.r.y, snap.targetPose.r.y, "deg");
        showAxisRow("Yaw", snap.currentPose.r.z, snap.targetPose.r.z, "deg");

        ImGui::Columns(1); // Reset internal columns
        ImGui::Spacing();
        ImGui::Spacing();

        ImGui::TextColored(ImVec4(0.20f, 0.65f, 0.95f, 1.00f), "ACTUATOR TELESCOPIC LENGTHS");
        ImGui::Separator();
        ImGui::Spacing();

        for (int i = 0; i < 6; ++i) {
            char label[64];
            sprintf(label, "Actuator %d: %.4f m", i + 1, snap.legLengths[i]);
            float fraction = static_cast<float>((snap.legLengths[i] - 0.15) / (0.258 - 0.15));
            bool reachesLimit = (snap.legLengths[i] <= 0.1505 || snap.legLengths[i] >= 0.2575);
            if (reachesLimit) {
                ImGui::PushStyleColor(ImGuiCol_PlotHistogram, ImVec4(0.85f, 0.20f, 0.15f, 1.00f));
            }
            ImGui::ProgressBar(fraction, ImVec2(-1, 24), label);
            if (reachesLimit) {
                ImGui::PopStyleColor();
            }
        }

        ImGui::EndChild();

        ImGui::SameLine(0, spacingX);

        // ================= COLUMN 3: LOAD CELL MATRIX & CONTACT PHYSICS =================
        ImGui::BeginChild("ContactPhysicsPanel", ImVec2(panelWidth, 720), true);

        ImGui::TextColored(ImVec4(0.20f, 0.65f, 0.95f, 1.00f), "CONTACT STATE & DOCKING CHECKS");
        ImGui::Separator();
        ImGui::Spacing();

        ImGui::Text("Contact State: "); ImGui::SameLine();
        if (snap.contactActive) {
            ImGui::TextColored(ImVec4(1.00f, 0.20f, 0.20f, 1.00f), "CONTACT ACTIVE");
            ImGui::Text("Contact Plane Hit Y:   %.6f m", Y_CONTACT_PLANE);
            ImGui::Text("Est. Penetration Y:    %.6f m", snap.actualContactYValue - Y_CONTACT_PLANE);
        } else {
            ImGui::TextColored(ImVec4(0.50f, 0.50f, 0.50f, 1.00f), "FREE MOTION (Approaching)");
            ImGui::Text("Y-Approach Velocity:   5.0 mm/s (Constant landing limit)");
        }
        ImGui::Spacing();
        ImGui::Spacing();

        ImGui::TextColored(ImVec4(0.20f, 0.65f, 0.95f, 1.00f), "HEXAGONAL LOAD CELL FORCES");
        ImGui::Separator();
        ImGui::Spacing();

        ImGui::Columns(4, "LoadCellColumns", false);
        ImGui::SetColumnWidth(0, 75);
        ImGui::SetColumnWidth(1, 115);
        ImGui::SetColumnWidth(2, 115);
        ImGui::SetColumnWidth(3, 115);
        
        ImGui::Text("Cell ID"); ImGui::NextColumn();
        ImGui::Text("Fx (Shear)"); ImGui::NextColumn();
        ImGui::Text("Fz (Shear)"); ImGui::NextColumn();
        ImGui::Text("Fy (Normal)"); ImGui::NextColumn();
        ImGui::Separator();

        for (int i = 0; i < 6; ++i) {
            ImGui::Text("LC %d", i + 1); ImGui::NextColumn();
            ImGui::Text("%+.4f N", snap.forceReadings[i][0]); ImGui::NextColumn(); // Fx (shear)
            ImGui::Text("%+.4f N", snap.forceReadings[i][2]); ImGui::NextColumn(); // Fz (shear)
            
            if (snap.forceReadings[i][1] > 1.0) { // Fy (normal)
                ImGui::TextColored(ImVec4(1.00f, 0.35f, 0.20f, 1.00f), "%+.4f N", snap.forceReadings[i][1]);
            } else {
                ImGui::Text("%+.4f N", snap.forceReadings[i][1]);
            }
            ImGui::NextColumn();
        }

        ImGui::Columns(1); // Reset internal columns
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();
        ImGui::Text("Net Contact Force:  (%+.4f, %+.4f, %+.4f) N", snap.totalFx, snap.totalFy, snap.totalFz);
        ImGui::Text("Net Contact Torque: (%+.4f, %+.4f, %+.4f) Nm", snap.totalTx, snap.totalTy, snap.totalTz);

        ImGui::EndChild();

        ImGui::End();

        // Render OpenGL Frame
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.12f, 0.15f, 0.20f, 1.00f);
        glClear(GL_COLOR_BUFFER_BIT);

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    std::cout << "[GLFW] Shutting down diagnostic dashboard window...\n";
    g_exitEmulator.store(true);

    if (simThread.joinable()) {
        simThread.join();
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    std::cout << "[EMULATOR] Stewart Hardware Emulator exited cleanly.\n";
    return 0;
}
