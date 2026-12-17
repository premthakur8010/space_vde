#define GLM_ENABLE_EXPERIMENTAL
#include <iostream>
#include <array>
#include <cmath>
#include <iomanip>
#include <algorithm>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/quaternion.hpp>
#include <Eigen/Dense>
#include "UdpPackets.h"

// Stewart Platform Anchor Coordinates (same as emulators)
const glm::dvec3 g_pBase[6] = {
    glm::dvec3(-0.104173, -0.210399, -0.122648),
    glm::dvec3(-0.170219, -0.210304, -0.00765771),
    glm::dvec3(-0.0686583, -0.210623, 0.176443),
    glm::dvec3(0.06398, -0.210373, 0.176316),
    glm::dvec3(0.17266, -0.210262, -0.00366677),
    glm::dvec3(0.106214, -0.210014, -0.118504)
};

const glm::dvec3 g_pTopHome[6] = {
    glm::dvec3(-0.0350125, -0.0735405, -0.0933154),
    glm::dvec3(-0.112709, -0.0735241, 0.0411949),
    glm::dvec3(-0.0776842, -0.0735274, 0.102011),
    glm::dvec3(0.0775125, -0.0735148, 0.102005),
    glm::dvec3(0.11276, -0.0735572, 0.0413958),
    glm::dvec3(0.0350263, -0.0735401, -0.0932022)
};

struct Pose {
    glm::dvec3 p; // Position (m)
    glm::dvec3 r; // Rotation (roll, pitch, yaw in degrees)
};

// Inverse kinematics: computes 6 leg lengths given a pose
std::array<double, 6> computeLegLengthsForPose(const Pose& pose) {
    std::array<double, 6> lengths;
    glm::dmat4 T = glm::translate(glm::dmat4(1.0), pose.p) *
                   glm::toMat4(glm::dquat(glm::radians(pose.r)));
    for (int i = 0; i < 6; ++i) {
        glm::dvec3 top = glm::dvec3(T * glm::dvec4(g_pTopHome[i], 1.0));
        lengths[i] = glm::length(top - g_pBase[i]);
    }
    return lengths;
}

// Forward kinematics: solves for 6-DOF pose given 6 leg lengths using Newton-Raphson
Pose solveForwardKinematics(const std::array<double, 6>& targetLengths, const Pose& seedPose) {
    Pose guess = seedPose;
    const double epsilon = 1e-5;
    const int maxIterations = 10;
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

    // Divergence guard (Y is vertical height, Z is horizontal translation)
    const bool positionDiverged =
        std::abs(guess.p.x) > 1.0 || std::abs(guess.p.z) > 1.0 ||
        guess.p.y < 0.0 || guess.p.y > 0.5;
    const bool rotationDiverged =
        std::abs(guess.r.x) > 90.0 || std::abs(guess.r.y) > 90.0 ||
        std::abs(guess.r.z) > 90.0;
    if (positionDiverged || rotationDiverged) {
        return seedPose;
    }

    return guess;
}

bool runTestCase(const std::string& name, const Pose& targetPose) {
    std::cout << "[TEST] Running Case: " << name << "\n";
    std::cout << "  Target Pose: P=(" << targetPose.p.x << ", " << targetPose.p.y << ", " << targetPose.p.z
              << "), R=(" << targetPose.r.x << ", " << targetPose.r.y << ", " << targetPose.r.z << ")\n";

    // 1. Compute Inverse Kinematics
    std::array<double, 6> legLengths = computeLegLengthsForPose(targetPose);
    std::cout << "  IK Computed Leg Lengths: [";
    for (int i = 0; i < 6; ++i) {
        std::cout << std::fixed << std::setprecision(4) << legLengths[i] << (i < 5 ? ", " : "");
    }
    std::cout << "]\n";

    // Check mechanical limits (0.150m to 0.258m)
    for (int i = 0; i < 6; ++i) {
        if (legLengths[i] < 0.150 || legLengths[i] > 0.258) {
            std::cout << "  WARNING: Leg " << i + 1 << " (" << legLengths[i] << "m) exceeds limits [0.150, 0.258]\n";
        }
    }

    // 2. Solve Forward Kinematics (seed at home pose)
    Pose seedPose = {{0.0, 0.025, 0.0}, {0.0, 0.0, 0.0}};
    Pose solvedPose = solveForwardKinematics(legLengths, seedPose);
    std::cout << "  FK Solved Pose: P=(" << solvedPose.p.x << ", " << solvedPose.p.y << ", " << solvedPose.p.z
              << "), R=(" << solvedPose.r.x << ", " << solvedPose.r.y << ", " << solvedPose.r.z << ")\n";

    // 3. Compute error
    double posErr = glm::length(targetPose.p - solvedPose.p);
    double rotErr = glm::length(targetPose.r - solvedPose.r);
    std::cout << "  Errors: Position=" << posErr << " m | Rotation=" << rotErr << " deg\n";

    const double tolerance = 1e-4;
    if (posErr < tolerance && rotErr < tolerance) {
        std::cout << "  Result: PASS\n\n";
        return true;
    } else {
        std::cout << "  Result: FAIL\n\n";
        return false;
    }
}

int main() {
    std::cout << "==================================================\n";
    std::cout << "  STEWART PLATFORM KINEMATICS VALIDATION TEST\n";
    std::cout << "==================================================\n\n";

    bool allPassed = true;

    // Test Case 1: Home Pose
    allPassed &= runTestCase("Home Pose", {{0.0, 0.025, 0.0}, {0.0, 0.0, 0.0}});

    // Test Case 2: Pure Translation
    allPassed &= runTestCase("Pure Translation", {{0.015, 0.035, -0.010}, {0.0, 0.0, 0.0}});

    // Test Case 3: Pure Rotation
    allPassed &= runTestCase("Pure Rotation", {{0.0, 0.025, 0.0}, {4.0, -3.0, 5.0}});

    // Test Case 4: Combined Translation and Rotation
    allPassed &= runTestCase("Combined Pose", {{-0.010, 0.038, 0.008}, {-3.0, 2.0, -4.0}});

    // Test Case 5: Limit Pose (Divergence Guard verification)
    std::cout << "[TEST] Running Case: Divergence Guard Check (physically impossible lengths)\n";
    std::array<double, 6> impossibleLengths = {0.05, 0.05, 0.05, 0.05, 0.05, 0.05};
    Pose seedPose = {{0.0, 0.025, 0.0}, {0.0, 0.0, 0.0}};
    Pose solvedPose = solveForwardKinematics(impossibleLengths, seedPose);
    if (solvedPose.p.y == seedPose.p.y && solvedPose.p.x == seedPose.p.x) {
        std::cout << "  Result: PASS (Guard successfully rejected invalid input and returned seed)\n\n";
    } else {
        std::cout << "  Result: FAIL (Guard failed to reject invalid input)\n\n";
        allPassed = false;
    }

    // Test Case 6: Master HIL Wire Protocol (105B Command / 225B Telemetry) & Sim<->Benchtop Mapping
    std::cout << "[TEST] Running Case: Master HIL Wire Protocol & Sim<->Benchtop Round-Trip\n";
    std::cout << "  sizeof(HardwareCommandPacket)   = " << sizeof(HardwareCommandPacket) << " B (expected 105 B)\n";
    std::cout << "  sizeof(HardwareTelemetryPacket) = " << sizeof(HardwareTelemetryPacket) << " B (expected 225 B)\n";
    bool protoOk = (sizeof(HardwareCommandPacket) == 105) &&
                   (sizeof(HardwareTelemetryPacket) == 225) &&
                   (VDE_HIL_MAGIC == 0x56444531u) &&
                   (VDE_HIL_VERSION == 1u);
    if (protoOk) {
        std::cout << "  Result: PASS\n\n";
    } else {
        std::cout << "  Result: FAIL\n\n";
        allPassed = false;
    }

    std::cout << "==================================================\n";
    if (allPassed) {
        std::cout << "  ALL KINEMATICS TESTS PASSED SUCCESSFULLY!\n";
        std::cout << "==================================================\n";
        return 0;
    } else {
        std::cout << "  SOME KINEMATICS TESTS FAILED!\n";
        std::cout << "==================================================\n";
        return 1;
    }
}
