#pragma once

#include <cstdint>
#include <cstddef>

// ============ UDP PACKET STRUCTURES ============
#pragma pack(push, 1)

static constexpr uint32_t VDE_HIL_MAGIC   = 0x56444531u; // "VDE1"
static constexpr uint32_t VDE_HIL_VERSION = 1u;

enum class HardwareCommandMode : uint8_t {
    TRACK_POSE = 0,
    STOP_HOLD  = 1,
    RESET_HOME = 2
};

// Authoritative Master HIL Command Packet (space_vde -> Hardware Emulator, UDP 5006, 105 bytes)
struct HardwareCommandPacket {
    uint32_t magic;            // Offset 0   (4B):  0x56444531 ("VDE1")
    uint32_t version;          // Offset 4   (4B):  1
    uint64_t sequence;         // Offset 8   (8B):  monotonic counter
    double   timeS;            // Offset 16  (8B):  simulation time [s]
    uint8_t  commandMode;      // Offset 24  (1B):  0 = TRACK_POSE, 1 = STOP_HOLD, 2 = RESET_HOME
    // Relative docking Pose in canonical space_vde Simulation Frame:
    // (+X = docking axis: -0.550 m separated -> 0.0 m contact -> >0.0 m penetration,
    //  +Y = up [m], +Z = lateral right [m], scalar-first unit quaternion q(w,x,y,z))
    double   relPosX, relPosY, relPosZ;              // Offset 25  (24B)
    double   relQuatW, relQuatX, relQuatY, relQuatZ; // Offset 49  (32B)
    // Relative linear velocity [m/s] in canonical Simulation Frame:
    double   relVelX, relVelY, relVelZ;              // Offset 81  (24B)
};

static_assert(sizeof(HardwareCommandPacket) == 105, "HardwareCommandPacket must be 105 bytes");
static_assert(offsetof(HardwareCommandPacket, commandMode) == 24, "commandMode offset must be 24");
static_assert(offsetof(HardwareCommandPacket, relPosX) == 25, "relPosX offset must be 25");
static_assert(offsetof(HardwareCommandPacket, relQuatW) == 49, "relQuatW offset must be 49");
static_assert(offsetof(HardwareCommandPacket, relVelX) == 81, "relVelX offset must be 81");

// Authoritative Master HIL Telemetry Packet (Hardware Emulator -> space_vde, UDP 5005, 225 bytes)
struct HardwareTelemetryPacket {
    uint32_t magic;            // Offset 0   (4B):  0x56444531 ("VDE1")
    uint32_t version;          // Offset 4   (4B):  1
    uint64_t sequence;         // Offset 8   (8B):  monotonic emulator tick counter
    double   timeS;            // Offset 16  (8B):  emulator elapsed time [s]
    // FK-solved / measured relative pose converted BACK to canonical space_vde Simulation Frame:
    double   measPosX, measPosY, measPosZ;              // Offset 24  (24B) [m]
    double   measQuatW, measQuatX, measQuatY, measQuatZ; // Offset 48  (32B) scalar-first unit q(w,x,y,z)
    double   legLengths[6];                             // Offset 80  (48B) actuator lengths [m]
    // Load-cell wrenches in canonical space_vde Simulation Frame (TORQUE FIRST, FORCE SECOND):
    double   gspTorqueX, gspTorqueY, gspTorqueZ;        // Offset 128 (24B) [N*m]
    double   gspForceX,  gspForceY,  gspForceZ;         // Offset 152 (24B) [N]
    double   fspTorqueX, fspTorqueY, fspTorqueZ;        // Offset 176 (24B) [N*m] (0 if single-platform benchtop)
    double   fspForceX,  fspForceY,  fspForceZ;         // Offset 200 (24B) [N]   (0 if single-platform benchtop)
    uint8_t  contactActive;                             // Offset 224 (1B): 1 = contact active, 0 = free motion
};

static_assert(sizeof(HardwareTelemetryPacket) == 225, "HardwareTelemetryPacket must be 225 bytes");
static_assert(offsetof(HardwareTelemetryPacket, measPosX) == 24, "measPosX offset must be 24");
static_assert(offsetof(HardwareTelemetryPacket, measQuatW) == 48, "measQuatW offset must be 48");
static_assert(offsetof(HardwareTelemetryPacket, legLengths) == 80, "legLengths offset must be 80");
static_assert(offsetof(HardwareTelemetryPacket, gspTorqueX) == 128, "gspTorqueX offset must be 128");
static_assert(offsetof(HardwareTelemetryPacket, gspForceX) == 152, "gspForceX offset must be 152");
static_assert(offsetof(HardwareTelemetryPacket, fspTorqueX) == 176, "fspTorqueX offset must be 176");
static_assert(offsetof(HardwareTelemetryPacket, fspForceX) == 200, "fspForceX offset must be 200");
static_assert(offsetof(HardwareTelemetryPacket, contactActive) == 224, "contactActive offset must be 224");

// Legacy wire format retained for internal standalone leg_joint_viewer compatibility
struct TelemetryPacket {
    uint32_t sequenceNumber;
    double   timestamp;
    double   x, y, z;             // Position in meters
    double   roll, pitch, yaw;    // Orientation in radians
    double   legLengths[6];       // Actuator lengths in meters
    double   fx, fy, fz;          // Net contact force (N)
    double   tx, ty, tz;          // Net contact torque (Nm)
    uint8_t  contactActive;       // 1 = contact, 0 = no contact
};

struct CommandPacket {
    uint32_t sequenceNumber;
    double   timestamp;
    double   targetX, targetY, targetZ;
    double   targetRoll, targetPitch, targetYaw;
    uint8_t  commandType;         // 0 = pose, 1 = stop, 2 = reset
};

#pragma pack(pop)
