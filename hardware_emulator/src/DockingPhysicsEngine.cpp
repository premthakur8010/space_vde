#include "DockingPhysicsEngine.h"
#include <iostream>
#include <iomanip>
#include <cmath>

DockingPhysicsEngine::DockingPhysicsEngine(const PlatformParameters& params)
    : parameters(params),
      lastLinearVelocity(Eigen::Vector3d::Zero()),
      lastAngularVelocity(Eigen::Vector3d::Zero()) {}

void DockingPhysicsEngine::updatePoseFromForces(const ContactEvent& contactEvent,
                                                 DockingPose& pose,
                                                 double timestep) {
    // Compute net force and torque from the XML contact sensors (body frame)
    Eigen::Vector3d netForce = computeNetForce(contactEvent);
    Eigen::Vector3d netTorque = computeNetTorque(contactEvent);
    
    // Compute accelerations (body frame)
    Eigen::Vector3d linearAccelBody;
    Eigen::Vector3d angularAccelBody;
    computeAccelerations(netForce, netTorque, linearAccelBody, angularAccelBody);
    
    // Get current orientation quaternion
    Eigen::Quaterniond q = pose.getQuaternion();
    
    // Rotate linear acceleration from body frame to world frame
    Eigen::Vector3d linearAccelWorld = q * linearAccelBody;
    
    // Update velocities:
    // lastLinearVelocity is in the world frame
    lastLinearVelocity += linearAccelWorld * timestep;
    // lastAngularVelocity is in the body frame
    lastAngularVelocity += angularAccelBody * timestep;
    
    // Position Update (world frame)
    Eigen::Vector3d deltaX = lastLinearVelocity * timestep;
    pose.x += deltaX.x();
    pose.y += deltaX.y();
    pose.z += deltaX.z();
    
    // Orientation Update using quaternion integration (body frame)
    double omega_norm = lastAngularVelocity.norm();
    if (omega_norm > 1e-9) {
        Eigen::Vector3d axis = lastAngularVelocity / omega_norm;
        double angle = omega_norm * timestep;
        Eigen::Quaterniond dq(Eigen::AngleAxisd(angle, axis));
        q = (q * dq).normalized();
    }
    DockingPose::quaternionToEuler(q, pose.roll, pose.pitch, pose.yaw);
}

void DockingPhysicsEngine::updatePoseByCoasting(DockingPose& pose, double timestep) {
    // Zero-G drifting requires very low damping.
    // DAMPING = 1.0 would be pure vacuum. 
    // We use 0.999 to allow long-term drift but prevent numerical explosion.
    const double DAMPING = 0.999; 
    lastLinearVelocity *= DAMPING;
    lastAngularVelocity *= DAMPING;
    
    // Apply drift velocity to pose (world frame)
    Eigen::Vector3d deltaX = lastLinearVelocity * timestep;
    pose.x += deltaX.x();
    pose.y += deltaX.y();
    pose.z += deltaX.z();
    
    // Orientation Update using quaternion integration (body frame)
    Eigen::Quaterniond q = pose.getQuaternion();
    double omega_norm = lastAngularVelocity.norm();
    if (omega_norm > 1e-9) {
        Eigen::Vector3d axis = lastAngularVelocity / omega_norm;
        double angle = omega_norm * timestep;
        Eigen::Quaterniond dq(Eigen::AngleAxisd(angle, axis));
        q = (q * dq).normalized();
    }
    DockingPose::quaternionToEuler(q, pose.roll, pose.pitch, pose.yaw);
}

void DockingPhysicsEngine::applySoftDockingStabilization(DockingPose& pose, double timestep) {
    // Stronger damping plus a small centering term keeps soft docking smooth
    // and prevents visible oscillation after first contact.
    const Eigen::Vector3d linearDamping(0.985, 0.985, 0.975);
    const Eigen::Vector3d angularDamping(0.94, 0.94, 0.94);
    const double translationalCentering = 1.4;
    const double verticalCentering = 0.7;
    const double rotationalCentering = 1.8;

    lastLinearVelocity = lastLinearVelocity.cwiseProduct(linearDamping);
    lastAngularVelocity = lastAngularVelocity.cwiseProduct(angularDamping);

    // Pull the suspended body gently back toward centered alignment (world frame)
    lastLinearVelocity.x() -= pose.x * translationalCentering * timestep;
    lastLinearVelocity.y() -= pose.y * translationalCentering * timestep;
    lastLinearVelocity.z() -= pose.z * verticalCentering * timestep;

    // Centering torque in body frame (approximately Euler angles for small angles)
    lastAngularVelocity.x() -= pose.roll * rotationalCentering * timestep;
    lastAngularVelocity.y() -= pose.pitch * rotationalCentering * timestep;
    lastAngularVelocity.z() -= pose.yaw * rotationalCentering * timestep;

    pose.x += lastLinearVelocity.x() * timestep;
    pose.y += lastLinearVelocity.y() * timestep;
    pose.z += lastLinearVelocity.z() * timestep;

    // Orientation Update using quaternion integration (body frame)
    Eigen::Quaterniond q = pose.getQuaternion();
    double omega_norm = lastAngularVelocity.norm();
    if (omega_norm > 1e-9) {
        Eigen::Vector3d axis = lastAngularVelocity / omega_norm;
        double angle = omega_norm * timestep;
        Eigen::Quaterniond dq(Eigen::AngleAxisd(angle, axis));
        q = (q * dq).normalized();
    }
    DockingPose::quaternionToEuler(q, pose.roll, pose.pitch, pose.yaw);
}

Eigen::Vector3d DockingPhysicsEngine::computeNetForce(const ContactEvent& contactEvent) {
    return contactEvent.getNetForce();
}

Eigen::Vector3d DockingPhysicsEngine::computeNetTorque(const ContactEvent& contactEvent) {
    Eigen::Vector3d netTorque = Eigen::Vector3d::Zero();
    for (const auto& forceReading : contactEvent.forces) {
        auto it = DockingPose::SENSOR_POSITIONS.find(forceReading.sensorID);
        if (it != DockingPose::SENSOR_POSITIONS.end()) {
            const Eigen::Vector3d& sensorPos = it->second;
            Eigen::Vector3d force = forceReading.getForceVector();
            netTorque += sensorPos.cross(force);
        }
    }
    return netTorque;
}

Eigen::Vector3d DockingPhysicsEngine::estimateContactPoint(
    const Eigen::Vector3d& netForce,
    const Eigen::Vector3d& netTorque) {
    double forceSquared = netForce.squaredNorm();
    if (forceSquared < 1e-10) return Eigen::Vector3d::Zero();
    return netForce.cross(netTorque) / forceSquared;
}

void DockingPhysicsEngine::computeAccelerations(
    const Eigen::Vector3d& netForce,
    const Eigen::Vector3d& netTorque,
    Eigen::Vector3d& linearAccel,
    Eigen::Vector3d& angularAccel) const {
    linearAccel = netForce / parameters.mass;

    // Bug #3: Eigen's dense .inverse() silently returns Inf/NaN for a singular
    // matrix. If any diagonal inertia entry is 0 (set via XML), every angular
    // acceleration becomes NaN and corrupts all future poses.
    const double det = parameters.inertia.determinant();
    if (std::abs(det) < 1e-12) {
        throw std::runtime_error(
            "[DockingPhysicsEngine] Inertia matrix is singular (det ~= 0). "
            "Check that all Ixx/Iyy/Izz entries in the scenario XML are positive.");
    }
    Eigen::Matrix3d inertiaInv = parameters.inertia.inverse();
    
    // Include gyroscopic torque: tau_gyro = omega x (I * omega)
    Eigen::Vector3d gyroscopicTorque = lastAngularVelocity.cross(parameters.inertia * lastAngularVelocity);
    Eigen::Vector3d netTorqueBody = netTorque - gyroscopicTorque;
    
    angularAccel = inertiaInv * netTorqueBody;
}

void DockingPhysicsEngine::integratePose(DockingPose& pose,
                                          const Eigen::Vector3d& linearAccel,
                                          const Eigen::Vector3d& angularAccel,
                                          double timestep) {
    Eigen::Quaterniond q = pose.getQuaternion();
    Eigen::Vector3d linearAccelWorld = q * linearAccel;

    Eigen::Vector3d posChange = 0.5 * linearAccelWorld * timestep * timestep;
    pose.x += posChange(0);
    pose.y += posChange(1);
    pose.z += posChange(2);
    
    double omega_norm = angularAccel.norm();
    if (omega_norm > 1e-9) {
        Eigen::Vector3d axis = angularAccel / omega_norm;
        double angle = 0.5 * omega_norm * timestep * timestep;
        Eigen::Quaterniond dq(Eigen::AngleAxisd(angle, axis));
        q = (q * dq).normalized();
    }
    DockingPose::quaternionToEuler(q, pose.roll, pose.pitch, pose.yaw);
}

void DockingPhysicsEngine::overrideLinearVelocityZ(double vz) {
    lastLinearVelocity.z() = vz;
}

void DockingPhysicsEngine::applyConstraintDamping(double linearScale, double angularScale) {
    lastLinearVelocity *= linearScale;
    lastAngularVelocity *= angularScale;
}

void DockingPhysicsEngine::printDiagnostics(double time,
                                             const ContactEvent& contactEvent,
                                             const DockingPose& pose) const {
    Eigen::Vector3d netForce = computeNetForce(contactEvent);
    Eigen::Vector3d netTorque = computeNetTorque(contactEvent);
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Time: " << time << " s | Net Force: [" << netForce.norm() << " N] Torque: [" << netTorque.norm() << " Nm]\n";
}
