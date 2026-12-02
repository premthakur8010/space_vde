/**
 * @file DynamicsEngine.hpp
 * @brief Central physics simulation coordinator for the Space Docking System.
 *
 * Coordinates execution of Chaser and Target 6-DOF dynamics, relative docking kinematics,
 * and platform pose computations at 1 kHz cycle frequency.
 */

#pragma once

#include <array>
#include <cstdint>

#include "CsvLogger.hpp"
#include "RelativeKinematics.hpp"
#include "SpacecraftDynamics.hpp"
#include "SpacecraftPoseComputation.hpp"
#include "Types.hpp"

namespace space_docking::dynamics
{
	/**
	 * @brief Central physics coordinator for the Dynamics Engine.
	 *
	 * PIPELINE IN STEP(dt):
	 * Each 1 ms cycle (1000 Hz) performs:
	 * 1. Force Routing: Resolves load-cell forces based on FrameMapping (DEFAULT vs FLIPPED).
	 * 2. Chaser Dynamics: Integrates 6-DOF translation and attitude via Symplectic Euler (SpacecraftDynamics::move).
	 * 3. Target Dynamics: Integrates Target 6-DOF state via Symplectic Euler (SpacecraftDynamics::move).
	 * 4. Platform Pose Computation: Blends physical testbed encoder feedback if active (SpacecraftPoseComputation::compute).
	 * 5. Relative Kinematics: Computes 14-element state vector Y (RelativeKinematics::compute).
	 * 6. Telemetry Decimation: Buffers high-rate telemetry into TelemetryAccumulator for CSV logging.
	 */
	class DynamicsEngine
	{
	public:
		DynamicsEngine() = default;
		~DynamicsEngine() = default;

		/**
		 * @brief Initialize engine with run configuration parameters loaded from XML.
		 */
		ErrorCode initialize(const RunConfig& config);

		/**
		 * @brief Update physical mass, inertia, and frame mapping dynamically without resetting trajectory.
		 */
		ErrorCode updateParameters(double chaserMass, const Matrix3& chaserInertia,
		                           double targetMass, const Matrix3& targetInertia,
		                           FrameMapping frameMapping);

		/**
		 * @brief Execute one physics cycle step.
		 * @param dt Step size in seconds (e.g. 0.001 s for 1 kHz).
		 */
		ErrorCode step(double dt);

		/**
		 * @brief Record real-time loop timing for the next step() so it is written into the CSV row.
		 * @param wallTimeS Wall-clock seconds since the run started.
		 * @param cyclePeriodUs Measured period of the current cycle in microseconds (0 if unknown).
		 */
		void setLoopTiming(double wallTimeS, double cyclePeriodUs) noexcept;

		/// @brief Inject latest load-cell force/torque and platform pose telemetry from the Stewart platforms.
		void setTelemetry(const Telemetry& t) noexcept;
		/// @brief Inject guidance/thruster wrenches for Chaser [0] and Target [1].
		void setNgcForces(const std::array<ForceTorque, 2>& f) noexcept;
		/// @brief Inject measured Ground Stewart Platform (GSP) leg lengths and pose feedback.
		void setGspFeedback(const GspFeedback& f) noexcept;
		/// @brief Alias for setGspFeedback() for legacy callers.
		void setGstFeedback(const GspFeedback& f) noexcept { setGspFeedback(f); }

		/// @brief Return the active RunConfig loaded at initialization / updated mid-run.
		[[nodiscard]] const RunConfig& getConfig() const noexcept { return m_config; }
		/// @brief Return the latest load-cell force/torque and platform pose telemetry.
		[[nodiscard]] const Telemetry& getTelemetry() const noexcept;
		/// @brief Return the latest Ground Stewart Platform (GSP) leg lengths and pose feedback.
		[[nodiscard]] const GspFeedback& getGspFeedback() const noexcept;
		/// @brief Return read-only reference to the Chaser spacecraft dynamics propagator.
		[[nodiscard]] const SpacecraftDynamics& getChaser() const noexcept;
		/// @brief Return read-only reference to the Target spacecraft dynamics propagator.
		[[nodiscard]] const SpacecraftDynamics& getTarget() const noexcept;
		/// @brief Return the latest 14-element relative docking state (pose, velocity, quaternion rate).
		[[nodiscard]] const RelativeState& getRelativeState() const noexcept;
		/// @brief Return the latest computed 3D poses: [0] = Chaser, [1] = Target.
		[[nodiscard]] const std::array<Pose, 2>& getPoses() const noexcept;

		/**
		 * @brief Flush all queued CSV telemetry log entries to disk.
		 */
		void flushLogs() noexcept;

		/// @brief Return mutable reference to the asynchronous CSV telemetry logger.
		[[nodiscard]] CsvLogger& getCsvLogger() noexcept;
		/// @brief Return read-only reference to the asynchronous CSV telemetry logger.
		[[nodiscard]] const CsvLogger& getCsvLogger() const noexcept;
		/// @brief Return total number of 1 ms physics steps executed.
		[[nodiscard]] uint64_t getStepCount() const noexcept;
		/// @brief Return elapsed simulation time in seconds.
		[[nodiscard]] double getSimTime() const noexcept;

	private:
		RunConfig m_config{};
		bool m_initialized{false};

		SpacecraftDynamics m_chaser{};
		SpacecraftDynamics m_target{};

		RelativeKinematics m_relativeKinematics{};
		SpacecraftPoseComputation m_poseComputation{};

		Telemetry m_currentTelemetry{};
		std::array<ForceTorque, 2> m_ngcForces{};
		GspFeedback m_latestGspFeedback{};

		RelativeState m_latestRelativeState{};
		std::array<Pose, 2> m_latestPoses{};

		CsvLogger m_csvLogger{};
		TelemetryAccumulator m_accumulator{};
		uint64_t m_stepCount{0};
		double m_simTime{0.0};
		double m_wallTimeS{0.0};      ///< Loop wall-clock time supplied by setLoopTiming()
		double m_cyclePeriodUs{0.0};  ///< Measured cycle period supplied by setLoopTiming()
	};
}
