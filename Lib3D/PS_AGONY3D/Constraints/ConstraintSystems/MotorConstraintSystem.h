#pragma once
#include "ConstraintSystemBase.h"

#include "PS_AGONY3D/Constraints/SoA/MotorSoA.h"
#include "PS_AGONY3D/Constraints/Solvers/MotorSolver.h"

#include <cmath>
#include <optional>

namespace PS_AGONY3D
{
	class MotorConstraintSystem final :
		public ConstraintSystemBase<ConstraintType::Motor, MotorSoA, MotorSoAViewer, MotorSolver, MotorConstraintSystem>
	{
		enum class CommandType : uint8_t
		{
			LocalAxisA,
			TargetSpeed,
			MaxTorque
		};
	public:
		// Body B is driven relative to body A. A static body A makes it behave like a motor on body B alone.
		struct CreateParams
		{
			Handle bodyHandleA;
			Handle bodyHandleB;
			Vec3 localAxisA;  // Spin axis in body A space; need not be normalized.
			Real targetSpeed; // Angular velocity of B relative to A about the axis.
			Real maxTorque;   // Torque limit.
		};

		struct Data
		{
			Handle bodyHandleA{};
			Handle bodyHandleB{};
			Vec3 localAxisA{ 1, 0, 0 };
			Real targetSpeed{ 0 };
			Real maxTorque{ 0 };
			Real accumulatedImpulse{ 0 }; // Last solved impulse (warm-start); useful as torque feedback.
		};

		// Appends a Motor between two resolved, awake bodies. Returns its dense index.
		// Call through SceneEditor::createMotor (wakes bodies, registers attachments).
		DenseIndex createAt(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const CreateParams& params)
		{
			return createImpl(bodyIndexA, bodyIndexB, sanitizeAxis(params.localAxisA), params.targetSpeed, std::fmax(Real(0), params.maxTorque));
		}

		// Re-normalized on apply; a zero-length axis is dropped.
		void queueLocalAxisA(Handle handle, const Vec3& axis) { pushCommand(CommandType::LocalAxisA, handle, axis); }
		// accumulatedImpulse is left untouched on change.
		void queueTargetSpeed(Handle handle, Real targetSpeed) { pushCommand(CommandType::TargetSpeed, handle, Vec3(targetSpeed, 0, 0)); }
		void queueMaxTorque(Handle handle, Real maxTorque) { pushCommand(CommandType::MaxTorque, handle, Vec3(maxTorque, 0, 0)); }

		void flushCommands(const BodySoA& bodies, std::vector<Handle>& bodiesToWake) override
		{
			flushImpl(bodies, bodiesToWake, [this](const ConstraintCommand& command, DenseIndex jointIndex)
				{
					switch (static_cast<CommandType>(command.type))
					{
					case CommandType::LocalAxisA:
					{
						Vec3 axis = command.value;
						if (normalizeAxis(axis))
						{
							soa.localAxisA[jointIndex] = axis;
						}
						break;
					}
					case CommandType::TargetSpeed:
						soa.targetSpeed[jointIndex] = command.value.x;
						break;
					case CommandType::MaxTorque:
						soa.maxTorque[jointIndex] = std::fmax(Real(0), command.value.x);
						break;
					}
				});
		}

		std::optional<Data> getDataAt(DenseIndex jointIndex, const BodySoA& bodies) const noexcept
		{
			if (jointIndex >= soa.getCount())
			{
				return std::nullopt;
			}

			const DensePair pair = soa.bodyIndexPair[jointIndex];

			return Data
			{
				bodies.handleAtUnchecked(pair.a),
				bodies.handleAtUnchecked(pair.b),
				soa.localAxisA[jointIndex],
				soa.targetSpeed[jointIndex],
				soa.maxTorque[jointIndex],
				soa.accumulatedImpulse[jointIndex]
			};
		}

		const char* getName() const noexcept override { return "Motor"; }
	};
}
