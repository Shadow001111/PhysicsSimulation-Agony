#pragma once
#include "ConstraintSystemBase.h"

#include "PS_AGONY3D/Constraints/SoA/PrismaticJointSoA.h"
#include "PS_AGONY3D/Constraints/Solvers/PrismaticJointSolver.h"

#include <cmath>
#include <optional>

namespace PS_AGONY3D
{
	class PrismaticJointConstraintSystem final :
		public ConstraintSystemBase<ConstraintType::PrismaticJoint, PrismaticJointSoA, PrismaticJointSoAViewer, PrismaticJointSolver, PrismaticJointConstraintSystem>
	{
		enum class CommandType : uint8_t
		{
			LocalAnchorA,
			LocalAnchorB,
			LocalAxisA,
			Stiffness,
			Damping,
			Limits,
			EnableLimit,
			ResetReferenceRotation
		};
	public:
		// Anchors are in body space, relative to the center of mass. The current relative rotation gets locked.
		struct CreateParams
		{
			Handle bodyHandleA;
			Handle bodyHandleB;
			Vec3 localAnchorA;
			Vec3 localAnchorB;
			Vec3 localAxisA; // Axis in body A space that translation is locked to; need not be normalized.
			Real stiffness;
			Real damping;
			Real lowerLimit = 0;
			Real upperLimit = 0;
			bool enableLimit = false;
		};

		struct Data
		{
			Handle bodyHandleA{};
			Handle bodyHandleB{};
			Vec3 localAnchorA{ 0 };
			Vec3 localAnchorB{ 0 };
			Vec3 localAxisA{ 1, 0, 0 };
			Quat referenceRotation{ 1, 0, 0, 0 };
			Real stiffness{ 0 };
			Real damping{ 0 };
			Real lowerLimit{ 0 };
			Real upperLimit{ 0 };
			bool enableLimit{ false };
		};

		// Appends a PrismaticJoint between two resolved, awake bodies. Returns its dense index.
		// Call through SceneEditor::createPrismaticJoint (wakes bodies, registers attachments).
		DenseIndex createAt(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const CreateParams& params, const BodySoA& bodies)
		{
			return createImpl(
				bodyIndexA, bodyIndexB,
				params.localAnchorA, params.localAnchorB, sanitizeAxis(params.localAxisA),
				computeReferenceRotation(bodies, bodyIndexA, bodyIndexB),
				params.stiffness, params.damping,
				std::fmin(params.lowerLimit, params.upperLimit), std::fmax(params.lowerLimit, params.upperLimit), params.enableLimit
			);
		}

		void queueLocalAnchorA(Handle handle, const Vec3& anchor) { pushCommand(CommandType::LocalAnchorA, handle, anchor); }
		void queueLocalAnchorB(Handle handle, const Vec3& anchor) { pushCommand(CommandType::LocalAnchorB, handle, anchor); }
		// Re-normalized on apply; a zero-length axis is dropped.
		void queueLocalAxisA(Handle handle, const Vec3& axis) { pushCommand(CommandType::LocalAxisA, handle, axis); }
		void queueStiffness(Handle handle, Real stiffness) { pushCommand(CommandType::Stiffness, handle, Vec3(stiffness, 0, 0)); }
		void queueDamping(Handle handle, Real damping) { pushCommand(CommandType::Damping, handle, Vec3(damping, 0, 0)); }
		// Order-insensitive: stored as [fmin, fmax].
		void queueLimits(Handle handle, Real lower, Real upper) { pushCommand(CommandType::Limits, handle, Vec3(lower, upper, 0)); }
		void queueEnableLimit(Handle handle, bool enable) { pushCommand(CommandType::EnableLimit, handle, Vec3(enable ? 1 : 0, 0, 0)); }
		// Locks rotation at the bodies' current relative rotation.
		void queueResetReferenceRotation(Handle handle) { pushCommand(CommandType::ResetReferenceRotation, handle, Vec3(0)); }

		void flushCommands(const BodySoA& bodies, std::vector<Handle>& bodiesToWake) override
		{
			flushImpl(bodies, bodiesToWake, [this, &bodies](const ConstraintCommand& command, DenseIndex jointIndex)
				{
					switch (static_cast<CommandType>(command.type))
					{
					case CommandType::LocalAnchorA:
						soa.localAnchorA[jointIndex] = command.value;
						break;
					case CommandType::LocalAnchorB:
						soa.localAnchorB[jointIndex] = command.value;
						break;
					case CommandType::LocalAxisA:
					{
						Vec3 axis = command.value;
						if (normalizeAxis(axis))
						{
							soa.localAxisA[jointIndex] = axis;
						}
						break;
					}
					case CommandType::Stiffness:
						soa.stiffness[jointIndex] = std::fmax(Real(0), command.value.x);
						break;
					case CommandType::Damping:
						soa.damping[jointIndex] = std::fmax(Real(0), command.value.x);
						break;
					case CommandType::Limits:
						soa.lowerLimit[jointIndex] = std::fmin(command.value.x, command.value.y);
						soa.upperLimit[jointIndex] = std::fmax(command.value.x, command.value.y);
						break;
					case CommandType::EnableLimit:
						soa.enableLimit[jointIndex] = static_cast<uint8_t>(command.value.x != Real(0));
						break;
					case CommandType::ResetReferenceRotation:
					{
						const DensePair pair = soa.bodyIndexPair[jointIndex];
						soa.referenceRotation[jointIndex] = computeReferenceRotation(bodies, pair.a, pair.b);
						break;
					}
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
				soa.localAnchorA[jointIndex],
				soa.localAnchorB[jointIndex],
				soa.localAxisA[jointIndex],
				soa.referenceRotation[jointIndex],
				soa.stiffness[jointIndex],
				soa.damping[jointIndex],
				soa.lowerLimit[jointIndex],
				soa.upperLimit[jointIndex],
				soa.enableLimit[jointIndex] != 0
			};
		}

		const char* getName() const noexcept override { return "PrismaticJoint"; }
	private:
		// Rotation of body B as seen from body A.
		static Quat computeReferenceRotation(const BodySoA& bodies, DenseIndex bodyIndexA, DenseIndex bodyIndexB) noexcept
		{
			return glm::normalize(glm::conjugate(bodies.rotation[bodyIndexA]) * bodies.rotation[bodyIndexB]);
		}
	};
}
