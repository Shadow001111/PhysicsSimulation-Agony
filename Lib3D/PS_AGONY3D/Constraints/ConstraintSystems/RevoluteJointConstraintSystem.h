#pragma once
#include "ConstraintSystemBase.h"

#include "PS_AGONY3D/Constraints/SoA/RevoluteJointSoA.h"
#include "PS_AGONY3D/Constraints/Solvers/RevoluteJointSolver.h"

#include <cmath>
#include <optional>

namespace PS_AGONY3D
{
	class RevoluteJointConstraintSystem final :
		public ConstraintSystemBase<ConstraintType::RevoluteJoint, RevoluteJointSoA, RevoluteJointSoAViewer, RevoluteJointSolver, RevoluteJointConstraintSystem>
	{
		enum class CommandType : uint8_t
		{
			LocalAnchorA,
			LocalAnchorB,
			LocalAxisA,
			LocalAxisB,
			Stiffness,
			Damping
		};
	public:
		// Anchors are in body space, relative to the center of mass.
		struct CreateParams
		{
			Handle bodyHandleA;
			Handle bodyHandleB;
			Vec3 localAnchorA;
			Vec3 localAnchorB;
			Vec3 localAxisA; // Hinge axis in body A space; need not be normalized. Body B's is captured at creation.
			Real stiffness;
			Real damping;
		};

		struct Data
		{
			Handle bodyHandleA{};
			Handle bodyHandleB{};
			Vec3 localAnchorA{ 0 };
			Vec3 localAnchorB{ 0 };
			Vec3 localAxisA{ 1, 0, 0 };
			Vec3 localAxisB{ 1, 0, 0 };
			Real stiffness{ 0 };
			Real damping{ 0 };
		};

		// Appends a RevoluteJoint between two resolved, awake bodies. Returns its dense index.
		// Call through SceneEditor::createRevoluteJoint (wakes bodies, registers attachments).
		DenseIndex createAt(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const CreateParams& params, const BodySoA& bodies)
		{
			const Vec3 axisA = sanitizeAxis(params.localAxisA);
			const Vec3 axisB = glm::conjugate(bodies.rotation[bodyIndexB]) * (bodies.rotation[bodyIndexA] * axisA);
			return createImpl(bodyIndexA, bodyIndexB, params.localAnchorA, params.localAnchorB, axisA, axisB, params.stiffness, params.damping);
		}

		void queueLocalAnchorA(Handle handle, const Vec3& anchor) { pushCommand(CommandType::LocalAnchorA, handle, anchor); }
		void queueLocalAnchorB(Handle handle, const Vec3& anchor) { pushCommand(CommandType::LocalAnchorB, handle, anchor); }
		// Re-normalized on apply; a zero-length axis is dropped.
		void queueLocalAxisA(Handle handle, const Vec3& axis) { pushCommand(CommandType::LocalAxisA, handle, axis); }
		void queueLocalAxisB(Handle handle, const Vec3& axis) { pushCommand(CommandType::LocalAxisB, handle, axis); }
		void queueStiffness(Handle handle, Real stiffness) { pushCommand(CommandType::Stiffness, handle, Vec3(stiffness, 0, 0)); }
		void queueDamping(Handle handle, Real damping) { pushCommand(CommandType::Damping, handle, Vec3(damping, 0, 0)); }

		void flushCommands(const BodySoA& bodies, std::vector<Handle>& bodiesToWake) override
		{
			flushImpl(bodies, bodiesToWake, [this](const ConstraintCommand& command, DenseIndex jointIndex)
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
					case CommandType::LocalAxisB:
					{
						Vec3 axis = command.value;
						if (normalizeAxis(axis))
						{
							soa.localAxisB[jointIndex] = axis;
						}
						break;
					}
					case CommandType::Stiffness:
						soa.stiffness[jointIndex] = std::fmax(Real(0), command.value.x);
						break;
					case CommandType::Damping:
						soa.damping[jointIndex] = std::fmax(Real(0), command.value.x);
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
				soa.localAnchorA[jointIndex],
				soa.localAnchorB[jointIndex],
				soa.localAxisA[jointIndex],
				soa.localAxisB[jointIndex],
				soa.stiffness[jointIndex],
				soa.damping[jointIndex]
			};
		}

		const char* getName() const noexcept override { return "RevoluteJoint"; }
	};
}
