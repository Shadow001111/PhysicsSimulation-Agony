#pragma once
#include "ConstraintSystemBase.h"

#include "PS_AGONY3D/Constraints/SoA/SpringSoA.h"
#include "PS_AGONY3D/Constraints/Solvers/SpringSolver.h"

#include <cmath>
#include <optional>

namespace PS_AGONY3D
{
	class SpringConstraintSystem final :
		public ConstraintSystemBase<ConstraintType::Spring, SpringSoA, SpringSoAViewer, SpringSolver, SpringConstraintSystem>
	{
		enum class CommandType : uint8_t
		{
			LocalAnchorA,
			LocalAnchorB,
			RestLength,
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
			Real restLength;
			Real stiffness;
			Real damping;
		};

		struct Data
		{
			Handle bodyHandleA{};
			Handle bodyHandleB{};
			Vec3 localAnchorA{ 0 };
			Vec3 localAnchorB{ 0 };
			Real restLength{ 0 };
			Real stiffness{ 0 };
			Real damping{ 0 };
		};

		// Appends a spring between two resolved, awake bodies. Returns its dense index.
		// Call through SceneEditor::createSpring (wakes bodies, registers attachments).
		DenseIndex createAt(DenseIndex bodyIndexA, DenseIndex bodyIndexB, const CreateParams& params)
		{
			return createImpl(bodyIndexA, bodyIndexB, params.localAnchorA, params.localAnchorB, params.restLength, params.stiffness, params.damping);
		}

		void queueLocalAnchorA(Handle handle, const Vec3& anchor) { pushCommand(CommandType::LocalAnchorA, handle, anchor); }
		void queueLocalAnchorB(Handle handle, const Vec3& anchor) { pushCommand(CommandType::LocalAnchorB, handle, anchor); }
		void queueRestLength(Handle handle, Real restLength) { pushCommand(CommandType::RestLength, handle, Vec3(restLength, 0, 0)); }
		void queueStiffness(Handle handle, Real stiffness) { pushCommand(CommandType::Stiffness, handle, Vec3(stiffness, 0, 0)); }
		void queueDamping(Handle handle, Real damping) { pushCommand(CommandType::Damping, handle, Vec3(damping, 0, 0)); }

		void flushCommands(const BodySoA& bodies, std::vector<Handle>& bodiesToWake) override
		{
			flushImpl(bodies, bodiesToWake, [this](const ConstraintCommand& command, DenseIndex springIndex)
				{
					switch (static_cast<CommandType>(command.type))
					{
					case CommandType::LocalAnchorA:
						soa.localAnchorA[springIndex] = command.value;
						break;
					case CommandType::LocalAnchorB:
						soa.localAnchorB[springIndex] = command.value;
						break;
					case CommandType::RestLength:
						soa.restLength[springIndex] = std::fmax(Real(0), command.value.x);
						break;
					case CommandType::Stiffness:
						soa.stiffness[springIndex] = std::fmax(Real(0), command.value.x);
						break;
					case CommandType::Damping:
						soa.damping[springIndex] = std::fmax(Real(0), command.value.x);
						break;
					}
				});
		}

		std::optional<Data> getDataAt(DenseIndex springIndex, const BodySoA& bodies) const noexcept
		{
			if (springIndex >= soa.getCount())
			{
				return std::nullopt;
			}

			const DensePair pair = soa.bodyIndexPair[springIndex];

			return Data
			{
				bodies.handleAtUnchecked(pair.a),
				bodies.handleAtUnchecked(pair.b),
				soa.localAnchorA[springIndex],
				soa.localAnchorB[springIndex],
				soa.restLength[springIndex],
				soa.stiffness[springIndex],
				soa.damping[springIndex]
			};
		}

		const char* getName() const noexcept override { return "Spring"; }
	};
}
