#pragma once
#include "ConstraintSystemBase.h"

#include "PS_AGONY2D/Constraints/SoA/SpringSoA.h"

#include "PS_AGONY2D/Solving/SpringSolver.h"

namespace PS_AGONY2D
{
	class SpringConstraintSystem final :
		public ConstraintSystemBase<ConstraintType::Spring, SpringSoA, SpringSoAViewer, SpringSolver, SpringConstraintSystem>
	{
		enum class Cmd : uint8_t { LocalAnchorA, LocalAnchorB, RestLength, Stiffness, Damping };
	public:
		struct CreateParams
		{
			Handle bodyHandleA;
			Handle bodyHandleB;
			Vec2 localAnchorA;
			Vec2 localAnchorB;
			Real restLength;
			Real stiffness;
			Real damping;
		};

		struct Data
		{
			Handle bodyHandleA{};
			Handle bodyHandleB{};
			Vec2 localAnchorA{ 0 };
			Vec2 localAnchorB{ 0 };
			Real restLength{ 0 };
			Real stiffness{ 0 };
			Real damping{ 0 };
		};

		// Appends a spring between two resolved, awake bodies. Returns its dense index.
		// Call through ObjectManager::createSpring (wakes bodies, registers attachments).
		ObjectDenseIndex createAt(ObjectDenseIndex a, ObjectDenseIndex b, const CreateParams& p)
		{
			return createImpl(a, b, p.localAnchorA, p.localAnchorB, p.restLength, p.stiffness, p.damping);
		}

		void queueLocalAnchorA(Handle h, Vec2 v) { pushCommand(Cmd::LocalAnchorA, h, v.x, v.y); }
		void queueLocalAnchorB(Handle h, Vec2 v) { pushCommand(Cmd::LocalAnchorB, h, v.x, v.y); }
		void queueRestLength(Handle h, Real v) { pushCommand(Cmd::RestLength, h, v); }
		void queueStiffness(Handle h, Real v) { pushCommand(Cmd::Stiffness, h, v); }
		void queueDamping(Handle h, Real v) { pushCommand(Cmd::Damping, h, v); }

		void flushCommands(const BodySoA& bodies, std::vector<Handle>& bodiesToWake) override
		{
			flushImpl(bodies, bodiesToWake, [this](const ConstraintCommand& c, ObjectDenseIndex i)
				{
					switch (static_cast<Cmd>(c.type))
					{
					case Cmd::LocalAnchorA: soa.localAnchorA[i] = Vec2(c.a, c.b); break;
					case Cmd::LocalAnchorB: soa.localAnchorB[i] = Vec2(c.a, c.b); break;
					case Cmd::RestLength: soa.restLength[i] = std::fmax(Real(0), c.a); break;
					case Cmd::Stiffness: soa.stiffness[i] = std::fmax(Real(0), c.a); break;
					case Cmd::Damping: soa.damping[i] = std::fmax(Real(0), c.a); break;
					}
				});
		}

		std::optional<Data> getDataAt(ObjectDenseIndex i, const BodySoA& bodies) const noexcept
		{
			if (i >= soa.getCount()) return std::nullopt;
			Data d;
			const ObjectPair bodyIndexPair = soa.bodyIndexPair[i];
			d.bodyHandleA = bodies.handleAtUnchecked(bodyIndexPair.a);
			d.bodyHandleB = bodies.handleAtUnchecked(bodyIndexPair.b);
			d.localAnchorA = soa.localAnchorA[i];
			d.localAnchorB = soa.localAnchorB[i];
			d.restLength = soa.restLength[i];
			d.stiffness = soa.stiffness[i];
			d.damping = soa.damping[i];
			return d;
		}

		const char* getName() const noexcept override { return "Spring"; }
	};
}