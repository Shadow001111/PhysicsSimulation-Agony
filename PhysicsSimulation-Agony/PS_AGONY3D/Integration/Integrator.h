#pragma once
#include "PS_AGONY3D/Objects/SoA/BodySoA.h"

namespace PS_AGONY3D::Integrator
{
	enum class IntegratorType : uint8_t
	{
		SemiImplicit,
		VelocityVerlet,
		COUNT
	};

	inline constexpr const char* integratorTypeToString(IntegratorType type)
	{
		switch (type)
		{
		case IntegratorType::SemiImplicit:
			return "SemiImplicit";
		case IntegratorType::VelocityVerlet:
			return "VelocityVerlet";
		default:
			return nullptr;
		}
	}

	struct Context
	{
		BodySoA& bodies;
		IndexRange range;
		Real deltaTime;
		const Vec3* accelerationPtr;

		Context(
			BodySoA& bodies,
			IndexRange range,
			Real deltaTime,
			const Vec3* accelerationPtr
		) :
			bodies(bodies),
			range(range),
			deltaTime(deltaTime),
			accelerationPtr(accelerationPtr)
		{}
	};

	void semiImplicit_Velocities(const Context& context);
	void semiImplicit_Kinematics(const Context& context);

	void velocityVerlet_Phase1(const Context& context);
	void velocityVerlet_Phase2(const Context& context);
}

