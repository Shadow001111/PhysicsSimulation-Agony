#pragma once
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"

namespace PS_AGONY2D::Integrator
{
	enum class IntegratorType : uint8_t
	{
		SemiImplicit,
		VelocityVerlet,
		COUNT
	};

	inline constexpr const char* integratorTypeToString(IntegratorType d)
	{
		switch (d)
		{
		case IntegratorType::SemiImplicit:   return "SemiImplicit";
		case IntegratorType::VelocityVerlet: return "VelocityVerlet";
		default:							 return nullptr;
		}
	}

	void semiImplicit_Velocities(BodySoA& bodies, IndexRange range, Real deltaTime);
	void semiImplicit_Kinematics(BodySoA& bodies, IndexRange range, Real deltaTime);

	void velocityVerlet_Phase1(BodySoA& bodies, IndexRange range, Real deltaTime);
	void velocityVerlet_Phase2(BodySoA& bodies, IndexRange range, Real deltaTime);
}

