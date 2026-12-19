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

	void integrateVelocities_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime);
	void integrateKinematics_SemiImplicit(BodySoA& bodies, IndexRange range, Real deltaTime);

	void integratePhase1_VelocityVerlet(BodySoA& bodies, IndexRange range, Real deltaTime);
	void integratePhase2_VelocityVerlet(BodySoA& bodies, IndexRange range, Real deltaTime);

	void computeRotationCosSin(BodySoA& bodies, IndexRange range);

	inline const char* integratorTypeToString(IntegratorType d)
	{
		switch (d)
		{
		case IntegratorType::SemiImplicit:   return "SemiImplicit";
		case IntegratorType::VelocityVerlet: return "VelocityVerlet";
		default:							 return nullptr;
		}
	}
}

