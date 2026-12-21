#pragma once
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"
#include "PS_AGONY2D/Objects/SoA/ColliderSoA.h"

namespace PS_AGONY2D
{
	void wrapBodyRotations(BodySoA& bodies, IndexRange range);

	void wrapColliderRotations(ColliderSoA& colliders, IndexRange range);

	void computeRotationCosSin(BodySoA& bodies, IndexRange range);
}

