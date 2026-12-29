#pragma once
#include "Common/Objects/ColliderShapeType.h"

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	enum class ColliderShapeType : ColliderShapeTypeId
	{
		Sphere,
		Box,
		Polyhedron,
		Capsule,
		COUNT
	};
}