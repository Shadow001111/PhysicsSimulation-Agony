#pragma once
#include "BvhNode.h"

#include "Common/Types/FloatingPoint.h"
#include "Common/Types/Dense.h"

namespace PS_AGONY2D
{
	// Non-owning pointers into a BvhTree. Valid until the tree is rebuilt.
	struct BvhTreeView
	{
		const BvhNode* nodes = nullptr;
		const Real* leafMinX = nullptr; // Full leaf AABB SoA; node.leafIndex selects the slice.
		const Real* leafMaxX = nullptr;
		const Real* leafMinY = nullptr;
		const Real* leafMaxY = nullptr;
		const DenseIndex* indices = nullptr; // Collider indices sorted by Morton code.
	};
}
