#pragma once
#include "PS_AGONY2D/Objects/AllObjectSoA.h"
#include "PS_AGONY2D/Constraints/ConstraintStorage.h"

#include <vector>

namespace PS_AGONY2D
{
	// Owns body, collider and shape data and keeps their cross-references valid while they move in memory.
	class ObjectStorage
	{
	public:
		BodySoA bodies;
		ColliderSoA colliders;
		CircleSoA circles;
		BoxSoA boxes;
		PolygonSoA polygons;
		CapsuleSoA capsules;

		// Set when colliders are created, destroyed or moved. Cleared once the BVH trees are rebuilt.
		bool spatialDirty = false;

		explicit ObjectStorage(ConstraintStorage& constraintStorage) noexcept :
			constraintStorage(constraintStorage)
		{
		}

		ObjectStorage(const ObjectStorage&) = delete;
		ObjectStorage& operator=(const ObjectStorage&) = delete;

		// Moves a body to another group. Returns the new dense index. Collider lists untouched.
		ObjectDenseIndex moveBodyToGroup(ObjectDenseIndex bodyIndex, BodyGroup target);
		// Moves every collider of the body (and their shapes) to the group.
		void moveBodyColliders(ObjectDenseIndex bodyIndex, BodyGroup target);
		// Moves a collider and its shape to the group. Returns the new collider index.
		ObjectDenseIndex moveColliderToGroup(ObjectDenseIndex colliderIndex, BodyGroup target);
		// Moves a just-appended collider (+ its already appended shape) from Unused to its body's group. Returns the new collider index.
		ObjectDenseIndex placeNewCollider(ObjectDenseIndex colliderIndex);
		void popBackShape(ColliderShapeType type);
	private:
		ConstraintStorage& constraintStorage;

		std::vector<Handle> colliderMoveScratch;

		// Swaps two bodies and re-points their colliders and constraints.
		void swapBodies(ObjectDenseIndex indexA, ObjectDenseIndex indexB);
		// Swaps two colliders and re-points owner bodies' lists and shape back-references.
		void swapColliders(ObjectDenseIndex indexA, ObjectDenseIndex indexB);
		// Swaps two entries of one shape SoA and re-points their colliders.
		void swapShapes(ColliderShapeType type, ObjectDenseIndex indexA, ObjectDenseIndex indexB);
		GroupRanges<BodyGroup>& shapeGroups(ColliderShapeType type) noexcept;
	};
}
