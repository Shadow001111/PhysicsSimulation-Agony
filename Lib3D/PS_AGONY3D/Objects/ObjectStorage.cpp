#include "ObjectStorage.h"
#include "ObjectHelpers.h"

#include <cmath>
#include <span>

namespace PS_AGONY3D
{
	void ObjectStorage::swapBodies(DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB)
		{
			return;
		}

		bodies.swap(indexA, indexB);

		for (const DenseIndex colliderIndex : bodies.colliderIndices[indexA])
		{
			colliders.bodyIndex[colliderIndex] = indexA;
		}
		for (const DenseIndex colliderIndex : bodies.colliderIndices[indexB])
		{
			colliders.bodyIndex[colliderIndex] = indexB;
		}

		constraintStorage.remapBodies(bodies, indexA, indexB);
	}

	void ObjectStorage::reorderDynamicObjects(std::span<const DenseIndex> colliderOrder)
	{
		// Bodies follow the first appearance of their colliders.
		const DenseIndex firstBodyIndex = static_cast<DenseIndex>(bodies.range(BodyGroup::Dynamic).begin);
		DenseIndex nextBodyIndex = firstBodyIndex;
		for (const DenseIndex colliderIndex : colliderOrder)
		{
			const DenseIndex bodyIndex = colliders.bodyIndex[colliderIndex];
			if (bodyIndex >= nextBodyIndex)
			{
				swapBodies(nextBodyIndex++, bodyIndex);
			}
		}

		// Colliders follow their bodies, so colliders of one body are adjacent.
		const DenseIndex firstColliderIndex = static_cast<DenseIndex>(colliders.range(BodyGroup::Dynamic).begin);
		DenseIndex nextColliderIndex = firstColliderIndex;
		for (DenseIndex bodyIndex = firstBodyIndex; bodyIndex < nextBodyIndex; bodyIndex++)
		{
			const auto& bodyColliders = bodies.colliderIndices[bodyIndex];
			while (true)
			{
				const auto unplaced = std::find_if(bodyColliders.begin(), bodyColliders.end(),
					[nextColliderIndex](DenseIndex colliderIndex) { return colliderIndex >= nextColliderIndex; });
				if (unplaced == bodyColliders.end())
				{
					break;
				}
				swapColliders(nextColliderIndex++, *unplaced);
			}
		}

		// Shapes follow their colliders within each shape type.
		std::array<DenseIndex, size_t(ColliderShapeType::COUNT)> nextShapeIndex{};
		nextShapeIndex[size_t(ColliderShapeType::Sphere)] = static_cast<DenseIndex>(spheres.range(BodyGroup::Dynamic).begin);
		nextShapeIndex[size_t(ColliderShapeType::Box)] = static_cast<DenseIndex>(boxes.range(BodyGroup::Dynamic).begin);
		nextShapeIndex[size_t(ColliderShapeType::Polyhedron)] = static_cast<DenseIndex>(polyhedra.range(BodyGroup::Dynamic).begin);
		nextShapeIndex[size_t(ColliderShapeType::Capsule)] = static_cast<DenseIndex>(capsules.range(BodyGroup::Dynamic).begin);

		for (DenseIndex colliderIndex = firstColliderIndex; colliderIndex < nextColliderIndex; colliderIndex++)
		{
			const ColliderShapeType type = ColliderShapeType(colliders.shapeType[colliderIndex]);
			swapShapes(type, nextShapeIndex[size_t(type)]++, colliders.shapeIndex[colliderIndex]);
		}
	}

	DenseIndex ObjectStorage::moveBodyToGroup(DenseIndex bodyIndex, BodyGroup target)
	{
		return moveInGroups(bodies.groups, bodyIndex, target,
			[this](DenseIndex indexA, DenseIndex indexB)
			{
				swapBodies(indexA, indexB);
			});
	}

	void ObjectStorage::swapColliders(DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB)
		{
			return;
		}

		colliders.swap(indexA, indexB);

		// With a shared owner, its collider set is unchanged.
		const DenseIndex ownerA = colliders.bodyIndex[indexA];
		const DenseIndex ownerB = colliders.bodyIndex[indexB];
		if (ownerA != ownerB)
		{
			const auto replaceFirst = [this](DenseIndex owner, DenseIndex from, DenseIndex to)
				{
					for (DenseIndex& colliderIndex : bodies.colliderIndices[owner])
					{
						if (colliderIndex == from)
						{
							colliderIndex = to;
							break;
						}
					}
				};

			replaceFirst(ownerA, indexB, indexA);
			replaceFirst(ownerB, indexA, indexB);
		}

		refreshShapeOwner(indexA);
		refreshShapeOwner(indexB);
	}

	void ObjectStorage::refreshShapeOwner(DenseIndex colliderIndex)
	{
		const DenseIndex shapeIndex = colliders.shapeIndex[colliderIndex];
		switch (ColliderShapeType(colliders.shapeType[colliderIndex]))
		{
		case ColliderShapeType::Sphere:
			spheres.colliderIndices[shapeIndex] = colliderIndex;
			break;
		case ColliderShapeType::Box:
			boxes.colliderIndices[shapeIndex] = colliderIndex;
			break;
		case ColliderShapeType::Polyhedron:
			polyhedra.colliderIndices[shapeIndex] = colliderIndex;
			break;
		case ColliderShapeType::Capsule:
			capsules.colliderIndices[shapeIndex] = colliderIndex;
			break;
		default:
			break;
		}
	}

	void ObjectStorage::swapShapes(ColliderShapeType type, DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB)
		{
			return;
		}

		const auto swapEntries = [this, indexA, indexB](auto& shapes)
			{
				shapes.swap(indexA, indexB);
				colliders.shapeIndex[shapes.colliderIndices[indexA]] = indexA;
				colliders.shapeIndex[shapes.colliderIndices[indexB]] = indexB;
			};

		switch (type)
		{
		case ColliderShapeType::Sphere:
			swapEntries(spheres);
			break;
		case ColliderShapeType::Box:
			swapEntries(boxes);
			break;
		case ColliderShapeType::Polyhedron:
			swapEntries(polyhedra);
			break;
		case ColliderShapeType::Capsule:
			swapEntries(capsules);
			break;
		default:
			break;
		}
	}

	GroupRanges<BodyGroup>& ObjectStorage::shapeGroups(ColliderShapeType type) noexcept
	{
		switch (type)
		{
		case ColliderShapeType::Box:
			return boxes.groups;
		case ColliderShapeType::Polyhedron:
			return polyhedra.groups;
		case ColliderShapeType::Capsule:
			return capsules.groups;
		case ColliderShapeType::Sphere:
		default:
			return spheres.groups;
		}
	}

	void ObjectStorage::popBackShape(ColliderShapeType type)
	{
		switch (type)
		{
		case ColliderShapeType::Sphere:
			spheres.popBack();
			break;
		case ColliderShapeType::Box:
			boxes.popBack();
			break;
		case ColliderShapeType::Polyhedron:
			polyhedra.popBack();
			break;
		case ColliderShapeType::Capsule:
			capsules.popBack();
			break;
		default:
			break;
		}
	}

	DenseIndex ObjectStorage::moveColliderToGroup(DenseIndex colliderIndex, BodyGroup target)
	{
		colliderIndex = moveInGroups(colliders.groups, colliderIndex, target,
			[this](DenseIndex indexA, DenseIndex indexB)
			{
				swapColliders(indexA, indexB);
			});

		const ColliderShapeType type = ColliderShapeType(colliders.shapeType[colliderIndex]);
		moveInGroups(shapeGroups(type), colliders.shapeIndex[colliderIndex], target,
			[this, type](DenseIndex indexA, DenseIndex indexB)
			{
				swapShapes(type, indexA, indexB);
			});

		return colliderIndex;
	}

	DenseIndex ObjectStorage::placeNewCollider(DenseIndex colliderIndex)
	{
		const DenseIndex bodyIndex = colliders.bodyIndex[colliderIndex];
		bodies.boundRadius[bodyIndex] = std::fmax(bodies.boundRadius[bodyIndex], ObjectHelpers::colliderReach(colliders, colliderIndex));
		return moveColliderToGroup(colliderIndex, bodies.groupOf(bodyIndex));
	}

	void ObjectStorage::moveBodyColliders(DenseIndex bodyIndex, BodyGroup target)
	{
		spatialDirty = true;

		std::span<const DenseIndex> colliderList = bodies.colliderIndices[bodyIndex];
		if (colliderList.size() == 1)
		{
			moveColliderToGroup(colliderList[0], target);
			return;
		}

		// Moving colliders invalidates dense indices, so they are tracked by handle.
		colliderMoveScratch.clear();
		for (const DenseIndex colliderIndex : colliderList)
		{
			colliderMoveScratch.push_back(colliders.handleAtUnchecked(colliderIndex));
		}
		for (const Handle handle : colliderMoveScratch)
		{
			moveColliderToGroup(colliders.indexOfUnchecked(handle), target);
		}
	}
}
