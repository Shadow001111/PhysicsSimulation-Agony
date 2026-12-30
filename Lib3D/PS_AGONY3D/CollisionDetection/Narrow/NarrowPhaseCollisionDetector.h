#pragma once
#include "PS_AGONY3D/Objects/AllObjectSoA.h"

#include "Common/CollisionDetection/Narrow/ContactCache.h"
#include "Common/SymmetricMatrix.h"
#include "Common/MemoryUsageTracking.h"
#include "Common/ScratchStorage/ScratchPool.h"
#include "Common/Types/ExecutionPolicy.h"
#include "Common/CollisionDetection/Narrow/ChunkData.h"

#include <algorithm>
#include <array>
#include <span>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct PersistentImpulses
	{
		std::array<Real, 4> normalImpulseAccumulator{};
		std::array<Vec3, 4> tangentImpulseAccumulator{}; // World space.
	};

	// Persistent manifold between two colliders, identified by handles (stable under swap-remove).
	// Collision methods fill it through the index constructor: the collider storage then holds dense indices
	// (indexA/indexB), and processPairs replaces them with handles before the data leaves the narrow phase.
	struct CollisionData
	{
		union
		{
			struct
			{
				Handle colliderA, colliderB;
			};
			struct
			{
				DenseIndex indexA;
				uint32_t paddingA;
				DenseIndex indexB;
				uint32_t paddingB;
			};
		};
		Vec3 normal;
		Real penetration;
		uint32_t contactCount;
		Vec3 contactPoints[4];
		uint32_t contactIds[4];
		PersistentImpulses persistentContactData{};

		CollisionData() noexcept :
			colliderA(), colliderB()
		{
		}

		CollisionData(
			DenseIndex colliderIndexA, DenseIndex colliderIndexB,
			Vec3 normal,
			Real depth,
			uint32_t contactCount,
			Vec3 contactPoint1, Vec3 contactPoint2, Vec3 contactPoint3, Vec3 contactPoint4,
			uint32_t contactId1, uint32_t contactId2, uint32_t contactId3, uint32_t contactId4
		) :
			normal(normal), penetration(depth), contactCount(contactCount)
		{
			indexA = colliderIndexA;
			indexB = colliderIndexB;
			contactPoints[0] = contactPoint1;
			contactPoints[1] = contactPoint2;
			contactPoints[2] = contactPoint3;
			contactPoints[3] = contactPoint4;
			contactIds[0] = contactId1;
			contactIds[1] = contactId2;
			contactIds[2] = contactId3;
			contactIds[3] = contactId4;
		}

		// Copies contact data if ids match.
		inline void matchConctats(const CollisionData& from)
		{
			for (uint32_t i = 0; i < contactCount; i++)
			{
				const uint32_t iId = contactIds[i];
				for (uint32_t j = 0; j < from.contactCount; j++)
				{
					const uint32_t jId = from.contactIds[j];
					if (iId == jId)
					{
						persistentContactData.normalImpulseAccumulator[i] = from.persistentContactData.normalImpulseAccumulator[j];
						persistentContactData.tangentImpulseAccumulator[i] = from.persistentContactData.tangentImpulseAccumulator[j];
					}
				}
			}
		}
	};

	class NarrowPhaseCollisionDetector
	{
		// When true, output order is identical for single/multi-threaded runs (and any thread count).
		// Both paths use the same fixed-size chunking, merged in chunk order.
		static constexpr bool DETERMINISTIC = true;
		static constexpr size_t DETERMINISTIC_CHUNK_SIZE = 1024;

		// When true, reuse computed manifolds if colliders haven't moved much from reuse time.
		//static constexpr bool CONTACT_REUSE_ENABLED = true;

		// Per-participant buffers for grouping one chunk of pairs by shape types.
		struct PartitionScratch
		{
			DensePair* canonicalPairs = nullptr;
			DensePair* groupedPairs = nullptr;
			uint8_t* groupIndices = nullptr;
		};

		using CollisionFunc = void(NarrowPhaseCollisionDetector::*)(
			std::span<const DensePair>, AppendBuffer<CollisionData>&
			);

		using CollisionFuncMatrix = SymmetricMatrix<CollisionFunc, COLLIDER_SHAPE_TYPE_COUNT>;

		static const CollisionFuncMatrix collisionFuncs;

		// Fields.

		CacheLineAlignedVector<NarrowPhaseInternal::ChunkData<CollisionData>> chunks;

		// Owns its buffer: the contents are swapped with a pool scratch every frame.
		OwningDynamicScratch<CollisionData> previousCollisionArray;
		ContactCache contactCache;

		// Full manifolds of sleeping islands, indexed by sleep island id - 2. Kept intact (geometry, ids, impulses), so a
		// woken island can be solved immediately instead of waiting for the narrow phase to regenerate its contacts.
		// A woken island's vector is cleared but keeps its capacity.
		std::vector<std::vector<CollisionData>> islandManifolds;

		// 'previousCollisionArray' was compacted/appended since 'contactCache' was built. Rebuilt lazily in findCollisions.
		bool contactCacheDirty = false;

		// SoA data viewers.
		BodySoAViewer bodies;
		ColliderSoAViewer colliders;
		SphereSoAViewer spheres;
		BoxSoAViewer boxes;
		PolyhedronSoAViewer polyhedra;
		CapsuleSoAViewer capsules;

		ExecutionPolicy executionPolicy{ UINT32_MAX };
	public:
		NarrowPhaseCollisionDetector() = default;
		~NarrowPhaseCollisionDetector() = default;
		NarrowPhaseCollisionDetector(const NarrowPhaseCollisionDetector&) = delete;
		NarrowPhaseCollisionDetector& operator=(const NarrowPhaseCollisionDetector&) = delete;
		NarrowPhaseCollisionDetector(NarrowPhaseCollisionDetector&&) = delete;
		NarrowPhaseCollisionDetector& operator=(NarrowPhaseCollisionDetector&&) = delete;

		void setDataViewers(
			const BodySoAViewer& bodies,
			const ColliderSoAViewer& colliders,
			const SphereSoAViewer& spheres,
			const BoxSoAViewer& boxes,
			const PolyhedronSoAViewer& polyhedra,
			const CapsuleSoAViewer& capsules
		);

		std::span<CollisionData> findCollisions(
			ScratchPool& scratchPool,
			std::span<const DensePair> colliderPairs
		);

		// 'collidersToCheck' and the first element of each 'outColliding' pair are COLLIDER indices.
		void findCollisionsInSphere(
			std::span<const DenseIndex> collidersToCheck,
			Vec3 position,
			Real radius,
			std::vector<std::pair<DenseIndex, Real>>& outColliding
		) const;

		// Call after solver run.
		void rebuildContactCache();

		// Moves every manifold touching a body of the Sleeping group from 'previousCollisionArray' to its sleep island's
		// storage (island id = bodies.sleepIslandId). Manifolds of deleted colliders are dropped.
		void sleepContactData(IndexRange sleepingBodies);

		// Restores the stored manifolds of the given islands (call after the narrow phase, before solving).
		// Pair already generated this frame: impulses are copied into it. Otherwise the stored manifold is appended
		// to 'previousCollisionArray' (may reallocate: re-fetch the span via getBodyCollisionData()).
		// Cost is proportional to the woken manifolds plus one light pass over 'previousCollisionArray'.
		void wakeContactData(ScratchPool& scratchPool, std::span<const uint32_t> islandIds);

		// For colliders whose shape, transform or existence changed (their saved contacts are invalid).
		// Sleeping islands: manifolds touching the colliders are erased and the ids of the affected islands are appended
		// to 'outSleepIslandIds' (ascending, unique). The caller wakes them.
		// Awake manifolds are kept; the other collider of each touching manifold is appended to 'outAwakePartners'.
		void takeContactsOfColliders(
			ScratchPool& scratchPool,
			std::span<const Handle> colliderHandles,
			std::vector<uint32_t>& outSleepIslandIds,
			std::vector<Handle>& outAwakePartners
		);

		void resetCollisionData();

		std::span<CollisionData> getBodyCollisionData() noexcept
		{
			return *previousCollisionArray;
		}

		std::span<const CollisionData> getBodyCollisionData() const noexcept
		{
			return *previousCollisionArray;
		}

		ExecutionPolicy& getExecutionPolicy() noexcept { return executionPolicy; }

		void collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const;
	private:
		bool isAlive(const CollisionData& collision) const noexcept
		{
			return colliders.handles->isValid(collision.colliderA) && colliders.handles->isValid(collision.colliderB);
		}

		// Order-independent: the same collider pair gives the same key whatever the dense order is.
		static uint64_t makePairKey(Handle first, Handle second) noexcept
		{
			return (uint64_t(std::min(first.slot, second.slot)) << 32) | uint64_t(std::max(first.slot, second.slot));
		}

		void findCollisionsSingleThreaded(
			ScratchPool& scratchPool,
			std::span<const DensePair> colliderPairs,
			DynamicScratch<CollisionData>& outCollisionData
		);

		void findCollisionsMultiThreaded(
			ScratchPool& scratchPool,
			std::span<const DensePair> colliderPairs,
			size_t workerCount,
			DynamicScratch<CollisionData>& outCollisionData
		);

		// Appends results to 'outCollisionData', converts their collider indices to handles and applies warm-starting
		// to the appended range only.
		void processPairs(
			std::span<const DensePair> pairs,
			const PartitionScratch& partition,
			AppendBuffer<CollisionData>& outCollisionData
		);

		// Converts dense collider indices to handles for results [firstResult, end) and, if the cache is not empty,
		// copies persistent impulses from the previous frame (read-only lookups, thread-safe).
		// Only contacts of pairs with the same collider order and matching contact ids are copied.
		void finalizeResults(size_t firstResult, std::span<CollisionData> results);

		// Signed distance from the collider surface to the query circle center, or the max Real if the circle is rejected early.
		Real sdfSphere(DenseIndex collider, DenseIndex shape, Vec3 position, Real radius) const;
		Real sdfBox(DenseIndex collider, DenseIndex shape, Vec3 position, Real radius) const;
		Real sdfPolyhedron(DenseIndex collider, DenseIndex shape, Vec3 position, Real radius) const;
		Real sdfCapsule(DenseIndex collider, DenseIndex shape, Vec3 position, Real radius) const;

		void collisionSphereSphere(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionSphereBox(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionBoxBox(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionSpherePolyhedron(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionBoxPolyhedron(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionPolyhedronPolyhedron(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionSphereCapsule(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionBoxCapsule(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionPolyhedronCapsule(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionCapsuleCapsule(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
	};
}