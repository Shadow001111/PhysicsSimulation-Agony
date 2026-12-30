#pragma once
#include "PS_AGONY2D/Objects/AllObjectSoA.h"

#include "Common/CollisionDetection/Narrow/ContactCache.h"
#include "Common/SymmetricMatrix.h"
#include "Common/MemoryUsageTracking.h"
#include "Common/ScratchStorage/ScratchPool.h"
#include "Common/Types/ExecutionPolicy.h"
#include "Common/CollisionDetection/Narrow/ChunkData.h"

#include <algorithm>
#include <array>
#include <span>

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	struct PersistentImpulses
	{
		Real normalImpulseAccumulator = 0;
		Real tangentImpulseAccumulator = 0;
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
		Vec2 normal;
		Real penetration;
		uint32_t contactCount;
		Vec2 contactPoints[2];
		uint32_t contactIds[2];
		std::array<PersistentImpulses, 2> persistentContactData{};

		CollisionData() noexcept :
			colliderA(), colliderB()
		{
		}

		CollisionData(
			DenseIndex colliderIndexA, DenseIndex colliderIndexB,
			Vec2 normal,
			Real depth,
			uint32_t contactCount,
			Vec2 contactPoint1, Vec2 contactPoint2,
			uint32_t contactId1, uint32_t contactId2
		) :
			normal(normal), penetration(depth), contactCount(contactCount)
		{
			indexA = colliderIndexA;
			indexB = colliderIndexB;
			contactPoints[0] = contactPoint1;
			contactPoints[1] = contactPoint2;
			contactIds[0] = contactId1;
			contactIds[1] = contactId2;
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
						persistentContactData[i] = from.persistentContactData[j];
					}
				}
			}
		}
	};

	// Collider transforms a manifold was computed at. Stored in arrays index-aligned with the manifold arrays.
	struct ContactReuseData
	{
		Vec2 posA, posB;
		Vec2 rotA, rotB; // (cos, sin).
		Real penetration; // Manifold penetration at these transforms.
		Vec2 contactPoints[2]; // Manifold contact points at these transforms.
	};

	// Per-frame outcome of the contact reuse test of every pair that had a manifold in the previous frame or none.
	struct ContactReuseStats
	{
		uint32_t reused = 0;
		uint32_t notCached = 0;
		uint32_t handleMismatch = 0;
		uint32_t movedLinear = 0;
		uint32_t movedAngular = 0;

		void add(const ContactReuseStats& other) noexcept
		{
			reused += other.reused;
			notCached += other.notCached;
			handleMismatch += other.handleMismatch;
			movedLinear += other.movedLinear;
			movedAngular += other.movedAngular;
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

		// Contact reuse snapshots. Always the same size and order as the manifold array they belong to
		// (current/previous, island and wake storage). Unused when CONTACT_REUSE_ENABLED is false.
		CacheLineAlignedVector<ContactReuseData> currentReuseArray;
		CacheLineAlignedVector<ContactReuseData> previousReuseArray;
		std::vector<std::vector<ContactReuseData>> islandReuse;
		std::vector<ContactReuseData> wakeStagingReuse;
		ContactReuseStats reuseStats;

		// 'previousCollisionArray' was compacted/appended since 'contactCache' was built. Rebuilt lazily in findCollisions.
		bool contactCacheDirty = false;

		// SoA data viewers.
		BodySoAViewer bodies;
		ColliderSoAViewer colliders;
		CircleSoAViewer circles;
		BoxSoAViewer boxes;
		PolygonSoAViewer polygons;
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
			const CircleSoAViewer& circles,
			const BoxSoAViewer& boxes,
			const PolygonSoAViewer& polygons,
			const CapsuleSoAViewer& capsules
		);

		std::span<CollisionData> findCollisions(
			ScratchPool& scratchPool,
			std::span<const DensePair> colliderPairs
		);

		// QUERIES.

		void findCollisionsInCircle(
			std::span<const DenseIndex> collidersToCheck,
			Vec2 position,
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
		Real sdfCircle(DenseIndex collider, DenseIndex shape, Vec2 position, Real radius) const;
		Real sdfBox(DenseIndex collider, DenseIndex shape, Vec2 position, Real radius) const;
		Real sdfPolygon(DenseIndex collider, DenseIndex shape, Vec2 position, Real radius) const;
		Real sdfCapsule(DenseIndex collider, DenseIndex shape, Vec2 position, Real radius) const;

		void collisionCircleCircle(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionCircleBox(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionCirclePolygon(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionCircleCapsule(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionBoxBox(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionBoxPolygon(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionBoxCapsule(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionPolygonPolygon(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionPolygonCapsule(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
		void collisionCapsuleCapsule(std::span<const DensePair> pairs, AppendBuffer<CollisionData>& outCollisionData);
	};
}