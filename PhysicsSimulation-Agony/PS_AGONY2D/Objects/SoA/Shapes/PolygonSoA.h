#pragma once
#include "PS_AGONY2D/ContainerUtilities.h"
#include "PS_AGONY2D/GroupRanges.h"
#include "PS_AGONY2D/Types/Types.h"

#include <span>
#include <memory>
#include <vector>

namespace PS_AGONY2D
{
	// Convex polygon local-space geometry: vertices plus precomputed outward unit edge normals.
	// Single allocation laid out as [vertices | normals]. normals()[i] belongs to edge i -> i+1.
	// Degenerate edges have a zero normal. Immutable after construction.
	class PolygonGeometry
	{
		static constexpr Real DEGENERATE_EDGE_LENGTH_SQUARED = Real(1e-8);

		std::unique_ptr<Vec2[]> dataPtr;
		size_t verticesCount = 0;

		void allocate(size_t count);
		void computeNormals() noexcept;
	public:
		PolygonGeometry() = default;
		explicit PolygonGeometry(const std::vector<Vec2>& vec);
		explicit PolygonGeometry(std::vector<Vec2>&& vec);
		explicit PolygonGeometry(const Vec2* verticesPtr, size_t count);

		PolygonGeometry(const PolygonGeometry&) = delete;
		PolygonGeometry& operator=(const PolygonGeometry&) = delete;

		PolygonGeometry(PolygonGeometry&&) = default;
		PolygonGeometry& operator=(PolygonGeometry&&) = default;

		size_t size() const noexcept { return verticesCount; }

		Vec2* vertices() noexcept { return dataPtr.get(); }
		const Vec2* vertices() const noexcept { return dataPtr.get(); }

		std::span<Vec2> verticesSpan() noexcept { return { vertices(), vertices() + verticesCount }; }
		std::span<const Vec2> verticesSpan() const noexcept { return { vertices(), vertices() + verticesCount }; }

		Vec2* normals() noexcept { return vertices() + verticesCount; }
		const Vec2* normals() const noexcept { return vertices() + verticesCount; }

		std::span<Vec2> normalsSpan() noexcept { return { normals(), normals() + verticesCount }; }
		std::span<const Vec2> normalsSpan() const noexcept { return { normals(), normals() + verticesCount }; }

		Vec2* begin() noexcept { return vertices(); }
		const Vec2* begin() const noexcept { return vertices(); }

		Vec2* end() noexcept { return vertices() + verticesCount; }
		const Vec2* end() const noexcept { return vertices() + verticesCount; }

		size_t getMemoryUsage() const noexcept;
	};

	// Define all scalar SoA fields.
	#define PS_AGONY_POLYGON_SOA_SCALAR_FIELDS(F) \
		F(colliderIndices, ObjectDenseIndex) \
		F(geometry, PolygonGeometry)

	struct PolygonSoA
	{
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_POLYGON_SOA_SCALAR_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		void append(
			ObjectDenseIndex colliderIndex,
			PolygonGeometry&& polygonGeometry
		);

		// Dense order follows BodyGroup of the owning collider. Changed by ObjectManager group moves only.
		GroupRanges groups;
		IndexRange range(BodyGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }

		// Swaps two entries in every field. Does not touch groups or collider back-references.
		void swap(ObjectDenseIndex a, ObjectDenseIndex b)
		{
			#define SWAP_FIELD_AB(name, type) std::swap(name[a], name[b]);
			PS_AGONY_POLYGON_SOA_SCALAR_FIELDS(SWAP_FIELD_AB)
			#undef SWAP_FIELD_AB
		}

		void swapWithBack(ObjectDenseIndex index);
		void popBack();

		size_t getCount() const noexcept { return colliderIndices.size(); }
		size_t getMemoryUsage() const noexcept;
	};

	class PolygonSoAViewer
	{
		size_t count = 0;
		GroupRanges groups;
	public:
		#define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
		PS_AGONY_POLYGON_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
		#undef DECLARE_VIEWER_FIELD

		PolygonSoAViewer() = default;
		explicit PolygonSoAViewer(const PolygonSoA& data) noexcept;

		IndexRange range(BodyGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }

		size_t getCount() const noexcept { return count; }
	};
}