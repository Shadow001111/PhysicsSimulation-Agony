#pragma once
#include "Common/Objects/BodyGroup.h"
#include "Common/ContainerUtilities.h"
#include "Common/Types/FloatingPoint.h"
#include "PS_AGONY3D/Geometry/PolyhedronDecomposition.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct HullPlane
	{
		Vec3 normal; // Outward, unit.
		Real offset;
	};

	// Range in faceIndices, CCW seen from outside.
	struct HullFace
	{
		uint16_t firstIndex;
		uint16_t count;
	};

	struct HullEdge
	{
		uint8_t vertexA, vertexB;
		uint8_t faceA, faceB;
	};

	// Non-owning convex hull.
	struct HullView
	{
		std::span<const Vec3> vertices;
		std::span<const HullPlane> planes;
		std::span<const HullFace> faces;
		std::span<const HullEdge> edges;
		const uint8_t* faceIndices = nullptr;
		Vec3 center{ 0 };
		Real innerRadius = 0; // Sphere at 'center' inside the hull.
	};

	// Convex polyhedron local-space geometry. Single allocation laid out as
	// [vertices | planes | faces | edges | faceIndices]. planes[i] belongs to faces[i].
	class PolyhedronGeometry
	{
		std::unique_ptr<std::byte[]> dataPtr;
		size_t dataSize = 0;
		HullView hull;
	public:
		PolyhedronGeometry() = default;
		// The mesh must be within polyhedron limits.
		explicit PolyhedronGeometry(const PhysicsGeometry::HullMesh& mesh);

		PolyhedronGeometry(const PolyhedronGeometry&) = delete;
		PolyhedronGeometry& operator=(const PolyhedronGeometry&) = delete;

		PolyhedronGeometry(PolyhedronGeometry&&) = default;
		PolyhedronGeometry& operator=(PolyhedronGeometry&&) = default;

		const HullView& view() const noexcept { return hull; }

		void translate(const Vec3& offset) noexcept;

		size_t getMemoryUsage() const noexcept { return dataSize; }
	};

	// Define all scalar SoA fields.
	#define PS_AGONY_POLYHEDRON_SOA_SCALAR_FIELDS(F) \
		F(colliderIndices, DenseIndex) \
		F(geometry, PolyhedronGeometry)

	struct PolyhedronSoA
	{
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_POLYHEDRON_SOA_SCALAR_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		void append(
			DenseIndex colliderIndex,
			PolyhedronGeometry&& polyhedronGeometry
		);

		// Dense order follows BodyGroup of the owning collider. Changed by ObjectStorage group moves only.
		GroupRanges<BodyGroup> groups;
		IndexRange range(BodyGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }

		// Swaps two entries in every field. Does not touch groups or collider back-references.
		void swap(DenseIndex a, DenseIndex b)
		{
			#define SWAP_FIELD_AB(name, type) std::swap(name[a], name[b]);
			PS_AGONY_POLYHEDRON_SOA_SCALAR_FIELDS(SWAP_FIELD_AB)
			#undef SWAP_FIELD_AB
		}

		void popBack();

		size_t getCount() const noexcept { return colliderIndices.size(); }
		size_t getMemoryUsage() const noexcept;
	};

	class PolyhedronSoAViewer
	{
		size_t count = 0;
		GroupRanges<BodyGroup> groups;
	public:
		#define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
		PS_AGONY_POLYHEDRON_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
		#undef DECLARE_VIEWER_FIELD

		PolyhedronSoAViewer() = default;
		explicit PolyhedronSoAViewer(const PolyhedronSoA& data) noexcept;

		IndexRange range(BodyGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }

		size_t getCount() const noexcept { return count; }
	};
}