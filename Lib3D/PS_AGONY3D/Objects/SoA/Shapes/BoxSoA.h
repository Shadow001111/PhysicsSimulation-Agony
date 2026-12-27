#pragma once
#include "Common/Objects/BodyGroup.h"
#include "Common/ContainerUtilities.h"
#include "Common/Types/FloatingPoint.h"

// Define all scalar SoA fields.
#define PS_AGONY_BOX_SOA_SCALAR_FIELDS(F) \
	F(colliderIndices, DenseIndex) \
	F(halfWidth, Real) \
	F(halfHeight, Real) \
	F(halfDepth, Real)

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct BoxSoA
	{
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_BOX_SOA_SCALAR_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		void append(
			DenseIndex colliderIndex,
			Real halfWidth,
			Real halfHeight,
			Real halfDepth
		);

		// Dense order follows BodyGroup of the owning collider. Changed by ObjectStorage group moves only.
		GroupRanges<BodyGroup> groups;
		IndexRange range(BodyGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }

		// Swaps two entries in every field. Does not touch groups or collider back-references.
		void swap(DenseIndex a, DenseIndex b)
		{
			#define SWAP_FIELD_AB(name, type) std::swap(name[a], name[b]);
			PS_AGONY_BOX_SOA_SCALAR_FIELDS(SWAP_FIELD_AB)
			#undef SWAP_FIELD_AB
		}

		void popBack();

		size_t getCount() const noexcept { return colliderIndices.size(); }
		size_t getMemoryUsage() const noexcept;
	};

	class BoxSoAViewer
	{
		size_t count = 0;
		GroupRanges<BodyGroup> groups;
	public:
		#define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
		PS_AGONY_BOX_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
		#undef DECLARE_VIEWER_FIELD

		BoxSoAViewer() = default;
		explicit BoxSoAViewer(const BoxSoA& data) noexcept;

		IndexRange range(BodyGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }

		size_t getCount() const noexcept { return count; }
	};
}