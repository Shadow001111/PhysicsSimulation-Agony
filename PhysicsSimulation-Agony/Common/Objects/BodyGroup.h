#pragma once
#include "Common/Types/GroupRanges.h"

#include "Common/Macros/EnumOperators.h"

#include <cstdint>

namespace PS_AGONY_COMMON
{
    inline constexpr uint32_t FIRST_SLEEP_ISLAND_ID = 2;

    // Ordered by ascending change frequency to reduce swap count.
    // Used by bodies, colliders and shapes: a collider and its shape share the owner body's group.
    enum class BodyGroup : uint8_t { Static, Sleeping, Dynamic, Unused };

    ENUM_CLASS_STEP_OPERATORS(BodyGroup)

    static_assert(
        size_t(BodyGroup::Sleeping) + 1 == size_t(BodyGroup::Dynamic) ||
        size_t(BodyGroup::Dynamic) + 1 == size_t(BodyGroup::Sleeping),
        "Sleeping and Dynamic groups must be adjacent."
    );

    inline constexpr bool SLEEPING_AFTER_DYNAMIC = BodyGroup::Sleeping > BodyGroup::Dynamic;
}
