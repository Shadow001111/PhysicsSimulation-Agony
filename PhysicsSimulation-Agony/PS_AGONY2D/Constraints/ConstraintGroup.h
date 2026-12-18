#pragma once
#include <cstdint>
#include <type_traits>

namespace PS_AGONY2D
{
	// Dense order [Inactive][Sleeping][Active][Unused], ascending by change frequency like BodyGroup.
	// Inactive: every body of the constraint is static. Sleeping: reserved, not implemented yet.
	enum class ConstraintGroup : uint8_t { Inactive, Sleeping, Active, Unused };

    constexpr ConstraintGroup operator+(ConstraintGroup c, int shift) noexcept
    {
        using U = std::underlying_type_t<ConstraintGroup>;
        return static_cast<ConstraintGroup>(static_cast<U>(c) + shift);
    }

    constexpr ConstraintGroup operator-(ConstraintGroup c, int shift) noexcept
    {
        using U = std::underlying_type_t<ConstraintGroup>;
        return static_cast<ConstraintGroup>(static_cast<U>(c) - shift);
    }

    // Pre.
    constexpr ConstraintGroup& operator++(ConstraintGroup& c) noexcept
    {
        c = c + 1;
        return c;
    }

    // Pre.
    constexpr ConstraintGroup& operator--(ConstraintGroup& c) noexcept
    {
        c = c - 1;
        return c;
    }

    // Post.
    constexpr ConstraintGroup operator++(ConstraintGroup& c, int) noexcept
    {
        ConstraintGroup old = c;
        ++c;
        return old;
    }

    // Post.
    constexpr ConstraintGroup operator--(ConstraintGroup& c, int) noexcept
    {
        ConstraintGroup old = c;
        --c;
        return old;
    }
}
