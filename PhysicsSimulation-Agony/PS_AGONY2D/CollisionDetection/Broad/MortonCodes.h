#pragma once

#include "Ecstasy/Core/Portability.h"

#include <concepts>
#include <cstdint>

namespace PS_AGONY2D::MortonCodes
{
    template <typename T>
    concept MortonCode =
        std::same_as<T, uint32_t> || std::same_as<T, uint64_t>;

    template <typename T>
    concept Coordinate =
        std::same_as<T, float> || std::same_as<T, double>;

    void u32_float(
        uint32_t count,
        const float* ECSTASY_RESTRICT xPtr,
        const float* ECSTASY_RESTRICT yPtr,
        uint32_t* ECSTASY_RESTRICT mortonCodePtr
    );

    void u32_double(
        uint32_t count,
        const double* ECSTASY_RESTRICT xPtr,
        const double* ECSTASY_RESTRICT yPtr,
        uint32_t* ECSTASY_RESTRICT mortonCodePtr
    );

    void u64_float(
        uint32_t count,
        const float* ECSTASY_RESTRICT xPtr,
        const float* ECSTASY_RESTRICT yPtr,
        uint64_t* ECSTASY_RESTRICT mortonCodePtr
    );

    void u64_double(
        uint32_t count,
        const double* ECSTASY_RESTRICT xPtr,
        const double* ECSTASY_RESTRICT yPtr,
        uint64_t* ECSTASY_RESTRICT mortonCodePtr
    );

    template <MortonCode MortonT, Coordinate RealT>
    inline void encode2D(
        uint32_t count,
        const RealT* ECSTASY_RESTRICT xPtr,
        const RealT* ECSTASY_RESTRICT yPtr,
        MortonT* ECSTASY_RESTRICT mortonCodePtr
    )
    {
        if constexpr (std::same_as<MortonT, uint32_t>)
        {
            if constexpr (std::same_as<RealT, float>)
            {
                u32_float(count, xPtr, yPtr, mortonCodePtr);
            }
            else
            {
                u32_double(count, xPtr, yPtr, mortonCodePtr);
            }
        }
        else
        {
            if constexpr (std::same_as<RealT, float>)
            {
                u64_float(count, xPtr, yPtr, mortonCodePtr);
            }
            else
            {
                u64_double(count, xPtr, yPtr, mortonCodePtr);
            }
        }
    }
}
