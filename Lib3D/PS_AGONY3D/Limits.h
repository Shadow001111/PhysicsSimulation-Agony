#pragma once
#include <cstddef>

namespace PS_AGONY3D
{
	constexpr size_t MIN_POLYHEDRON_VERTEX_COUNT = 4;
	constexpr size_t MAX_POLYHEDRON_VERTEX_COUNT = 64;
	constexpr size_t MAX_POLYHEDRON_FACE_COUNT = MAX_POLYHEDRON_VERTEX_COUNT * 2 - 4;
	constexpr size_t MAX_POLYHEDRON_FACE_VERTEX_COUNT = 16;
}
