#pragma once
#include "Common/Types/FloatingPoint.h"

#include <cstddef>
#include <span>
#include <vector>

namespace PS_AGONY2D::PhysicsGeometry
{
	using namespace PS_AGONY_COMMON;

	enum class ConcaveDecompositionMethod
	{
		EarClipping, // Triangles only.
		Bayazit, // Recursive split at reflex vertices + greedy merge. Few parts, not guaranteed minimal.
		ReflexAngleBisector // Worse than 'bayazit, but has different topology, which MAY be better, at least by visuals.
	};

	enum class ConvexDecompositionMethod
	{
		Fan,   // Fan from vertex 0 in chunks. O(n), fewest pieces (ceil((n-2)/(max-2))), but thin slivers.
		Bisect // Recursive cut between opposite vertices. Compact, balanced pieces; slightly more of them.
	};

	// Returns true if CCW 'vertices' form a convex polygon (winding is NOT normalized).
	// Fewer than 4 vertices is trivially convex.
	bool isConvexPolygon(std::span<const Vec2> vertices);

	// True if the closed outline is simple: no edge crossings/touching, no spikes,
	// no coincident non-adjacent vertices. O(n^2); meant for creation-time validation.
	bool isSimplePolygon(std::span<const Vec2> vertices);

	// Removes vertices lying on a straight line between their neighbors.
	void removeStraightCorners(std::vector<Vec2>& vertices);

	// Splits a simple CCW outline into convex pieces of at most MAX_POLYGON_VERTEX_COUNT vertices.
	// Expects the output of PhysicsGeometry::preparePolygonOutline.
	std::vector<std::vector<Vec2>> decomposePolygon(
		std::vector<Vec2> outline,
		ConcaveDecompositionMethod concaveMethod = ConcaveDecompositionMethod::Bayazit,
		ConvexDecompositionMethod convexMethod = ConvexDecompositionMethod::Fan
	);
}