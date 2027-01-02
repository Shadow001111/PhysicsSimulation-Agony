#pragma once
#include "Core.h"

#include <algorithm>

namespace PS_AGONY2D::CcdDetail
{
	// Convex core of a moving shape, point reflected, in the mover's own frame. Rounded shapes add 'radius'.
	struct MovingShape
	{
		Vec2 vertices[MAX_POLYGON_VERTEX_COUNT];
		Vec2 normals[MAX_POLYGON_VERTEX_COUNT];
		size_t count;
		Real radius;
		Real maxExtent;
		Real rotationCos;
		Real rotationSin;
	};

	template<ColliderShapeType Type>
	MovingShape makeMovingShape(const StaticShapes& shapes, DenseIndex shapeIndex, Real maxExtent, Real rotationCos, Real rotationSin)
	{
		MovingShape moving;
		moving.maxExtent = maxExtent;
		moving.rotationCos = rotationCos;
		moving.rotationSin = rotationSin;
		if constexpr (Type == ColliderShapeType::Box)
		{
			const Real halfWidth = shapes.boxHalfWidth[shapeIndex];
			const Real halfHeight = shapes.boxHalfHeight[shapeIndex];
			moving.vertices[0] = { halfWidth, halfHeight };
			moving.vertices[1] = { -halfWidth, halfHeight };
			moving.vertices[2] = { -halfWidth, -halfHeight };
			moving.vertices[3] = { halfWidth, -halfHeight };
			moving.normals[0] = { Real(0), Real(1) };
			moving.normals[1] = { Real(-1), Real(0) };
			moving.normals[2] = { Real(0), Real(-1) };
			moving.normals[3] = { Real(1), Real(0) };
			moving.count = 4;
			moving.radius = Real(0);
		}
		else if constexpr (Type == ColliderShapeType::Capsule)
		{
			const Real halfLength = shapes.capsuleHalfLength[shapeIndex];
			moving.vertices[0] = { halfLength, Real(0) };
			moving.vertices[1] = { -halfLength, Real(0) };
			moving.normals[0] = { Real(0), Real(1) };
			moving.normals[1] = { Real(0), Real(-1) };
			moving.count = 2;
			moving.radius = shapes.capsuleRadius[shapeIndex];
		}
		else
		{
			const PolygonGeometry& geometry = shapes.polygons[shapeIndex];
			moving.count = geometry.size();
			for (size_t vertexIndex = 0; vertexIndex < moving.count; vertexIndex++)
			{
				moving.vertices[vertexIndex] = -geometry.vertices()[vertexIndex];
				moving.normals[vertexIndex] = -geometry.normals()[vertexIndex];
			}
			moving.radius = Real(0);
		}
		return moving;
	}

	// Lowest vertex, lowest x on ties.
	__forceinline size_t lowestVertex(const Vec2* vertices, size_t count)
	{
		size_t lowestIndex = 0;
		for (size_t vertexIndex = 1; vertexIndex < count; vertexIndex++)
		{
			if (vertices[vertexIndex].y < vertices[lowestIndex].y ||
				(vertices[vertexIndex].y == vertices[lowestIndex].y && vertices[vertexIndex].x < vertices[lowestIndex].x))
			{
				lowestIndex = vertexIndex;
			}
		}
		return lowestIndex;
	}

	// Minkowski sum of two convex counter-clockwise polygons (2 vertices = segment). Edges are merged by angle.
	// Output edge i runs from outVertices[i] to outVertices[i + 1] with outward normal outNormals[i]. Returns the vertex count.
	inline size_t minkowskiSum(
		const Vec2* firstVertices, const Vec2* firstNormals, size_t firstCount,
		const Vec2* secondVertices, const Vec2* secondNormals, size_t secondCount,
		Vec2* outVertices, Vec2* outNormals
	)
	{
		size_t firstIndex = lowestVertex(firstVertices, firstCount);
		size_t secondIndex = lowestVertex(secondVertices, secondCount);
		size_t firstLeft = firstCount;
		size_t secondLeft = secondCount;
		Vec2 current = firstVertices[firstIndex] + secondVertices[secondIndex];
		size_t outCount = 0;

		while (firstLeft + secondLeft != 0)
		{
			const size_t firstNext = firstIndex + 1 == firstCount ? 0 : firstIndex + 1;
			const size_t secondNext = secondIndex + 1 == secondCount ? 0 : secondIndex + 1;
			const Vec2 firstEdge = firstVertices[firstNext] - firstVertices[firstIndex];
			const Vec2 secondEdge = secondVertices[secondNext] - secondVertices[secondIndex];
			const Real cross = firstEdge.x * secondEdge.y - firstEdge.y * secondEdge.x;

			const bool takeFirst = secondLeft == 0 || (firstLeft != 0 && cross >= Real(0));
			const bool takeSecond = firstLeft == 0 || (secondLeft != 0 && cross <= Real(0));

			outVertices[outCount] = current;
			if (takeFirst)
			{
				outNormals[outCount] = firstNormals[firstIndex];
				current += firstEdge;
				firstIndex = firstNext;
				firstLeft--;
			}
			if (takeSecond)
			{
				if (!takeFirst) outNormals[outCount] = secondNormals[secondIndex];
				current += secondEdge;
				secondIndex = secondNext;
				secondLeft--;
			}
			outCount++;
		}
		return outCount;
	}

	// Earliest hit time of the moving shape against static or sleeping collider 'colliderIndex'. Only hits earlier than 'bestTime' matter.
	inline Real castMoving(
		const StaticShapes& shapes, DenseIndex colliderIndex, const MovingShape& moving,
		Vec2 begin, Vec2 delta, Real deltaSquaredLength, Real bestTime, Real skin
	)
	{
		const Real staticCos = shapes.cosR[colliderIndex];
		const Real staticSin = shapes.sinR[colliderIndex];
		const Real relativeX = begin.x - shapes.posX[colliderIndex];
		const Real relativeY = begin.y - shapes.posY[colliderIndex];

		// Bounding circle reject: the closest approach of the origins exceeds the sum of both max extents.
		const Real combinedExtent = moving.maxExtent + shapes.maxExtent[colliderIndex];
		const Real closestTime = std::clamp(-(relativeX * delta.x + relativeY * delta.y) / deltaSquaredLength, Real(0), bestTime);
		const Real closestX = relativeX + delta.x * closestTime;
		const Real closestY = relativeY + delta.y * closestTime;
		if (closestX * closestX + closestY * closestY > combinedExtent * combinedExtent) return NO_HIT;

		// Into the static collider's local frame (inverse rotation).
		const Vec2 startLocal = { staticCos * relativeX + staticSin * relativeY, staticCos * relativeY - staticSin * relativeX };
		const Vec2 deltaLocal = { staticCos * delta.x + staticSin * delta.y, staticCos * delta.y - staticSin * delta.x };

		// Mover orientation relative to the static collider.
		const Real relativeCos = moving.rotationCos * staticCos + moving.rotationSin * staticSin;
		const Real relativeSin = moving.rotationSin * staticCos - moving.rotationCos * staticSin;

		Vec2 moverVertices[MAX_POLYGON_VERTEX_COUNT];
		Vec2 moverNormals[MAX_POLYGON_VERTEX_COUNT];
		for (size_t vertexIndex = 0; vertexIndex < moving.count; vertexIndex++)
		{
			const Vec2 vertex = moving.vertices[vertexIndex];
			const Vec2 normal = moving.normals[vertexIndex];
			moverVertices[vertexIndex] = { relativeCos * vertex.x - relativeSin * vertex.y, relativeSin * vertex.x + relativeCos * vertex.y };
			moverNormals[vertexIndex] = { relativeCos * normal.x - relativeSin * normal.y, relativeSin * normal.x + relativeCos * normal.y };
		}

		const DenseIndex shapeIndex = shapes.shapeIndex[colliderIndex];
		Vec2 localVertices[4];
		Vec2 localNormals[4];
		const Vec2* staticVertices = localVertices;
		const Vec2* staticNormals = localNormals;
		size_t staticCount = 0;
		Real staticRadius = Real(0);
		switch (ColliderShapeType(shapes.type[colliderIndex]))
		{
		case ColliderShapeType::Circle:
			staticRadius = shapes.circleRadius[shapeIndex];
			break;
		case ColliderShapeType::Box:
		{
			const Real halfWidth = shapes.boxHalfWidth[shapeIndex];
			const Real halfHeight = shapes.boxHalfHeight[shapeIndex];
			localVertices[0] = { -halfWidth, -halfHeight };
			localVertices[1] = { halfWidth, -halfHeight };
			localVertices[2] = { halfWidth, halfHeight };
			localVertices[3] = { -halfWidth, halfHeight };
			localNormals[0] = { Real(0), Real(-1) };
			localNormals[1] = { Real(1), Real(0) };
			localNormals[2] = { Real(0), Real(1) };
			localNormals[3] = { Real(-1), Real(0) };
			staticCount = 4;
			break;
		}
		case ColliderShapeType::Polygon:
		{
			const PolygonGeometry& geometry = shapes.polygons[shapeIndex];
			staticVertices = geometry.vertices();
			staticNormals = geometry.normals();
			staticCount = geometry.size();
			break;
		}
		case ColliderShapeType::Capsule:
		{
			const Real halfLength = shapes.capsuleHalfLength[shapeIndex];
			localVertices[0] = { -halfLength, Real(0) };
			localVertices[1] = { halfLength, Real(0) };
			localNormals[0] = { Real(0), Real(-1) };
			localNormals[1] = { Real(0), Real(1) };
			staticCount = 2;
			staticRadius = shapes.capsuleRadius[shapeIndex];
			break;
		}
		default: __builtin_unreachable();
		}

		const Real radius = moving.radius + staticRadius;
		if (staticCount == 0)
		{
			return castConvex(startLocal, deltaLocal, deltaSquaredLength, moverVertices, moverNormals, moving.count, radius, bestTime, skin);
		}

		Vec2 sumVertices[MAX_CONVEX_VERTEX_COUNT];
		Vec2 sumNormals[MAX_CONVEX_VERTEX_COUNT];
		const size_t sumCount = minkowskiSum(
			staticVertices, staticNormals, staticCount,
			moverVertices, moverNormals, moving.count,
			sumVertices, sumNormals
		);
		return castConvex(startLocal, deltaLocal, deltaSquaredLength, sumVertices, sumNormals, sumCount, radius, bestTime, skin);
	}
}
