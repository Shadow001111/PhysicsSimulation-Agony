#pragma once
#include "Core.h"

namespace PS_AGONY2D::CcdDetail
{
	// Convex core of a moving shape, point reflected, in the mover's own frame. Rounded shapes add 'radius'.
	struct MovingShape
	{
		Vec2 vertices[MAX_POLYGON_VERTEX_COUNT];
		Vec2 normals[MAX_POLYGON_VERTEX_COUNT];
		size_t count;
		Real radius;
		Real rotCos;
		Real rotSin;
	};

	template<ColliderShapeType Type>
	MovingShape makeMovingShape(const StaticShapes& s, ObjectDenseIndex shape, Real rotCos, Real rotSin)
	{
		MovingShape m;
		m.rotCos = rotCos;
		m.rotSin = rotSin;
		if constexpr (Type == ColliderShapeType::Box)
		{
			const Real hw = s.boxHalfWidth[shape];
			const Real hh = s.boxHalfHeight[shape];
			m.vertices[0] = { hw, hh };
			m.vertices[1] = { -hw, hh };
			m.vertices[2] = { -hw, -hh };
			m.vertices[3] = { hw, -hh };
			m.normals[0] = { Real(0), Real(1) };
			m.normals[1] = { Real(-1), Real(0) };
			m.normals[2] = { Real(0), Real(-1) };
			m.normals[3] = { Real(1), Real(0) };
			m.count = 4;
			m.radius = Real(0);
		}
		else if constexpr (Type == ColliderShapeType::Capsule)
		{
			const Real hl = s.capsuleHalfLength[shape];
			m.vertices[0] = { hl, Real(0) };
			m.vertices[1] = { -hl, Real(0) };
			m.normals[0] = { Real(0), Real(1) };
			m.normals[1] = { Real(0), Real(-1) };
			m.count = 2;
			m.radius = s.capsuleRadius[shape];
		}
		else
		{
			const PolygonGeometry& g = s.polygons[shape];
			m.count = g.size();
			for (size_t i = 0; i < m.count; i++)
			{
				m.vertices[i] = -g.vertices()[i];
				m.normals[i] = -g.normals()[i];
			}
			m.radius = Real(0);
		}
		return m;
	}

	// Lowest vertex, lowest x on ties.
	__forceinline size_t lowestVertex(const Vec2* v, size_t count)
	{
		size_t lowest = 0;
		for (size_t i = 1; i < count; i++)
		{
			if (v[i].y < v[lowest].y || (v[i].y == v[lowest].y && v[i].x < v[lowest].x)) lowest = i;
		}
		return lowest;
	}

	// Minkowski sum of two convex counter-clockwise polygons (2 vertices = segment). Edges are merged by angle.
	// Output edge i runs from ov[i] to ov[i + 1] with outward normal on[i]. Returns the vertex count.
	inline size_t minkowskiSum(
		const Vec2* pv, const Vec2* pn, size_t pc,
		const Vec2* qv, const Vec2* qn, size_t qc,
		Vec2* ov, Vec2* on
	)
	{
		size_t i = lowestVertex(pv, pc);
		size_t j = lowestVertex(qv, qc);
		size_t pLeft = pc;
		size_t qLeft = qc;
		Vec2 current = pv[i] + qv[j];
		size_t out = 0;

		while (pLeft + qLeft != 0)
		{
			const size_t iNext = i + 1 == pc ? 0 : i + 1;
			const size_t jNext = j + 1 == qc ? 0 : j + 1;
			const Vec2 ep = pv[iNext] - pv[i];
			const Vec2 eq = qv[jNext] - qv[j];
			const Real cross = ep.x * eq.y - ep.y * eq.x;

			const bool takeP = qLeft == 0 || (pLeft != 0 && cross >= Real(0));
			const bool takeQ = pLeft == 0 || (qLeft != 0 && cross <= Real(0));

			ov[out] = current;
			if (takeP)
			{
				on[out] = pn[i];
				current += ep;
				i = iNext;
				pLeft--;
			}
			if (takeQ)
			{
				if (!takeP) on[out] = qn[j];
				current += eq;
				j = jNext;
				qLeft--;
			}
			out++;
		}
		return out;
	}

	// Earliest hit time of the moving shape against static or sleeping collider 'colliderIndex'. Only hits earlier than 'best' matter.
	inline Real castMoving(const StaticShapes& s, ObjectDenseIndex colliderIndex, const MovingShape& m, Vec2 begin, Vec2 d, Real dd, Real best, Real skin)
	{
		const Real cs = s.cosR[colliderIndex];
		const Real sn = s.sinR[colliderIndex];
		const Real rx = begin.x - s.posX[colliderIndex];
		const Real ry = begin.y - s.posY[colliderIndex];

		// Into the static collider's local frame (inverse rotation).
		const Vec2 q0 = { cs * rx + sn * ry, cs * ry - sn * rx };
		const Vec2 dl = { cs * d.x + sn * d.y, cs * d.y - sn * d.x };

		// Mover orientation relative to the static collider.
		const Real rc = m.rotCos * cs + m.rotSin * sn;
		const Real rs = m.rotSin * cs - m.rotCos * sn;

		Vec2 moverVertices[MAX_POLYGON_VERTEX_COUNT];
		Vec2 moverNormals[MAX_POLYGON_VERTEX_COUNT];
		for (size_t i = 0; i < m.count; i++)
		{
			const Vec2 v = m.vertices[i];
			const Vec2 n = m.normals[i];
			moverVertices[i] = { rc * v.x - rs * v.y, rs * v.x + rc * v.y };
			moverNormals[i] = { rc * n.x - rs * n.y, rs * n.x + rc * n.y };
		}

		const ObjectDenseIndex shape = s.shapeIndex[colliderIndex];
		Vec2 localVertices[4];
		Vec2 localNormals[4];
		const Vec2* staticVertices = localVertices;
		const Vec2* staticNormals = localNormals;
		size_t staticCount = 0;
		Real staticRadius = Real(0);
		switch (s.type[colliderIndex])
		{
		case ColliderShapeType::Circle:
			staticRadius = s.circleRadius[shape];
			break;
		case ColliderShapeType::Box:
		{
			const Real hw = s.boxHalfWidth[shape];
			const Real hh = s.boxHalfHeight[shape];
			localVertices[0] = { -hw, -hh };
			localVertices[1] = { hw, -hh };
			localVertices[2] = { hw, hh };
			localVertices[3] = { -hw, hh };
			localNormals[0] = { Real(0), Real(-1) };
			localNormals[1] = { Real(1), Real(0) };
			localNormals[2] = { Real(0), Real(1) };
			localNormals[3] = { Real(-1), Real(0) };
			staticCount = 4;
			break;
		}
		case ColliderShapeType::Polygon:
		{
			const PolygonGeometry& g = s.polygons[shape];
			staticVertices = g.vertices();
			staticNormals = g.normals();
			staticCount = g.size();
			break;
		}
		case ColliderShapeType::Capsule:
		{
			const Real hl = s.capsuleHalfLength[shape];
			localVertices[0] = { -hl, Real(0) };
			localVertices[1] = { hl, Real(0) };
			localNormals[0] = { Real(0), Real(-1) };
			localNormals[1] = { Real(0), Real(1) };
			staticCount = 2;
			staticRadius = s.capsuleRadius[shape];
			break;
		}
		}

		const Real radius = m.radius + staticRadius;
		if (staticCount == 0) return castConvex(q0, dl, dd, moverVertices, moverNormals, m.count, radius, best, skin);

		Vec2 sumVertices[MAX_CONVEX_VERTEX_COUNT];
		Vec2 sumNormals[MAX_CONVEX_VERTEX_COUNT];
		const size_t sumCount = minkowskiSum(staticVertices, staticNormals, staticCount, moverVertices, moverNormals, m.count, sumVertices, sumNormals);
		return castConvex(q0, dl, dd, sumVertices, sumNormals, sumCount, radius, best, skin);
	}
}