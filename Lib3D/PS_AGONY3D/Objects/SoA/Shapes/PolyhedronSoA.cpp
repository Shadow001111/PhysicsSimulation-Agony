#include "PolyhedronSoA.h"
#include "PS_AGONY3D/Limits.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace PS_AGONY3D
{
	PolyhedronGeometry::PolyhedronGeometry(const PhysicsGeometry::HullMesh& mesh)
	{
		// Face that walks each directed edge.
		uint8_t edgeFaces[MAX_POLYHEDRON_VERTEX_COUNT][MAX_POLYHEDRON_VERTEX_COUNT]{};

		size_t indexCount = 0;
		for (size_t faceIndex = 0; faceIndex < mesh.faces.size(); faceIndex++)
		{
			const std::vector<uint32_t>& face = mesh.faces[faceIndex];
			for (size_t i = 0; i < face.size(); i++)
			{
				edgeFaces[face[i]][face[(i + 1) % face.size()]] = uint8_t(faceIndex);
			}
			indexCount += face.size();
		}

		const size_t vertexCount = mesh.vertices.size();
		const size_t faceCount = mesh.faces.size();
		const size_t edgeCount = indexCount / 2;

		dataSize = vertexCount * sizeof(Vec3) + faceCount * (sizeof(HullPlane) + sizeof(HullFace))
			+ edgeCount * sizeof(HullEdge) + indexCount;
		dataPtr.reset(new std::byte[dataSize]);

		Vec3* vertices = reinterpret_cast<Vec3*>(dataPtr.get());
		HullPlane* planes = reinterpret_cast<HullPlane*>(vertices + vertexCount);
		HullFace* faces = reinterpret_cast<HullFace*>(planes + faceCount);
		HullEdge* edges = reinterpret_cast<HullEdge*>(faces + faceCount);
		uint8_t* faceIndices = reinterpret_cast<uint8_t*>(edges + edgeCount);

		std::copy(mesh.vertices.begin(), mesh.vertices.end(), vertices);

		uint16_t firstIndex = 0;
		size_t edgeIndex = 0;
		for (size_t faceIndex = 0; faceIndex < faceCount; faceIndex++)
		{
			const std::vector<uint32_t>& face = mesh.faces[faceIndex];

			// Newell normal, stable for slightly non-planar polygons.
			Vec3 normal(0);
			Vec3 center(0);
			for (size_t i = 0; i < face.size(); i++)
			{
				const uint32_t from = face[i];
				const uint32_t to = face[(i + 1) % face.size()];
				normal += glm::cross(mesh.vertices[from], mesh.vertices[to]);
				center += mesh.vertices[from];
				faceIndices[firstIndex + i] = uint8_t(from);

				// The other face of the edge walks it in the opposite direction.
				if (from < to)
				{
					edges[edgeIndex++] = { uint8_t(from), uint8_t(to), uint8_t(faceIndex), edgeFaces[to][from] };
				}
			}
			normal = glm::normalize(normal);
			planes[faceIndex] = { normal, glm::dot(normal, center / Real(face.size())) };
			faces[faceIndex] = { firstIndex, uint16_t(face.size()) };
			firstIndex += uint16_t(face.size());
		}

		hull = {
			{ vertices, vertexCount },
			{ planes, faceCount },
			{ faces, faceCount },
			{ edges, edgeCount },
			faceIndices
		};

		Vec3 hullCenter(0);
		for (size_t i = 0; i < vertexCount; i++)
		{
			hullCenter += vertices[i];
		}
		hullCenter /= Real(vertexCount);

		Real innerRadius = std::numeric_limits<Real>::max();
		for (size_t i = 0; i < faceCount; i++)
		{
			innerRadius = std::fmin(innerRadius, planes[i].offset - glm::dot(planes[i].normal, hullCenter));
		}

		hull.center = hullCenter;
		hull.innerRadius = innerRadius;
	}

	void PolyhedronGeometry::translate(const Vec3& offset) noexcept
	{
		Vec3* vertices = reinterpret_cast<Vec3*>(dataPtr.get());
		HullPlane* planes = reinterpret_cast<HullPlane*>(vertices + hull.vertices.size());

		for (size_t i = 0; i < hull.vertices.size(); i++) vertices[i] += offset;
		for (size_t i = 0; i < hull.planes.size(); i++) planes[i].offset += glm::dot(planes[i].normal, offset);
		hull.center += offset;
	}

	void PolyhedronSoA::append(
		DenseIndex colliderIndex,
		PolyhedronGeometry&& polyhedronGeometry
	)
	{
		this->colliderIndices.push_back(colliderIndex);
		this->geometry.emplace_back(std::move(polyhedronGeometry));
	}

	void PolyhedronSoA::popBack()
	{
		if (colliderIndices.empty()) [[unlikely]]
		{
			return;
		}

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_POLYHEDRON_SOA_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	size_t PolyhedronSoA::getMemoryUsage() const noexcept
	{
		size_t total = 0;

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_POLYHEDRON_SOA_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		for (const auto& polyhedron : geometry)
		{
			total += polyhedron.getMemoryUsage();
		}
		return total;
	}

	PolyhedronSoAViewer::PolyhedronSoAViewer(const PolyhedronSoA& data) noexcept :
		count(data.getCount()), groups(data.groups)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data();
		PS_AGONY_POLYHEDRON_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}