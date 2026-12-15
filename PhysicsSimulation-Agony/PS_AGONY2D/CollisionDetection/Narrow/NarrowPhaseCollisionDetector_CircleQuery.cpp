#include "NarrowPhaseCollisionDetector.h"
#include "HelperMethods.h"
#include "Constants.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>
#include <limits>

namespace PS_AGONY2D
{
    namespace
    {
        constexpr Real NO_HIT = std::numeric_limits<Real>::max();
    }

    void NarrowPhaseCollisionDetector::findCollisionsInCircle(
        std::span<const ObjectDenseIndex> collidersToCheck,
        Vec2 pos, Real radius,
        std::vector<std::pair<ObjectDenseIndex, Real>>& outColliding
    ) const
    {
        for (ObjectDenseIndex colliderIndex : collidersToCheck)
        {
            const ObjectDenseIndex shapeIdx = colliders.shapeIndex[colliderIndex];

            Real sdf;
            switch (colliders.shapeType[colliderIndex])
            {
            case ColliderShapeType::Circle: sdf = sdfCircle(colliderIndex, shapeIdx, pos, radius); break;
            case ColliderShapeType::Box: sdf = sdfBox(colliderIndex, shapeIdx, pos, radius); break;
            case ColliderShapeType::Polygon: sdf = sdfPolygon(colliderIndex, shapeIdx, pos, radius); break;
            case ColliderShapeType::Capsule: sdf = sdfCapsule(colliderIndex, shapeIdx, pos, radius); break;
            default: continue;
            }

            if (sdf < radius)
            {
                outColliding.emplace_back(colliderIndex, sdf);
            }
        }
    }

    __forceinline Real NarrowPhaseCollisionDetector::sdfCircle(ObjectDenseIndex collider, ObjectDenseIndex shape, Vec2 pos, Real radius) const
    {
        const Vec2 colliderPos = { colliders.worldPosX[collider], colliders.worldPosY[collider] };
        const Real otherRadius = circles.radius[shape];
        const Vec2 delta = colliderPos - pos;
        const Real distSquared = glm::dot(delta, delta);

        // Colliding iff dist < otherRadius + radius: decide on squared values, sqrt only on a hit.
        const Real radiusSum = otherRadius + radius;
        if (radiusSum <= Real(0) || distSquared >= radiusSum * radiusSum) return NO_HIT;

        return std::sqrt(distSquared) - otherRadius;
    }

    __forceinline Real NarrowPhaseCollisionDetector::sdfBox(ObjectDenseIndex collider, ObjectDenseIndex shape, Vec2 pos, Real radius) const
    {
        const Vec2 colliderPos = { colliders.worldPosX[collider], colliders.worldPosY[collider] };
        const Real cosB = colliders.worldRotationCos[collider];
        const Real sinB = colliders.worldRotationSin[collider];
        const Real halfWidthB = boxes.halfWidth[shape];
        const Real halfHeightB = boxes.halfHeight[shape];

        const Vec2 right = { cosB, sinB };
        const Vec2 up = { -sinB, cosB };

        const Vec2 d = pos - colliderPos;
        const Vec2 circleLocalPosition = {
            glm::dot(d, right),
            glm::dot(d, up)
        };

        const Real dx = std::fabs(circleLocalPosition.x) - halfWidthB;
        const Real dy = std::fabs(circleLocalPosition.y) - halfHeightB;

        // Outside along one axis by at least 'radius': the distance cannot be smaller. Skips the sqrt.
        const Real maxD = std::fmax(dx, dy);
        if (maxD > Real(0) && maxD >= radius) return NO_HIT;

        const Real extX = std::fmax(Real(0), dx);
        const Real extY = std::fmax(Real(0), dy);
        const Real distOutside = std::sqrt(extX * extX + extY * extY);
        const Real distInside = std::fmin(Real(0), maxD);

        return distInside + distOutside;
    }

    __forceinline Real NarrowPhaseCollisionDetector::sdfPolygon(ObjectDenseIndex collider, ObjectDenseIndex shape, Vec2 pos, Real radius) const
    {
        const Vec2 colliderPos = { colliders.worldPosX[collider], colliders.worldPosY[collider] };
        const Real cosB = colliders.worldRotationCos[collider];
        const Real sinB = colliders.worldRotationSin[collider];
        const PolygonGeometry& geometry = polygons.geometry[shape];
        const Vec2* ECSTASY_RESTRICT localVerts = geometry.vertices();
        const Vec2* ECSTASY_RESTRICT localNormals = geometry.normals();
        const size_t vertexCount = geometry.size();

        const Vec2 rightB = { cosB, sinB };
        const Vec2 upB = { -sinB, cosB };

        const Vec2 d = pos - colliderPos;
        const Vec2 circleLocal = {
            glm::dot(d, rightB),
            glm::dot(d, upB)
        };

        uint32_t supportEdge = 0;
        Real maxSeparation = 0;
        if (!findSupportEdge(localVerts, localNormals, vertexCount, circleLocal, radius, supportEdge, maxSeparation)) return NO_HIT;

        if (maxSeparation >= ZERO_DIVISION_BOUNDARY)
        {
            const Vec2 a = localVerts[supportEdge];
            const Vec2 b = localVerts[nextIndex(supportEdge, uint32_t(vertexCount))];
            const Vec2 q = closestPointOnSegment(circleLocal, a, b);
            return glm::length(circleLocal - q);
        }

        // Inside the polygon: 'maxSeparation' is the negative depth.
        return maxSeparation;
    }

    __forceinline Real NarrowPhaseCollisionDetector::sdfCapsule(ObjectDenseIndex collider, ObjectDenseIndex shape, Vec2 pos, Real radius) const
    {
        const Vec2 colliderPos = { colliders.worldPosX[collider], colliders.worldPosY[collider] };
        const Real halfLengthB = capsules.halfLength[shape];
        const Real capsuleRadius = capsules.radius[shape];
        const Vec2 axis = { colliders.worldRotationCos[collider], colliders.worldRotationSin[collider] };

        // Closest point of the capsule core to the query center.
        const Vec2 d = pos - colliderPos;
        const Real t = clampValue(glm::dot(d, axis), -halfLengthB, halfLengthB);
        const Vec2 delta = d - axis * t;
        const Real distSquared = glm::dot(delta, delta);

        // Colliding iff dist < capsuleRadius + radius: decide on squared values, sqrt only on a hit.
        const Real radiusSum = capsuleRadius + radius;
        if (radiusSum <= Real(0) || distSquared >= radiusSum * radiusSum) return NO_HIT;

        return std::sqrt(distSquared) - capsuleRadius;
    }
}
