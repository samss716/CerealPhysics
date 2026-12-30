#pragma once

#include "math/Vector3.h"
#include <cstddef>
// gets collision info for impulse solver
struct CollisionInfo
{

    std::size_t bodyAIndex;
    std::size_t bodyBIndex;

    // contact geometry information

    Vector3 normal;
    Vector3 contactPoint; // point of contact between the two bodies
                          // store approx world-space position where the two collision shapes touch.
    double penetration;

    // accumulated impulses for iterative collision resolution
    double accumulatedNormalImpulse = 0.0;
    Vector3 accumulatedTangentImpulse = Vector3(0.0);
};