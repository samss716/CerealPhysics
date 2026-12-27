#pragma once

#include "math/Vector3.h"
// gets collision info for impulse solver
struct CollisionInfo
{

    std::size_t bodyAIndex;
    std::size_t bodyBIndex;

    Vector3 normal;
    Vector3 contactPoint; // point of contact between the two bodies
                          // store approx world-space position where the two collision shapes touch.
    double penetration;
};