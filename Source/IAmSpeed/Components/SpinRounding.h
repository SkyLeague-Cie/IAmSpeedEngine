#pragma once

#include "CoreMinimal.h"

#if !UE_BUILD_SHIPPING
namespace Speed::Testing
{
/**
 * A torque that holds a spin exactly on its speed limit cancels to a rounding residue, not always to an exact zero,
 * and applying the limit again may rewrite the last digits. The contact-free witness accepts such a residue only:
 * 8 units in the last place, about 1.3e-14 rad/s for a spin of 7.25 rad/s. Any real change of spin is far larger.
 */
inline bool IsOnlySpinRounding(const FVector& SpinChange, const FVector& Spin)
{
    return SpinChange.Size() <= 8.0 * DBL_EPSILON * Spin.Size();
}
}
#endif
