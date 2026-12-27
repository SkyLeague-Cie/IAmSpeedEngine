#pragma once

#include "CoreMinimal.h"

namespace Speed
{
/** A point of the struck body and the fixed surface it can reach. */
struct FHeldBodyPoint
{
	FVector Point = FVector::ZeroVector;
	FVector Normal = FVector::UpVector; // from the surface towards the body
	double AllowedClosingSpeed = 0;     // the surface refuses only what goes beyond it
};

struct FHeldBodyImpact
{
	double Impulse = 0; // extra impulse along the impact normal: + on the striking sphere, - on the body
	FVector DeltaVelocity = FVector::ZeroVector;
	FVector DeltaAngularVelocity = FVector::ZeroVector;
	bool bSolved = false;
};

/**
 * What fixed surfaces add while a sphere strikes a body that lies on them. The usual impulse, already in the
 * velocities given here, treats the body as free: it sinks, takes the sphere along, and only the body is stopped
 * afterwards. Here the surfaces push during the impact. The sphere and the body keep the relative normal speed that
 * the usual impulse gave them, and no point closes on its surface faster than allowed.
 * ImpactNormal goes from the body to the sphere and passes through the centre of the sphere. No friction is added.
 */
IAMSPEED_API FHeldBodyImpact SolveHeldBodyImpact(
	TConstArrayView<FHeldBodyPoint> Points, const FVector& ImpactPoint, const FVector& ImpactNormal,
	const FVector& COM, const FVector& Velocity, const FVector& AngularVelocity,
	double InverseMass, const FMatrix& WorldInverseInertia, double SphereInverseMass);
}
