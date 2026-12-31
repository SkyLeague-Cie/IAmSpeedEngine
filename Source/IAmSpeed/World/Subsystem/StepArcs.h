#pragma once

#include "CoreMinimal.h"

namespace Speed
{
/**
 * Two accelerations, one for the first part of a step and one for the rest. Together they change the velocity by Applied
 * and move the body as if it had the velocity (start + Requested) for the whole step. Requested is the change of velocity
 * that the forces ask for. Applied is what the limit leaves of it. Without a limit they are six times the acceleration of
 * the step, then a quarter of its opposite.
 * The velocity has no jump inside the step nor where one step ends and the next one starts, whatever the forces do.
 */
struct FStepArcs
{
	/**
	 * Length of the first part, as a share of the step. Shorter: the path stays closer to the straight line at the final
	 * velocity, so fewer impacts that this line would not have, but a stronger push in the first part.
	 */
	static constexpr double FirstPart = .2;

	FVector First = FVector::ZeroVector;
	FVector Second = FVector::ZeroVector;
	/** The single acceleration that gives the same change of velocity. */
	FVector Plain = FVector::ZeroVector;
	/** Velocity where the parts meet, less the velocity that Plain gives there. */
	FVector Bulge = FVector::ZeroVector;

	FStepArcs() = default;
	FStepArcs(const FVector& Applied, const FVector& InBulge, const double StepSeconds)
		: First(Applied / StepSeconds + InBulge / (FirstPart * StepSeconds))
		, Second(Applied / StepSeconds - InBulge / ((1. - FirstPart) * StepSeconds))
		, Plain(Applied / StepSeconds), Bulge(InBulge) {}
	/** Share goes from 0, a single acceleration for the whole step, to 1. */
	static FStepArcs Advance(const FVector& Requested, const FVector& Applied, const double Share, const double StepSeconds)
	{
		return FStepArcs(Applied, Share * (2. * Requested - Applied), StepSeconds);
	}

	/** The first part in the solver's clock, so that both parts add up to the step without any rounding. */
	static float FirstSeconds(const float StepSeconds) { return StepSeconds - float((1. - FirstPart) * StepSeconds); }
	/** What the part adds to Plain. */
	FVector ExtraAcceleration(const bool bFirstPart) const { return (bFirstPart ? First : Second) - Plain; }
	/** What the parts add, at this time, to the velocity that Plain alone gives. Nothing at either end of the step. */
	FVector ExtraVelocity(const bool bFirstPart, const double TimeInStep, const double StepSeconds) const
	{
		return ExtraAcceleration(bFirstPart) * (bFirstPart ? TimeInStep : TimeInStep - StepSeconds);
	}
};

/** True when vehicles advance this way. See p.IAmSpeed.Body.AdvanceAtEndOfStepVelocity. */
IAMSPEED_API bool AdvancesAtEndOfStepVelocity();
}
