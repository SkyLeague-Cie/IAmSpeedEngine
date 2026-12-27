#pragma once

#include "CoreMinimal.h"

namespace Speed
{
/**
 * Acceleration a contact must add along its normal so that the body does not enter the surface during the step.
 * A contact only answers the push the body's own separation does not absorb: a body that rests or approaches gets the
 * full answer, a body that leaves gets less and less of it, down to none, without a step.
 *
 * @param Push				Acceleration along the normal, negative toward the surface.
 * @param AlreadyApplied	Acceleration along the normal that was applied before Push in the same step.
 * @param SeparatingSpeed	Speed of the body relative to the surface along the normal, positive when leaving. 0: full answer.
 * @param StepsPerSecond	Rate of the full step.
 */
inline double ContactReaction(double Push, double AlreadyApplied, double SeparatingSpeed, double StepsPerSecond)
{
    if (!(Push < 0.0)) return 0.0;
    const double Absorbed = FMath::Max(SeparatingSpeed, 0.0) * StepsPerSecond + FMath::Min(AlreadyApplied, 0.0);
    return FMath::Max(-Push - FMath::Max(Absorbed, 0.0), 0.0);
}

/**
 * How far a surface with another normal goes on with the contact of this one, from the dot product of both normals.
 * All of it while that surface can carry back at least half of a push along this normal (up to 45 degrees), then
 * smoothly down to none at a right angle, where the other surface says nothing about this contact.
 */
inline double ContactContinuity(double NormalDot)
{
    const double Share = FMath::Min(2.0 * FMath::Square(FMath::Max(NormalDot, 0.0)), 1.0);
    return Share * Share * (3.0 - 2.0 * Share);
}

/**
 * Mean speed at which a body really leaves a surface during the step.
 *
 * @param Leaving		Speed along the normal, above 0: the answer on a plane.
 * @param GapHere		Present distance along the normal, 0 or below. An overlap left by the last step is not a motion.
 * @param DotHere		Dot product of the normal and of the one found at the present position.
 * @param GapAhead		Distance along the normal after the step without any push.
 * @param DotAhead		Dot product of the normal and of the one found after the step.
 */
inline double SpeedAwayFromSurface(double Leaving, double GapHere, double DotHere, double GapAhead, double DotAhead,
    double StepsPerSecond)
{
    const double Overlap = FMath::Max(-GapHere, 0.0) * ContactContinuity(DotHere);
    const double Measured = FMath::Clamp((GapAhead + Overlap) * StepsPerSecond, 0.0, Leaving);
    return Leaving - (Leaving - Measured) * ContactContinuity(DotAhead);
}

struct FAnsweringContact
{
    FVector Normal = FVector::ZeroVector;
    double SeparatingSpeed = 0.0;
};

/** Adds to Push the answer of every contact. Applied is the acceleration of the body before Push in the same step. */
inline void AnswerPush(FVector& Push, const FVector& Applied, TConstArrayView<FAnsweringContact> Contacts,
    double StepsPerSecond, int32 Passes)
{
    for (int32 Pass = 0; Pass < Passes; ++Pass)
    {
        bool bChanged = false;
        for (const FAnsweringContact& Contact : Contacts)
        {
            const float AlongNormal = FVector::DotProduct(Push, Contact.Normal);
            const double Reaction = ContactReaction(AlongNormal, FVector::DotProduct(Applied, Contact.Normal),
                Contact.SeparatingSpeed, StepsPerSecond);
            if (Reaction > 0.0)
            {
                Push += Reaction * Contact.Normal;
                bChanged = true;
            }
        }
        if (!bChanged) return;
    }
}
}
