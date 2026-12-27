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
