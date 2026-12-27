#include "ContactReaction.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS && !UE_BUILD_SHIPPING
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedContactReactionTest, "IAmSpeed.Components.ContactReaction",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ServerContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedContactReactionTest::RunTest(const FString&)
{
    using Speed::ContactReaction;
    using Speed::FAnsweringContact;
    constexpr double Rate = 120.0, Gravity = 650.0;
    TestEqual(TEXT("at rest, everything is answered"), ContactReaction(-Gravity, 0.0, 0.0, Rate), Gravity);
    TestEqual(TEXT("approaching, everything is answered"), ContactReaction(-Gravity, 0.0, -30.0, Rate), Gravity);
    TestEqual(TEXT("leaving fast, nothing is answered"), ContactReaction(-Gravity, 0.0, 50.0, Rate), 0.0);
    TestEqual(TEXT("leaving slowly, only the rest is answered"), ContactReaction(-Gravity, 0.0, 2.0, Rate), Gravity - 240.0, 1.e-9);
    TestEqual(TEXT("a push away needs no answer"), ContactReaction(Gravity, 0.0, 0.0, Rate), 0.0);
    // The separation is spent once, whatever the number of forces and their order.
    const double First = ContactReaction(-Gravity, 0.0, 3.0, Rate);
    const double Second = ContactReaction(-100.0, -Gravity + First, 3.0, Rate);
    TestEqual(TEXT("two forces share one separation"), First + Second, ContactReaction(-Gravity - 100.0, 0.0, 3.0, Rate), 1.e-9);
    // Small offset, small difference: no step anywhere, at rest included.
    for (double Speed = -1.0; Speed < 7.0; Speed += 0.01)
    {
        const double Change = FMath::Abs(ContactReaction(-Gravity, 0.0, Speed + 0.01, Rate) - ContactReaction(-Gravity, 0.0, Speed, Rate));
        if (Change > 0.01 * Rate + 1.e-9) { AddError(TEXT("the answer jumps")); break; }
    }
    // The body never ends the step faster into the surface than it was, nor below zero if it was leaving.
    for (double Speed = 0.0; Speed < 7.0; Speed += 0.01)
    {
        if (Speed + (ContactReaction(-Gravity, 0.0, Speed, Rate) - Gravity) / Rate < -1.e-9) { AddError(TEXT("the body enters the surface")); break; }
    }
    // A slow departure climbs while part of gravity is answered. Per unit of mass the step may add at most
    // (Gravity / Rate)^2 / 8, near half a step of gravity, and nothing from one step of gravity on.
    const double StepOfGravity = Gravity / Rate;
    double LargestGain = 0.0;
    for (double Speed = 0.0; Speed < 7.0; Speed += 0.001)
    {
        const double End = Speed + (ContactReaction(-Gravity, 0.0, Speed, Rate) - Gravity) / Rate;
        const double Gain = 0.5 * (End * End - Speed * Speed) + Gravity * 0.5 * (Speed + End) / Rate;
        LargestGain = FMath::Max(LargestGain, Gain);
        if (Speed >= StepOfGravity && Gain > 1.e-9) { AddError(TEXT("a fast departure gains energy")); break; }
    }
    TestEqual(TEXT("largest energy added by one step"), LargestGain, StepOfGravity * StepOfGravity / 8.0, 1.e-4);

    // A plane: the speed along the normal, whatever overlap the last step left.
    using Speed::SpeedAwayFromSurface;
    for (const double Overlap : {0.0, 0.001, 0.01, 0.05})
        for (const double Leaving : {0.1, 1.0, 5.0, 500.0})
            TestEqual(TEXT("a plane gives the leaving speed"),
                SpeedAwayFromSurface(Leaving, -Overlap, 1.0, Leaving / Rate - Overlap, 1.0, Rate), Leaving, 1.e-9);
    // Leaving the floor beside a wall at a right angle: reaching the wall or not, ahead or now, changes nothing.
    TestEqual(TEXT("overlapping a wall ahead"), SpeedAwayFromSurface(500.0, 0.0, 1.0, -1.0, 0.0, Rate), 500.0, 1.e-9);
    TestEqual(TEXT("overlapping a wall now"), SpeedAwayFromSurface(500.0, -1.0, 0.0, 0.5, 1.0, Rate), 60.0, 1.e-9);
    // A curve that turns by 10 degrees in a fast step still holds the sphere.
    TestEqual(TEXT("meeting a curve again"),
        SpeedAwayFromSurface(500.0, 0.0, 1.0, 0.0, FMath::Cos(FMath::DegreesToRadians(10.0)), Rate), 0.0, 1.e-9);
    // The same beside a wall leaning by a few degrees either way, pressed on the floor by up to 40 times gravity. The next
    // position goes across the wall by a hundredth of a centimetre each way: the answer of the floor may not jump.
    for (const double Lean : {0.0, 0.5, 2.0, 5.0})
    for (const double Pressed : {-Gravity, -4000.0, -20000.0, -26000.0})
    for (const double Leaving : {2.0, 30.0, 500.0})
    {
        const double Tan = FMath::Tan(FMath::DegreesToRadians(Lean));
        double Last = -1.0;
        for (int32 Offset = -10; Offset <= 10; ++Offset)
        {
            // Depth of the next position inside the wall, and what a query down from 1 cm above it finds.
            const double Depth = 0.001 * Offset, Reach = Leaving / Rate;
            const bool bInside = Depth > Tan, bHit = bInside || (Lean > 0.0 && Depth > -Reach * Tan);
            const double Gap = bInside ? -1.0 : bHit ? -Depth / Tan : Reach;
            const double Speed = SpeedAwayFromSurface(Leaving, 0.0, 1.0, FMath::Min(Gap, Reach),
                bHit ? FMath::Sin(FMath::DegreesToRadians(Lean)) : 1.0, Rate);
            const double Answer = ContactReaction(Pressed, 0.0, Speed, Rate);
            if (Last >= 0.0 && FMath::Abs(Answer - Last) > 0.002 * -Pressed)
            {
                AddError(FString::Printf(TEXT("the floor's answer jumps beside a wall: lean %g, pressed %g, leaving %g, %g to %g"), Lean, Pressed, Leaving, Last, Answer));
            }
            Last = Answer;
        }
    }
    // Small offset, small difference: neither the angle nor the distance ahead makes a step.
    for (double Degrees = 0.0; Degrees < 95.0; Degrees += 0.01)
    {
        const auto At = [](double Angle) { return Speed::ContactContinuity(FMath::Cos(FMath::DegreesToRadians(Angle))); };
        if (FMath::Abs(At(Degrees + 0.01) - At(Degrees)) > 0.0006) { AddError(TEXT("the continuity of a contact jumps")); break; }
    }

    const FVector Down(0.0, 0.0, -Gravity), Up = FVector::UpVector, FromWall = FVector::ForwardVector;
    const auto Answered = [Rate](FVector Push, const FVector& Applied, TConstArrayView<FAnsweringContact> Contacts)
    {
        Speed::AnswerPush(Push, Applied, Contacts, Rate, 4);
        return Push;
    };
    // Resting on the floor while leaving a wall, in both orders: the floor answers everything, the wall lets the push through.
    const FVector Push = Down + FVector(-300.0, 40.0, 0.0);
    const FAnsweringContact RestingFloor{Up, 0.0}, LeftWall{FromWall, 50.0};
    TestTrue(TEXT("resting on the floor, leaving the wall"),
        Answered(Push, FVector::ZeroVector, {RestingFloor, LeftWall}).Equals(FVector(-300.0, 40.0, 0.0), 1.e-3));
    TestTrue(TEXT("the order of the contacts does not matter"),
        Answered(Push, FVector::ZeroVector, {LeftWall, RestingFloor}).Equals(FVector(-300.0, 40.0, 0.0), 1.e-3));
    // Leaving the floor while pressed on a wall: gravity is kept, the wall answers its own push only.
    TestTrue(TEXT("leaving the floor, pressed on the wall"),
        Answered(Push, FVector::ZeroVector, {{Up, 50.0}, {FromWall, 0.0}}).Equals(FVector(0.0, 40.0, -Gravity), 1.e-3));
    // A second force finds the separation already spent by the first one.
    TestTrue(TEXT("the separation is spent once"),
        Answered(FVector(0.0, 0.0, -100.0), FVector(0.0, 0.0, -360.0), {{Up, 3.0}}).IsNearlyZero(1.e-3));
    // A moving body: only the relative speed counts. The sphere rises at 40, the body under it at 40, then at 20.
    TestTrue(TEXT("carried by a rising body"), Answered(Down, FVector::ZeroVector, {{Up, 40.0 - 40.0}}).IsNearlyZero(1.e-3));
    TestTrue(TEXT("leaving a rising body"), Answered(Down, FVector::ZeroVector, {{Up, 40.0 - 20.0}}).Equals(Down, 1.e-3));
    TestTrue(TEXT("caught by a rising body"), Answered(Down, FVector::ZeroVector, {{Up, 40.0 - 60.0}}).IsNearlyZero(1.e-3));
    return true;
}
#endif
