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
