#include "CarBallContactImpulse.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCarBallContactRoundedEdgeTest,"IAmSpeed.Collision.CarBallContact.RoundedEdges",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCarBallContactRoundedEdgeTest::RunTest(const FString&)
{
    using Speed::CarBallContact::RoundedEdgeLoss;
    const FQuat Rotation = FRotator(20.0, -35.0, 10.0).Quaternion();
    const auto Loss = [&](const FVector& Local) { return RoundedEdgeLoss(Rotation.RotateVector(Local.GetSafeNormal()), Rotation, 2.0); };
    TestEqual(TEXT("A flat face keeps its distance"), Loss(FVector(0, 0, 1)), 0.0, 1e-9);
    TestEqual(TEXT("Middle of an edge"), Loss(FVector(0, -1, 1)), 2.0 * (FMath::Sqrt(2.0) - 1.0), 1e-9);
    TestEqual(TEXT("Corner"), Loss(FVector(1, -1, 1)), 2.0 * (FMath::Sqrt(3.0) - 1.0), 1e-9);
    double Before = 0.0, Largest = 0.0;
    for (int32 Step = 1; Step <= 900; ++Step)
    {
        const double Angle = FMath::DegreesToRadians(Step * 0.1), Now = Loss(FVector(0, FMath::Sin(Angle), FMath::Cos(Angle)));
        Largest = FMath::Max(Largest, FMath::Abs(Now - Before)); Before = Now;
    }
    TestTrue(TEXT("A small turn around the edge changes the distance a little"), Largest <= 2.0 * FMath::DegreesToRadians(0.1) + 1e-9);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCarBallContactTurnAheadTest,"IAmSpeed.Collision.CarBallContact.TurnAhead",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCarBallContactTurnAheadTest::RunTest(const FString&)
{
    using Speed::CarBallContact::TurnAheadAtPoint;
    const FVector Arm(60, 10, 20), Turn(0.4, -0.7, 0.2);
    const FVector Added = FVector::CrossProduct(Turn, Arm);
    TestTrue(TEXT("Without a turn nothing is added"), TurnAheadAtPoint(FVector::ZeroVector, Arm, FVector::UpVector).IsZero());
    TestTrue(TEXT("Towards the sphere: the speed of the point"), TurnAheadAtPoint(Turn, Arm, Added).Equals(Added, 1e-9));
    TestTrue(TEXT("Straight away from the sphere: nothing, the hit stays"), TurnAheadAtPoint(Turn, Arm, -Added).IsNearlyZero(1e-9));
    // All around the point, by small steps: never away from the sphere, always whole along the face, and no jump.
    const FVector Side = FVector::CrossProduct(Added, FVector(0.3, 0.9, -0.2)).GetSafeNormal(), Along = Added.GetSafeNormal();
    FVector Before = TurnAheadAtPoint(Turn, Arm, Along);
    double Largest = 0.0;
    for (int32 Step = 1; Step <= 3600; ++Step)
    {
        const double Angle = FMath::DegreesToRadians(Step * 0.1);
        const FVector N = FMath::Cos(Angle) * Along + FMath::Sin(Angle) * Side, Now = TurnAheadAtPoint(Turn, Arm, N);
        const double Closer = FVector::DotProduct(Now, N);
        if (!TestTrue(TEXT("Never away from the sphere"), Closer >= -1e-9) ||
            !TestTrue(TEXT("The part along the face is whole"), (Now - Closer * N).Equals(Added - FVector::DotProduct(Added, N) * N, 1e-9))) return false;
        Largest = FMath::Max(Largest, (Now - Before).Size());
        Before = Now;
    }
    TestTrue(TEXT("A small change of direction changes it a little"), Largest <= 2.0 * Added.Size() * FMath::DegreesToRadians(0.1) + 1e-9);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCarBallContactInsideGapTest,"IAmSpeed.Collision.CarBallContact.InsideGap",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCarBallContactInsideGapTest::RunTest(const FString&)
{
    using Speed::CarBallContact::TouchInsideGap;
    constexpr float Radius = 91.25f;
    FRandomStream Random(310127);
    Speed::SBox Box(FVector(310.0, -120.0, 48.0), FVector(60.0, 42.0, 18.0), FRotator(12.0, 35.0, -8.0).Quaternion(),
        FVector::ZeroVector, FVector::ZeroVector, FVector::ZeroVector, FVector::ZeroVector);
    Box.bProductionNonpenetratingSphereContacts = true;
    const auto HitAt = [&](const float Above, const bool bWithGap, SHitResult& Hit)
    {
        const FVector Local(Random.FRandRange(-50.f, 50.f), Random.FRandRange(-35.f, 35.f), Box.Max.Z + Radius + Above);
        Speed::SSphere Ball(Box.WorldCenter + Box.Rot.RotateVector(Local), Radius, -200.0 * Box.Rot.GetAxisZ(), FVector::ZeroVector);
        Ball.bProductionNonpenetratingBoxContacts = true;
        // What ContactGapCm gives for a ball closer than the gap: its own distance. Nothing for a ball inside the box.
        const float Gap = bWithGap ? FMath::Max(0.0f, Box.SphereOBBSeparation(Box.Rot, Box.WorldCenter, Ball.Center, Radius, nullptr, true)) : 0.0f;
        Ball.Radius = Radius + Gap;
        const bool bHit = Box.TryIntersectNextFrame(Ball, 1.0f / 120.0f, 8, Hit);
        TouchInsideGap(Gap, Hit);
        return bHit;
    };
    for (int32 Sample = 0; Sample < 2000; ++Sample)
    {
        SHitResult Hit;
        if (!TestTrue(TEXT("A ball inside the gap touches"), HitAt(Random.FRandRange(0.01f, 1.9f), true, Hit)) ||
            !TestTrue(TEXT("It touches at once"), Hit.TOI < 1.e-6f) ||
            !TestFalse(TEXT("It never starts inside the box"), Hit.bStartPenetrating) ||
            !TestTrue(TEXT("It has no depth"), Hit.PenetrationDepth <= 1.e-4f)) return false;
    }
    SHitResult Inside;
    TestTrue(TEXT("A ball inside the box touches"), HitAt(-0.5f, true, Inside));
    TestTrue(TEXT("A ball inside the box keeps its depth"), Inside.bStartPenetrating && FMath::IsNearlyEqual(Inside.PenetrationDepth, 0.5f, 1.e-3f));
    SHitResult Rounding(true, FVector::ZeroVector, FVector::UpVector, 0.0f);
    Rounding.bStartPenetrating = true;
    Rounding.PenetrationDepth = 3.8e-6f;
    TouchInsideGap(0.0f, Rounding);
    TestTrue(TEXT("Without a gap nothing changes"), Rounding.bStartPenetrating && Rounding.PenetrationDepth == 3.8e-6f);
    return true;
}
#endif
