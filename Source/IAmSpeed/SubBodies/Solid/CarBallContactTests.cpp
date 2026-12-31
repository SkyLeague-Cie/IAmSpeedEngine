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
#endif
