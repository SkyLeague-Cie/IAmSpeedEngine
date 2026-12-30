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
#endif
