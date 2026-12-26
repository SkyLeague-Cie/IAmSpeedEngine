#include "SpinRounding.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS && !UE_BUILD_SHIPPING
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedSpinRoundingTest, "IAmSpeed.Components.SpinRounding",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ServerContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSpinRoundingTest::RunTest(const FString&)
{
    using Speed::Testing::IsOnlySpinRounding;
    const FVector Spin(0.0, -7.25, 0.0);
    TestTrue(TEXT("no change"), IsOnlySpinRounding(FVector::ZeroVector, Spin));
    TestTrue(TEXT("two last digits"), IsOnlySpinRounding(FVector(0.0, 1.78e-15, 0.0), Spin));
    TestFalse(TEXT("a change of 1e-12 rad/s"), IsOnlySpinRounding(FVector(0.0, 1.e-12, 0.0), Spin));
    TestFalse(TEXT("a change of 0.001 rad/s"), IsOnlySpinRounding(FVector(0.001, 0.0, 0.0), Spin));
    TestTrue(TEXT("no spin and no change"), IsOnlySpinRounding(FVector::ZeroVector, FVector::ZeroVector));
    TestFalse(TEXT("any change without spin"), IsOnlySpinRounding(FVector(1.e-15, 0.0, 0.0), FVector::ZeroVector));
    TestFalse(TEXT("invalid change"), IsOnlySpinRounding(FVector(NAN, 0.0, 0.0), Spin));
    return true;
}
#endif
