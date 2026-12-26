#if WITH_DEV_AUTOMATION_TESTS
#include "SUtils.h"
#include "IAmSpeed/World/Subsystem/StepTurnRate.h"
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedSmallRotationIntegrationTest,
	"IAmSpeed.PhysicalLaws.Integration.SmallRotationContinuity",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSmallRotationIntegrationTest::RunTest(const FString& Parameters)
{
	const FVector Axis = FVector(1, -2, 3).GetSafeNormal();
	for (double Angle : { 1.e-3, 1.e-7, 1.1e-8, 9.e-9, 1.e-10, 1.e-14 })
	{
		const FVector W = Axis * Angle;
		const FQuat Q = Speed::SBox::IntegrateRotation(FQuat::Identity, W, FVector::ZeroVector, 1.f);
		const FQuat Expected(Axis, Angle);
		TestTrue(TEXT("every representable finite rotation advances the orientation"), Q.X != 0 && Q.Y != 0 && Q.Z != 0);
		TestTrue(TEXT("exponential map remains accurate on both sides of the former cutoff"),
			FMath::Abs(Q.X - Expected.X) <= 16 * DBL_EPSILON * Angle &&
			FMath::Abs(Q.Y - Expected.Y) <= 16 * DBL_EPSILON * Angle &&
			FMath::Abs(Q.Z - Expected.Z) <= 16 * DBL_EPSILON * Angle);
		const FQuat Half = Speed::SBox::IntegrateRotation(FQuat::Identity, W, FVector::ZeroVector, .5f);
		const FQuat Split = Speed::SBox::IntegrateRotation(Half, W, FVector::ZeroVector, .5f);
		TestTrue(TEXT("splitting a tiny constant spin does not suppress its motion"), Split.Equals(Q, 16 * DBL_EPSILON));
	}
	const FQuat Initial = FRotator(20, 40, 80).Quaternion();
	TestTrue(TEXT("exact zero motion preserves the original quaternion"),
		Speed::SBox::IntegrateRotation(Initial, FVector::ZeroVector, FVector::ZeroVector, 1.f) == Initial);

	// The end-of-step turn rule: same final rate, and a step cut by impacts turns as far as an uncut one.
	constexpr float Step = 1.f / 120.f;
	for (const FVector& Acceleration : { FVector::ZeroVector, FVector(0, 0, 45), FVector(3, -2, 30) })
	{
		Speed::FKinematicState Opening;
		Opening.Rotation = FRotator(-.5, 40, 1).Quaternion();
		Opening.AngularVelocity = FVector(.05, -.1, 2.);
		Opening.AngularAcceleration = Acceleration;
		Speed::FKinematicState Turning = Opening;
		Speed::TurnAtEndOfStepRate(Turning, Step);
		const Speed::FKinematicState Whole = Turning.Integrate(Step);

		TestTrue(TEXT("the angular velocity at the end of the step is unchanged"),
			FVector(Whole.AngularVelocity) == FVector(Opening.Integrate(Step).AngularVelocity));
		TestTrue(TEXT("the step turns at its final rate"), Whole.Rotation.Equals(
			Speed::SBox::IntegrateRotation(Opening.Rotation, Whole.AngularVelocity, FVector::ZeroVector, Step), 1.e-12));

		for (const TArray<float>& Cuts : { TArray<float>{ .37f }, TArray<float>{ .11f, .83f }, TArray<float>{ .02f, .2f, .45f, .46f, .97f } })
		{
			Speed::FKinematicState Cut = Turning;
			// The tempting wrong form: keep the acceleration and turn each piece at that piece's own final rate.
			Speed::FKinematicState Wrong = Opening;
			float Previous = 0.f;
			const auto Advance = [&](const float To)
			{
				const float Piece = (To - Previous) * Step;
				Cut = Cut.Integrate(Piece);
				Speed::FKinematicState Local = Wrong;
				Speed::TurnAtEndOfStepRate(Local, Piece);
				Wrong = Local.Integrate(Piece);
				Wrong.AngularAcceleration = Acceleration;
				Previous = To;
			};
			for (const float Time : Cuts) Advance(Time);
			Advance(1.f);
			TestTrue(TEXT("a cut step turns as far as an uncut one"), Cut.Rotation.Equals(Whole.Rotation, 1.e-7));
			if (!Acceleration.IsZero())
				TestFalse(TEXT("this test sees a turn rule that depends on the cuts"), Wrong.Rotation.Equals(Whole.Rotation, 1.e-6));
		}
	}
	return true;
}
#endif
