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

	// The loss of a driving car: the same on every axis, towards zero, to a stop and never past it.
	{
		const FVector V(1000, -.002, -30), A(12, 0, 0);
		const auto After = [&](const FVector& From, const FVector& Acceleration) { return FVector(From + Speed::AccelerationWithLoss(From, Acceleration, .48, Step) * Step); };
		TestTrue(TEXT("each axis loses the same, and a crawl stops"), After(V, A).Equals(FVector(1000.1 - .004, 0, -30 + .004), 1.e-6));
		TestTrue(TEXT("a body at rest stays at rest"), After(FVector::ZeroVector, FVector::ZeroVector).IsZero());
		TestTrue(TEXT("no loss changes nothing"), Speed::AccelerationWithLoss(V, A, 0., Step) == A);
		for (const double Speed0 : { -.0041, -.004, -.0039, 0., .0039, .004, .0041 })
			TestTrue(TEXT("a small change of speed gives a small change of result"),
				FMath::Abs(After(FVector(Speed0 + 1.e-5, 0, 0), A * 0).X - After(FVector(Speed0, 0, 0), A * 0).X) <= 1.01e-5);
	}

	// A car at rest on its wheels does not creep towards or away from the ground; its other motion is untouched.
	{
		const FVector Up = FVector::UpVector;
		const auto After = [&](const double Speed0) { const FVector V(1000, 20, Speed0); return FVector(V + Speed::AccelerationWithoutCreep(V, FVector::ZeroVector, Up, .6, Step) * Step); };
		TestTrue(TEXT("a creep stops, the rest of the motion stays"), After(.28).Equals(FVector(1000, 20, 0), 1.e-9) && After(-.28).Equals(FVector(1000, 20, 0), 1.e-9));
		TestTrue(TEXT("a real motion is kept"), After(.61).Equals(FVector(1000, 20, .61), 1.e-9) && After(-30).Equals(FVector(1000, 20, -30), 1.e-9));
		for (const double Speed0 : { -.6, -.45, -.3, 0., .3, .45, .6 })
			TestTrue(TEXT("a small change of creep gives a small change of result"), FMath::Abs(After(Speed0 + 1.e-5).Z - After(Speed0).Z) <= 2.01e-5);
	}

	// The angular velocity a contact reads: the one of the impact time, with no jump where a step ends and the next one starts.
	const FVector Lever(70, 25, 10), Approach = FVector(1, .1, .1).GetSafeNormal(), Rate(0, 0, 1.5);
	for (const double Sign : { 1., -1. })
	{
		const FVector First(0, 0, .16 * Sign), Second(0, 0, -.12 * Sign);
		const FVector Before = Rate + First - Speed::TurnStillToCome(First, 0., Step, Lever, Approach, 900.);
		const FVector After = Rate + First + Second - Speed::TurnStillToCome(Second, Step, Step, Lever, Approach, 900.);
		TestTrue(TEXT("a contact reads the same angular velocity on both sides of a step boundary"), Before.Equals(After, 1.e-12));
		TestTrue(TEXT("half way through the step, half of the change is still to come"),
			Speed::TurnStillToCome(First, .5 * Step, Step, Lever, Approach, 900.).Equals(.5 * First, 1.e-9));
		FVector Previous = Speed::TurnStillToCome(First, Step, Step, Lever, Approach, 0.);
		for (double Closing = 0.; Closing <= 40.; Closing += .05)
		{
			const FVector Rest = Speed::TurnStillToCome(First, Step, Step, Lever, Approach, Closing);
			TestTrue(TEXT("an approaching contact stays an approaching one"),
				Closing - FVector::DotProduct(FVector::CrossProduct(Rest, Lever), Approach) >= .1 * Closing - 1.e-9);
			TestTrue(TEXT("a graze stays a graze"),
				Closing - FVector::DotProduct(FVector::CrossProduct(Rest, Lever), Approach) <= 1.9 * Closing + 1.e-9);
			TestTrue(TEXT("a slightly faster approach changes the rate slightly"), (Rest - Previous).Size() <= .004);
			Previous = Rest;
		}
	}

	// Whole contacts: response, turn given back, push. Bodies like a car on its wheels and a free sphere, no rebound or some.
	const auto Around = [&](const FVector& W, const FVector& R) { return FVector::DotProduct(FVector::CrossProduct(W, R), Approach); };
	const FMatrix CarInv = FScaleMatrix(FVector(1. / 1.2e5, 1. / 2.e5, 1. / 2.6e5)), SphereInv = FScaleMatrix(FVector(1. / 1.e5));
	constexpr float CarMass = 180.f, SphereMass = 30.f;
	struct FPair { Speed::FKinematicState Car, Sphere; };
	const auto Closing = [&](const FPair& P)
	{
		return FVector::DotProduct(FVector(P.Car.Velocity) - FVector(P.Sphere.Velocity), Approach)
			+ Around(P.Car.AngularVelocity, Lever) - Around(P.Sphere.AngularVelocity, Lever - FVector(P.Sphere.Location));
	};
	const auto Give = [&](FPair& P, const FVector& J)
	{
		P.Sphere.Velocity += J / SphereMass; P.Car.Velocity -= J / CarMass;
		P.Car.AngularVelocity -= CarInv.TransformVector(FVector::CrossProduct(Lever, J));
	};
	// One contact of a step whose change of rate is Change, with Left of the step to go. Returns the approach that remains.
	const auto Meet = [&](FPair& P, const FVector& Change, const double Left, const double Rebound, const bool bPush)
	{
		const FVector Rest = Speed::TurnStillToCome(Change, Left * Step, Step, Lever, Approach, Closing(P));
		P.Car.AngularVelocity -= Rest;
		const FVector AxN = FVector::CrossProduct(Lever, Approach);
		Give(P, Approach * ((1. + Rebound) * Closing(P) / (1. / CarMass + 1. / SphereMass + FVector::DotProduct(AxN, CarInv.TransformVector(AxN)))));
		P.Car.AngularVelocity += Rest;
		if (bPush) Give(P, Speed::PushOfTurnGivenBack(Lever, Approach, Around(Rest, Lever), P.Car, CarMass, CarInv, P.Sphere, SphereMass, SphereInv));
		return Closing(P);
	};
	const FVector Turn(0, 0, -.16);
	const double Gain = Around(Turn, Lever);
	TestTrue(TEXT("this change of rate brings the contact point closer"), Gain > 2.);
	// Next to a miss, which gives nothing, whether the turn still to come brings the car closer or takes it away.
	for (const double Sign : { 1., -1. })
	{
		FPair Graze;
		Graze.Car.AngularVelocity = FVector(0, 0, 1.5);
		Graze.Sphere.Location = Lever + Approach * 100.;
		const FVector Before = Approach * (Around(Graze.Car.AngularVelocity, Lever) - .01);
		Graze.Sphere.Velocity = Before;
		Meet(Graze, Turn * Sign, 1., 0., true);
		TestTrue(TEXT("a graze hardly moves the sphere"), (FVector(Graze.Sphere.Velocity) - Before).Size() <= .05);
	}
	for (const double Rebound : { 0., .3, .6 })
	for (const double Speed0 : { 1., 5., 15., 40., 900. })
	{
		FPair Start;
		Start.Car.AngularVelocity = FVector(0, 0, 1.5);
		Start.Sphere.Location = Lever + Approach * 100.;
		Start.Sphere.Velocity = Approach * (Around(Start.Car.AngularVelocity, Lever) - Speed0);
		// Just before the boundary, then the next step with the same contact if it closes again.
		FPair Early = Start;
		Meet(Early, FVector::ZeroVector, 0., Rebound, true);
		Early.Car.AngularVelocity += Turn;
		if (Closing(Early) > 1.e-9) Meet(Early, Turn, 1., Rebound, true);
		// Just after it.
		FPair Late = Start;
		Late.Car.AngularVelocity += Turn;
		FPair NoPush = Late, EndRate = Late;
		TestTrue(TEXT("the contact does not come back in the step"), Meet(Late, Turn, 1., Rebound, true) <= 1.e-6);
		if (Rebound == 0.) TestTrue(TEXT("this test sees a contact that comes back"), Meet(NoPush, Turn, 1., Rebound, false) > 1.);
		Meet(EndRate, FVector::ZeroVector, 0., Rebound, true);
		const double Jump = (FVector(Late.Sphere.Velocity) - FVector(Early.Sphere.Velocity)).Size();
		const double Former = (FVector(EndRate.Sphere.Velocity) - FVector(Early.Sphere.Velocity)).Size();
		AddInfo(FString::Printf(TEXT("Rebound %.1f approach %.0f cm/s: jump at the boundary %.4f cm/s, at the end-of-step rate %.4f"), Rebound, Speed0, Jump, Former));
		TestTrue(TEXT("the same contact on both sides of a step boundary leaves the sphere at the same speed"), Jump <= .01);
	}
	return true;
}
#endif
