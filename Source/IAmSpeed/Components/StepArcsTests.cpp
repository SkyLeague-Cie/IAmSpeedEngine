#if WITH_DEV_AUTOMATION_TESTS
#include "SpeedWheeledComponent.h"
#include "SpeedMovementComponent.h"
#include "IAmSpeed/SubBodies/Solid/SphereSubBody.h"
#include "IAmSpeed/SubBodies/Solid/BoxSubBody.h"
#include "IAmSpeed/World/Collision/BoxRestingSupport.h"
#include "Misc/AutomationTest.h"
#include "UObject/StrongObjectPtr.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedStepArcsTest,
	"IAmSpeed.PhysicalLaws.Integration.StepInTwoParts",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedStepArcsTest::RunTest(const FString& Parameters)
{
	constexpr float Step = 1.f / 120.f;
	const float FirstPart = Speed::FStepArcs::FirstSeconds(Step);
	TestTrue(TEXT("the two parts add up to the step"), FirstPart + (Step - FirstPart) == Step
		&& double(FirstPart) + double(Step - FirstPart) == double(Step));
	TestTrue(TEXT("the first part keeps its share"), FMath::IsNearlyEqual(double(FirstPart), Speed::FStepArcs::FirstPart * Step, 1.e-9));

	Speed::Analytic::FAnalyticWorldData Data;
	Speed::Analytic::FBoundedPlane Plane;
	Plane.SourceId = 1; Plane.SurfaceId = 2; Plane.FeatureId = 3; Plane.PrimitiveId = 4;
	Plane.HalfExtents = FVector2d(1000, 1000);
	Plane.BlockingChannels = MAX_uint64;
	Plane.bAuthorityEligible = true;
	Data.Planes.Add(Plane);
	if (!TestTrue(TEXT("floor"), Data.FinalizeAndValidate())) return false;
	Speed::FAnalyticStaticCollisionWorld Floor(Data);

	TStrongObjectPtr<USpeedWheeledComponent> Car(NewObject<USpeedWheeledComponent>());
	TStrongObjectPtr<UBoxSubBody> Box(NewObject<UBoxSubBody>());
	Car->SubBodies = { Box.Get() };
	Car->GravityZ = -650.f;
	Box->Initialize(Car.Get());
	Box->SetBoxExtent(FVector(60, 40, 20));
	Car->SetIsFrozen(false);
	const auto Place = [&](const FVector& Location, const FVector& Velocity, const FVector& Acceleration, const FVector& Turning = FVector::ZeroVector)
	{
		SKinematic State;
		State.Location = Location;
		State.Velocity = Velocity;
		State.Acceleration = Acceleration;
		State.AngularAcceleration = Turning;
		Car->EndStepArcs();
		Car->SetKinematicState(State);
		Car->UpdateSubBodiesKinematics();
	};
	const auto Advance = [&](const float Seconds)
	{
		Car->SetKinematicState(Car->GetKinematicState().Integrate(Seconds));
		Car->UpdateSubBodiesKinematics();
	};

	// A box that lies on the floor and slides, pushed forward. Its support cancels one constant push, so the step keeps one.
	const FVector Pushed(900, 0, -650);
	Car->SetStaticCollisionWorldForFrame(&Floor, Step);
	for (const double Rising : { 0., -1.e-15, 1.e-15, 1., 5. }) // to the last bit, and still pressed down at the end of the step
	{
		Place(FVector(0, 0, 20), FVector(1500, 0, Rising), Pushed);
		TestFalse(TEXT("no impact showed this contact to the box"), Box->HasPersistentGroundContact());
		TestFalse(TEXT("a sliding box keeps one acceleration"), Car->BeginStepArcs(Step, true));
		TestTrue(TEXT("nothing moved"), Car->GetPhysAcceleration() == Pushed && Car->GetPhysAngularAcceleration().IsZero());
	}
	double Previous = 0.;
	for (double Rising = 5.; Rising <= 12.; Rising += .05)
	{
		Place(FVector(0, 0, 20), FVector(1500, 0, Rising), Pushed);
		Car->BeginStepArcs(Step, true);
		const double Share = Car->VelocityArcs.Bulge.Size() / (Pushed.Size() * Step);
		TestTrue(TEXT("a box that leaves the floor a little faster takes part a little more"), Share >= Previous - 1.e-9 && Share <= Previous + .02);
		Previous = Share;
	}
	TestTrue(TEXT("a box that really leaves the floor takes part fully"), FMath::IsNearlyEqual(Previous, 1., 1.e-6));
	// The same box struck by the floor and bouncing: the forces decide alone, at any speed. In between they count little by little.
	TStrongObjectPtr<UBoxSubBody> Ground(NewObject<UBoxSubBody>());
	Ground->SetCollisionObjectType(ECC_WorldStatic);
	FPhysicalContactConstraint Impact;
	Impact.Normal = FVector::UpVector;
	Impact.ContactPoint = FVector(60, 0, 0);
	Impact.SourceSubBody = Box.Get();
	Impact.OtherComponent = Ground.Get();
	for (const double Rising : { 0., 20., 200. })
	{
		Place(FVector(0, 0, 20.01), FVector(1500, 0, Rising), Pushed);
		Car->RegisterPhysicalConstraint(Impact);
		TestTrue(TEXT("this test sees the impact"), Car->GetPhysicalConstraints().Num() == 1);
		TestFalse(TEXT("a box that bounces under its weight keeps one acceleration"), Car->BeginStepArcs(Step, true));
		Place(FVector(0, 0, 20.01), FVector(1500, 0, Rising), FVector(900, 0, 325));
		TestTrue(TEXT("one that is lifted takes part"), Car->BeginStepArcs(Step, true));
		TestTrue(TEXT("by half with half its weight"), FMath::IsNearlyEqual(Car->VelocityArcs.Bulge.Size(), .5 * FVector(900, 0, 325).Size() * Step, 1.e-6));
		Car->ClearPhysicalConstraints();
	}
	Place(FVector(0, 0, 20.01), FVector(1500, 0, 0), Pushed);
	TestTrue(TEXT("so does a box just above it"), Car->BeginStepArcs(Step, true));
	Car->SetStaticCollisionWorldForFrame(nullptr);
	Place(FVector(0, 0, 20), FVector(1500, 0, 0), Pushed);
	TestTrue(TEXT("this test sees a support that is not found"), Car->BeginStepArcs(Step, true));

	// In the air: whenever another body meets it, the car shows the velocities and the push that a step in one piece has there.
	const FVector Forward(500, 20, -30), Turning(3, -5, 2), Kick(-40, 6, 25), Spun(.2, -.1, .4);
	for (const double At : { 0., .05, .15, .2, .4, .7, 1. })
	{
		Place(FVector(0, 0, 400), Forward, Pushed, Turning);
		const SKinematic Opening = Car->GetKinematicState(), Alone = Opening.Integrate(float(At * Step));
		if (!TestTrue(TEXT("a car in the air takes part"), Car->BeginStepArcs(Step, true))) return false;
		const bool bFirst = At <= .2;
		if (bFirst) Advance(FMath::Min(float(At * Step), FirstPart));
		else
		{
			Advance(FirstPart);
			Car->TurnStepArcs(Step);
			Advance(float(At * Step) - FirstPart);
		}
		const SKinematic Inside = Car->GetKinematicState();
		if (At == .2) TestTrue(TEXT("this test sees what the parts add"), !Inside.Velocity.Equals(Alone.Velocity, 5.) && !Inside.AngularVelocity.Equals(Alone.AngularVelocity, .03));
		const auto Aside = Car->PutStepArcsAside(bFirst, At * Step, Step);
		TestTrue(TEXT("the other body reads the plain velocity"), Car->GetPhysCOMVelocity().Equals(Alone.Velocity, 1.e-3));
		TestTrue(TEXT("and the plain angular velocity"), Car->GetPhysAngularVelocity().Equals(Alone.AngularVelocity, 1.e-6));
		TestTrue(TEXT("and the push of the step"), Car->GetPhysAcceleration().Equals(Pushed, 1.e-6) && Car->GetPhysAngularAcceleration().Equals(Turning, 1.e-8));
		Car->PutStepArcsBack(Aside);
		TestTrue(TEXT("without a response nothing changes"), Car->GetPhysCOMVelocity().Equals(Inside.Velocity, 1.e-9)
			&& Car->GetPhysAngularVelocity().Equals(Inside.AngularVelocity, 1.e-12) && Car->GetPhysAcceleration() == Inside.Acceleration
			&& Car->GetPhysAngularAcceleration() == Inside.AngularAcceleration);

		// A response in between: the car ends the step with its own velocity plus what the response gave.
		const auto Struck = Car->PutStepArcsAside(bFirst, At * Step, Step);
		Car->SetPhysCOMVelocity(Car->GetPhysCOMVelocity() + Kick);
		Car->SetPhysAngularVelocity(Car->GetPhysAngularVelocity() + Spun);
		Car->PutStepArcsBack(Struck);
		if (bFirst)
		{
			Advance(FirstPart - FMath::Min(float(At * Step), FirstPart));
			Car->TurnStepArcs(Step);
			Advance(Step - FirstPart);
		}
		else Advance(Step - float(At * Step));
		Car->EndStepArcs();
		const SKinematic Whole = Opening.Integrate(Step);
		TestTrue(TEXT("the response is all that changed the end of the step"), Car->GetPhysCOMVelocity().Equals(Whole.Velocity + Kick, 1.e-3)
			&& Car->GetPhysAngularVelocity().Equals(Whole.AngularVelocity + Spun, 1.e-6));

		// A response that puts the push into the velocity clears it, and it stays cleared.
		Place(FVector(0, 0, 400), Forward, Pushed, Turning);
		Car->BeginStepArcs(Step, true);
		const auto Cleared = Car->PutStepArcsAside(true, 0., Step);
		Car->SetPhysAcceleration(FVector::ZeroVector);
		Car->PutStepArcsBack(Cleared);
		TestTrue(TEXT("a cleared push does not come back"), Car->GetPhysAcceleration().IsZero() && !Car->GetPhysAngularAcceleration().IsZero());
	}

	// Wheels on a sphere they let through: only their push counts from the start of the step, and the turn as in free flight.
	const FVector Weight(0, 0, -650), OffSphere(0, 40, 2000), Start(0, 0, 400), Rolling(1, 0, 0);
	for (const double Part : { 0., .01, .5, 1. })
	{
		const FVector Push = Part * OffSphere, Turn(200. - 60. * Part, 0, 0);
		Place(Start, Forward, Weight + Push, Turn);
		Car->SetPhysAngularVelocity(Rolling);
		Car->PushOffSpheres.Emplace();
		Car->PushOffSpheres->Acceleration = Push;
		Car->PushOffSpheres->SpinAcceleration = FVector(-60. * Part, 0, 0);
		if (!TestTrue(TEXT("a car on a sphere takes part"), Car->BeginStepArcs(Step, true, true))) return false;
		TestFalse(TEXT("the push of one step is used once"), Car->PushOffSpheres.IsSet());
		Advance(FirstPart);
		Car->TurnStepArcs(Step);
		Advance(Step - FirstPart);
		Car->EndStepArcs();
		const FVector Plain = Start + Forward * Step + .5 * Step * Step * (Weight + Push), Early = .5 * Step * Step * Push;
		TestTrue(TEXT("it ends the step with the velocity of a step in one piece"), Car->GetPhysCOMVelocity().Equals(Forward + (Weight + Push) * Step, 1.e-3));
		TestTrue(TEXT("the push of the wheels moved it for the whole step, its weight as before"), Car->GetKinematicState().Location.Equals(Plain + Early, 1.e-3));
		const FVector End = Rolling + Turn * Step;
		TestTrue(TEXT("its spin is the one of a step in one piece"), Car->GetPhysAngularVelocity().Equals(End, 1.e-5));
		TestTrue(TEXT("and it turned at that rate for the whole step"), Car->GetKinematicState().Rotation.AngularDistance(FQuat(FVector::ForwardVector, End.X * Step)) < 1.e-4);
	}
	// When these wheels push again at a new velocity, what the others gave the car stays. No wheel is left here to push.
	Place(Start, Forward, Weight + OffSphere, Turning);
	Car->PushOffSpheres.Emplace();
	Car->PushOffSpheres->Acceleration = OffSphere;
	Car->PushOffSpheres->SpinAcceleration = .5 * Turning;
	Car->RenewPushOffSpheres();
	TestTrue(TEXT("only the former push is taken back"), Car->GetPhysAcceleration().Equals(Weight, 1.e-9) && Car->GetPhysAngularAcceleration().Equals(.5 * Turning, 1.e-12));
	TestTrue(TEXT("and the step knows the new one"), Car->PushOffSpheres.IsSet() && Car->PushOffSpheres->Acceleration.IsZero() && Car->PushOffSpheres->SpinAcceleration.IsZero());
	Car->PushOffSpheres->Acceleration = OffSphere;
	Car->ForgetPushOffSpheres();
	TestFalse(TEXT("a push taken back in its own step moves nothing"), Car->BeginStepArcs(Step, true, true));
	// The caller takes back what the contacts of the wheels gave. Of a wheel near its sphere, without a contact, it knows nothing.
	Place(Start, Forward, Weight + OffSphere, Turning);
	Car->PushOffSpheres.Emplace();
	Car->PushOffSpheres->Acceleration = OffSphere;
	Car->PushOffSpheres->Near = .25 * OffSphere;
	Car->PushOffSpheres->NearSpin = .5 * Turning;
	TestTrue(TEXT("a car that sets its own turn can add the one of such a wheel"), Car->GetSpinAccelerationOffNearbySpheres() == .5 * Turning);
	Car->ForgetPushOffSpheres();
	TestTrue(TEXT("and nothing without it"), Car->GetSpinAccelerationOffNearbySpheres().IsZero());
	TestTrue(TEXT("the push of a wheel near its sphere goes with it"), !Car->PushOffSpheres.IsSet()
		&& Car->GetPhysAcceleration().Equals(Weight + .75 * OffSphere, 1.e-9) && Car->GetPhysAngularAcceleration().Equals(.5 * Turning, 1.e-12));
	Place(Start, Forward, Weight, .5 * Turning);
	Car->RenewPushOffSpheres();
	TestTrue(TEXT("without such a push nothing changes"), Car->GetPhysAcceleration().Equals(Weight, 1.e-9));
	// At the speed limit, which refuses this push: the car moves by it in this step, but no further than at the velocity before the limit.
	const double Limit = Car->GetPhysMaxSpeed();
	const FVector Refused(2000, 0, 0);
	Place(Start, FVector(Limit, 0, 0), FVector::ZeroVector);
	Car->PushOffSpheres.Emplace();
	Car->PushOffSpheres->Acceleration = Refused;
	TestTrue(TEXT("a car at its speed limit takes part"), Car->BeginStepArcs(Step, true, true));
	Advance(FirstPart);
	Car->TurnStepArcs(Step);
	Advance(Step - FirstPart);
	Car->EndStepArcs();
	const double Further = Car->GetKinematicState().Location.X - Limit * Step;
	TestTrue(TEXT("it moves by half of the push that the limit refuses"), FMath::IsNearlyEqual(Further, .5 * Refused.X * Step * Step, 2.e-3));
	TestTrue(TEXT("and ends the step at its limit"), FMath::IsNearlyEqual(Car->GetPhysCOMVelocity().Size(), Limit, 1.e-2));
	Place(Start, Forward, Weight + OffSphere, Turning);
	TestFalse(TEXT("without a wheel on such a sphere the step keeps one acceleration"), Car->BeginStepArcs(Step, true, true));
	TestTrue(TEXT("and nothing moved"), Car->GetPhysAcceleration() == Weight + OffSphere && Car->GetPhysAngularAcceleration() == Turning);
	Car->SetStaticCollisionWorldForFrame(&Floor, Step);
	Place(FVector(0, 0, 20), FVector(1500, 0, 0), Pushed);
	Car->PushOffSpheres.Emplace();
	Car->PushOffSpheres->Acceleration = Weight;
	TestFalse(TEXT("a sphere that presses a car on the floor does not move it"), Car->BeginStepArcs(Step, true, true));
	Car->SetStaticCollisionWorldForFrame(nullptr);
	// A support that all the forces of the car leave, while the sphere alone presses the car against it.
	const FVector Arm = Impact.ContactPoint - FVector(0, 0, 20.01), Presses(0, 0, -300), Tips(0, 2, 0);
	Previous = 0.;
	for (double Lift = 0.; Lift <= 2400.; Lift += 10.)
	{
		Place(FVector(0, 0, 20.01), FVector(1500, 0, 0), FVector(0, 0, Lift), Tips);
		Car->RegisterPhysicalConstraint(Impact);
		Car->PushOffSpheres.Emplace();
		Car->PushOffSpheres->Acceleration = Presses;
		Car->PushOffSpheres->SpinAcceleration = Tips;
		const bool bTakesPart = Car->BeginStepArcs(Step, true, true);
		Car->ClearPhysicalConstraints();
		const double AtSupport = (Car->GetPhysAcceleration() + FVector::CrossProduct(Car->GetPhysAngularAcceleration(), Arm)).Z;
		TestTrue(TEXT("the first part never sends the car back to its support"), !bTakesPart || AtSupport >= -1.e-6);
		const double Share = bTakesPart ? Car->VelocityArcs.Bulge.Size() / (Presses.Size() * Step) : 0.;
		TestTrue(TEXT("a car that leaves it faster takes part a little more"), Share >= Previous - 1.e-9 && Share <= Previous + .01);
		Previous = Share;
	}
	TestTrue(TEXT("and fully in the end"), FMath::IsNearlyEqual(Previous, 1., 1.e-6));
	Car->EndStepArcs();
	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedSphereStepArcsTest,
	"IAmSpeed.PhysicalLaws.StepArcs.SphereKeepsItsDistanceToACar",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSphereStepArcsTest::RunTest(const FString& Parameters)
{
	constexpr float Step = 1.f / 120.f;
	const float FirstPart = Speed::FStepArcs::FirstSeconds(Step);
	const FVector Fall(0, 0, -600);
	TStrongObjectPtr<USpeedMovementComponent> Ball(NewObject<USpeedMovementComponent>());
	TStrongObjectPtr<USphereSubBody> Sphere(NewObject<USphereSubBody>());
	Ball->SetSubBodies(TArray<USSubBody*>{ Sphere.Get() }); // as a ball does: the list of solid bodies stays empty
	Ball->PhysMass = 10.f;
	Ball->PhysMaxSpeed = 1000.f;
	Sphere->Initialize(Ball.Get());
	Ball->SetIsFrozen(false);
	const auto Place = [&](const FVector& Velocity)
	{
		Ball->EndSphereStepArcs();
		SKinematic State;
		State.Location = FVector(0, 0, 500);
		State.Velocity = Velocity;
		State.Acceleration = Fall;
		Ball->SetKinematicState(State);
		Ball->UpdateSubBodiesKinematics();
	};
	const auto Advance = [&](const float Seconds)
	{
		Ball->SetKinematicState(Ball->GetKinematicState().Integrate(Seconds));
		Ball->SetPhysCOMVelocity(Ball->GetPhysCOMVelocity());
	};

	// The second speed meets the limit exactly at the end of the step.
	for (const FVector& Opening : { FVector(300, -20, 100), FVector(0, 0, -995) })
	{
		Place(Opening);
		if (!TestTrue(TEXT("a sphere in the air takes part"), Ball->BeginSphereStepArcs(Step))) return false;
		Advance(FirstPart);
		Ball->TurnSphereStepArcs();
		Advance(Step - FirstPart);
		Ball->EndSphereStepArcs();
		const FVector End = Opening + Fall * Step;
		TestTrue(TEXT("it ends the step with the velocity of a step in one piece"), Ball->GetPhysCOMVelocity().Equals(End, 1.e-3));
		TestTrue(TEXT("and has moved at that velocity, as a car does"), Ball->GetPhysCOM().Equals(FVector(0, 0, 500) + End * Step, 1.e-3));
		TestTrue(TEXT("what reads the step afterwards sees its force"), Ball->GetPhysAcceleration().Equals(Fall, 1.e-6));
	}

	// A contact at any time: the response reads the plain motion, and the rest of the step keeps it.
	for (const double At : { 0., .1, .2, .5, .9 })
	{
		const FVector Opening(300, -20, 100);
		Place(Opening);
		Ball->BeginSphereStepArcs(Step);
		const bool bFirst = At <= .2;
		if (bFirst) Advance(FMath::Min(float(At * Step), FirstPart));
		else
		{
			Advance(FirstPart);
			Ball->TurnSphereStepArcs();
			Advance(float(At * Step) - FirstPart);
		}
		Ball->LeaveSphereStepArcs(bFirst, At * Step, Step);
		TestTrue(TEXT("a contact reads the plain velocity and the plain force"), Ball->GetPhysCOMVelocity().Equals(Opening + Fall * (At * Step), 1.e-3)
			&& Ball->GetPhysAcceleration().Equals(Fall, 1.e-6));
		if (bFirst)
		{
			Advance(FirstPart - FMath::Min(float(At * Step), FirstPart));
			Ball->TurnSphereStepArcs();
			Advance(Step - FirstPart);
		}
		else Advance(Step - float(At * Step));
		Ball->EndSphereStepArcs();
		TestTrue(TEXT("and the step ends with the plain velocity"), Ball->GetPhysCOMVelocity().Equals(Opening + Fall * Step, 1.e-3));
	}

	SHitResult Touch;
	Touch.bBlockingHit = true;
	Sphere->SetFutureHit(Touch);
	Sphere->AcceptHit();
	Place(FVector(300, 0, 0));
	TestTrue(TEXT("a replay without the last contact makes the same choice"), Sphere->HasHit() && Ball->BeginSphereStepArcs(Step));
	Ball->EndSphereStepArcs();
	Ball->SetPhysAcceleration(FVector::ZeroVector);
	TestFalse(TEXT("a sphere without acceleration keeps one part"), Ball->BeginSphereStepArcs(Step));
	return !HasAnyErrors();
}
#endif
