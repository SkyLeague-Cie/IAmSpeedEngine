#if WITH_DEV_AUTOMATION_TESTS
#include "IBoxSweeper.h"
#include "ISphereSweeper.h"
#include "SweepTOISelection.h"
#include <limits>
#include "HAL/IConsoleManager.h"
#include "IAmSpeed/SubBodies/Solid/BoxSubBody.h"
#include "IAmSpeed/SubBodies/Solid/CarBallContactImpulse.h"
#include "IAmSpeed/SubBodies/Solid/SphereSubBody.h"
#include "IAmSpeed/SubBodies/Solid/SWheelSubBody.h"
#include "Misc/AutomationTest.h"
#include "Misc/ScopeExit.h"
#include "IAmSpeed/Components/SpeedWheeledComponent.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	// Plain C++ fixtures exercise the real sweeper implementations without a
	// world, solver or UObject subclass. Only partner selection is supplied here.
	template <typename TSweeper>
	class TCandidateFixture final : public TSweeper
	{
	public:
		SKinematic State;
		TArray<TWeakObjectPtr<UBoxSubBody>> Boxes;
		TArray<TWeakObjectPtr<USphereSubBody>> Spheres;
		TArray<TWeakObjectPtr<USWheelSubBody>> Wheels;
		TSet<const UPrimitiveComponent*> Ignored;
		const UPrimitiveComponent* Skipped = nullptr;
		FCollisionResponseParams Responses;

		bool Run(int32 Kind, SHitResult& Hit, float& TOI, float Delta = 1.0f / 300.0f)
		{
			if (Kind == 0) return this->SweepVsBoxes(nullptr, Hit, Delta, TOI);
			if (Kind == 1) return this->SweepVsSpheres(nullptr, Hit, Delta, TOI);
			return this->SweepVsWheels(nullptr, Hit, Delta, TOI);
		}
		bool InternalSweep(UWorld*, const FVector&, const FVector&, SHitResult&, const float&) override { return false; }
		const SKinematic& GetKinematicState() const override { return State; }
		FCollisionShape GetCollisionShape(float = 0.0f) const override { return FCollisionShape(); }
		ECollisionChannel GetCollisionChannel() const override { return ECC_WorldDynamic; }
		const FCollisionResponseParams& GetResponseParams() const override { return Responses; }
		FCollisionQueryParams BuildTraceParams() const override { return FCollisionQueryParams(); }
		const TArray<TWeakObjectPtr<UBoxSubBody>>& GetExternalBoxSubBodies() const override { return Boxes; }
		const TArray<TWeakObjectPtr<USphereSubBody>>& GetExternalSphereSubBodies() const override { return Spheres; }
		const TArray<TWeakObjectPtr<USWheelSubBody>>& GetExternalWheelSubBodies() const override { return Wheels; }
		bool ComponentHasBeenIgnored(const UPrimitiveComponent& Other) const override { return Ignored.Contains(&Other); }
		// Each fixture overrides the relevant shape's hooks; no runtime type check.
		float GetRadiusWithMargin() const { return 10.0f; }
		FVector GetBoxExtent() const { return FVector(10.0); }
		bool ShouldSkipBoxSweep(const UBoxSubBody& Other) const { return Skipped == &Other; }
		bool ShouldSkipSphereSweep(const USphereSubBody& Other) const { return Skipped == &Other; }
	};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedSweeperCandidatesTest,
	"IAmSpeed.ContactDetection.SweeperCandidates",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedSweeperCandidatesTest::RunTest(const FString& Parameters)
{
	TStrongObjectPtr<UBoxSubBody> BoxA(NewObject<UBoxSubBody>()), BoxB(NewObject<UBoxSubBody>());
	TStrongObjectPtr<USphereSubBody> SphereA(NewObject<USphereSubBody>()), SphereB(NewObject<USphereSubBody>());
	TStrongObjectPtr<USWheelSubBody> WheelA(NewObject<USWheelSubBody>()), WheelB(NewObject<USWheelSubBody>());
	SKinematic PartnerState;
	PartnerState.Location = FVector(15.0, 0.0, 0.0);
	for (USSubBody* Body : { static_cast<USSubBody*>(BoxA.Get()), static_cast<USSubBody*>(BoxB.Get()),
		static_cast<USSubBody*>(SphereA.Get()), static_cast<USSubBody*>(SphereB.Get()),
		static_cast<USSubBody*>(WheelA.Get()), static_cast<USSubBody*>(WheelB.Get()) })
	{
		Body->SetKinematicState(PartnerState);
	}
	TCandidateFixture<ISphereSweeper> SphereFixture;
	TCandidateFixture<IBoxSweeper> BoxFixture;
	const auto Check = [this](auto& Fixture, auto& List, auto* A, auto* B,
		int32 Kind, bool bPreservesMiss, bool bHasSkipHook)
	{
		SHitResult Hit;
		float TOI = -1;
		TestFalse(TEXT("empty partner list misses"), Fixture.Run(Kind, Hit, TOI));
		List.AddDefaulted(); // Invalid weak entry before two equal-time candidates.
		List.Add(A);
		List.Add(B);
		TestTrue(TEXT("valid candidates still hit after invalid entry"), Fixture.Run(Kind, Hit, TOI));
		TestTrue(TEXT("first equal-time partner wins"), Hit.Component.Get() == A && Hit.SubBody.Get() == A);
		TestEqual(TEXT("initial overlap remains at time zero"), TOI, 0.0f);
		List.Swap(1, 2);
		TestTrue(TEXT("reordered candidates still hit"), Fixture.Run(Kind, Hit, TOI));
		TestTrue(TEXT("tie arbitration follows caller order"), Hit.Component.Get() == B);
		Fixture.Ignored.Add(B);
		TestTrue(TEXT("ignored first candidate leaves second eligible"), Fixture.Run(Kind, Hit, TOI));
		TestTrue(TEXT("ignored candidate cannot win"), Hit.Component.Get() == A);
		Fixture.Ignored.Add(A);
		Hit.FrameTag = 99;
		TestFalse(TEXT("all ignored partners miss"), Fixture.Run(Kind, Hit, TOI));
		TestEqual(TEXT("each sweep retains its existing miss-output contract"), Hit.FrameTag, bPreservesMiss ? 99u : 0u);
		Fixture.Ignored.Reset();
		if (bHasSkipHook)
		{
			Fixture.Skipped = B;
			TestTrue(TEXT("virtual skip hook leaves second eligible"), Fixture.Run(Kind, Hit, TOI));
			TestTrue(TEXT("virtual skip hook excludes first partner"), Hit.Component.Get() == A);
			Fixture.Skipped = nullptr;
		}
		// Lifetime state is checked afresh on the next sweep, never memoized.
		B->MarkAsGarbage();
		TestTrue(TEXT("garbage partner is skipped on a later sweep"), Fixture.Run(Kind, Hit, TOI));
		TestTrue(TEXT("live partner wins after lifetime invalidation"), Hit.Component.Get() == A);
		B->ClearGarbage();
		List.Reset();
	};
	Check(SphereFixture, SphereFixture.Boxes, BoxA.Get(), BoxB.Get(), 0, false, true);
	Check(SphereFixture, SphereFixture.Spheres, SphereA.Get(), SphereB.Get(), 1, false, false);
	Check(SphereFixture, SphereFixture.Wheels, WheelA.Get(), WheelB.Get(), 2, false, false);
	Check(BoxFixture, BoxFixture.Boxes, BoxA.Get(), BoxB.Get(), 0, true, false);
	Check(BoxFixture, BoxFixture.Spheres, SphereA.Get(), SphereB.Get(), 1, false, true);
	Check(BoxFixture, BoxFixture.Wheels, WheelA.Get(), WheelB.Get(), 2, false, false);

	// The pair kernel accepts the closed frame endpoint. The sweeper must
	// retain its payload and first-partner priority at that same endpoint.
	{
		TCandidateFixture<ISphereSweeper> Endpoint;
		Endpoint.State.Velocity = FVector(1.0, 0.0, 0.0);
		SphereA->SetRadiusForConfiguration(.99f);
		SphereB->SetRadiusForConfiguration(.99f);
		SKinematic AtEndpoint;
		AtEndpoint.Location = FVector(12.0, 0.0, 0.0);
		SphereA->SetKinematicState(AtEndpoint);
		SphereB->SetKinematicState(AtEndpoint);
		Endpoint.Spheres = { SphereA.Get(), SphereB.Get() };
		SHitResult Hit;
		float TOI = -1.0f;
		TestTrue(TEXT("sphere pair contact at frame endpoint is retained"), Endpoint.Run(1, Hit, TOI, 1.0f));
		TestEqual(TEXT("closed endpoint remains exact"), TOI, 1.0f);
		TestTrue(TEXT("first endpoint partner supplies the payload"), Hit.SubBody.Get() == SphereA.Get());
		Endpoint.Spheres.Swap(0, 1);
		TestTrue(TEXT("reordered endpoint pair still hits"), Endpoint.Run(1, Hit, TOI, 1.0f));
		TestTrue(TEXT("equal endpoint keeps caller order"), Hit.SubBody.Get() == SphereB.Get());
		AtEndpoint.Location.X = 11.5;
		SphereA->SetKinematicState(AtEndpoint);
		TestTrue(TEXT("earlier contact replaces first endpoint"), Endpoint.Run(1, Hit, TOI, 1.0f));
		TestEqual(TEXT("strictly earlier pair wins"), TOI, .5f);
		TestTrue(TEXT("earlier pair supplies its own payload"), Hit.SubBody.Get() == SphereA.Get());
	}

	// Shared member/component arbitration: the unselected initial horizon is
	// not a prior hit. Once selected, ties retain the first candidate.
	TestTrue(TEXT("first horizon candidate is eligible"), Speed::ShouldSelectSweepTOI(1.f, 1.f, false));
	TestFalse(TEXT("selected horizon tie retains earlier candidate"), Speed::ShouldSelectSweepTOI(1.f, 1.f, true));
	TestTrue(TEXT("strictly earlier candidate is eligible"), Speed::ShouldSelectSweepTOI(.5f, 1.f, true));
	TestFalse(TEXT("equal interior tie retains earlier candidate"), Speed::ShouldSelectSweepTOI(.5f, .5f, true));
	TestFalse(TEXT("later candidate cannot replace selection"), Speed::ShouldSelectSweepTOI(1.f, .5f, true));
	TestFalse(TEXT("candidate beyond initial horizon is ineligible"), Speed::ShouldSelectSweepTOI(2.f, 1.f, false));
	TestFalse(TEXT("unordered candidate cannot supply hit payload"), Speed::ShouldSelectSweepTOI(std::numeric_limits<float>::quiet_NaN(), 1.f, false));

	// Real UBox peers: a consumed asymmetric contact must be excluded before
	// minimum-TOI selection, leaving a different later collision discoverable.
	{
		constexpr float Delta = 1.0f / 300.0f;
		TStrongObjectPtr<USpeedWheeledComponent> OwnerA(NewObject<USpeedWheeledComponent>());
		TStrongObjectPtr<USpeedWheeledComponent> OwnerB(NewObject<USpeedWheeledComponent>());
		TStrongObjectPtr<USpeedWheeledComponent> OwnerC(NewObject<USpeedWheeledComponent>());
		TStrongObjectPtr<UBoxSubBody> Sweeper(NewObject<UBoxSubBody>());
		TStrongObjectPtr<UBoxSubBody> ConsumedPeer(NewObject<UBoxSubBody>());
		TStrongObjectPtr<UBoxSubBody> LaterPeer(NewObject<UBoxSubBody>());
		Sweeper->Initialize(OwnerA.Get());
		ConsumedPeer->Initialize(OwnerB.Get());
		LaterPeer->Initialize(OwnerC.Get());
		for (UBoxSubBody* Box : { Sweeper.Get(), ConsumedPeer.Get(), LaterPeer.Get() })
			Box->SetBoxExtent(FVector(10.0));
		SKinematic Moving, Overlap, Later;
		Moving.Velocity = FVector(6000.0, 0.0, 0.0);
		Overlap.Location = FVector(15.0, 0.0, 0.0);
		Later.Location = FVector(30.0, 0.0, 0.0);
		Sweeper->SetKinematicState(Moving);
		ConsumedPeer->SetKinematicState(Overlap);
		LaterPeer->SetKinematicState(Later);
		const TArray<USSubBody*> Partners = { ConsumedPeer.Get(), LaterPeer.Get() };
		Sweeper->AddExternalSubBodies(Partners);
		TestEqual(TEXT("real distinct parents admit both box partners"), Sweeper->GetExternalBoxSubBodies().Num(), 2);
		ConsumedPeer->IgnoredComponents.AddUnique(Sweeper.Get());
		TestFalse(TEXT("asymmetric exclusion is not locally mirrored"), Sweeper->ComponentHasBeenIgnored(*ConsumedPeer));
		TestTrue(TEXT("peer holds the real reverse exclusion"), ConsumedPeer->ComponentHasBeenIgnored(*Sweeper));
		SHitResult Pending;
		Pending.Component = LaterPeer.Get(); Pending.SubBody = LaterPeer.Get();
		Pending.FrameTag = 713; Pending.bBlockingHit = true; Pending.TOI = .002f;
		ConsumedPeer->SetFutureHit(Pending);
		SHitResult Current = Pending; Current.FrameTag = 714;
		ConsumedPeer->SetHit(Current);
		const auto ReverseIgnoredBefore = ConsumedPeer->IgnoredComponents;
		const auto LocalIgnoredBefore = Sweeper->IgnoredComponents;
		SHitResult Hit;
		float TOI = -1;
		TestTrue(TEXT("reverse-excluded zero-TOI box leaves a later collision"), Sweeper->SweepVsBoxes(nullptr, Hit, Delta, TOI));
		TestTrue(TEXT("third real box wins before minimum selection"), Hit.Component.Get() == LaterPeer.Get() && Hit.SubBody.Get() == LaterPeer.Get());
		TestTrue(TEXT("later real collision occurs strictly inside the frame"), TOI > 0.0f && TOI < Delta);
		TestTrue(TEXT("filter does not consume unrelated peer future hit"),
			ConsumedPeer->GetFutureHit().Component.Get() == LaterPeer.Get() &&
			ConsumedPeer->GetFutureHit().SubBody.Get() == LaterPeer.Get() &&
			ConsumedPeer->GetFutureHit().FrameTag == 713 && ConsumedPeer->GetFutureHit().TOI == .002f);
		TestTrue(TEXT("filter preserves unrelated peer current hit"),
			ConsumedPeer->GetHit().Component.Get() == LaterPeer.Get() &&
			ConsumedPeer->GetHit().SubBody.Get() == LaterPeer.Get() &&
			ConsumedPeer->GetHit().FrameTag == 714 && ConsumedPeer->GetHit().TOI == .002f);
		TestTrue(TEXT("sweep preserves both directional ignored lists"),
			ConsumedPeer->IgnoredComponents == ReverseIgnoredBefore && Sweeper->IgnoredComponents == LocalIgnoredBefore);
		Sweeper->RemoveExternalSubBodies({ LaterPeer.Get() });
		Hit.FrameTag = 99;
		TestFalse(TEXT("only reverse-excluded real peer misses"), Sweeper->SweepVsBoxes(nullptr, Hit, Delta, TOI));
		TestEqual(TEXT("reverse-exclusion miss preserves the box output contract"), Hit.FrameTag, 99u);
		ConsumedPeer->ResetForFrame(Delta);
		TestFalse(TEXT("real frame reset retires reverse exclusion"), ConsumedPeer->ComponentHasBeenIgnored(*Sweeper));
		TestTrue(TEXT("reset peer is eligible again in the following frame"), Sweeper->SweepVsBoxes(nullptr, Hit, Delta, TOI));
		TestTrue(TEXT("reset peer is the selected real box"), Hit.Component.Get() == ConsumedPeer.Get());
		TestEqual(TEXT("reset overlap retains exact zero TOI"), TOI, 0.0f);
	}

	// At 120 Hz, a sphere-side sweep must see the box resolver's directional
	// exclusion before an already consumed overlap can hide a later hit.
	{
		constexpr float Delta = 1.0f / 120.0f;
		TStrongObjectPtr<USpeedWheeledComponent> SphereOwner(NewObject<USpeedWheeledComponent>());
		TStrongObjectPtr<USpeedWheeledComponent> EarlyOwner(NewObject<USpeedWheeledComponent>());
		TStrongObjectPtr<USpeedWheeledComponent> LaterOwner(NewObject<USpeedWheeledComponent>());
		TStrongObjectPtr<USphereSubBody> Sphere(NewObject<USphereSubBody>());
		TStrongObjectPtr<UBoxSubBody> EarlyBox(NewObject<UBoxSubBody>());
		TStrongObjectPtr<UBoxSubBody> LaterBox(NewObject<UBoxSubBody>());
		Sphere->Initialize(SphereOwner.Get());
		EarlyBox->Initialize(EarlyOwner.Get());
		LaterBox->Initialize(LaterOwner.Get());
		Sphere->SetMobility(EComponentMobility::Movable);
		Sphere->SetRadiusForConfiguration(9.99f);
		EarlyBox->SetBoxExtent(FVector(10.0));
		LaterBox->SetBoxExtent(FVector(10.0));

		SKinematic Moving, Early, Later;
		Moving.Velocity = FVector(6000.0, 0.0, 0.0);
		Early.Location = FVector(15.0, 0.0, 0.0);
		Later.Location = FVector(40.0, 0.0, 0.0);
		Sphere->SetKinematicState(Moving);
		EarlyBox->SetKinematicState(Early);
		LaterBox->SetKinematicState(Later);
		Sphere->AddExternalSubBodies({ EarlyBox.Get(), LaterBox.Get() });

		SHitResult Hit;
		float TOI = -1.0f;
		TestTrue(TEXT("initial sphere-box overlap is detected"), Sphere->SweepVsBoxes(nullptr, Hit, Delta, TOI));
		TestTrue(TEXT("the early box wins before either pair is consumed"),
			Hit.SubBody.Get() == EarlyBox.Get());
		TestEqual(TEXT("initial overlap occurs at zero TOI"), TOI, 0.0f);

		SHitResult ConsumedHit;
		ConsumedHit.Component = Sphere.Get();
		ConsumedHit.SubBody = Sphere.Get();
		ConsumedHit.bBlockingHit = true;
		EarlyBox->SetFutureHit(ConsumedHit);
		EarlyBox->AcceptHit();
		TestTrue(TEXT("box acceptance consumes the sphere for this frame"), EarlyBox->ComponentHasBeenIgnored(*Sphere));
		TestFalse(TEXT("box acceptance leaves the sphere's local exclusion asymmetric"),
			Sphere->ComponentHasBeenIgnored(*EarlyBox));

		TestTrue(TEXT("an independent later box remains visible"), Sphere->SweepVsBoxes(nullptr, Hit, Delta, TOI));
		TestTrue(TEXT("the sphere sweep skips the reverse-ignored overlap"),
			Hit.SubBody.Get() == LaterBox.Get());
		TestTrue(TEXT("the later contact is strictly within the 120 Hz step"), TOI > 0.0f && TOI < Delta);

		Sphere->RemoveExternalSubBodies({ LaterBox.Get() });
		TestFalse(TEXT("the consumed pair alone does not publish a sweep hit"),
			Sphere->SweepVsBoxes(nullptr, Hit, Delta, TOI));
		EarlyBox->ResetForFrame(Delta);
		TestTrue(TEXT("the consumed overlap is eligible again in the following frame"),
			Sphere->SweepVsBoxes(nullptr, Hit, Delta, TOI));
		TestTrue(TEXT("the sphere sees the early box after the reset"),
			Hit.SubBody.Get() == EarlyBox.Get());
		TestEqual(TEXT("frame reset restores the exact zero-TOI contact"), TOI, 0.0f);
	}

	// A ball already inside the contact gap of a car hitbox touches where it is. Its distance, measured again with the radius raised by
	// that gap, is zero up to a rounding: two starts one rounding apart must give the same kind of hit, from both sweeps.
	{
		constexpr float Delta = 1.0f / 120.0f;
		constexpr double Rounding = 4.e-6;
		IConsoleVariable* GapCm = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.Collision.CarBallContactGapCm"));
		if (!TestNotNull(TEXT("the setting of the gap exists"), GapCm)) return false;
		const float PreviousGap = GapCm->GetFloat();
		ON_SCOPE_EXIT { GapCm->Set(PreviousGap, ECVF_SetByCode); };
		GapCm->Set(1.9f, ECVF_SetByCode);

		TStrongObjectPtr<USpeedWheeledComponent> BallOwner(NewObject<USpeedWheeledComponent>());
		TStrongObjectPtr<USpeedWheeledComponent> CarOwner(NewObject<USpeedWheeledComponent>());
		TStrongObjectPtr<USphereSubBody> Ball(NewObject<USphereSubBody>());
		TStrongObjectPtr<UBoxSubBody> Hitbox(NewObject<UBoxSubBody>());
		Ball->Initialize(BallOwner.Get());
		Hitbox->Initialize(CarOwner.Get());
		Ball->SetMobility(EComponentMobility::Movable);
		Ball->SetRadiusForConfiguration(91.25f);
		Ball->SetProductionNonpenetratingBoxContacts(true);
		Hitbox->SetBoxExtent(FVector(60.0, 42.0, 18.0));
		Hitbox->SetProductionNonpenetratingSphereContacts(true);
		Ball->AddExternalSubBodies({ Hitbox.Get() });
		Hitbox->AddExternalSubBodies({ Ball.Get() });

		FRandomStream Random(310127);
		SKinematic Car, Falling;
		FVector Local = FVector::ZeroVector;
		const auto PlaceBall = [&](const double Above)
		{
			const double Height = Hitbox->MakeBox().Extent().Z + double(Ball->MakeSphere().Radius) + Above;
			Falling.Location = Car.Location + Car.Rotation.RotateVector(Local + Height * FVector::UpVector);
			Falling.Velocity = -100.0 * Car.Rotation.GetUpVector();
			Ball->SetKinematicState(Falling);
		};
		const auto Sweep = [&](const bool bFromBall, SHitResult& Hit)
		{
			float TOI = -1.0f;
			return bFromBall ? Ball->SweepVsBoxes(nullptr, Hit, Delta, TOI) : Hitbox->SweepVsSpheres(nullptr, Hit, Delta, TOI);
		};
		constexpr int32 Samples = 1000;
		int32 BelowZero = 0;
		for (int32 Sample = 0; Sample < Samples; ++Sample)
		{
			Car.Location = FVector(Random.FRandRange(-3000.f, 3000.f), Random.FRandRange(-4000.f, 4000.f), Random.FRandRange(50.f, 1500.f));
			Car.Rotation = FRotator(Random.FRandRange(-80.f, 80.f), Random.FRandRange(-180.f, 180.f), Random.FRandRange(-180.f, 180.f)).Quaternion();
			Hitbox->SetKinematicState(Car);
			Local = FVector(Random.FRandRange(-50.f, 50.f), Random.FRandRange(-35.f, 35.f), 0.0);
			// At 100 cm/s the ball is inside the gap up to 1.07 cm away.
			const double Above = Random.FRandRange(0.05f, 1.0f);
			for (const double Shift : { 0.0, Rounding })
			{
				PlaceBall(Above + Shift);
				for (const bool bFromBall : { true, false })
				{
					SHitResult Hit;
					if (!TestTrue(TEXT("a ball inside the gap touches"), Sweep(bFromBall, Hit)) ||
						!TestTrue(TEXT("it touches at once"), Hit.TOI < 1.e-5f) ||
						!TestFalse(TEXT("it never starts inside the box"), Hit.bStartPenetrating) ||
						!TestTrue(TEXT("it has no depth"), Hit.PenetrationDepth == 0.0f)) return false;
				}
				// The same pair without the sweeps, to know what the rounding alone says.
				const SSBox Shape = Hitbox->MakeBox();
				SSphere Raised = Ball->MakeSphere();
				Raised.Radius += Speed::CarBallContact::ContactGapCm(Raised, Shape, CarOwner.Get(), false);
				SHitResult Alone;
				if (Shape.TryIntersectNextFrame(Raised, Delta, 8, Alone) && Alone.bStartPenetrating) ++BelowZero;
			}
		}
		TestTrue(TEXT("these starts hold both signs of the rounding, so a sweep that kept it would have failed"),
			BelowZero > Samples / 5 && BelowZero < 2 * Samples - Samples / 5);

		// A real overlap keeps its depth, with and without a gap.
		for (const float Gap : { 1.9f, 0.0f })
		{
			GapCm->Set(Gap, ECVF_SetByCode);
			PlaceBall(-0.5);
			for (const bool bFromBall : { true, false })
			{
				SHitResult Hit;
				TestTrue(TEXT("a ball inside the box touches"), Sweep(bFromBall, Hit));
				TestTrue(TEXT("a ball inside the box keeps its depth"), Hit.bStartPenetrating && FMath::IsNearlyEqual(Hit.PenetrationDepth, 0.5f, 1.e-3f));
			}
		}
	}
	return true;
}
#endif
