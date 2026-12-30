#if WITH_DEV_AUTOMATION_TESTS
#include "PlanarSqueeze.h"
#include "Misc/AutomationTest.h"

namespace
{
// A box of 120 x 80 x 40 cm whose centre is ahead of and above the centre of mass, against a wall that faces -X.
Speed::FPlanarSqueezeInput MakeHit(const FQuat& Q, const FVector& V)
{
	const FVector E(60, 40, 20), O(10, 0, 20);
	const FVector Inverse(3. / (E.Y * E.Y + E.Z * E.Z), 3. / (E.X * E.X + E.Z * E.Z), 3. / (E.X * E.X + E.Y * E.Y));
	Speed::FPlanarSqueezeInput In;
	In.InvMass = 1. / 100.;
	const FVector Axis[3] = { Q.RotateVector(FVector(1, 0, 0)), Q.RotateVector(FVector(0, 1, 0)), Q.RotateVector(FVector(0, 0, 1)) };
	for (int32 A = 0; A < 3; ++A) for (int32 B = 0; B < 3; ++B)
	{
		In.InvI.M[A][B] = 0;
		for (int32 K = 0; K < 3; ++K) In.InvI.M[A][B] += In.InvMass * Inverse[K] * Axis[K][A] * Axis[K][B];
	}
	double Lead = -DBL_MAX;
	for (int32 I = 0; I < 8; ++I)
	{
		In.Corners[I] = Q.RotateVector(O + FVector(I & 1 ? E.X : -E.X, I & 2 ? E.Y : -E.Y, I & 4 ? E.Z : -E.Z));
		Lead = FMath::Max(Lead, In.Corners[I].X);
	}
	In.N = FVector(-1, 0, 0);
	In.FaceOffset = -Lead;
	In.V = V;
	In.Bounce = 0.3; In.FaceBounce = 0.05; In.Friction = 0.3; In.Seconds = 0.016; In.SlideFade = 100; In.SpinLimit = 5.5; In.SpinSeconds = 1. / 120.;
	return In;
}
FQuat Yaw(const double Degrees) { return FQuat(FVector(0, 0, 1), FMath::DegreesToRadians(Degrees)); }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedPlanarSqueezeTest, "IAmSpeed.PhysicalLaws.NormalResponse.PlanarSqueeze",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedPlanarSqueezeTest::RunTest(const FString& Parameters)
{
	// Values of a separate calculation, written in another language from the same law.
	struct FReference { FQuat Q; FVector V, AfterV, AfterW; };
	const FReference References[] = {
		{ FQuat(0, 0, 0.0021816598343367697, 0.99999762017735183), FVector(500, 0, -35), FVector(-30.0808072, 0, -87.2121021), FVector(-0.0115497757, -1.2520925, -0.0588337474) },
		{ FQuat(0, 0, 0.010908091494182374, 0.99994050500014975), FVector(1800, 0, -35), FVector(-95.4112728, 0, -230.660628), FVector(0.363515303, -3.46939342, -0.363978751) },
		{ FQuat(-0.0018260116073394788, 0.069732569942780001, 0.026113182577443994, 0.99722220997451816), FVector(1800, 600, -35), FVector(-162.243494, 392.30576, -22.8845026), FVector(-0.00915702384, -5.39204741, -1.08717303) },
		{ FQuat(0, 0, 0, 1), FVector(2300, 0, 0), FVector(-105.246817, 0, 0), FVector(0, -5.50021834, 0) },
		// Here one corner leaves the wall before the next one comes.
		{ FQuat(0, 0, 0.078459095727844944, 0.99691733373312796), FVector(500, 0, -35), FVector(-100.618183, 0, -75.1458724), FVector(0.272409792, -0.942545185, -0.362803179) },
		{ FQuat(0, 0, 0.10452846326765347, 0.99452189536827329), FVector(1000, 0, -35), FVector(-100.237857, 0, -108.215671), FVector(0.364914679, -1.37207454, -0.24454782) },
		{ FQuat(0, 0, 0.15643446504023087, 0.98768834059513777), FVector(1800, 0, -35), FVector(-107.349474, 0, -181.770201), FVector(0.807837385, -2.28629156, -1.9375977) } };
	for (const FReference& R : References)
	{
		const auto Answer = Speed::SolvePlanarSqueeze(MakeHit(R.Q, R.V));
		TestTrue(TEXT("the squeeze ends"), Answer.bSolved);
		const FVector V = R.V + Answer.DeltaVelocity, W = Answer.DeltaAngularVelocity;
		TestTrue(FString::Printf(TEXT("speed %s for %s"), *V.ToString(), *R.AfterV.ToString()), V.Equals(R.AfterV, 1.e-3));
		TestTrue(FString::Printf(TEXT("spin %s for %s"), *W.ToString(), *R.AfterW.ToString()), W.Equals(R.AfterW, 1.e-5));
	}
	for (const double Speed : { 500., 1000., 1800., 2300. })
	{
		FVector Previous;
		for (int32 I = -180; I <= 180; ++I)
		{
			const FVector Before(Speed, 0, -35);
			const auto Answer = Speed::SolvePlanarSqueeze(MakeHit(Yaw(I * .25), Before));
			const auto Mirror = Speed::SolvePlanarSqueeze(MakeHit(Yaw(-I * .25), Before));
			TestTrue(TEXT("every attitude has an answer"), Answer.bSolved && Mirror.bSolved);
			const FVector D = Answer.DeltaVelocity, M = Mirror.DeltaVelocity;
			TestTrue(TEXT("left and right mirror each other"), D.Equals(FVector(M.X, -M.Y, M.Z), 1.e-3));
			if (FMath::Abs(I) <= 20) TestTrue(TEXT("the box leaves the wall, more slowly than it came"), Before.X + D.X < 0 && Before.X + D.X > -.3 * Speed);
			if (I > -180) TestTrue(FString::Printf(TEXT("%.0f cm/s: from %.2f to %.2f degrees the speed changes by %.1f cm/s, at most 50"), Speed, (I - 1) * .25, I * .25, (D - Previous).Size()), (D - Previous).Size() <= 50);
			Previous = D;
		}
	}
	auto Bad = MakeHit(FQuat::Identity, FVector(500, 0, 0));
	Bad.InvMass = 0;
	TestFalse(TEXT("a box without mass is refused"), Speed::SolvePlanarSqueeze(Bad).bSolved);
	Bad = MakeHit(FQuat::Identity, FVector(500, 0, 0));
	Bad.N = FVector::ZeroVector;
	TestFalse(TEXT("a face without a normal is refused"), Speed::SolvePlanarSqueeze(Bad).bSolved);
	const auto Leaving = Speed::SolvePlanarSqueeze(MakeHit(FQuat::Identity, FVector(-500, 0, 0)));
	TestFalse(TEXT("a box that leaves gets no answer"), Leaving.bSolved);
	return true;
}
#endif
