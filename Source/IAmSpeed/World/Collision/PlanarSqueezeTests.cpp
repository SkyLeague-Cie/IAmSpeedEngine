#if WITH_DEV_AUTOMATION_TESTS
#include "PlanarSqueeze.h"
#include "Misc/AutomationTest.h"

namespace
{
// A box of 120 x 80 x 40 cm whose centre is ahead of and above the centre of mass, against a wall that faces -X.
Speed::FPlanarSqueezeInput MakeHit(const FQuat& Q, const FVector& V, const FVector& W = FVector::ZeroVector)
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
	In.Up = FVector(0, 0, 1);
	In.FaceOffset = -Lead;
	In.V = V;
	In.W = W;
	In.Bounce = 0.3; In.FaceBounce = 0.05; In.Friction = 0.3; In.Seconds = 0.016; In.SlideFade = 0.4; In.SlipLine = 1.; In.SpinLimit = 5.5; In.SpinSeconds = 1. / 120.;
	return In;
}
FQuat Yaw(const double Degrees) { return FQuat(FVector(0, 0, 1), FMath::DegreesToRadians(Degrees)); }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedPlanarSqueezeTest, "IAmSpeed.PhysicalLaws.NormalResponse.PlanarSqueeze",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedPlanarSqueezeTest::RunTest(const FString& Parameters)
{
	// Values of a separate calculation, written in another language from the same law.
	struct FReference { FQuat Q; FVector V, W, AfterV, AfterW; double OwnTurn = 0; };
	const FReference References[] = {
		{ FQuat(0, 0, 0.0021816598343367697, 0.99999762017735183), FVector(500, 0, -35), FVector(0, 0, 0), FVector(-29.3613535, 0, -90.7082704), FVector(0.00135589205, -1.29629782, -0.0585543518) },
		{ FQuat(0, 0, 0.010908091494182374, 0.99994050500014975), FVector(1800, 0, -35), FVector(0, 0, 0), FVector(-92.9068407, 0, -271.688926), FVector(0.027522096, -3.88433506, -0.467479375) },
		{ FQuat(-0.0018260116073394788, 0.069732569942780001, 0.026113182577443994, 0.99722220997451816), FVector(1800, 600, -35), FVector(0, 0, 0), FVector(-72.9384419, 530.311438, -477.182035), FVector(-0.170999133, -5.43306544, -0.838188038) },
		{ FQuat(0, 0, 0, 1), FVector(2300, 0, 0), FVector(0, 0, 0), FVector(-114.668126, 0, -320.596307), FVector(0, -4.58269062, 0) },
		// Here one corner leaves the wall before the next one comes.
		{ FQuat(0, 0, 0.078459095727844944, 0.99691733373312796), FVector(500, 0, -35), FVector(0, 0, 0), FVector(-100.828344, 0, -76.2522168), FVector(0.249195574, -0.948282971, -0.338116463) },
		{ FQuat(0, 0, 0.10452846326765347, 0.99452189536827329), FVector(1000, 0, -35), FVector(0, 0, 0), FVector(-100.109376, 0, -109.394377), FVector(0.291715283, -1.39710585, -0.228056987) },
		{ FQuat(0, 0, 0.15643446504023087, 0.98768834059513777), FVector(1800, 0, -35), FVector(0, 0, 0), FVector(-104.202218, 0, -182.078445), FVector(0.568233356, -2.26821207, -1.91377313) },
		// A long slide: the friction across acts too.
		{ FQuat(-0.034072239281146978, 0.0075536335929234045, -0.21630776477329444, 0.97570127397103124), FVector(1000, -900, 150), FVector(0, 0, 0), FVector(-74.2025039, -747.696211, 20.4970663), FVector(-1.48903394, -1.05670532, 5.18835396) },
		// Corners that already slide fast because the box turns: the friction keeps the direction of that slip.
		{ FQuat(-0.052217014097794348, 0.16561121050749114, 0.29613740272754274, 0.93922784727601605), FVector(300, 900, -250), FVector(1.5, -3, 2), FVector(28.940957, 819.765216, -252.561224), FVector(2.15305006, -5.06099626, 0.0263118851) },
		{ FQuat(0.022557566113149834, -0.25783416049629954, 0.084185982829369191, 0.96225018689905828), FVector(400, -200, -300), FVector(0, 5, 0), FVector(83.0525016, -172.380132, -245.292365), FVector(-1.494177, -4.8032892, -0.42949727) },
		// The box goes on turning itself: a later corner counts less.
		{ FQuat(0, 0, 0.10452846326765347, 0.99452189536827329), FVector(1000, 0, -35), FVector(0, 0, 0), FVector(-99.8837866, 0, -109.386833), FVector(0.291840903, -1.39691484, -0.233327028), 20 },
		{ FQuat(0, 0, 0.15643446504023087, 0.98768834059513777), FVector(1800, 0, -35), FVector(0, 0, 0), FVector(63.4710942, 0, -173.808424), FVector(0.318391943, -1.57212516, -5.27972433), 45 },
	};
	for (const FReference& R : References)
	{
		auto Hit = MakeHit(R.Q, R.V, R.W);
		Hit.OwnTurn = R.OwnTurn;
		const auto Answer = Speed::SolvePlanarSqueeze(Hit);
		TestTrue(TEXT("the squeeze ends"), Answer.bSolved);
		const FVector V = R.V + Answer.DeltaVelocity, W = R.W + Answer.DeltaAngularVelocity;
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
	// Along the wall, before the hit: 10 cm/s more hardly count.
	for (const double Speed : { 500., 1000., 1800., 2300. }) for (const bool bFall : { true, false })
	{
		FVector Previous;
		for (int32 I = -60; I <= 60; ++I)
		{
			const FVector Before(Speed, bFall ? 0 : I * 10., bFall ? I * 10. : -35);
			const auto Answer = Speed::SolvePlanarSqueeze(MakeHit(Yaw(1.25), Before));
			TestTrue(TEXT("every slide has an answer"), Answer.bSolved);
			const FVector After = Before + Answer.DeltaVelocity;
			if (I > -60) TestTrue(FString::Printf(TEXT("%.0f cm/s into the wall, %s from %d to %d: the speed changes by %.1f cm/s, at most 50"), Speed, bFall ? TEXT("up") : TEXT("side"), (I - 1) * 10, I * 10, (After - Previous).Size()), (After - Previous).Size() <= 50);
			Previous = After;
		}
	}
	// At an angle, a second corner comes back after the first one. The answer already counts it, so the box then flies off and no
	// corner meets the wall again soon: a slow second touch would grow like a square root of the angle.
	for (const double Speed : { 500., 1000., 1800., 2300. }) for (const double Slide : { 0., 300., 600. })
	{
		for (double Angle = 5; Angle <= 25; Angle += .25)
		{
			const auto Hit = MakeHit(Yaw(Angle), FVector(Speed, Slide, -35));
			const auto Answer = Speed::SolvePlanarSqueeze(Hit);
			const FVector V = Hit.V + Answer.DeltaVelocity, W = Hit.W + Answer.DeltaAngularVelocity;
			const FVector Turn = W.GetClampedToMaxSize(5.5);
			double Fastest = 0;
			for (double Time = .01; Time <= .1501; Time += .0025) for (const FVector& Corner : Hit.Corners)
			{
				const FVector Arm = FQuat(Turn / FMath::Max(Turn.Size(), 1.e-9), Turn.Size() * Time).RotateVector(Corner);
				if (V.X * Time + Arm.X > -Hit.FaceOffset) Fastest = FMath::Max(Fastest, V.X + FVector::CrossProduct(Turn, Arm).X);
			}
			TestTrue(FString::Printf(TEXT("%.0f cm/s, slide %.0f, %.2f degrees: a corner comes back at %.0f cm/s, at most 1"), Speed, Slide, Angle, Fastest), Fastest <= 1);
		}
	}
	// The spin that the box can still give itself, from none to a whole manoeuvre: a small part of it hardly counts, and none of it when the corners come together.
	for (const double Speed : { 500., 1000., 1800., 2300. }) for (const double Angle : { 1.25, 5., 9., 12., 15., 18., 21. })
	{
		FVector First, Previous;
		for (int32 Turn = 0; Turn <= 60; ++Turn)
		{
			auto Hit = MakeHit(Yaw(Angle), FVector(Speed, 0, -35));
			Hit.OwnTurn = Turn;
			const auto Answer = Speed::SolvePlanarSqueeze(Hit);
			TestTrue(TEXT("every manoeuvre has an answer"), Answer.bSolved);
			const FVector D = Answer.DeltaVelocity;
			if (Turn == 0) First = D;
			else TestTrue(FString::Printf(TEXT("%.0f cm/s, %.2f degrees: with %d rad/s of its own instead of %d the speed changes by %.1f cm/s, at most 50"), Speed, Angle, Turn, Turn - 1, (D - Previous).Size()), (D - Previous).Size() <= 50);
			if (Angle <= 5) TestTrue(TEXT("a nearly frontal hit does not depend on the manoeuvre"), D.Equals(First, 1.e-3));
			Previous = D;
		}
	}
	// Value 2 of WallSqueeze: the share of this answer beside the spin that the box can still give itself.
	TestEqual(TEXT("whole with no spin of its own"), Speed::Squeeze::ShareBesideOwnTurn(0), 1.);
	TestEqual(TEXT("whole with 10 rad/s"), Speed::Squeeze::ShareBesideOwnTurn(10), 1.);
	TestEqual(TEXT("half with 25 rad/s"), Speed::Squeeze::ShareBesideOwnTurn(25), .5, 1.e-12);
	TestEqual(TEXT("nothing with 40 rad/s"), Speed::Squeeze::ShareBesideOwnTurn(40), 0.);
	TestEqual(TEXT("nothing with more"), Speed::Squeeze::ShareBesideOwnTurn(60), 0.);
	for (double Turn = .5; Turn <= 60; Turn += .5)
	{
		const double Step = Speed::Squeeze::ShareBesideOwnTurn(Turn - .5) - Speed::Squeeze::ShareBesideOwnTurn(Turn);
		TestTrue(TEXT("the share only goes down, by at most 5.1 percent for each rad/s"), Step >= 0 && Step <= .0255);
	}
	auto Bad = MakeHit(FQuat::Identity, FVector(500, 0, 0));
	Bad.InvMass = 0;
	TestFalse(TEXT("a box without mass is refused"), Speed::SolvePlanarSqueeze(Bad).bSolved);
	Bad = MakeHit(FQuat::Identity, FVector(500, 0, 0));
	Bad.N = FVector::ZeroVector;
	TestFalse(TEXT("a face without a normal is refused"), Speed::SolvePlanarSqueeze(Bad).bSolved);
	Bad = MakeHit(FQuat::Identity, FVector(500, 0, 0));
	Bad.Up = FVector(1, 0, 0);
	TestFalse(TEXT("a line that leaves the face is refused"), Speed::SolvePlanarSqueeze(Bad).bSolved);
	Bad = MakeHit(FQuat::Identity, FVector(500, 0, 0));
	Bad.OwnTurn = -1;
	TestFalse(TEXT("a negative spin of its own is refused"), Speed::SolvePlanarSqueeze(Bad).bSolved);
	const auto Leaving = Speed::SolvePlanarSqueeze(MakeHit(FQuat::Identity, FVector(-500, 0, 0)));
	TestFalse(TEXT("a box that leaves gets no answer"), Leaving.bSolved);
	return true;
}
#endif
