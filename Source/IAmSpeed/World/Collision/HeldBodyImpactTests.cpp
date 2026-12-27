#if WITH_DEV_AUTOMATION_TESTS
#include "HeldBodyImpact.h"
#include "Misc/AutomationTest.h"
#include "Math/QuatRotationTranslationMatrix.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedHeldBodyImpactTest,
	"IAmSpeed.PhysicalLaws.NormalResponse.SphereOnABodyHeldByTheWorld",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedHeldBodyImpactTest::RunTest(const FString& Parameters)
{
	const FVector COM(0, 0, 20), Up(0, 0, 1);
	constexpr double InvMass = 1. / 180, InvSphere = 1. / 30, Fall = 800;
	FMatrix InvI = FMatrix::Identity;
	InvI.M[0][0] = InvMass / 700; InvI.M[1][1] = InvMass / 1500; InvI.M[2][2] = InvMass / 2000;
	const auto Along = [&](const FVector& P, const FVector& N) { const FVector T = FVector::CrossProduct(P - COM, N); return InvMass + FVector::DotProduct(T, InvI.TransformVector(T)); };

	struct FEnd { double Sphere; FVector V, W; double Energy, Before; bool bSolved; };
	// A sphere falls at (X, Y) on the top of a body at rest; the usual impulse is plastic. Gap: allowed closing speed.
	const auto Strike = [&](const double X, const double Y, const double Allowed, const double BodySpeed = 0)
	{
		const FVector P(X, Y, 40);
		const double J = (Fall + BodySpeed) / (InvSphere + Along(P, Up));
		double Sphere = -Fall + J * InvSphere;
		FVector V = Up * (BodySpeed - J * InvMass), W = -J * InvI.TransformVector(FVector::CrossProduct(P - COM, Up));
		Speed::FHeldBodyPoint Points[4];
		for (int32 I = 0; I < 4; ++I) Points[I] = { FVector(I & 1 ? 60 : -60, I & 2 ? 40 : -40, 0), Up, Allowed };
		const auto R = Speed::SolveHeldBodyImpact(Points, P, Up, COM, V, W, InvMass, InvI, InvSphere);
		Sphere += R.Impulse * InvSphere; V += R.DeltaVelocity; W += R.DeltaAngularVelocity;
		const auto Energy = [&](const double S, const FVector& L, const FVector& A) { return .5 * (S * S / InvSphere + L.SizeSquared() / InvMass + A.X * A.X / InvI.M[0][0] + A.Y * A.Y / InvI.M[1][1] + A.Z * A.Z / InvI.M[2][2]); };
		for (const auto& C : Points)
			TestTrue(TEXT("no corner closes faster than allowed"), FVector::DotProduct(V + FVector::CrossProduct(W, C.Point - COM), Up) >= -Allowed - 1e-6);
		TestTrue(TEXT("the sphere does not enter the body"), Sphere - FVector::DotProduct(V + FVector::CrossProduct(W, P - COM), Up) >= -1e-6);
		TestTrue(TEXT("the world only pushes"), R.Impulse >= 0);
		return FEnd{ Sphere, V, W, Energy(Sphere, V, W), Energy(-Fall, Up * BodySpeed, FVector::ZeroVector), R.bSolved };
	};

	for (const double X : { 0., 35., 59. })
	for (const double Y : { 0., 25., -39. })
	{
		const FEnd Held = Strike(X, Y, 0);
		TestTrue(TEXT("solved"), Held.bSolved);
		TestTrue(TEXT("a body lying on its face does not move under the sphere"), FMath::Abs(Held.Sphere) < 1e-6 && Held.V.Size() < 1e-6 && Held.W.Size() < 1e-8);
		const FEnd Free = Strike(X, Y, 1e6);
		TestTrue(TEXT("a surface out of reach changes nothing"), FMath::Abs(Free.Sphere + Fall * Along(FVector(X, Y, 40), Up) / (InvSphere + Along(FVector(X, Y, 40), Up))) < 1e-6);
	}
	// Small change of position or of distance, small change of answer; the energy never grows.
	for (double Y = 0; Y < 70; Y += .1)
	{
		const FEnd A = Strike(20, Y, 0), B = Strike(20, Y + .1, 0);
		TestTrue(TEXT("energy"), A.bSolved && A.Energy <= A.Before + 1e-6);
		TestTrue(TEXT("0.1 cm to the side"), FMath::Abs(A.Sphere - B.Sphere) < 3 && (A.V - B.V).Size() < 3);
	}
	for (double Allowed = 0; Allowed < 250; ++Allowed)
	{
		const FEnd A = Strike(20, 25, Allowed), B = Strike(20, 25, Allowed + 1);
		TestTrue(TEXT("a gap that grows"), A.bSolved && A.Energy <= A.Before + 1e-6 && FMath::Abs(A.Sphere - B.Sphere) <= 1.5 && B.Sphere <= A.Sphere + 1e-6);
	}
	return !HasAnyErrors();
}
#endif
