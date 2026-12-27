#include "HeldBodyImpact.h"
#include <cfloat>

namespace Speed
{
FHeldBodyImpact SolveHeldBodyImpact(
	TConstArrayView<FHeldBodyPoint> Points, const FVector& ImpactPoint, const FVector& ImpactNormal,
	const FVector& COM, const FVector& Velocity, const FVector& AngularVelocity,
	const double InverseMass, const FMatrix& WorldInverseInertia, const double SphereInverseMass)
{
	FHeldBodyImpact Result;
	const int32 Rows = Points.Num() + 1; // the impact, then the points
	if (Points.Num() > 4 || InverseMass <= 0 || SphereInverseMass < 0) return Result;

	// Every impulse is >= 0, every speed left is >= 0, and an impulse exists only where the speed left is 0.
	FVector Push[5], Turn[5], Spin[5];
	double A[5][5], SpeedLeft[5], Scale = 1;
	Push[0] = -ImpactNormal;
	Turn[0] = FVector::CrossProduct(ImpactPoint - COM, Push[0]);
	SpeedLeft[0] = 0;
	for (int32 I = 1; I < Rows; ++I)
	{
		const FHeldBodyPoint& P = Points[I - 1];
		Push[I] = P.Normal;
		Turn[I] = FVector::CrossProduct(P.Point - COM, P.Normal);
		SpeedLeft[I] = FVector::DotProduct(Velocity, P.Normal) + FVector::DotProduct(AngularVelocity, Turn[I]) + P.AllowedClosingSpeed;
		Scale = FMath::Max(Scale, FMath::Abs(SpeedLeft[I]));
	}
	for (int32 I = 0; I < Rows; ++I) Spin[I] = WorldInverseInertia.TransformVector(Turn[I]);
	for (int32 I = 0; I < Rows; ++I)
		for (int32 J = 0; J < Rows; ++J)
			A[I][J] = InverseMass * FVector::DotProduct(Push[I], Push[J]) + FVector::DotProduct(Turn[I], Spin[J])
				+ (I == 0 && J == 0 ? SphereInverseMass : 0);

	// The speeds of the solution are unique, so any set that satisfies every row gives the same answer.
	double Best[5] = {}, BestError = DBL_MAX;
	for (uint32 Set = 0; Set < (1u << Rows) && BestError > 1e-10 * Scale; ++Set)
	{
		int32 Index[5], Count = 0;
		double M[5][6];
		for (int32 I = 0; I < Rows; ++I) if (Set & (1u << I)) Index[Count++] = I;
		for (int32 R = 0; R < Count; ++R)
		{
			for (int32 C = 0; C < Count; ++C) M[R][C] = A[Index[R]][Index[C]];
			M[R][Count] = -SpeedLeft[Index[R]];
		}
		bool bRegular = true;
		for (int32 K = 0; K < Count && bRegular; ++K)
		{
			int32 Pivot = K;
			for (int32 R = K + 1; R < Count; ++R) if (FMath::Abs(M[R][K]) > FMath::Abs(M[Pivot][K])) Pivot = R;
			// Four points of one face push in only three independent ways: a smaller set holds the answer.
			if (FMath::Abs(M[Pivot][K]) <= 1e-10 * A[Index[K]][Index[K]]) { bRegular = false; break; }
			if (Pivot != K) for (int32 C = 0; C <= Count; ++C) Swap(M[K][C], M[Pivot][C]);
			for (int32 R = 0; R < Count; ++R)
			{
				if (R == K) continue;
				const double F = M[R][K] / M[K][K];
				for (int32 C = K; C <= Count; ++C) M[R][C] -= F * M[K][C];
			}
		}
		if (!bRegular) continue;
		double X[5] = {}, Error = 0;
		for (int32 K = 0; K < Count; ++K) X[Index[K]] = M[K][Count] / M[K][K];
		for (int32 I = 0; I < Rows; ++I)
		{
			double Left = SpeedLeft[I];
			for (int32 J = 0; J < Rows; ++J) Left += A[I][J] * X[J];
			Error = FMath::Max3(Error, -Left, -X[I] * A[I][I]);
			if (Set & (1u << I)) Error = FMath::Max(Error, FMath::Abs(Left));
		}
		if (!FMath::IsFinite(Error) || Error >= BestError) continue;
		BestError = Error;
		for (int32 I = 0; I < Rows; ++I) Best[I] = FMath::Max(0.0, X[I]);
	}
	if (BestError > 1e-6 * Scale) return Result;

	Result.Impulse = Best[0];
	for (int32 I = 0; I < Rows; ++I)
	{
		Result.DeltaVelocity += Best[I] * InverseMass * Push[I];
		Result.DeltaAngularVelocity += Best[I] * Spin[I];
	}
	Result.bSolved = true;
	return Result;
}
}
