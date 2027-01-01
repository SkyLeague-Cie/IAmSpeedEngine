#if WITH_DEV_AUTOMATION_TESTS
#include "AnalyticWorldQuery.h"
#include "IAmSpeed/World/Collision/StaticCollisionWorld.h"
#include "Algo/Reverse.h"
#include "HAL/PlatformTime.h"
#include "Math/RandomStream.h"
#include "Misc/AutomationTest.h"

// A sphere against the edges and corners of solids made of flat faces.
namespace SolidEdgeContactTests
{
using namespace Speed::Analytic;
constexpr double Radius = 90.0;

void AddFace(FAnalyticWorldData& World, uint64 Source, const TArray<FVector3d>& Corners, const FVector3d& Inside)
{
	FBoundedPlane Face;
	FVector3d Centre = FVector3d::ZeroVector;
	for (const auto& Corner : Corners) Centre += Corner;
	Centre /= Corners.Num();
	Face.AxisU = (Corners[1] - Corners[0]).GetSafeNormal();
	Face.Normal = FVector3d::CrossProduct(Corners[1] - Corners[0], Corners[2] - Corners[0]).GetSafeNormal();
	if (FVector3d::DotProduct(Face.Normal, Centre - Inside) < 0.0) Face.Normal = -Face.Normal;
	Face.AxisV = FVector3d::CrossProduct(Face.Normal, Face.AxisU);
	Face.Origin = Centre;
	double Area = 0.0;
	for (const auto& Corner : Corners)
	{
		const FVector2d Local(FVector3d::DotProduct(Corner - Centre, Face.AxisU), FVector3d::DotProduct(Corner - Centre, Face.AxisV));
		Face.DomainVertices.Add(Local);
		Face.HalfExtents.X = FMath::Max(Face.HalfExtents.X, FMath::Abs(Local.X));
		Face.HalfExtents.Y = FMath::Max(Face.HalfExtents.Y, FMath::Abs(Local.Y));
	}
	for (int32 I = 0; I < Face.DomainVertices.Num(); ++I)
	{
		const auto& A = Face.DomainVertices[I];
		const auto& B = Face.DomainVertices[(I + 1) % Face.DomainVertices.Num()];
		Area += A.X * B.Y - A.Y * B.X;
	}
	if (Area < 0.0) Algo::Reverse(Face.DomainVertices);
	Face.SourceId = Source;
	Face.SurfaceId = Face.FeatureId = Face.PrimitiveId = uint64(World.Planes.Num()) + 1;
	Face.BlockingChannels = MAX_uint64;
	Face.bAuthorityEligible = Face.bSolidFace = true;
	World.Planes.Add(Face);
}

// An upright prism; Base turns around the vertical axis.
void AddPrism(FAnalyticWorldData& World, uint64 Source, const TArray<FVector2d>& Base, double Bottom, double Top)
{
	FVector3d Inside = FVector3d::ZeroVector;
	TArray<FVector3d> Low, High;
	for (const auto& P : Base)
	{
		Low.Add(FVector3d(P.X, P.Y, Bottom));
		High.Add(FVector3d(P.X, P.Y, Top));
		Inside += FVector3d(P.X, P.Y, 0.5 * (Bottom + Top)) / double(Base.Num());
	}
	AddFace(World, Source, Low, Inside);
	AddFace(World, Source, High, Inside);
	for (int32 I = 0; I < Base.Num(); ++I)
	{
		const int32 J = (I + 1) % Base.Num();
		AddFace(World, Source, {Low[I], Low[J], High[J], High[I]}, Inside);
	}
}

void AddBox(FAnalyticWorldData& World, uint64 Source, const FVector3d& Low, const FVector3d& High)
{
	AddPrism(World, Source, {{Low.X, Low.Y}, {High.X, Low.Y}, {High.X, High.Y}, {Low.X, High.Y}}, Low.Z, High.Z);
}

TArray<FVector2d> Circle(int32 Count, double Size)
{
	TArray<FVector2d> Points;
	for (int32 I = 0; I < Count; ++I)
	{
		const double Angle = 2.0 * UE_DOUBLE_PI * I / Count;
		Points.Add(FVector2d(Size * FMath::Cos(Angle), Size * FMath::Sin(Angle)));
	}
	return Points;
}

// Distance from a point to an upright prism, measured without the query code. Negative inside.
double DistanceToPrism(const TArray<FVector2d>& Base, double Bottom, double Top, const FVector3d& P)
{
	double Side = MAX_dbl;
	bool bInside = true;
	for (int32 I = 0; I < Base.Num(); ++I)
	{
		const FVector2d A = Base[I], E = Base[(I + 1) % Base.Num()] - A, D(P.X - A.X, P.Y - A.Y);
		Side = FMath::Min(Side, (D - FMath::Clamp(FVector2d::DotProduct(D, E) / E.SquaredLength(), 0.0, 1.0) * E).Length());
		bInside &= E.X * D.Y - E.Y * D.X >= 0.0;
	}
	if (bInside) Side = -Side;
	const double Height = FMath::Max(Bottom - P.Z, P.Z - Top);
	if (Side <= 0.0 || Height <= 0.0) return FMath::Max(Side, Height);
	return FMath::Sqrt(Side * Side + Height * Height);
}

FWorldQuery Shot(const FVector3d& Start, const FVector3d& End)
{
	FWorldQuery Query;
	Query.Shape = EQueryShape::Sphere;
	Query.Radius = Radius;
	Query.Start = Start;
	Query.End = End;
	Query.bAuthorityOnly = true;
	Query.bSolidEdges = true;
	return Query;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSpeedSolidEdgeContactTest, "IAmSpeed.Collision.SolidEdges",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FSpeedSolidEdgeContactTest::RunTest(const FString&)
{
	using namespace SolidEdgeContactTests;
	FRandomStream Random(20270101);
	const auto Direction = [&Random]()
	{
		FVector3d D;
		do D = FVector3d(Random.FRandRange(-1.f, 1.f), Random.FRandRange(-1.f, 1.f), Random.FRandRange(-1.f, 1.f));
		while (D.Length() < 0.1 || D.Length() > 1.0);
		return D.GetSafeNormal();
	};

	// 1. One solid, seen from everywhere: the sphere stops exactly when it reaches the solid.
	struct FSolid { TArray<FVector2d> Base; double Bottom, Top; };
	const FSolid Solids[] = {{Circle(64, 180.0), 0.0, 400.0}, {Circle(4, 250.0), 0.0, 300.0}, {Circle(3, 250.0), -50.0, 50.0}};
	for (const FSolid& Solid : Solids)
	{
		FAnalyticWorldData Data;
		AddPrism(Data, 1, Solid.Base, Solid.Bottom, Solid.Top);
		FString Reason;
		if (!TestTrue(TEXT("The solid is valid: ") + Reason, Data.FinalizeAndValidate(&Reason))) return false;
		const Speed::FAnalyticStaticCollisionWorld World(Data);
		const FVector3d Centre(0.0, 0.0, 0.5 * (Solid.Bottom + Solid.Top));
		int32 EdgeHits = 0, MissedWithoutEdges = 0;
		double WorstGap = 0.0, WorstNormal = 1.0;
		bool bWrongAnswer = false;
		for (int32 Index = 0; Index < 4000; ++Index)
		{
			// Half of the shots aim at the axis of the solid, as in the real defect.
			const FVector3d Target = Centre + (Index % 2 ? FVector3d::ZeroVector : Random.FRandRange(0.f, 300.f) * Direction());
			const FVector3d Start = Centre + 900.0 * Direction();
			FWorldQuery Query = Shot(Start, Target);
			const FWorldHit Hit = World.SweepSingle(Query);
			// Distance to a convex solid along a line is convex: halve to its minimum, then to the contact.
			const auto DistanceAt = [&](double T) { return DistanceToPrism(Solid.Base, Solid.Bottom, Solid.Top, FMath::Lerp(Start, Target, T)) - Radius; };
			double Low = 0.0, High = 1.0;
			for (int32 Pass = 0; Pass < 200; ++Pass)
			{
				const double A = Low + (High - Low) / 3.0, B = High - (High - Low) / 3.0;
				(DistanceAt(A) < DistanceAt(B) ? High : Low) = DistanceAt(A) < DistanceAt(B) ? B : A;
			}
			const double Deepest = DistanceAt(Low);
			if (FMath::Abs(Deepest) < 1.0e-3) continue; // a graze, decided by the last digits
			if (Hit.bHit != (Deepest < 0.0))
			{
				bWrongAnswer = true;
				AddError(FString::Printf(TEXT("Shot %d: hit=%d, deepest=%.6f"), Index, Hit.bHit ? 1 : 0, Deepest));
				break;
			}
			if (!Hit.bHit) continue;
			double Before = 0.0, After = Low;
			for (int32 Pass = 0; Pass < 100; ++Pass)
			{
				const double Middle = 0.5 * (Before + After);
				(DistanceAt(Middle) > 0.0 ? Before : After) = Middle;
			}
			WorstGap = FMath::Max(WorstGap, FMath::Abs(Hit.Time - After) * (Target - Start).Length() *
				FMath::Abs(FVector3d::DotProduct((Target - Start).GetSafeNormal(), Hit.Normal)));
			WorstNormal = FMath::Min(WorstNormal, FVector3d::DotProduct(Hit.Normal, (Hit.Location - Hit.Point).GetSafeNormal()));
			EdgeHits += Hit.SurfaceFeatureKind != Speed::EContactFeatureKind::Face ? 1 : 0;
			Query.bSolidEdges = false;
			const FWorldHit Without = World.SweepSingle(Query);
			MissedWithoutEdges += !Without.bHit || Without.Time > Hit.Time + 1.0e-9 ? 1 : 0;
		}
		AddInfo(FString::Printf(TEXT("[SolidEdges] sides=%d edge_hits=%d late_or_missed_without_edges=%d worst_gap=%.9f"),
			Solid.Base.Num(), EdgeHits, MissedWithoutEdges, WorstGap));
		TestFalse(TEXT("Every shot that reaches the solid is stopped"), bWrongAnswer);
		TestTrue(TEXT("The contact is at the surface of the solid"), WorstGap < 1.0e-5);
		TestTrue(TEXT("The normal points from the contact to the centre"), WorstNormal > 1.0 - 1.0e-9);
		TestTrue(TEXT("The shots do meet edges"), EdgeHits > 100);
		TestTrue(TEXT("Those edges are missed without the option"), MissedWithoutEdges > 100);
	}

	// 2. Flush tiles of several solids answer exactly as they do without the option.
	{
		FAnalyticWorldData Data;
		uint64 Source = 0;
		for (int32 X = -5; X < 5; ++X) for (int32 Y = -5; Y < 5; ++Y)
			AddBox(Data, ++Source, FVector3d(100.0 * X, 100.0 * Y, -50.0), FVector3d(100.0 * X + 100.0, 100.0 * Y + 100.0, 0.0));
		FString Reason;
		if (!TestTrue(TEXT("The tiles are valid"), Data.FinalizeAndValidate(&Reason))) return false;
		const Speed::FAnalyticStaticCollisionWorld World(Data);
		int32 Different = 0, Contacts = 0;
		for (int32 Index = 0; Index < 4000; ++Index)
		{
			// Resting heights from 0.2 cm inside to 0.2 cm above, rolling, falling or rising.
			const FVector3d Start(Random.FRandRange(-350.f, 350.f), Random.FRandRange(-350.f, 350.f), Radius + Random.FRandRange(-.2f, .2f));
			const FVector3d End = Start + FVector3d(Random.FRandRange(-30.f, 30.f), Random.FRandRange(-30.f, 30.f), Random.FRandRange(-5.f, 1.f));
			for (const bool bOverlap : {false, true})
			{
				FWorldQuery Query = Shot(Start, bOverlap ? Start : End);
				FWorldHit With, Without;
				const auto Ask = [&](FWorldHit& Out) { if (bOverlap) World.TryFindDeepestOverlap(Query, Out); else Out = World.SweepSingle(Query); };
				Ask(With);
				Query.bSolidEdges = false;
				Ask(Without);
				Contacts += Without.bHit ? 1 : 0;
				Different += With.bHit != Without.bHit || With.Time != Without.Time || With.Normal != Without.Normal ||
					With.PenetrationDepth != Without.PenetrationDepth || With.PrimitiveId != Without.PrimitiveId ? 1 : 0;
			}
		}
		TestTrue(TEXT("The sphere does touch the tiles"), Contacts > 2000);
		TestEqual(TEXT("A joint between flush tiles changes nothing"), Different, 0);
	}

	// 3. A sphere that rests on a floor still meets the upright edge of a box that stands on it.
	{
		FAnalyticWorldData Data;
		AddBox(Data, 1, FVector3d(-2000.0, -2000.0, -50.0), FVector3d(2000.0, 2000.0, 0.0));
		AddPrism(Data, 2, Circle(4, 250.0), 0.0, 300.0); // its edge points to -X
		FString Reason;
		if (!TestTrue(TEXT("Floor and box are valid"), Data.FinalizeAndValidate(&Reason))) return false;
		const Speed::FAnalyticStaticCollisionWorld World(Data);
		for (const double Height : {Radius - 0.1, Radius, Radius + 0.1})
		{
			FWorldHit Hit;
			TestTrue(TEXT("The overlap is asked"), World.TryFindDeepestOverlap(Shot(FVector3d(-250.0 - Radius + 1.0, 0.0, Height), FVector3d(-250.0 - Radius + 1.0, 0.0, Height)), Hit));
			TestTrue(TEXT("The upright edge pushes the sphere back"), Hit.bHit && Hit.Normal.X < -0.999 && FMath::IsNearlyEqual(Hit.PenetrationDepth, 1.0, 1.0e-9));
		}
		const FWorldHit Fast = World.SweepSingle(Shot(FVector3d(-1900.0, 0.0, Radius + 0.1), FVector3d(1900.0, 0.0, Radius + 0.1)));
		TestTrue(TEXT("One very long step is stopped by the edge in its axis"), Fast.bHit && FMath::IsNearlyEqual(Fast.Location.X, -250.0 - Radius, 1.0e-6));
	}

	// 4. The marker alone changes no answer, and a world without it keeps its hash.
	{
		FAnalyticWorldData Marked;
		AddPrism(Marked, 1, Circle(4, 250.0), 0.0, 300.0);
		FAnalyticWorldData Plain = Marked;
		for (auto& Face : Plain.Planes) Face.bSolidFace = false;
		if (!TestTrue(TEXT("Both worlds are valid"), Marked.FinalizeAndValidate() && Plain.FinalizeAndValidate())) return false;
		TestNotEqual(TEXT("The marker is part of the identity of a world"), Marked.StableHash(), Plain.StableHash());
		const Speed::FAnalyticStaticCollisionWorld MarkedWorld(Marked), PlainWorld(Plain);
		FWorldQuery Query = Shot(FVector3d(-900.0, 0.0, 150.0), FVector3d(-200.0, 0.0, 150.0));
		TestTrue(TEXT("With both, the edge stops the sphere"), MarkedWorld.SweepSingle(Query).bHit);
		TestFalse(TEXT("Without the marker, nothing changes"), PlainWorld.SweepSingle(Query).bHit);
		Query.bSolidEdges = false;
		TestFalse(TEXT("Without the option, nothing changes"), MarkedWorld.SweepSingle(Query).bHit);
	}

	// 5. Cost of one question, printed for reading only: a pillar of 64 faces, then the same pillar among 400 flush tiles.
	for (const bool bLoaded : {false, true})
	{
		FAnalyticWorldData Data;
		uint64 Source = 1;
		AddPrism(Data, Source, Circle(64, 180.0), 0.0, 400.0);
		if (bLoaded) for (int32 X = -10; X < 10; ++X) for (int32 Y = -10; Y < 10; ++Y)
			AddBox(Data, ++Source, FVector3d(100.0 * X, 100.0 * Y, -50.0), FVector3d(100.0 * X + 100.0, 100.0 * Y + 100.0, 0.0));
		if (!TestTrue(TEXT("The timed world is valid"), Data.FinalizeAndValidate())) return false;
		const Speed::FAnalyticStaticCollisionWorld World(Data);
		constexpr int32 Count = 4000;
		TArray<FWorldQuery> Queries;
		for (int32 Index = 0; Index < Count; ++Index)
		{
			const double Angle = Random.FRandRange(0.f, 6.28f);
			const FVector3d Out(FMath::Cos(Angle), FMath::Sin(Angle), 0.0);
			const FVector3d Start = (180.0 + Radius + Random.FRandRange(0.1f, 10.f)) * Out + FVector3d(0.0, 0.0, Radius + 0.1);
			Queries.Add(Shot(Start, Start - 12.0 * Out - FVector3d(0.0, 0.0, 0.05)));
		}
		double Fastest[2] = {MAX_dbl, MAX_dbl};
		int32 Hits = 0;
		for (int32 Pass = 0; Pass < 10; ++Pass) for (int32 Option = 0; Option < 2; ++Option)
		{
			for (auto& Query : Queries) Query.bSolidEdges = Option != 0;
			const double Begin = FPlatformTime::Seconds();
			for (const auto& Query : Queries) Hits += World.SweepSingle(Query).bHit ? 1 : 0;
			Fastest[Option] = FMath::Min(Fastest[Option], FPlatformTime::Seconds() - Begin);
		}
		AddInfo(FString::Printf(TEXT("[SolidEdgesCost] faces=%d microseconds_per_question without=%.3f with=%.3f hits=%d"),
			Data.Planes.Num(), Fastest[0] * 1.0e6 / Count, Fastest[1] * 1.0e6 / Count, Hits));
	}
	return !HasAnyErrors();
}

// A small sphere, the size of a wheel, above the joints of bulging and hollow surfaces made of flat faces.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSpeedRollingJointTest, "IAmSpeed.Collision.RollingJoints",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FSpeedRollingJointTest::RunTest(const FString&)
{
	using namespace SolidEdgeContactTests;
	constexpr double Wheel = 15.0, Size = 1000.0, Height = 4000.0;
	FRandomStream Random(20270102);
	const auto Probe = [](const FVector3d& Start, const FVector3d& End)
	{
		FWorldQuery Query = Shot(Start, End);
		Query.Radius = Wheel;
		Query.bSolidEdges = false;
		Query.bRollingJoints = true;
		return Query;
	};
	const auto SameAnswer = [](const FWorldHit& A, const FWorldHit& B)
	{
		return A.bHit == B.bHit && A.Time == B.Time && A.Normal == B.Normal && A.Point == B.Point &&
			A.PenetrationDepth == B.PenetrationDepth && A.PrimitiveId == B.PrimitiveId;
	};
	const auto Build = [&](FAnalyticWorldData& Data) { FString Reason; return TestTrue(TEXT("The world is valid"), Data.FinalizeAndValidate(&Reason)); };

	// 1. A bulging road of 64 faces, 5.6 degrees apart: the probe always finds it, at the exact place.
	{
		FAnalyticWorldData Data;
		const TArray<FVector2d> Base = Circle(64, Size);
		AddPrism(Data, 1, Base, 0.0, Height);
		for (auto& Face : Data.Planes) { Face.bSolidFace = false; Face.bRollingSurface = true; }
		if (!Build(Data)) return false;
		const Speed::FAnalyticStaticCollisionWorld World(Data);
		int32 Missed = 0, MissedWithout = 0, Joints = 0;
		double WorstGap = 0.0;
		for (int32 Index = 0; Index < 20000; ++Index)
		{
			const double Angle = Random.FRandRange(0.f, 6.28318f), Tilt = Random.FRandRange(-.1f, .1f);
			const FVector3d Out(FMath::Cos(Angle), FMath::Sin(Angle), 0.0), Across(-Out.Y, Out.X, 0.0);
			const FVector3d Start = (Size + Wheel + 10.0) * Out + FVector3d(0.0, 0.0, Random.FRandRange(500.f, 3500.f));
			FWorldQuery Query = Probe(Start, Start - 23.0 * (Out + Tilt * Across).GetSafeNormal());
			const FWorldHit Hit = World.SweepSingle(Query);
			Query.bRollingJoints = false;
			MissedWithout += World.SweepSingle(Query).bHit ? 0 : 1;
			if (!Hit.bHit) { ++Missed; continue; }
			WorstGap = FMath::Max(WorstGap, FMath::Abs(DistanceToPrism(Base, 0.0, Height, Hit.Location) - Wheel));
			Joints += Hit.SurfaceFeatureKind == Speed::EContactFeatureKind::Face ? 0 : 1;
		}
		AddInfo(FString::Printf(TEXT("[RollingJoints] missed=%d missed_without=%d joints=%d worst_gap=%.9f"), Missed, MissedWithout, Joints, WorstGap));
		TestEqual(TEXT("The ground is found everywhere"), Missed, 0);
		TestTrue(TEXT("It is not without the option"), MissedWithout > 50);
		TestTrue(TEXT("The wheel rests exactly on the road"), WorstGap < 1.0e-5);

		// The probe starts in contact or sunk in, as with a compressed suspension, and slides over two joints. Depth and
		// normal are those of the exact distance to the road. The direction to the nearest point of a convex solid
		// turns by no more than the way travelled divided by the distance: nothing jumps between face and joint.
		for (const double Depth : {0.0, 0.01, 0.5, 2.0, 6.0})
		{
			constexpr double Slide = 0.02;
			const double Turn = Slide / Size, Span = 2.5 * 2.0 * UE_DOUBLE_PI / 64.0;
			int32 Lost = 0, AtJoint = 0;
			double WorstDepth = 0.0, WorstNormal = 0.0, WorstTurn = 0.0;
			FVector3d Before = FVector3d::ZeroVector;
			for (double Angle = -0.5 * Span; Angle <= 0.5 * Span; Angle += Turn)
			{
				const FVector3d Out(FMath::Cos(Angle), FMath::Sin(Angle), 0.0);
				// Along the radius, put the centre at the wanted distance from the road.
				double Low = Size - 20.0, High = Size + 20.0;
				for (int32 Pass = 0; Pass < 40; ++Pass)
				{
					const double Middle = 0.5 * (Low + High);
					(DistanceToPrism(Base, 0.0, Height, Middle * Out + FVector3d(0.0, 0.0, 2000.0)) < Wheel - Depth ? Low : High) = Middle;
				}
				const FVector3d Start = High * Out + FVector3d(0.0, 0.0, 2000.0);
				const FWorldHit Hit = World.SweepSingle(Probe(Start, Start - 23.0 * Out));
				if (!Hit.bHit) { ++Lost; Before = FVector3d::ZeroVector; continue; }
				AtJoint += Hit.SurfaceFeatureKind == Speed::EContactFeatureKind::Face ? 0 : 1;
				WorstDepth = FMath::Max(WorstDepth, FMath::Abs(Hit.PenetrationDepth - Depth) + FMath::Abs((Hit.Location - Start).Length()));
				// From the centre, go back along the normal: the nearest point of the road must be there.
				WorstNormal = FMath::Max(WorstNormal, FMath::Abs(DistanceToPrism(Base, 0.0, Height, Start - (Wheel - Depth) * Hit.Normal)));
				if (!Before.IsZero()) WorstTurn = FMath::Max(WorstTurn, (Hit.Normal - Before).Length());
				Before = Hit.Normal;
			}
			const double Way = Slide * (1.0 + Wheel / Size) * 1.01;
			AddInfo(FString::Printf(TEXT("[RollingJointsSunk] depth=%.2f lost=%d at_joint=%d worst_depth=%.9f worst_normal=%.9f worst_turn=%.9f allowed=%.9f"),
				Depth, Lost, AtJoint, WorstDepth, WorstNormal, WorstTurn, Way / (Wheel - Depth)));
			const FString Name = FString::Printf(TEXT("Sunk by %.2f cm: "), Depth);
			TestEqual(Name + TEXT("the ground is found everywhere"), Lost, 0);
			TestTrue(Name + TEXT("the slide does pass over joints"), AtJoint > 100);
			TestTrue(Name + TEXT("the depth is exact"), WorstDepth < 1.0e-5);
			TestTrue(Name + TEXT("the normal points away from the nearest point"), WorstNormal < 1.0e-5);
			TestTrue(Name + TEXT("the normal does not jump"), WorstTurn <= Way / (Wheel - Depth) + 1.0e-7);
		}

		// The end of the road: straight down beside the rim, the joints that stop there hold nothing.
		int32 Different = 0;
		for (int32 Index = 0; Index < 20000; ++Index)
		{
			const double Angle = Index % 2 ? (Index / 2 % 64) * UE_DOUBLE_PI / 32.0 : Random.FRandRange(0.f, 6.28318f);
			const double Away = Size + Random.FRandRange(-5.f, 20.f);
			const FVector3d Start(Away * FMath::Cos(Angle), Away * FMath::Sin(Angle), Height + Wheel + 10.0);
			FWorldQuery Query = Probe(Start, Start - FVector3d(0.0, 0.0, 40.0));
			const FWorldHit With = World.SweepSingle(Query);
			Query.bRollingJoints = false;
			Different += SameAnswer(With, World.SweepSingle(Query)) ? 0 : 1;
		}
		TestEqual(TEXT("The end of a road holds no wheel"), Different, 0);
	}

	// 2. Sharp edges, the border of a platform and hollow joints answer as they do without the option.
	struct FScene { const TCHAR* Name; int32 Sides; bool bHollow; };
	for (const FScene& Scene : {FScene{TEXT("a platform"), 4, false}, FScene{TEXT("faces 22.5 degrees apart"), 16, false}, FScene{TEXT("a hollow road"), 64, true}})
	{
		FAnalyticWorldData Data;
		AddPrism(Data, 1, Circle(Scene.Sides, Size), 0.0, Height);
		if (Scene.bHollow) for (auto& Face : Data.Planes)
		{
			Face.Normal = -Face.Normal; // the road is the inner side
			Face.AxisV = -Face.AxisV;
			for (auto& Corner : Face.DomainVertices) Corner.Y = -Corner.Y;
			Algo::Reverse(Face.DomainVertices);
		}
		if (!Build(Data)) return false;
		const Speed::FAnalyticStaticCollisionWorld World(Data);
		int32 Different = 0, Contacts = 0;
		for (int32 Index = 0; Index < 20000; ++Index)
		{
			// Half of the probes are close to an edge.
			const double Angle = Index % 2 ? (Index / 2 % Scene.Sides) * 2.0 * UE_DOUBLE_PI / Scene.Sides + Random.FRandRange(-.02f, .02f) : Random.FRandRange(0.f, 6.28318f);
			const FVector3d Out(FMath::Cos(Angle), FMath::Sin(Angle), 0.0);
			const FVector3d Start = (Scene.bHollow ? Size - Wheel - 10.0 : Size + Wheel + 10.0) * Out + FVector3d(0.0, 0.0, Random.FRandRange(-20.f, float(Height) + 20.f));
			FWorldQuery Query = Probe(Start, Start + (Scene.bHollow ? 30.0 : -30.0) * Out + FVector3d(Random.FRandRange(-5.f, 5.f), Random.FRandRange(-5.f, 5.f), Random.FRandRange(-5.f, 5.f)));
			const FWorldHit With = World.SweepSingle(Query);
			Query.bRollingJoints = false;
			const FWorldHit Without = World.SweepSingle(Query);
			Contacts += Without.bHit ? 1 : 0;
			Different += SameAnswer(With, Without) ? 0 : 1;
		}
		TestTrue(FString(TEXT("The probes do touch ")) + Scene.Name, Contacts > 1000);
		TestEqual(FString(TEXT("Nothing changes on ")) + Scene.Name, Different, 0);
	}

	// 3. Without the marker nothing changes, and the marker is part of the identity of a world.
	{
		FAnalyticWorldData Plain;
		AddPrism(Plain, 1, Circle(64, Size), 0.0, Height);
		for (auto& Face : Plain.Planes) Face.bSolidFace = false;
		FAnalyticWorldData Marked = Plain;
		for (auto& Face : Marked.Planes) Face.bRollingSurface = true;
		if (!Build(Plain) || !Build(Marked)) return false;
		TestNotEqual(TEXT("Two worlds, two identities"), Marked.StableHash(), Plain.StableHash());
		const Speed::FAnalyticStaticCollisionWorld MarkedWorld(Marked), PlainWorld(Plain);
		const FWorldQuery Query = Probe(FVector3d(Size + Wheel + 10.0, 0.0, 1000.0), FVector3d(Size + Wheel - 10.0, 0.0, 1000.0));
		TestTrue(TEXT("The marked joint answers"), MarkedWorld.SweepSingle(Query).bHit);
		TestFalse(TEXT("The plain joint does not"), PlainWorld.SweepSingle(Query).bHit);
	}
	return !HasAnyErrors();
}
#endif
