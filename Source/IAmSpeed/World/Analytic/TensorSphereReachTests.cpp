#if WITH_DEV_AUTOMATION_TESTS && !UE_BUILD_SHIPPING
#include "AnalyticWorldQuery.h"
#include "HAL/IConsoleManager.h"
#include "Math/RandomStream.h"
#include "Misc/AutomationTest.h"
#include "Misc/ScopeExit.h"

namespace
{
using namespace Speed::Analytic;

FTensorBezierPatch MakeBicubicPatch(const uint64 Id, TFunctionRef<FVector3d(int32, int32)> Point)
{
	FTensorBezierPatch Patch;
	Patch.SourceId = 1; Patch.SurfaceId = 10 + Id; Patch.FeatureId = 20 + Id;
	Patch.PrimitiveId = 30 + Id; Patch.CanonicalGroupId = 40;
	Patch.bQueryCollisionEnabled = true;
	Patch.BlockingChannels = MAX_uint64;
	Patch.Surface.DegreeU = 3; Patch.Surface.DegreeV = 3;
	for (int32 U = 0; U < 4; ++U)
		for (int32 V = 0; V < 4; ++V) Patch.Surface.ControlPoints.Add(Point(U, V));
	return Patch;
}

bool SameContact(const FWorldHit& A, const FWorldHit& B)
{
	const auto Same = [](const auto& X, const auto& Y) { return FMemory::Memcmp(&X, &Y, sizeof(X)) == 0; };
	return A.bHit == B.bHit && A.bStartPenetrating == B.bStartPenetrating && Same(A.Time, B.Time) &&
		Same(A.PenetrationDepth, B.PenetrationDepth) && Same(A.GeometricErrorBoundCm, B.GeometricErrorBoundCm) &&
		Same(A.Location, B.Location) && Same(A.Point, B.Point) && Same(A.QueryPoint, B.QueryPoint) && Same(A.Normal, B.Normal) &&
		A.QueryFeatureKind == B.QueryFeatureKind && A.SurfaceFeatureKind == B.SurfaceFeatureKind &&
		A.QueryFeatureIndex == B.QueryFeatureIndex && A.SurfaceFeatureIndex == B.SurfaceFeatureIndex &&
		A.SurfaceId == B.SurfaceId && A.FeatureId == B.FeatureId && A.PrimitiveId == B.PrimitiveId &&
		A.bSurfaceNormalMayVary == B.bSurfaceNormalMayVary && A.AnalyticProviderId == B.AnalyticProviderId;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedTensorSphereReachTest, "IAmSpeed.AnalyticWorld.TensorSphereReach",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

// Leaving out the cells a sphere cannot touch in time must never change the contact, nor
// the deepest overlap of a sphere that does not move, nor the hit of a ray, also when two facets are touched at the same instant or when the sphere starts inside.
bool FIAmSpeedTensorSphereReachTest::RunTest(const FString&)
{
	IConsoleVariable* Setting = IConsoleManager::Get().FindConsoleVariable(TEXT("p.IAmSpeed.AnalyticWorld.TensorSphereReach"));
	if (!TestNotNull(TEXT("Setting"), Setting)) return false;
	const int32 Before = Setting->GetInt();
	ON_SCOPE_EXIT { Setting->Set(Before, ECVF_SetByConsole); };

	// Two flat squares with uneven control points, so that they are cut into many
	// small cells, sharing one edge; then a quarter pipe that continues the second.
	constexpr double Uneven[4] = { 0.0, 20.0, 90.0, 400.0 };
	constexpr double K = 0.5522847498307936;
	const FVector2d Arc[4] = { {0.0, 0.0}, {300.0 * K, 0.0}, {300.0, 300.0 * (1.0 - K)}, {300.0, 300.0} };
	FAnalyticWorldData World, PlainWorld;
	World.TensorBezierPatches.Add(MakeBicubicPatch(1, [&](int32 U, int32 V) { return FVector3d(Uneven[U] - 400.0, Uneven[V], 0.0); }));
	World.TensorBezierPatches.Add(MakeBicubicPatch(2, [&](int32 U, int32 V) { return FVector3d(Uneven[U], Uneven[V], 0.0); }));
	World.TensorBezierPatches.Add(MakeBicubicPatch(3, [&](int32 U, int32 V) { return FVector3d(400.0 + Arc[U].X, Uneven[V], Arc[U].Y); }));
	PlainWorld.TensorBezierPatches = World.TensorBezierPatches;
	// The setting also prepares the oriented boxes of a new world. Without them the
	// search leaves fewer cells out, and must still find the same contact.
	FString Reason;
	Setting->Set(0, ECVF_SetByConsole);
	if (!TestTrue(TEXT("The surfaces are valid"), PlainWorld.FinalizeAndValidate(&Reason))) { AddError(Reason); return false; }
	Setting->Set(1, ECVF_SetByConsole);
	if (!TestTrue(TEXT("The surfaces are valid with their boxes"), World.FinalizeAndValidate(&Reason))) { AddError(Reason); return false; }
	TestEqual(TEXT("No box when not requested"), PlainWorld.TensorBezierPatches[0].ApproximationCellOrientedNodes.Num(), 0);
	TestEqual(TEXT("One box per node"), World.TensorBezierPatches[0].ApproximationCellOrientedNodes.Num(), World.TensorBezierPatches[0].ApproximationCellBvhNodes.Num());
	bool bInside = true;
	for (const FTensorBezierPatch& Patch : World.TensorBezierPatches)
		for (int32 Node = 0; Node < Patch.ApproximationCellOrientedNodes.Num(); ++Node)
		{
			TArray<int32> Stack = { Node };
			const FOrientedNodeBounds& Box = Patch.ApproximationCellOrientedNodes[Node];
			const FBox3d Wide = Box.Bounds.ExpandBy(1.0e-9);
			if (Node % 16 != 0) continue;
			while (!Stack.IsEmpty())
			{
				const FTriangleBvhNode& Current = Patch.ApproximationCellBvhNodes[Stack.Pop()];
				if (!Current.IsLeaf()) { Stack.Add(Current.LeftChild); Stack.Add(Current.RightChild); continue; }
				for (int32 Offset = 0; Offset < Current.IndexCount; ++Offset)
					for (const FVector3d& Corner : Patch.ApproximationCells[Patch.ApproximationCellBvhIndices[Current.FirstIndex + Offset]].Corners)
						bInside &= Wide.IsInsideOrOn(Box.ToLocal(Corner));
			}
		}
	TestTrue(TEXT("Every box holds all its facets"), bInside);

	const FWorldQueryService Full(World), Short(World), Plain(PlainWorld);
	FRandomStream Random(1);
	uint64 MaximumFull = 0, MaximumShort = 0;
	int32 Hits = 0, Inside = 0, StillHits = 0, RayHits = 0, Different = 0;
	constexpr int32 Total = 6000;
	for (int32 Index = 0; Index < Total; ++Index)
	{
		const FTensorBezierPatch& Patch = World.TensorBezierPatches[Index % 3];
		const auto& Cell = Patch.ApproximationCells[Random.RandHelper(Patch.ApproximationCells.Num())];
		const FVector3d Normal = FVector3d::CrossProduct(Cell.Corners[2] - Cell.Corners[0], Cell.Corners[3] - Cell.Corners[0]).GetSafeNormal() *
			(Random.RandHelper(2) ? 1.0 : -1.0);
		// Every other sphere aims at a shared corner or edge: an exact tie.
		const FVector3d Aim = Index % 4 == 0 ? Cell.Corners[0] : Index % 4 == 2 ? 0.5 * (Cell.Corners[0] + Cell.Corners[1]) :
			FMath::Lerp(Cell.Corners[0], Cell.Corners[3], double(Random.GetFraction()));
		FWorldQuery Query;
		Query.Shape = EQueryShape::Sphere;
		Query.bIncludeCompactPatches = true;
		Query.Radius = Random.FRandRange(4.0f, 90.0f);
		const double Height = Index % 5 == 0 ? Query.Radius - 2.0 : Index % 5 == 1 ? Query.Radius : Query.Radius + Random.FRandRange(0.0f, 30.0f);
		const FVector3d Slide(Random.FRandRange(-20.0f, 20.0f), Random.FRandRange(-20.0f, 20.0f), Random.FRandRange(-20.0f, 20.0f));
		Query.Start = Aim + Height * Normal;
		Query.End = Query.Start - double(Random.FRandRange(-10.0f, 50.0f)) * Normal + (Index % 3 == 0 ? FVector3d::ZeroVector : Slide);
		const bool bRay = Index % 7 == 1;
		if (bRay)
		{
			Query.Shape = EQueryShape::Ray;
			Query.Radius = 0.0;
			Query.Start = Aim + double(Random.FRandRange(1.0f, 20.0f)) * Normal + (Index % 2 ? Slide : FVector3d::ZeroVector);
			Query.End = 2.0 * Aim - Query.Start;
		}
		const bool bStill = Index % 7 == 0;
		if (bStill) Query.End = Query.Start;
		else if (Query.Start == Query.End) continue;
		const auto Play = [&](const FWorldQueryService& Service)
		{
			FWorldHit Hit;
			if (!bStill) Hit = Service.Sweep(Query);
			else if (!Service.TryFindDeepestOverlap(Query, Hit)) AddError(TEXT("The overlap search refused a sphere"));
			return Hit;
		};
		Setting->Set(0, ECVF_SetByConsole);
		const uint64 Facets0 = FWorldQueryService::GetCurvedSearchCounts().Facets;
		const FWorldHit Expected = Play(Full);
		const uint64 Facets1 = FWorldQueryService::GetCurvedSearchCounts().Facets;
		Setting->Set(2, ECVF_SetByConsole);
		const FWorldHit Hit = Play(Short);
		const uint64 Facets2 = FWorldQueryService::GetCurvedSearchCounts().Facets;
		Setting->Set(1, ECVF_SetByConsole);
		const FWorldHit PlainHit = Play(Plain);
		MaximumFull = FMath::Max(MaximumFull, Facets1 - Facets0);
		MaximumShort = FMath::Max(MaximumShort, Facets2 - Facets1);
		Hits += Expected.bHit; Inside += Expected.bStartPenetrating; StillHits += bStill && Expected.bHit; RayHits += bRay && Expected.bHit;
		if ((!SameContact(Hit, Expected) || !SameContact(PlainHit, Expected)) && ++Different <= 10)
			AddError(FString::Printf(TEXT("Other contact for sphere %d radius %.17g start %s end %s: full %d %.17g, short %d %.17g"), Index, Query.Radius,
				*Query.Start.ToString(), *Query.End.ToString(), Expected.bHit, Expected.Time, Hit.bHit, Hit.Time));
	}
	AddInfo(FString::Printf(TEXT("cells=%d hits=%d inside=%d still=%d rays=%d different=%d facets full max=%llu short max=%llu"),
		World.TensorBezierPatches[0].ApproximationCells.Num(), Hits, Inside, StillHits, RayHits, Different, MaximumFull, MaximumShort));
	TestEqual(TEXT("Same contact, to the bit"), Different, 0);
	// A count, not a time: about eight times fewer facets when written, at least four required.
	TestTrue(TEXT("The dearest search tests far fewer facets"), 4 * MaximumShort <= MaximumFull);
	TestTrue(TEXT("Enough contacts and initial overlaps"), Hits > Total / 3 && Inside > 200 && StillHits > 50 && RayHits > 200);
	return !HasAnyErrors();
}
#endif
