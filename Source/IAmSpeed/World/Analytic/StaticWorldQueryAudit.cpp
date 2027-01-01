#include "StaticWorldQueryAudit.h"
#include "Engine/World.h"
#include "JoinedAnalyticQueryPrefetch1075.h"
#include "IAmSpeed/SubBodies/Solid/SWheelSubBody.h"
#include <limits>
#include "TorusWorldQuery.h"
#include "IAmSpeed/SubBodies/Solid/TorusSphereSweep.h"
#include <stdexcept>

#include "AnalyticWorldData.h"
#include "AnalyticWorldQuery.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "IAmSpeed/World/Subsystem/SpeedWorldSubsystem.h"
#include "IAmSpeed/World/Collision/StaticCollisionWorld.h"
#include "IAmSpeed/World/Collision/PreparedCanonicalStaticQueryService.h"
#include "IAmSpeed/World/Collision/CollisionResponseMask.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#endif

namespace Speed::Analytic
{
namespace
{
	TAutoConsoleVariable<int32> CVarAuditEnabled(
		TEXT("p.IAmSpeed.StaticWorldQuery.Audit"), 0,
		TEXT("Logs a deterministic hash of every static-world query reached by each canonical frame."));
	TAutoConsoleVariable<int32> CVarShadowEnabled(
		TEXT("p.IAmSpeed.AnalyticWorld.Shadow"), 0,
		TEXT("Runs the immutable analytical world beside Unreal static queries; never changes authority."));
	TAutoConsoleVariable<int32> CVarMeshShadowEnabled(
		TEXT("p.IAmSpeed.AnalyticWorld.MeshShadow"), 0,
		TEXT("Includes baked triangle faces in analytical shadow queries; never changes authority."));
	TAutoConsoleVariable<int32> CVarCompactShadowEnabled(
		TEXT("p.IAmSpeed.AnalyticWorld.CompactShadow"), 0,
		TEXT("Includes compact analytical patches in shadow queries; never changes authority."));
	TAutoConsoleVariable<int32> CVarCompactShadowDetailEnabled(
		TEXT("p.IAmSpeed.AnalyticWorld.CompactShadow.Detail"), 0,
		TEXT("Logs compact-patch shadow hits for bounded divergence classification."));
	TAutoConsoleVariable<int32> CVarCompactAuthorityEnabled(
		TEXT("p.IAmSpeed.AnalyticWorld.CompactAuthority"), 0,
		TEXT("Experimental: replaces audited Unreal static queries with compact patches."));
	TAutoConsoleVariable<int32> CVarAuthorityChaosShadowEnabled(
		TEXT("p.IAmSpeed.AnalyticWorld.AuthorityChaosShadow"), 0,
		TEXT("Diagnostic only: replays the first authoritative analytical Box hit through UWorld/Chaos without changing its result."));
	TAutoConsoleVariable<int32> CVarResidualSelectionAuditEnabled(
		TEXT("p.IAmSpeed.AnalyticWorld.ResidualSelectionAudit"), 0,
		TEXT("Diagnostic only: logs the first strict residual-triangle selection in each physical frame."));
	TAutoConsoleVariable<int32> CVarStrictQueryDetailEnabled(
		TEXT("p.IAmSpeed.AnalyticWorld.StrictQueryDetail"), 0,
		TEXT("Strict analytical query diagnostics.\n")
		TEXT("0: disabled (default)\n")
		TEXT("1: compact provider-set transitions plus the first miss in a frame\n")
		TEXT("2: every strict query; use only for very short captures"));
	TAutoConsoleVariable<int32> CVarStrictQueryDetailFrameStart(
		TEXT("p.IAmSpeed.AnalyticWorld.StrictQueryDetail.FrameStart"), -1,
		TEXT("Optional inclusive canonical-frame lower bound for StrictQueryDetail logs; negative disables the bound."));
	TAutoConsoleVariable<int32> CVarStrictQueryDetailFrameEnd(
		TEXT("p.IAmSpeed.AnalyticWorld.StrictQueryDetail.FrameEnd"), -1,
		TEXT("Optional inclusive canonical-frame upper bound for StrictQueryDetail logs; negative disables the bound."));
	TAutoConsoleVariable<int32> CVarStaticCollisionBackend(
		TEXT("p.IAmSpeed.StaticCollision.Backend"), 2,
		TEXT("Static collision backend: 0=UnrealLegacy, 1=AnalyticHybrid, 2=SurfaceAnalytic. SurfaceAnalytic never falls back to UWorld."));
	TAutoConsoleVariable<float> CVarPointToleranceCm(
		TEXT("p.IAmSpeed.AnalyticWorld.Shadow.PointToleranceCm"), 0.1f,
		TEXT("Maximum point/location difference reported equal in analytical shadow mode."));
	TAutoConsoleVariable<float> CVarNormalTolerance(
		TEXT("p.IAmSpeed.AnalyticWorld.Shadow.NormalTolerance"), 1.0e-4f,
		TEXT("Maximum normal vector distance reported equal in analytical shadow mode."));
	TAutoConsoleVariable<float> CVarTimeTolerance(
		TEXT("p.IAmSpeed.AnalyticWorld.Shadow.TimeTolerance"), 1.0e-6f,
		TEXT("Maximum normalized sweep-time difference reported equal in analytical shadow mode."));
	TAutoConsoleVariable<float> CVarPenetrationToleranceCm(
		TEXT("p.IAmSpeed.AnalyticWorld.Shadow.PenetrationToleranceCm"), 0.1f,
		TEXT("Maximum penetration-depth difference reported equal in analytical shadow mode."));

	constexpr uint64 AuditFnvOffset = 14695981039346656037ull;
	constexpr uint64 AuditFnvPrime = 1099511628211ull;

	struct FPreviousTransition
	{
		bool bLegacyHit = false;
		bool bAnalyticHit = false;
		uint64 LegacyFeature = 0;
		uint64 AnalyticFeature = 0;
	};

	struct FFrameState
	{
		bool bActive = false;
		bool bFirstDivergenceReported = false;
		bool bFirstHitDivergenceReported = false;
		uint64 Frame = 0;
		uint32 QueryCount = 0;
		uint32 LegacySweepCount = 0;
		uint32 AuthorityAttemptCount = 0;
		uint32 AuthorityCoveredCount = 0;
        uint32 CanonicalPoseClearCount = 0;
		uint32 AuthorityFallbackCount = 0;
		uint32 StrictMissingWorldCount = 0;
		uint32 ResidualSelectionDetailCount = 0;
		uint32 StrictHitCount = 0;
		uint32 StrictMissCount = 0;
		uint32 PreviousStrictMissCount = 0;
		uint32 StrictFirstMissAuthorityAttempt = 0;
		bool bStrictFirstMissCaptured = false;
		bool bHasPreviousStrictProviderHash = false;
		double AuthorityMilliseconds = 0.0;
		double MaximumAuthorityMilliseconds = 0.0;
		uint64 LegacyHash = AuditFnvOffset;
		uint64 AnalyticHash = AuditFnvOffset;
		uint64 PreviousStrictProviderHash = 0;
		FWorldQuery StrictFirstMissQuery;
		const FAnalyticWorldData* World = nullptr;
		const USpeedWorldSubsystem* RuntimeBridge = nullptr;
		const Speed::IStaticCollisionWorld* StaticWorld = nullptr;
		const UWorld* QueryWorld = nullptr;
		TArray<FPreviousTransition> PreviousTransitions;
		TArray<uint64, TInlineAllocator<16>> StrictProviderIds;
		uint32 MatchCount = 0;
		uint32 MismatchCount = 0;
		uint32 FieldMismatches[9] = {};
	};

	thread_local FFrameState GStaticWorldAuditFrame;

	// Canonical queries share one immutable bridge for the duration of the frame.
	// Calls outside that frame, or against another world, retain ordinary lookup.
	const USpeedWorldSubsystem* ResolveRuntimeBridge(UWorld* QueryWorld)
	{
		if (QueryWorld && GStaticWorldAuditFrame.bActive && GStaticWorldAuditFrame.QueryWorld == QueryWorld && GStaticWorldAuditFrame.RuntimeBridge)
		{
			return GStaticWorldAuditFrame.RuntimeBridge;
		}
		return QueryWorld ? QueryWorld->GetSubsystem<USpeedWorldSubsystem>() : nullptr;
	}

	Speed::EStaticCollisionBackend SelectedBackend()
	{
		const int32 Requested = FMath::Clamp(
			CVarStaticCollisionBackend.GetValueOnAnyThread(), 0, 2);
		if (Requested == 0 &&
			CVarCompactAuthorityEnabled.GetValueOnAnyThread() != 0)
		{
			return Speed::EStaticCollisionBackend::AnalyticHybrid;
		}
		return static_cast<Speed::EStaticCollisionBackend>(Requested);
	}

	void AuditHashBytes(uint64& Hash, const void* Data, SIZE_T Size)
	{
		const uint8* Bytes = static_cast<const uint8*>(Data);
		for (SIZE_T Index = 0; Index < Size; ++Index)
		{
			Hash ^= Bytes[Index];
			Hash *= AuditFnvPrime;
		}
	}

	template <typename T>
	void AuditHashValue(uint64& Hash, const T& Value)
	{
		AuditHashBytes(Hash, &Value, sizeof(T));
	}

	void HashVector(uint64& Hash, const FVector& Value)
	{
		AuditHashValue(Hash, Value.X);
		AuditHashValue(Hash, Value.Y);
		AuditHashValue(Hash, Value.Z);
	}

	const TCHAR* SiteName(const EStaticQuerySite Site)
	{
		switch (Site)
		{
		case EStaticQuerySite::SolidSweep: return TEXT("SolidSweep");
		case EStaticQuerySite::SensorSweep: return TEXT("SensorSweep");
		case EStaticQuerySite::SubBodySweep: return TEXT("SubBodySweep");
		case EStaticQuerySite::WheelSuspensionProbe: return TEXT("WheelSuspensionProbe");
		case EStaticQuerySite::WheelEstablishedSupportProbe: return TEXT("WheelEstablishedSupportProbe");
		case EStaticQuerySite::RayWheelSuspensionProbe: return TEXT("RayWheelSuspensionProbe");
		case EStaticQuerySite::RayWheelEstablishedSupportProbe: return TEXT("RayWheelEstablishedSupportProbe");
		case EStaticQuerySite::BoxPenetrationProjection: return TEXT("BoxPenetrationProjection");
		case EStaticQuerySite::SpherePenetrationProjection: return TEXT("SpherePenetrationProjection");
		case EStaticQuerySite::SpherePenetrationResidual: return TEXT("SpherePenetrationResidual");
		case EStaticQuerySite::BoxPersistentSupportProbe: return TEXT("BoxPersistentSupportProbe");
		default: return TEXT("Unknown");
		}
	}

	uint64 LegacySurfaceId(const FHitResult& Hit)
	{
		const UPrimitiveComponent* Component = Hit.Component.Get();
		const AActor* Owner = Component ? Component->GetOwner() : nullptr;
		return Owner ? StableStringId(Owner->GetPathName()) : 0;
	}

	uint64 LegacyFeatureId(const FHitResult& Hit)
	{
		const uint64 SurfaceId = LegacySurfaceId(Hit);
		return SurfaceId == 0 ? 0 : CombineStableIds(
			SurfaceId, static_cast<uint64>(EFeatureKind::Interior) + 1ull);
	}

	FWorldQuery MakeQuery(
		const FVector& Start,
		const FVector& End,
		const FQuat& Rotation,
		const FCollisionShape& Shape,
		const uint8 TraceChannel,
		const uint64 ObjectTypes,
		const bool bObjectQuery,
		const FCollisionResponseParams* ResponseParams = nullptr)
	{
		FWorldQuery Query;
		Query.Start = FVector3d(Start);
		Query.End = FVector3d(End);
		Query.Rotation = FQuat4d(Rotation);
		Query.TraceChannel = TraceChannel;
		Query.ObjectTypes = ObjectTypes;
		if (!bObjectQuery && ResponseParams)
		{
			Query.BlockingObjectTypes = GetBlockingResponseMask(ResponseParams->CollisionResponse);
		}
		Query.bObjectQuery = bObjectQuery;
		Query.bApplyCollisionFilter = true;
		Query.bIncludeCompactPatches =
			CVarCompactShadowEnabled.GetValueOnAnyThread() != 0;
		Query.bIncludeTriangles =
			CVarMeshShadowEnabled.GetValueOnAnyThread() != 0;
		if (Shape.IsSphere())
		{
			Query.Shape = EQueryShape::Sphere;
			Query.Radius = Shape.GetSphereRadius();
		}
		else if (Shape.IsBox())
		{
			Query.Shape = EQueryShape::Box;
			Query.HalfExtent = FVector3d(Shape.GetExtent());
		}
		else
		{
			Query.Shape = EQueryShape::Ray;
		}
		return Query;
	}

	FHitResult ToUnrealHit(
		const FWorldQuery& Query, const FWorldHit& Analytic,
		const USpeedWorldSubsystem* RuntimeBridge)
	{
		FHitResult Result;
		if (!Analytic.bHit) return Result;
		Result.bBlockingHit = true;
		Result.bStartPenetrating = Analytic.bStartPenetrating;
		Result.Time = static_cast<float>(Analytic.Time);
		Result.Distance = static_cast<float>(
			(Query.End - Query.Start).Length() * Analytic.Time);
		Result.Location = FVector(Analytic.Location);
		Result.ImpactPoint = FVector(Analytic.Point);
		Result.Normal = FVector(Analytic.Normal);
		Result.ImpactNormal = FVector(Analytic.Normal);
		Result.PenetrationDepth = static_cast<float>(Analytic.PenetrationDepth);
		Result.TraceStart = FVector(Query.Start);
		Result.TraceEnd = FVector(Query.End);
		Result.FaceIndex = static_cast<int32>(
			Analytic.PrimitiveId & 0x7fffffffull);
		if (RuntimeBridge && Analytic.SourceId != 0)
		{
			Result.Component = RuntimeBridge->FindAnalyticSourceComponent(
				Analytic.SourceId);
		}
		return Result;
	}

	void AuditResidualSelection(
		const FWorldQuery& Query,
		const FWorldHit& AuthorityHit,
		const Speed::IStaticCollisionWorld& StaticWorld)
	{
		if (CVarResidualSelectionAuditEnabled.GetValueOnAnyThread() == 0 ||
			GStaticWorldAuditFrame.ResidualSelectionDetailCount != 0 || !AuthorityHit.bHit ||
			!Query.bIncludeTriangles)
		{
			return;
		}

		FWorldQuery PolishedQuery = Query;
		PolishedQuery.bIncludeTriangles = false;
		const FWorldHit PolishedHit = StaticWorld.SweepSingle(PolishedQuery);
		const bool bSameProvider = PolishedHit.bHit &&
			PolishedHit.SourceId == AuthorityHit.SourceId &&
			PolishedHit.SurfaceId == AuthorityHit.SurfaceId &&
			PolishedHit.PrimitiveId == AuthorityHit.PrimitiveId;
		if (bSameProvider)
		{
			return;
		}
		FWorldQuery NormalRayQuery = PolishedQuery;
		NormalRayQuery.Shape = EQueryShape::Ray;
		NormalRayQuery.Radius = 0.0;
		NormalRayQuery.HalfExtent = FVector3d::ZeroVector;
		NormalRayQuery.Rotation = FQuat4d::Identity;
		NormalRayQuery.Start = AuthorityHit.Point + 100.0 * AuthorityHit.Normal;
		NormalRayQuery.End = AuthorityHit.Point - 100.0 * AuthorityHit.Normal;
		const FWorldHit NormalRayHit = StaticWorld.SweepSingle(NormalRayQuery);
		if (GStaticWorldAuditFrame.World)
		{
			FBox3d QueryBounds(EForceInit::ForceInit);
			QueryBounds += Query.Start;
			QueryBounds += Query.End;
			if (Query.Shape == EQueryShape::Sphere)
			{
				QueryBounds = QueryBounds.ExpandBy(Query.Radius);
			}
			else if (Query.Shape == EQueryShape::Box)
			{
				QueryBounds = QueryBounds.ExpandBy(Query.HalfExtent.Length());
			}
			static thread_local TSet<uint64> LoggedCandidateSurfaces;
			for (const FPiecewiseTensorBezierPatch& Patch :
				GStaticWorldAuditFrame.World->PiecewiseTensorBezierPatches)
			{
				if (!Patch.Bounds.Intersect(QueryBounds) ||
					LoggedCandidateSurfaces.Contains(Patch.SurfaceId))
				{
					continue;
				}
				LoggedCandidateSurfaces.Add(Patch.SurfaceId);
				const bool bCanBlock = Query.bObjectQuery
					? Patch.ObjectType < 64 &&
						(Query.ObjectTypes & (1ull << Patch.ObjectType)) != 0
					: Query.TraceChannel < 64 &&
						(Patch.BlockingChannels & (1ull << Query.TraceChannel)) != 0 &&
						Patch.ObjectType < 64 &&
						(Query.BlockingObjectTypes & (1ull << Patch.ObjectType)) != 0;
				UE_LOG(LogTemp, Display,
					TEXT("[AnalyticResidualCandidate] Frame=%llu Surface=%016llX Primitive=%016llX Group=%016llX BoundsMin=%s BoundsMax=%s Cells=%d ObjectType=%u BlockingChannels=%016llX QueryTraceChannel=%u QueryBlockingObjectTypes=%016llX QueryEnabled=%d Authority=%d CanBlock=%d"),
					GStaticWorldAuditFrame.Frame, Patch.SurfaceId, Patch.PrimitiveId,
					Patch.CanonicalGroupId, *FVector(Patch.Bounds.Min).ToString(),
					*FVector(Patch.Bounds.Max).ToString(), Patch.Cells.Num(),
					Patch.ObjectType, Patch.BlockingChannels, Query.TraceChannel,
					Query.BlockingObjectTypes, Patch.bQueryCollisionEnabled ? 1 : 0,
					Patch.bAuthorityEligible ? 1 : 0, bCanBlock ? 1 : 0);
			}
		}

		++GStaticWorldAuditFrame.ResidualSelectionDetailCount;
		UE_LOG(LogTemp, Display,
			TEXT("[AnalyticResidualSelection] Frame=%llu Shape=%u Start=%s End=%s Rotation=%s HalfExtent=%s Radius=%.17g RequiredSource=%016llX RequiredSurface=%016llX RequiredGroup=%016llX ResidualTime=%.17g ResidualPoint=%s ResidualNormal=%s ResidualSource=%016llX ResidualSurface=%016llX ResidualFeature=%016llX ResidualPrimitive=%016llX PolishedHit=%d PolishedTime=%.17g PolishedPoint=%s PolishedNormal=%s PolishedSource=%016llX PolishedSurface=%016llX PolishedFeature=%016llX PolishedPrimitive=%016llX NormalRayHit=%d NormalRayTime=%.17g NormalRayPoint=%s NormalRayNormal=%s NormalRaySource=%016llX NormalRaySurface=%016llX NormalRayFeature=%016llX NormalRayPrimitive=%016llX"),
			GStaticWorldAuditFrame.Frame, static_cast<uint8>(Query.Shape),
			*FVector(Query.Start).ToString(), *FVector(Query.End).ToString(),
			*FQuat(Query.Rotation).ToString(), *FVector(Query.HalfExtent).ToString(),
			Query.Radius, Query.RequiredSourceId, Query.RequiredSurfaceId,
			Query.RequiredCanonicalGroupId, AuthorityHit.Time,
			*FVector(AuthorityHit.Point).ToString(),
			*FVector(AuthorityHit.Normal).ToString(), AuthorityHit.SourceId,
			AuthorityHit.SurfaceId, AuthorityHit.FeatureId,
			AuthorityHit.PrimitiveId, PolishedHit.bHit ? 1 : 0,
			PolishedHit.Time, *FVector(PolishedHit.Point).ToString(),
			*FVector(PolishedHit.Normal).ToString(), PolishedHit.SourceId,
			PolishedHit.SurfaceId, PolishedHit.FeatureId,
			PolishedHit.PrimitiveId, NormalRayHit.bHit ? 1 : 0,
			NormalRayHit.Time, *FVector(NormalRayHit.Point).ToString(),
			*FVector(NormalRayHit.Normal).ToString(), NormalRayHit.SourceId,
			NormalRayHit.SurfaceId, NormalRayHit.FeatureId,
			NormalRayHit.PrimitiveId);
	}

	void LogStrictQueryDetail(
		const FWorldQuery& Query,
		const FWorldHit& Hit,
		const uint32 AuthorityAttempt,
		const Speed::IStaticCollisionWorld& StaticWorld,
		const bool bOverlapQuery = false)
	{
		const int32 DetailMode =
			CVarStrictQueryDetailEnabled.GetValueOnAnyThread();
		if (DetailMode <= 0)
		{
			return;
		}
		const int32 DetailFrameStart =
			CVarStrictQueryDetailFrameStart.GetValueOnAnyThread();
		const int32 DetailFrameEnd =
			CVarStrictQueryDetailFrameEnd.GetValueOnAnyThread();
		if ((DetailFrameStart >= 0 &&
				GStaticWorldAuditFrame.Frame < static_cast<uint64>(DetailFrameStart)) ||
			(DetailFrameEnd >= 0 &&
				GStaticWorldAuditFrame.Frame > static_cast<uint64>(DetailFrameEnd)))
		{
			return;
		}
		if (Hit.bHit)
		{
			++GStaticWorldAuditFrame.StrictHitCount;
			if (Hit.PrimitiveId != 0)
			{
				GStaticWorldAuditFrame.StrictProviderIds.AddUnique(Hit.PrimitiveId);
			}
		}
		else
		{
			++GStaticWorldAuditFrame.StrictMissCount;
		}
		if (DetailMode == 1)
		{
			if (Hit.bHit || GStaticWorldAuditFrame.bStrictFirstMissCaptured)
			{
				return;
			}
			GStaticWorldAuditFrame.bStrictFirstMissCaptured = true;
			GStaticWorldAuditFrame.StrictFirstMissAuthorityAttempt = AuthorityAttempt;
			GStaticWorldAuditFrame.StrictFirstMissQuery = Query;
			return;
		}
		UE_LOG(LogTemp, Display,
			TEXT("[AnalyticStrictQuery] Frame=%llu Attempt=%u TorusTrajectory=%d Shape=%u Start=%s End=%s Rotation=%s HalfExtent=%s Radius=%.17g RequiredSource=%016llX RequiredSurface=%016llX RequiredGroup=%016llX Hit=%d StartPenetrating=%d PenetrationDepth=%.17g ErrorCm=%.17g Time=%.17g Point=%s Normal=%s Source=%016llX Surface=%016llX Feature=%016llX Primitive=%016llX CanonicalGroup=%016llX"),
			GStaticWorldAuditFrame.Frame, AuthorityAttempt, Query.bExcludeTori ? 1 : 0, static_cast<uint8>(Query.Shape),
			*FVector(Query.Start).ToString(), *FVector(Query.End).ToString(),
			*FQuat(Query.Rotation).ToString(), *FVector(Query.HalfExtent).ToString(),
			Query.Radius, Query.RequiredSourceId, Query.RequiredSurfaceId,
			Query.RequiredCanonicalGroupId, Hit.bHit ? 1 : 0,
			Hit.bStartPenetrating ? 1 : 0, Hit.PenetrationDepth,
			Hit.GeometricErrorBoundCm, Hit.Time,
			*FVector(Hit.Point).ToString(), *FVector(Hit.Normal).ToString(),
			Hit.SourceId, Hit.SurfaceId, Hit.FeatureId, Hit.PrimitiveId,
			Hit.CanonicalGroupId);
		if (!Hit.bHit)
		{
			FWorldQuery ResidualQuery = Query;
			ResidualQuery.bIncludeTriangles = true;
			FWorldHit ResidualHit;
			if (bOverlapQuery) StaticWorld.TryFindDeepestOverlap(ResidualQuery, ResidualHit);
			else ResidualHit = StaticWorld.SweepSingle(ResidualQuery);
			UE_LOG(LogTemp, Display,
				TEXT("[AnalyticStrictResidual] Frame=%llu Attempt=%u Hit=%d StartPenetrating=%d PenetrationDepth=%.17g Time=%.17g Point=%s Normal=%s Source=%016llX Surface=%016llX Feature=%016llX Primitive=%016llX CanonicalGroup=%016llX"),
				GStaticWorldAuditFrame.Frame, AuthorityAttempt, ResidualHit.bHit ? 1 : 0,
				ResidualHit.bStartPenetrating ? 1 : 0,
				ResidualHit.PenetrationDepth, ResidualHit.Time,
				*FVector(ResidualHit.Point).ToString(),
				*FVector(ResidualHit.Normal).ToString(), ResidualHit.SourceId,
				ResidualHit.SurfaceId, ResidualHit.FeatureId,
				ResidualHit.PrimitiveId, ResidualHit.CanonicalGroupId);
		}
	}

	void ReportDivergence(
		const EStaticQuerySite Site, const uint32 QueryOrdinal, const TCHAR* Field,
		const FWorldQuery& Query, const bool bLegacyHit,
		const FHitResult& Legacy, const FWorldHit& Analytic)
	{
		if (GStaticWorldAuditFrame.bFirstDivergenceReported)
		{
			return;
		}
		GStaticWorldAuditFrame.bFirstDivergenceReported = true;
		UE_LOG(LogTemp, Warning,
			TEXT("[AnalyticShadowFirstDivergence] Frame=%llu Query=%u Site=%s Field=%s"),
			GStaticWorldAuditFrame.Frame, QueryOrdinal, SiteName(Site), Field);
		const UPrimitiveComponent* LegacyComponent = Legacy.Component.Get();
		const AActor* LegacyOwner = LegacyComponent ? LegacyComponent->GetOwner() : nullptr;
		UE_LOG(LogTemp, Display,
			TEXT("[AnalyticShadowFirstDivergenceDetail] Frame=%llu Query=%u Site=%s Shape=%u Start=%s End=%s Rotation=%s HalfExtent=%s Radius=%.17g TraceChannel=%u ObjectTypes=%016llX BlockingObjectTypes=%016llX LegacyHit=%d LegacyTime=%.9g LegacyLocation=%s LegacyPoint=%s LegacyNormal=%s LegacyStartPenetrating=%d LegacyPenetrationDepth=%.9g LegacyOwner=%s LegacyComponent=%s LegacyFace=%d AnalyticHit=%d AnalyticTime=%.17g AnalyticLocation=%s AnalyticPoint=%s AnalyticNormal=%s AnalyticStartPenetrating=%d AnalyticPenetrationDepth=%.17g AnalyticSource=%016llX AnalyticSurface=%016llX AnalyticFeature=%016llX AnalyticPrimitive=%016llX"),
			GStaticWorldAuditFrame.Frame, QueryOrdinal, SiteName(Site), static_cast<uint8>(Query.Shape),
			*FVector(Query.Start).ToString(), *FVector(Query.End).ToString(),
			*FQuat(Query.Rotation).ToString(), *FVector(Query.HalfExtent).ToString(),
			Query.Radius, Query.TraceChannel, Query.ObjectTypes,
			Query.BlockingObjectTypes, bLegacyHit ? 1 : 0,
			bLegacyHit ? Legacy.Time : 1.0f,
			bLegacyHit ? *Legacy.Location.ToString() : TEXT("None"),
			bLegacyHit ? *Legacy.ImpactPoint.ToString() : TEXT("None"),
			bLegacyHit ? *Legacy.ImpactNormal.ToString() : TEXT("None"),
			bLegacyHit && Legacy.bStartPenetrating ? 1 : 0,
			bLegacyHit ? Legacy.PenetrationDepth : 0.0f,
			LegacyOwner ? *LegacyOwner->GetPathName() : TEXT("None"),
			LegacyComponent ? *LegacyComponent->GetPathName() : TEXT("None"),
			bLegacyHit ? Legacy.FaceIndex : INDEX_NONE, Analytic.bHit ? 1 : 0,
			Analytic.Time, *FVector(Analytic.Location).ToString(),
			*FVector(Analytic.Point).ToString(), *FVector(Analytic.Normal).ToString(),
			Analytic.bStartPenetrating ? 1 : 0, Analytic.PenetrationDepth,
			Analytic.SourceId, Analytic.SurfaceId, Analytic.FeatureId,
			Analytic.PrimitiveId);
	}

	void ReportHitDivergence(
		const EStaticQuerySite Site, const uint32 QueryOrdinal,
		const FWorldQuery& Query, const bool bLegacyHit,
		const FHitResult& Legacy, const FWorldHit& Analytic)
	{
		if (GStaticWorldAuditFrame.bFirstHitDivergenceReported) return;
		GStaticWorldAuditFrame.bFirstHitDivergenceReported = true;
		const UPrimitiveComponent* LegacyComponent = Legacy.Component.Get();
		UE_LOG(LogTemp, Display,
			TEXT("[AnalyticShadowFirstHitDivergence] Frame=%llu Query=%u Site=%s Shape=%u Start=%s End=%s Rotation=%s HalfExtent=%s Radius=%.17g LegacyHit=%d LegacyTime=%.9g LegacyPoint=%s LegacyNormal=%s LegacyStartPenetrating=%d LegacyPenetrationDepth=%.9g LegacyComponent=%s LegacyFace=%d AnalyticHit=%d AnalyticTime=%.17g AnalyticPoint=%s AnalyticNormal=%s AnalyticStartPenetrating=%d AnalyticPenetrationDepth=%.17g AnalyticSource=%016llX AnalyticSurface=%016llX AnalyticFeature=%016llX AnalyticPrimitive=%016llX"),
			GStaticWorldAuditFrame.Frame, QueryOrdinal, SiteName(Site),
			static_cast<uint8>(Query.Shape), *FVector(Query.Start).ToString(),
			*FVector(Query.End).ToString(), *FQuat(Query.Rotation).ToString(),
			*FVector(Query.HalfExtent).ToString(), Query.Radius,
			bLegacyHit ? 1 : 0, bLegacyHit ? Legacy.Time : 1.0f,
			bLegacyHit ? *Legacy.ImpactPoint.ToString() : TEXT("None"),
			bLegacyHit ? *Legacy.ImpactNormal.ToString() : TEXT("None"),
			bLegacyHit && Legacy.bStartPenetrating ? 1 : 0,
			bLegacyHit ? Legacy.PenetrationDepth : 0.0f,
			LegacyComponent ? *LegacyComponent->GetPathName() : TEXT("None"),
			bLegacyHit ? Legacy.FaceIndex : INDEX_NONE,
			Analytic.bHit ? 1 : 0, Analytic.Time,
			*FVector(Analytic.Point).ToString(), *FVector(Analytic.Normal).ToString(),
			Analytic.bStartPenetrating ? 1 : 0, Analytic.PenetrationDepth,
			Analytic.SourceId, Analytic.SurfaceId, Analytic.FeatureId,
			Analytic.PrimitiveId);
	}

	void HashLegacyHit(uint64& Hash, const bool bHit, const FHitResult& Hit)
	{
		AuditHashValue(Hash, bHit);
		if (!bHit)
		{
			return;
		}
		AuditHashValue(Hash, Hit.Time);
		HashVector(Hash, Hit.Location);
		HashVector(Hash, Hit.ImpactPoint);
		HashVector(Hash, Hit.ImpactNormal);
		AuditHashValue(Hash, Hit.bStartPenetrating);
		AuditHashValue(Hash, Hit.PenetrationDepth);
		const uint64 SurfaceId = LegacySurfaceId(Hit);
		const uint64 FeatureId = LegacyFeatureId(Hit);
		AuditHashValue(Hash, SurfaceId);
		AuditHashValue(Hash, FeatureId);
		AuditHashValue(Hash, Hit.FaceIndex);
	}

	void HashAnalyticHit(uint64& Hash, const FWorldHit& Hit)
	{
		AuditHashValue(Hash, Hit.bHit);
		if (!Hit.bHit)
		{
			return;
		}
		AuditHashValue(Hash, Hit.Time);
		AuditHashValue(Hash, Hit.Location.X);
		AuditHashValue(Hash, Hit.Location.Y);
		AuditHashValue(Hash, Hit.Location.Z);
		AuditHashValue(Hash, Hit.Point.X);
		AuditHashValue(Hash, Hit.Point.Y);
		AuditHashValue(Hash, Hit.Point.Z);
		AuditHashValue(Hash, Hit.QueryPoint.X);
		AuditHashValue(Hash, Hit.QueryPoint.Y);
		AuditHashValue(Hash, Hit.QueryPoint.Z);
		AuditHashValue(Hash, Hit.Normal.X);
		AuditHashValue(Hash, Hit.Normal.Y);
		AuditHashValue(Hash, Hit.Normal.Z);
		AuditHashValue(Hash, Hit.bStartPenetrating);
		AuditHashValue(Hash, Hit.PenetrationDepth);
		AuditHashValue(Hash, Hit.bSurfaceNormalMayVary);
		AuditHashValue(Hash, Hit.QueryFeatureKind);
		AuditHashValue(Hash, Hit.SurfaceFeatureKind);
		AuditHashValue(Hash, Hit.QueryFeatureIndex);
		AuditHashValue(Hash, Hit.SurfaceFeatureIndex);
		AuditHashValue(Hash, Hit.SurfaceId);
		AuditHashValue(Hash, Hit.FeatureId);
	}

	void Compare(
		const EStaticQuerySite Site,
		const uint32 QueryOrdinal,
		const FWorldQuery& Query,
		const bool bLegacyHit,
		const FHitResult& Legacy,
		const FWorldHit& Analytic)
	{
		if (GStaticWorldAuditFrame.PreviousTransitions.Num() <= static_cast<int32>(QueryOrdinal))
		{
			GStaticWorldAuditFrame.PreviousTransitions.SetNum(QueryOrdinal + 1);
		}
		FPreviousTransition& Previous = GStaticWorldAuditFrame.PreviousTransitions[QueryOrdinal];
		const uint64 LegacyFeature = bLegacyHit ? LegacyFeatureId(Legacy) : 0;
		const bool bLegacyTransition = Previous.bLegacyHit != bLegacyHit ||
			(Previous.bLegacyHit && Previous.LegacyFeature != LegacyFeature);
		const bool bAnalyticTransition = Previous.bAnalyticHit != Analytic.bHit ||
			(Previous.bAnalyticHit && Previous.AnalyticFeature != Analytic.FeatureId);
		Previous.bLegacyHit = bLegacyHit;
		Previous.bAnalyticHit = Analytic.bHit;
		Previous.LegacyFeature = LegacyFeature;
		Previous.AnalyticFeature = Analytic.FeatureId;

		const TCHAR* DivergenceField = nullptr;
		int32 DivergenceIndex = INDEX_NONE;
		if (bLegacyHit != Analytic.bHit)
		{
			ReportHitDivergence(
				Site, QueryOrdinal, Query, bLegacyHit, Legacy, Analytic);
			DivergenceField = TEXT("Hit");
			DivergenceIndex = 0;
		}
		else if (bLegacyHit &&
			FMath::Abs(static_cast<double>(Legacy.Time) - Analytic.Time) >
			CVarTimeTolerance.GetValueOnAnyThread())
		{
			DivergenceField = TEXT("Time");
			DivergenceIndex = 1;
		}
		else if (bLegacyHit &&
			FVector3d::Distance(FVector3d(Legacy.Location), Analytic.Location) >
			CVarPointToleranceCm.GetValueOnAnyThread())
		{
			DivergenceField = TEXT("Location");
			DivergenceIndex = 2;
		}
		else if (bLegacyHit &&
			FVector3d::Distance(FVector3d(Legacy.ImpactPoint), Analytic.Point) >
			CVarPointToleranceCm.GetValueOnAnyThread())
		{
			DivergenceField = TEXT("Point");
			DivergenceIndex = 3;
		}
		else if (bLegacyHit &&
			FVector3d::Distance(FVector3d(Legacy.ImpactNormal), Analytic.Normal) >
			CVarNormalTolerance.GetValueOnAnyThread())
		{
			DivergenceField = TEXT("Normal");
			DivergenceIndex = 4;
		}
		else if (bLegacyHit &&
			(LegacySurfaceId(Legacy) != Analytic.SurfaceId ||
				LegacyFeatureId(Legacy) != Analytic.FeatureId))
		{
			DivergenceField = TEXT("Feature");
			DivergenceIndex = 5;
		}
		else if (bLegacyHit && Legacy.bStartPenetrating !=
			Analytic.bStartPenetrating)
		{
			DivergenceField = TEXT("StartPenetrating");
			DivergenceIndex = 7;
		}
		else if (bLegacyHit && FMath::Abs(
			static_cast<double>(Legacy.PenetrationDepth) -
				Analytic.PenetrationDepth) >
			CVarPenetrationToleranceCm.GetValueOnAnyThread())
		{
			DivergenceField = TEXT("PenetrationDepth");
			DivergenceIndex = 8;
		}
		else if (bLegacyTransition != bAnalyticTransition)
		{
			DivergenceField = TEXT("Transition");
			DivergenceIndex = 6;
		}
		if (DivergenceField)
		{
			++GStaticWorldAuditFrame.MismatchCount;
			++GStaticWorldAuditFrame.FieldMismatches[DivergenceIndex];
			ReportDivergence(
				Site, QueryOrdinal, DivergenceField, Query, bLegacyHit, Legacy, Analytic);
		}
		else
		{
			++GStaticWorldAuditFrame.MatchCount;
		}
	}

	void Record(
		const EStaticQuerySite Site,
		const FVector& Start,
		const FVector& End,
		const FQuat& Rotation,
		const FCollisionShape& Shape,
		const uint8 TraceChannel,
		const uint64 ObjectTypes,
		const bool bObjectQuery,
		const FCollisionResponseParams* ResponseParams,
		const bool bHit,
		const FHitResult& UnrealHit,
		const uint64 RequiredSourceId = 0,
		const uint64 RequiredSurfaceId = 0,
		const uint64 RequiredCanonicalGroupId = 0)
	{
		if (!GStaticWorldAuditFrame.bActive)
		{
			return;
		}
		const uint32 QueryOrdinal = GStaticWorldAuditFrame.QueryCount++;
		// Authority counters remain live without paying for unused diagnostic
		// hashes and UObject path strings. Shadow comparison still needs both.
		if (!FStaticWorldQueryAudit::IsEnabled())
		{
			return;
		}
		AuditHashValue(GStaticWorldAuditFrame.LegacyHash, Site);
		HashVector(GStaticWorldAuditFrame.LegacyHash, Start);
		HashVector(GStaticWorldAuditFrame.LegacyHash, End);
		AuditHashValue(GStaticWorldAuditFrame.LegacyHash, Rotation.X);
		AuditHashValue(GStaticWorldAuditFrame.LegacyHash, Rotation.Y);
		AuditHashValue(GStaticWorldAuditFrame.LegacyHash, Rotation.Z);
		AuditHashValue(GStaticWorldAuditFrame.LegacyHash, Rotation.W);
		const FVector ShapeExtent = Shape.GetExtent();
		HashVector(GStaticWorldAuditFrame.LegacyHash, ShapeExtent);
		HashLegacyHit(GStaticWorldAuditFrame.LegacyHash, bHit, UnrealHit);

		if (!FStaticWorldQueryAudit::IsShadowEnabled() || !GStaticWorldAuditFrame.World)
		{
			return;
		}
		FWorldQuery Query = MakeQuery(
			Start, End, Rotation, Shape, TraceChannel, ObjectTypes, bObjectQuery,
			ResponseParams);
		Query.RequiredSourceId = RequiredSourceId;
		Query.RequiredSurfaceId = RequiredSurfaceId;
		Query.RequiredCanonicalGroupId = RequiredCanonicalGroupId;
		const FWorldHit AnalyticHit = FWorldQueryService(*GStaticWorldAuditFrame.World).Sweep(Query);
		AuditHashValue(GStaticWorldAuditFrame.AnalyticHash, Site);
		HashAnalyticHit(GStaticWorldAuditFrame.AnalyticHash, AnalyticHit);
		Compare(Site, QueryOrdinal, Query, bHit, UnrealHit, AnalyticHit);
		if (CVarCompactShadowDetailEnabled.GetValueOnAnyThread() != 0 &&
			CVarCompactShadowEnabled.GetValueOnAnyThread() != 0 &&
			Query.Shape == EQueryShape::Box)
		{
			UE_LOG(LogTemp, Display,
				TEXT("[AnalyticCompactShadowBoxQuery] Frame=%llu Query=%u Site=%s Start=%s End=%s Rotation=%s HalfExtent=%s LegacyHit=%d LegacyTime=%.9g LegacyPoint=%s LegacyNormal=%s LegacyStartPenetrating=%d LegacyPenetrationDepth=%.9g AnalyticHit=%d AnalyticTime=%.17g AnalyticPoint=%s AnalyticNormal=%s AnalyticStartPenetrating=%d AnalyticPenetrationDepth=%.17g Source=%016llX Surface=%016llX Feature=%016llX Primitive=%016llX CanonicalGroup=%016llX"),
				GStaticWorldAuditFrame.Frame, QueryOrdinal, SiteName(Site),
				*FVector(Query.Start).ToString(), *FVector(Query.End).ToString(),
				*FQuat(Query.Rotation).ToString(),
				*FVector(Query.HalfExtent).ToString(), bHit ? 1 : 0,
				bHit ? UnrealHit.Time : 1.0f,
				bHit ? *UnrealHit.ImpactPoint.ToString() : TEXT("None"),
				bHit ? *UnrealHit.ImpactNormal.ToString() : TEXT("None"),
				bHit && UnrealHit.bStartPenetrating ? 1 : 0,
				bHit ? UnrealHit.PenetrationDepth : 0.0f,
				AnalyticHit.bHit ? 1 : 0, AnalyticHit.Time,
				*FVector(AnalyticHit.Point).ToString(),
				*FVector(AnalyticHit.Normal).ToString(),
				AnalyticHit.bStartPenetrating ? 1 : 0,
				AnalyticHit.PenetrationDepth, AnalyticHit.SourceId,
				AnalyticHit.SurfaceId, AnalyticHit.FeatureId,
				AnalyticHit.PrimitiveId, AnalyticHit.CanonicalGroupId);
		}
		if (CVarCompactShadowDetailEnabled.GetValueOnAnyThread() != 0 &&
			CVarCompactShadowEnabled.GetValueOnAnyThread() != 0 &&
			AnalyticHit.bHit && AnalyticHit.PrimitiveId != 0)
		{
			UE_LOG(LogTemp, Display,
				TEXT("[AnalyticCompactShadowHit] Frame=%llu Query=%u Site=%s Shape=%u LegacyHit=%d LegacyTime=%.9g LegacyPoint=%s LegacyNormal=%s LegacyStartPenetrating=%d LegacyPenetrationDepth=%.9g AnalyticTime=%.17g AnalyticPoint=%s AnalyticNormal=%s AnalyticStartPenetrating=%d AnalyticPenetrationDepth=%.17g Surface=%016llX Feature=%016llX Primitive=%016llX CanonicalGroup=%016llX"),
				GStaticWorldAuditFrame.Frame, QueryOrdinal, SiteName(Site),
				static_cast<uint8>(Query.Shape), bHit ? 1 : 0,
				bHit ? UnrealHit.Time : 1.0f,
				bHit ? *UnrealHit.ImpactPoint.ToString() : TEXT("None"),
				bHit ? *UnrealHit.ImpactNormal.ToString() : TEXT("None"),
				bHit && UnrealHit.bStartPenetrating ? 1 : 0,
				bHit ? UnrealHit.PenetrationDepth : 0.0f,
				AnalyticHit.Time, *FVector(AnalyticHit.Point).ToString(),
				*FVector(AnalyticHit.Normal).ToString(),
				AnalyticHit.bStartPenetrating ? 1 : 0,
				AnalyticHit.PenetrationDepth, AnalyticHit.SurfaceId,
				AnalyticHit.FeatureId, AnalyticHit.PrimitiveId,
				AnalyticHit.CanonicalGroupId);
		}
	}
}

bool FStaticWorldQueryAudit::IsEnabled()
{
	return CVarAuditEnabled.GetValueOnAnyThread() != 0 || IsShadowEnabled();
}

bool FStaticWorldQueryAudit::IsShadowEnabled()
{
	return CVarShadowEnabled.GetValueOnAnyThread() != 0;
}

bool FStaticWorldQueryAudit::IsCompactAuthorityEnabled()
{
	return SelectedBackend() != Speed::EStaticCollisionBackend::UnrealLegacy;
}

bool FStaticWorldQueryAudit::IsSurfaceAnalyticBackend()
{
	return SelectedBackend() == Speed::EStaticCollisionBackend::SurfaceAnalytic;
}

bool FStaticWorldQueryAudit::IsAuthorityChaosShadowEnabled()
{
	return CVarAuthorityChaosShadowEnabled.GetValueOnAnyThread() != 0;
}

bool FStaticWorldQueryAudit::TryRecordEmptySingle(
	UWorld* World, const uint8 TraceChannel, const FCollisionResponseParams& ResponseParams)
{
	// The canonical frame owns an immutable world. Outside it, retain ordinary
	// lookup and missing-world/fallback diagnostics. Detailed audits keep their
	// original query representation, hashes and ordinal-dependent diagnostics.
	if (!World || !GStaticWorldAuditFrame.bActive || World != GStaticWorldAuditFrame.QueryWorld || !GStaticWorldAuditFrame.StaticWorld ||
		!IsSurfaceAnalyticBackend() || IsEnabled() ||
		CVarStrictQueryDetailEnabled.GetValueOnAnyThread() != 0 ||
		CVarResidualSelectionAuditEnabled.GetValueOnAnyThread() != 0 ||
		IsAuthorityChaosShadowEnabled())
		return false;
	if (TraceChannel < 64 && GetBlockingResponseMask(ResponseParams.CollisionResponse) != 0)
		return false;

	// Preserve the cheap query accounting. There is no authority kernel to time.
	++GStaticWorldAuditFrame.QueryCount;
	++GStaticWorldAuditFrame.AuthorityAttemptCount;
	++GStaticWorldAuditFrame.AuthorityCoveredCount;
	return true;
}

namespace
{
TAutoConsoleVariable<int32> CVarWheelQueryPrefetch1075(
    TEXT("p.IAmSpeed.Parallel.WheelQueryPrefetch1075"), 0,
    TEXT("Experimental joined wheel-ground query prefetch. Default off. Reuse requires exact current query/context/dt/type; all physical effects remain serial."));
thread_local FScopedWheelSuspensionPrefetch1075::FImpl* GJoinedPrefetch1075 = nullptr;
thread_local FAnalyticPrefetchConsumer1075 GPrefetchConsumer1075;
}
struct FScopedWheelSuspensionPrefetch1075::FImpl
{
    FJoinedAnalyticQueryCache1075 Cache;
    FAnalyticPrefetchStats1075 Stats;
    FImpl(TConstArrayView<FAnalyticPrefetchQuery1075> Entries,
        TConstArrayView<FWorldHit> Hits, const FAnalyticPrefetchContext1075& Context)
        : Cache(Entries, Hits, Context) {}
};
bool IsWheelSuspensionPrefetch1075Requested()
{
    return CVarWheelQueryPrefetch1075.GetValueOnAnyThread() != 0;
}
const TCHAR* WheelSuspensionPrefetch1075Status()
{
    return TEXT("DisabledCanonicalCacheAndOutputFEnvUnqualified");
}
bool IsWheelSuspensionPrefetch1075Enabled()
{
    // Deliberately neutralized: private and canonical query-cache hit/miss paths
    // can leave different output numeric status. No CVar can bypass this gate.
    return false;
}
FScopedWheelSuspensionPrefetch1075::FScopedWheelSuspensionPrefetch1075(
    TConstArrayView<TObjectPtr<USWheelSubBody>> Wheels, float Delta)
{
    if (!IsWheelSuspensionPrefetch1075Enabled()) return;
    FAnalyticPrefetchStats1075 Stats;
    Stats.ScopeAttempts=1;
    const auto Fallback = [&]()
    {
        Stats.FallbackScopes=1;
        Private::AccumulateAnalyticPrefetchStats1075(Stats);
    };
    if (GJoinedPrefetch1075 || Wheels.Num()>FJoinedAnalyticQueryCache1075::MaximumQueries ||
        !FStaticWorldQueryAudit::IsSurfaceAnalyticBackend()) { Fallback(); return; }
    UWorld* World=nullptr;
    for (const auto& Wheel : Wheels)
        if (Wheel) { World=Wheel->GetWorld(); break; }
    const USpeedWorldSubsystem* Bridge=ResolveRuntimeBridge(World);
    const Speed::IStaticCollisionWorld* StaticWorld=Bridge ? Bridge->GetStaticCollisionWorld() : nullptr;
    if (!World || !GStaticWorldAuditFrame.bActive || GStaticWorldAuditFrame.QueryWorld!=World ||
        GStaticWorldAuditFrame.RuntimeBridge!=Bridge || !StaticWorld ||
        StaticWorld->GetBackend()!=Speed::EStaticCollisionBackend::SurfaceAnalytic ||
        !StaticWorld->CanPrefetchIndependentQueries1075()) { Fallback(); return; }
    const FImmutableStaticQueryIdentity1075 Identity=StaticWorld->GetImmutableQueryIdentity1075();
    if (!Identity.IsValid()) { Fallback(); return; }
    TArray<FAnalyticPrefetchQuery1075> Entries;
    Entries.Reserve(Wheels.Num());
    for (const auto& Wheel : Wheels)
    {
        if (!Wheel || Wheel->GetWorld()!=World) continue;
        FAnalyticPrefetchQuery1075 Entry;
        if (Wheel->TryCaptureGroundQuery1075(Delta,Entry)) Entries.Add(MoveTemp(Entry));
    }
    Stats.Captured=Entries.Num();
    if (Entries.Num()<StaticWorld->GetMinimumIndependentQueryItems()) { Fallback(); return; }
    TArray<FWorldQuery> Queries;
    Queries.Reserve(Entries.Num());
    for (const auto& Entry : Entries) Queries.Add(Entry.Query);
    TArray<FWorldHit> Hits;
    Hits.SetNum(Queries.Num());
    Speed::FIndependentQueryBatchStats Dispatch;
    // This dedicated API returns false BEFORE any query on a serial/diagnostic
    // fallback. A changed observer setting cannot execute a speculative recorder.
    if (!StaticWorld->SweepPrefetchBatch1075(Queries,Hits,&Dispatch)) { Fallback(); return; }
    Stats.Computed=Hits.Num();
    Stats.PreparedBatches=1;
    Stats.MaximumLogicalLanes=Dispatch.DispatchedLogicalLanes;
    Stats.MaximumNativeThreads=Dispatch.DistinctNativeThreads;
    Stats.MaximumNonEmptyLanes=Dispatch.NonEmptyLanes1075;
    const FAnalyticPrefetchContext1075 Context{World,Bridge,Identity,GStaticWorldAuditFrame.Frame,
        CaptureFrameFloatingPointContext()};
    State=MakeUnique<FImpl>(Entries,Hits,Context);
    State->Stats=Stats;
    // All lane-private services have restored their numeric contexts and joined.
    // No worker can see this owner TLS, and physical callbacks have not moved.
    GJoinedPrefetch1075=State.Get();
}
FScopedWheelSuspensionPrefetch1075::~FScopedWheelSuspensionPrefetch1075()
{
    if (!State) return;
    if (GJoinedPrefetch1075==State.Get()) GJoinedPrefetch1075=nullptr;
    State->Stats.Reused=State->Cache.Consumed();
    State->Stats.Rejected=State->Cache.Rejected();
    for (int32 Reason=0; Reason<8; ++Reason)
        State->Stats.RejectedReasons[Reason]=State->Cache.RejectedFor(EAnalyticPrefetchReuse1075(Reason));
    State->Stats.Unused=State->Stats.Computed-State->Stats.Reused;
    Private::AccumulateAnalyticPrefetchStats1075(State->Stats);
}
FScopedAnalyticPrefetchConsumer1075::FScopedAnalyticPrefetchConsumer1075(
    const USWheelSubBody* Wheel, float Delta)
{
    if (!GJoinedPrefetch1075) return;
    Previous=GPrefetchConsumer1075;
    GPrefetchConsumer1075.Owner=Wheel;
    GPrefetchConsumer1075.ExactType=Wheel ? Wheel->GetClass() : nullptr;
    FMemory::Memcpy(&GPrefetchConsumer1075.DeltaBits,&Delta,sizeof(Delta));
    bInstalled=true;
}
FScopedAnalyticPrefetchConsumer1075::~FScopedAnalyticPrefetchConsumer1075()
{
    if (bInstalled) GPrefetchConsumer1075=Previous;
}
FWorldQuery FStaticWorldQueryAudit::MakeStrictSingleQuery1075(
    const FVector& Start, const FVector& End, const FQuat& Rotation,
    const FCollisionShape& Shape, uint8 TraceChannel,
    const FCollisionResponseParams& ResponseParams)
{
    FWorldQuery Query=MakeQuery(Start,End,Rotation,Shape,TraceChannel,0,false,&ResponseParams);
    Query.bAuthorityOnly=true;
    Query.bIncludeCompactPatches=true;
    Query.bIncludeTriangles=false;
    return Query;
}
namespace
{
bool TryConsumeJoinedQuery1075(UWorld* World, const USpeedWorldSubsystem* Bridge,
    const Speed::IStaticCollisionWorld& StaticWorld, const FWorldQuery& Query, FWorldHit& Out)
{
    if (!GJoinedPrefetch1075 || !GPrefetchConsumer1075.Owner) return false;
    // A callback may have enabled a query observer since capture. Preserve its
    // original serial boundary instead of consuming an earlier unobserved hit.
    if (!StaticWorld.CanPrefetchIndependentQueries1075()) return false;
    const FAnalyticPrefetchContext1075 Current{World,Bridge,
        StaticWorld.GetImmutableQueryIdentity1075(),GStaticWorldAuditFrame.Frame,
        CaptureFrameFloatingPointContext()};
    return GJoinedPrefetch1075->Cache.TryConsume(Current,GPrefetchConsumer1075,
        Query,1.0,Out)==EAnalyticPrefetchReuse1075::Reused;
}
}

bool FStaticWorldQueryAudit::TryCompactAuthoritySingle(
	UWorld* World,
	const FVector& Start, const FVector& End, const FQuat& Rotation,
	const FCollisionShape& Shape, const uint8 TraceChannel,
	const FCollisionResponseParams& ResponseParams,
	FHitResult& OutHit, bool& bOutHit, FWorldHit* OutAnalyticHit,
	const uint64 RequiredSourceId, const uint64 RequiredSurfaceId,
	const uint64 RequiredCanonicalGroupId,
	const FVector& ReferenceNormal,
	const float MinimumReferenceNormalDot,
	const bool bAllowEstablishedFaceContactAtBoundary,const FTorusSweepTrajectory* TorusTrajectory,
	const bool bSolidEdges, const bool bRollingJoints)
{
	const double AuthorityStartSeconds = FPlatformTime::Seconds();
	ON_SCOPE_EXIT
	{
		const double ElapsedMilliseconds =
			(FPlatformTime::Seconds() - AuthorityStartSeconds) * 1000.0;
		GStaticWorldAuditFrame.AuthorityMilliseconds += ElapsedMilliseconds;
		GStaticWorldAuditFrame.MaximumAuthorityMilliseconds = FMath::Max(
			GStaticWorldAuditFrame.MaximumAuthorityMilliseconds, ElapsedMilliseconds);
	};
	if (OutAnalyticHit) *OutAnalyticHit = FWorldHit();
	if (!IsCompactAuthorityEnabled())
	{
		return false;
	}
	++GStaticWorldAuditFrame.AuthorityAttemptCount;
	const bool bStrict =
		SelectedBackend() == Speed::EStaticCollisionBackend::SurfaceAnalytic;
	const USpeedWorldSubsystem* RuntimeBridge = ResolveRuntimeBridge(World);
	const Speed::IStaticCollisionWorld* StaticWorld = RuntimeBridge
		? RuntimeBridge->GetStaticCollisionWorld() : nullptr;
	if (!StaticWorld)
	{
		if (!bStrict)
		{
			++GStaticWorldAuditFrame.AuthorityFallbackCount;
			return false;
		}
		++GStaticWorldAuditFrame.StrictMissingWorldCount;
		// Strict missing authority is UNKNOWN, never a clear sweep. The owner
		// pulse catches this refusal and becomes terminal before any integration.
		throw std::runtime_error("SurfaceAnalytic static collision world unavailable (single)");
	}
	if (const auto* Data = RuntimeBridge->GetAnalyticWorldData())
        RequireCurrentAnalyticNumericContext(Data->NumericContract);
	FWorldQuery Query = MakeQuery(
		Start, End, Rotation, Shape, TraceChannel, 0, false, &ResponseParams);
	Query.RequiredSourceId = RequiredSourceId;
	Query.RequiredSurfaceId = RequiredSurfaceId;
	Query.RequiredCanonicalGroupId = RequiredCanonicalGroupId;
	Query.ReferenceNormal = FVector3d(ReferenceNormal);
	Query.MinimumReferenceNormalDot = MinimumReferenceNormalDot;
	Query.bAllowEstablishedFaceContactAtBoundary =
		bAllowEstablishedFaceContactAtBoundary;
    Query.bExcludeTori=TorusTrajectory!=nullptr;
	Query.bSolidEdges = bSolidEdges && bStrict;
	Query.bRollingJoints = bRollingJoints && bStrict;
	Query.bAuthorityOnly = true;
	Query.bIncludeCompactPatches = true;
	// Hybrid retains the certified indexed-face safety net.  Strict authority
	// consumes polished providers only and therefore cannot silently select the
	// residual representation.
	Query.bIncludeTriangles = !bStrict;
	FWorldHit Analytic;
	if (!bStrict)
	{
		if (!StaticWorld->TrySweepAuthority(Query, Analytic))
		{
			++GStaticWorldAuditFrame.AuthorityFallbackCount;
			return false;
		}
	}
	else
	{
		// A trajectory carries release20 torus semantics absent from the joined
		// wheel-query capture contract. Preserve its canonical owner query.
		if (TorusTrajectory || !TryConsumeJoinedQuery1075(World, RuntimeBridge, *StaticWorld, Query, Analytic))
			Analytic = StaticWorld->SweepSingle(Query);

	}
	if (bStrict)
	{
		AuditResidualSelection(Query, Analytic, *StaticWorld);
	}
    if (TorusTrajectory)
    {
        const auto& Motion=*TorusTrajectory;
        const double Dt=Motion.DeltaSeconds;
        if (!Shape.IsBox() && !Shape.IsSphere()) throw std::runtime_error("Unsupported torus query shape");
        const double ShapeRadius=Shape.IsBox() ? Query.HalfExtent.Size() : Query.Radius;
        const double MotionBound=Dt*(Motion.Owner.Velocity.Size()+Motion.Owner.Acceleration.Size()*Dt+
            (Motion.Owner.AngularVelocity.Size()+Motion.Owner.AngularAcceleration.Size()*Dt)*(Motion.LocalOffset.Size()+ShapeRadius));
        auto Filter=Query;Filter.bExcludeTori=false;
        auto Broad=Filter;Broad.Shape=EQueryShape::Sphere;
        Broad.Start=Motion.Owner.Location;Broad.End=Motion.Owner.Integrate(Motion.DeltaSeconds).Location;
        // A circumsphere encloses all rotations/offsets; acceleration-to-chord
        // deviation is bounded over the whole frame. Inflation is broad-phase only.
        Broad.Radius=ShapeRadius+Motion.LocalOffset.Size()+Motion.Owner.Acceleration.Size()*(0.125*Dt*Dt)+.001;
        StaticWorld->VisitTorusCandidates(Broad,[&](const FTorusSurface& Torus)
        {
            if (!bStrict) throw std::runtime_error("Authored tori require SurfaceAnalytic collision");
            const auto Enclosure=Speed::Geometry::SweepTorusSphere(Torus.Geometry,
                Torus.Pose.InverseTransformPosition(Broad.Start),Torus.Pose.InverseTransformPosition(Broad.End),Broad.Radius,0.);
            if (Enclosure.Result==Speed::Geometry::ETorusSweepResult::Miss) return;
            const auto PoseAt=[&Motion](double Time){return Motion.PoseAt(Time);};
            // For exp(w*t+.5*alpha*t^2), the matrix-exponential derivative
            // enclosure gives |point''| <= |a|+(|alpha|+W^2)*span.
            // SKinematic samples float time/t^2 (<=.75*float-epsilon*L
            // for these operations);8*epsilon*(1+L) also encloses their
            // composition. Enclose the rigid double transform separately.
            // Preserve those operations and
            // the rigid double transform rather than assuming exact samples.
            const double Span=Motion.LocalOffset.Size()+ShapeRadius;
            const double W=Motion.Owner.AngularVelocity.Size()+Motion.Owner.AngularAcceleration.Size()*Dt;
            const double AccelerationBound=Dt*Dt*(Motion.Owner.Acceleration.Size()+
                (Motion.Owner.AngularAcceleration.Size()+W*W)*Span);
            const double PoseError=8.*double(std::numeric_limits<float>::epsilon())*(1.+MotionBound)+
                64.*std::numeric_limits<double>::epsilon()*(1.+Motion.Owner.Location.Size()+Torus.Pose.GetTranslation().Size()+Span+Torus.Geometry.MajorRadius);
            const FWorldHit Candidate=SweepTorusBoundedTrajectory(Filter,Torus,PoseAt,MotionBound,AccelerationBound,PoseError);
            if (Candidate.bHit && (!Analytic.bHit || Candidate.Time<Analytic.Time ||
                (Candidate.Time==Analytic.Time && Candidate.PrimitiveId<Analytic.PrimitiveId))) Analytic=Candidate;
        });
    }
    if (bStrict)
        LogStrictQueryDetail(Query,Analytic,GStaticWorldAuditFrame.AuthorityAttemptCount,*StaticWorld);
	++GStaticWorldAuditFrame.AuthorityCoveredCount;
	if (OutAnalyticHit) *OutAnalyticHit = Analytic;
	OutHit = ToUnrealHit(Query, Analytic, RuntimeBridge);
	bOutHit = Analytic.bHit;
	return true;
}

bool FStaticWorldQueryAudit::TryCompactAuthorityMulti(
	UWorld* World,
	const FVector& Start, const FVector& End, const FQuat& Rotation,
	const FCollisionShape& Shape, const uint64 ObjectTypes,
	TArray<FHitResult>& OutHits,
	FWorldHit* OutAnalyticHit)
{
	return TryCompactAuthorityMulti(World, Start, End, Rotation, Shape,
		ObjectTypes, OutHits, OutAnalyticHit, nullptr);
}

bool FStaticWorldQueryAudit::TryCompactAuthorityMulti(
	UWorld* World,
	const FVector& Start, const FVector& End, const FQuat& Rotation,
	const FCollisionShape& Shape, const uint64 ObjectTypes,
	TArray<FHitResult>& OutHits,
	FWorldHit* OutAnalyticHit,
	const PreparedExecution::FNativeSphereProjectionScope* Projection,
	const bool bSolidEdges)
{
	if (OutAnalyticHit)
	{
		*OutAnalyticHit = FWorldHit();
	}
	const double AuthorityStartSeconds = FPlatformTime::Seconds();
	ON_SCOPE_EXIT
	{
		const double ElapsedMilliseconds =
			(FPlatformTime::Seconds() - AuthorityStartSeconds) * 1000.0;
		GStaticWorldAuditFrame.AuthorityMilliseconds += ElapsedMilliseconds;
		GStaticWorldAuditFrame.MaximumAuthorityMilliseconds = FMath::Max(
			GStaticWorldAuditFrame.MaximumAuthorityMilliseconds, ElapsedMilliseconds);
	};
	if (!IsCompactAuthorityEnabled())
	{
		return false;
	}
	++GStaticWorldAuditFrame.AuthorityAttemptCount;
	const bool bStrict =
		SelectedBackend() == Speed::EStaticCollisionBackend::SurfaceAnalytic;
	const USpeedWorldSubsystem* RuntimeBridge = ResolveRuntimeBridge(World);
	const Speed::IStaticCollisionWorld* StaticWorld = RuntimeBridge
		? RuntimeBridge->GetStaticCollisionWorld() : nullptr;
	if (!StaticWorld)
	{
		if (!bStrict)
		{
			++GStaticWorldAuditFrame.AuthorityFallbackCount;
			return false;
		}
		++GStaticWorldAuditFrame.StrictMissingWorldCount;
		throw std::runtime_error("SurfaceAnalytic static collision world unavailable (multi)");
	}
	FWorldQuery Query = MakeQuery(
		Start, End, Rotation, Shape, 0, ObjectTypes, true);
	const bool bSweepFilter = Projection && Projection->ApplySweepFilter(Query);
	Query.bSolidEdges = bSolidEdges && bStrict;
	Query.bAuthorityOnly = true;
	Query.bIncludeCompactPatches = true;
	Query.bIncludeTriangles = !bStrict;
	FWorldHit Analytic;
	if (!bStrict)
	{
		if (!StaticWorld->TrySweepAuthority(Query, Analytic))
		{
			++GStaticWorldAuditFrame.AuthorityFallbackCount;
			return false;
		}
	}
	else
	{
        const auto prepared=StaticWorld->GetPreparedQueryService();
        if(prepared&&prepared->MatchesPreparedSnapshot(StaticWorld->GetPreparedSnapshot())&&
            prepared->TryCanonicalFixedBoxOverlapClearance(Query))
        {
            // This is a successful canonical pose-clear operation, not the
            // miss of an old facet kernel and not an accepted collision event.
            OutHits.Reset();
            ++GStaticWorldAuditFrame.CanonicalPoseClearCount;
            ++GStaticWorldAuditFrame.AuthorityCoveredCount;
            if(CVarStrictQueryDetailEnabled.GetValueOnAnyThread()>0&&
                (CVarStrictQueryDetailFrameStart.GetValueOnAnyThread()<0||
                    GStaticWorldAuditFrame.Frame>=uint64(CVarStrictQueryDetailFrameStart.GetValueOnAnyThread()))&&
                (CVarStrictQueryDetailFrameEnd.GetValueOnAnyThread()<0||
                    GStaticWorldAuditFrame.Frame<=uint64(CVarStrictQueryDetailFrameEnd.GetValueOnAnyThread())))
                UE_LOG(LogTemp,Display,TEXT("[CanonicalFixedBoxPoseClear] Frame=%llu Attempt=%u CanonicalCount=%u"),
                    GStaticWorldAuditFrame.Frame,GStaticWorldAuditFrame.AuthorityAttemptCount,
                    GStaticWorldAuditFrame.CanonicalPoseClearCount);
            return true;
        }
		const bool bProjection = !bSweepFilter && Projection && Projection->IsActive() && prepared &&
			prepared->MatchesPreparedSnapshot(StaticWorld->GetPreparedSnapshot());
		const bool bFound = bProjection
			? prepared->TryFindDeepestSphereProjection(Query, *Projection, Analytic)
			: StaticWorld->TryFindDeepestOverlap(Query, Analytic);
		if (!bFound)
		{
			// A failed operation is not a clear pose, and strict physics must
			// never fall through to an unsafe worker-thread Unreal scene query.
			throw std::runtime_error("SurfaceAnalytic overlap query is unsupported or invalid");
		}
		LogStrictQueryDetail(Query, Analytic, GStaticWorldAuditFrame.AuthorityAttemptCount,
			*StaticWorld, true);
	}
	if (bStrict)
	{
		AuditResidualSelection(Query, Analytic, *StaticWorld);
	}
	if (OutAnalyticHit)
	{
		*OutAnalyticHit = Analytic;
	}
	++GStaticWorldAuditFrame.AuthorityCoveredCount;
	OutHits.Reset();
	if (Analytic.bHit)
	{
		OutHits.Add(ToUnrealHit(Query, Analytic, RuntimeBridge));
	}
	return true;
}

bool FStaticWorldQueryAudit::ShouldBuildAnalyticWorld()
{
	// ExecCmds used by headless tests may be applied after OnWorldBeginPlay.
	// Importing immutable source data is side-effect free; only query execution
	// and comparison remain gated by the default-off shadow CVar.
	return true;
}

void FStaticWorldQueryAudit::BeginFrame(
	const uint64 Frame, const FAnalyticWorldData* WorldData,
	const USpeedWorldSubsystem* RuntimeBridge)
{
	GStaticWorldAuditFrame.bActive = IsEnabled() || IsCompactAuthorityEnabled();
	GStaticWorldAuditFrame.Frame = Frame;
	GStaticWorldAuditFrame.QueryCount = 0;
	GStaticWorldAuditFrame.LegacySweepCount = 0;
	GStaticWorldAuditFrame.AuthorityAttemptCount = 0;
	GStaticWorldAuditFrame.AuthorityCoveredCount = 0;
    GStaticWorldAuditFrame.CanonicalPoseClearCount = 0;
	GStaticWorldAuditFrame.AuthorityFallbackCount = 0;
	GStaticWorldAuditFrame.StrictMissingWorldCount = 0;
	GStaticWorldAuditFrame.ResidualSelectionDetailCount = 0;
	GStaticWorldAuditFrame.StrictHitCount = 0;
	GStaticWorldAuditFrame.StrictMissCount = 0;
	GStaticWorldAuditFrame.StrictFirstMissAuthorityAttempt = 0;
	GStaticWorldAuditFrame.bStrictFirstMissCaptured = false;
	GStaticWorldAuditFrame.StrictFirstMissQuery = FWorldQuery();
	GStaticWorldAuditFrame.StrictProviderIds.Reset();
	GStaticWorldAuditFrame.AuthorityMilliseconds = 0.0;
	GStaticWorldAuditFrame.MaximumAuthorityMilliseconds = 0.0;
	GStaticWorldAuditFrame.LegacyHash = AuditFnvOffset;
	GStaticWorldAuditFrame.AnalyticHash = AuditFnvOffset;
	GStaticWorldAuditFrame.World = WorldData;
	GStaticWorldAuditFrame.RuntimeBridge = RuntimeBridge;
	GStaticWorldAuditFrame.StaticWorld = RuntimeBridge ? RuntimeBridge->GetStaticCollisionWorld() : nullptr;
	GStaticWorldAuditFrame.QueryWorld = RuntimeBridge ? RuntimeBridge->GetWorld() : nullptr;
	GStaticWorldAuditFrame.MatchCount = 0;
	GStaticWorldAuditFrame.MismatchCount = 0;
	FMemory::Memzero(GStaticWorldAuditFrame.FieldMismatches);
}

void FStaticWorldQueryAudit::EndFrame()
{
	if (!GStaticWorldAuditFrame.bActive)
	{
		return;
	}
	if (IsEnabled())
	{
		UE_LOG(LogTemp, Display,
			TEXT("[StaticWorldQueryFrame] Frame=%llu Queries=%u LegacySweeps=%u AuthorityAttempts=%u AuthorityCovered=%u AuthorityFallback=%u StrictMissingWorld=%u Backend=%u LegacyHash=%016llX ShadowHash=%016llX Shadow=%d MeshShadow=%d Matches=%u Mismatches=%u Fields=%u/%u/%u/%u/%u/%u/%u/%u/%u"),
			GStaticWorldAuditFrame.Frame, GStaticWorldAuditFrame.QueryCount, GStaticWorldAuditFrame.LegacySweepCount,
			GStaticWorldAuditFrame.AuthorityAttemptCount,
			GStaticWorldAuditFrame.AuthorityCoveredCount, GStaticWorldAuditFrame.AuthorityFallbackCount,
			GStaticWorldAuditFrame.StrictMissingWorldCount, static_cast<uint8>(SelectedBackend()),
			GStaticWorldAuditFrame.LegacyHash, GStaticWorldAuditFrame.AnalyticHash,
			IsShadowEnabled() ? 1 : 0,
			CVarMeshShadowEnabled.GetValueOnAnyThread() != 0 ? 1 : 0,
			GStaticWorldAuditFrame.MatchCount, GStaticWorldAuditFrame.MismatchCount,
			GStaticWorldAuditFrame.FieldMismatches[0], GStaticWorldAuditFrame.FieldMismatches[1],
			GStaticWorldAuditFrame.FieldMismatches[2], GStaticWorldAuditFrame.FieldMismatches[3],
			GStaticWorldAuditFrame.FieldMismatches[4], GStaticWorldAuditFrame.FieldMismatches[5],
			GStaticWorldAuditFrame.FieldMismatches[6], GStaticWorldAuditFrame.FieldMismatches[7],
			GStaticWorldAuditFrame.FieldMismatches[8]);
	}
	if (CVarStrictQueryDetailEnabled.GetValueOnAnyThread() == 1 &&
		GStaticWorldAuditFrame.AuthorityAttemptCount > 0)
	{
		GStaticWorldAuditFrame.StrictProviderIds.Sort();
		uint64 ProviderHash = AuditFnvOffset;
		FString ProviderList;
		for (const uint64 PrimitiveId : GStaticWorldAuditFrame.StrictProviderIds)
		{
			AuditHashValue(ProviderHash, PrimitiveId);
			if (!ProviderList.IsEmpty())
			{
				ProviderList += TEXT(",");
			}
			ProviderList += FString::Printf(TEXT("%016llX"), PrimitiveId);
		}
		const bool bProviderSetChanged =
			!GStaticWorldAuditFrame.bHasPreviousStrictProviderHash ||
			ProviderHash != GStaticWorldAuditFrame.PreviousStrictProviderHash;
		const bool bMissCountChanged =
			!GStaticWorldAuditFrame.bHasPreviousStrictProviderHash ||
			GStaticWorldAuditFrame.StrictMissCount != GStaticWorldAuditFrame.PreviousStrictMissCount;
		if (bProviderSetChanged || bMissCountChanged)
		{
			UE_LOG(LogTemp, Display,
				TEXT("[AnalyticStrictQueryFrame] Frame=%llu Attempts=%u Hits=%u Misses=%u ProviderCount=%d ProviderHash=%016llX Providers=%s ProviderChanged=%d MissCountChanged=%d"),
				GStaticWorldAuditFrame.Frame, GStaticWorldAuditFrame.AuthorityAttemptCount, GStaticWorldAuditFrame.StrictHitCount,
				GStaticWorldAuditFrame.StrictMissCount, GStaticWorldAuditFrame.StrictProviderIds.Num(), ProviderHash,
				*ProviderList, bProviderSetChanged ? 1 : 0,
				bMissCountChanged ? 1 : 0);
			if (GStaticWorldAuditFrame.StrictMissCount > 0 &&
				GStaticWorldAuditFrame.bStrictFirstMissCaptured)
			{
				const FWorldQuery& Query = GStaticWorldAuditFrame.StrictFirstMissQuery;
				UE_LOG(LogTemp, Display,
					TEXT("[AnalyticStrictMiss] Frame=%llu Attempt=%u Shape=%u Start=%s End=%s Rotation=%s HalfExtent=%s Radius=%.17g RequiredSource=%016llX RequiredSurface=%016llX RequiredGroup=%016llX"),
					GStaticWorldAuditFrame.Frame, GStaticWorldAuditFrame.StrictFirstMissAuthorityAttempt,
					static_cast<uint8>(Query.Shape),
					*FVector(Query.Start).ToString(),
					*FVector(Query.End).ToString(),
					*FQuat(Query.Rotation).ToString(),
					*FVector(Query.HalfExtent).ToString(), Query.Radius,
					Query.RequiredSourceId, Query.RequiredSurfaceId,
					Query.RequiredCanonicalGroupId);
			}
		}
		GStaticWorldAuditFrame.PreviousStrictProviderHash = ProviderHash;
		GStaticWorldAuditFrame.PreviousStrictMissCount = GStaticWorldAuditFrame.StrictMissCount;
		GStaticWorldAuditFrame.bHasPreviousStrictProviderHash = true;
	}
	GStaticWorldAuditFrame.bActive = false;
	GStaticWorldAuditFrame.World = nullptr;
	GStaticWorldAuditFrame.RuntimeBridge = nullptr;
	GStaticWorldAuditFrame.StaticWorld = nullptr;
	GStaticWorldAuditFrame.QueryWorld = nullptr;
}

#if !UE_BUILD_SHIPPING
bool FStaticWorldQueryAudit::IsQualificationContactTraceFrame(uint64 Frame)
{
    struct FTraceWindow
    {
        uint64 First = 0;
        uint64 Last = 360;
        bool bEnabled = false;
    };
    static const auto Window = []
    {
        FTraceWindow Value;
        const TCHAR* Args = FCommandLine::Get();
        Value.bEnabled = FParse::Param(Args, TEXT("SLFreeplayC2TransientQualification")) &&
            FParse::Param(Args, TEXT("unattended")) && FParse::Param(Args, TEXT("RenderOffscreen"));
        FParse::Value(Args, TEXT("SLC2TraceFirst="), Value.First);
        FParse::Value(Args, TEXT("SLC2TraceLast="), Value.Last);
        return Value;
    }();
    return Window.bEnabled && Window.Last >= Window.First && Window.Last - Window.First <= 600 &&
        Frame >= Window.First && Frame <= Window.Last;
}

bool FStaticWorldQueryAudit::TryObserveStrictFrame(UWorld* World, uint64& OutFrame, uint64& OutSceneGeneration)
{
    OutFrame = OutSceneGeneration = 0;
    const auto& Frame = GStaticWorldAuditFrame;
    if (!World || !Frame.bActive || Frame.QueryWorld != World || !Frame.RuntimeBridge || !IsSurfaceAnalyticBackend())
        return false;
    const auto* Provider = Frame.RuntimeBridge->GetStaticCollisionWorld();
    if (!Provider)
        return false;
    const auto Identity = Provider->GetImmutableQueryIdentity1075();
    if (!Identity.IsValid())
        return false;
    OutFrame = Frame.Frame;
    OutSceneGeneration = Identity.Generation;
    return true;
}
#if WITH_EDITOR
const Speed::IStaticCollisionWorld* FStaticWorldQueryAudit::ReadStrictFrameProviderForObservation(
    UWorld* World, uint64 FrameNumber, uint64 Generation)
{
    const auto& Frame=GStaticWorldAuditFrame;
    uint64 CurrentFrame=0, CurrentGeneration=0;
    if (!TryObserveStrictFrame(World,CurrentFrame,CurrentGeneration) ||
        CurrentFrame!=FrameNumber || CurrentGeneration!=Generation || !Frame.StaticWorld ||
        Frame.StaticWorld!=Frame.RuntimeBridge->GetStaticCollisionWorld())
        return nullptr;
    return Frame.StaticWorld;
}
#endif

#endif

const Speed::IStaticCollisionWorld* FStaticWorldQueryAudit::ReadStrictProviderForPhysics(
    UWorld* World, uint64 OwnerFrame)
{
    const auto& Frame = GStaticWorldAuditFrame;
    if (!World || !Frame.bActive || Frame.QueryWorld != World || !Frame.RuntimeBridge ||
        !IsSurfaceAnalyticBackend() || Frame.Frame + 1 != OwnerFrame || !Frame.StaticWorld ||
        Frame.StaticWorld != Frame.RuntimeBridge->GetStaticCollisionWorld())
    {
        return nullptr;
    }
    const auto Identity = Frame.StaticWorld->GetImmutableQueryIdentity1075();
    return Identity.IsValid() && Identity.Data == Frame.RuntimeBridge->GetAnalyticWorldData()
        ? Frame.StaticWorld : nullptr;
}

FStaticWorldQueryCounters FStaticWorldQueryAudit::GetCurrentFrameCounters()
{
	FStaticWorldQueryCounters Counters;
	Counters.QueryCount = GStaticWorldAuditFrame.QueryCount;
	Counters.LegacySweepCount = GStaticWorldAuditFrame.LegacySweepCount;
	Counters.AuthorityAttemptCount = GStaticWorldAuditFrame.AuthorityAttemptCount;
	Counters.AuthorityCoveredCount = GStaticWorldAuditFrame.AuthorityCoveredCount;
    Counters.CanonicalPoseClearCount = GStaticWorldAuditFrame.CanonicalPoseClearCount;
	Counters.AuthorityFallbackCount = GStaticWorldAuditFrame.AuthorityFallbackCount;
	Counters.StrictMissingWorldCount = GStaticWorldAuditFrame.StrictMissingWorldCount;
	Counters.AuthorityMilliseconds = GStaticWorldAuditFrame.AuthorityMilliseconds;
	Counters.MaximumAuthorityMilliseconds = GStaticWorldAuditFrame.MaximumAuthorityMilliseconds;
	return Counters;
}

uint32 FStaticWorldQueryAudit::BeginPreparedProbeQuery(bool first)
{
    if(first&&GStaticWorldAuditFrame.bActive)++GStaticWorldAuditFrame.QueryCount;
    return ++GStaticWorldAuditFrame.AuthorityAttemptCount;
}
void FStaticWorldQueryAudit::EndPreparedProbeQuery(EStaticQuerySite site,const FWorldQuery& query,const FWorldHit& hit,
    uint32 attempt,double elapsed,bool completed)
{
    GStaticWorldAuditFrame.AuthorityMilliseconds+=elapsed;
    GStaticWorldAuditFrame.MaximumAuthorityMilliseconds=FMath::Max(GStaticWorldAuditFrame.MaximumAuthorityMilliseconds,elapsed);
    if(!completed)return; // Unknown/exception is an attempt, never a covered miss.
    ++GStaticWorldAuditFrame.AuthorityCoveredCount;
    if(IsEnabled())
    {
        AuditHashValue(GStaticWorldAuditFrame.AnalyticHash,site);HashVector(GStaticWorldAuditFrame.AnalyticHash,FVector(query.Start));
        HashVector(GStaticWorldAuditFrame.AnalyticHash,FVector(query.End));HashAnalyticHit(GStaticWorldAuditFrame.AnalyticHash,hit);
    }
    // Existing detailed logging can issue residual queries; this observer MUST
    // remain values-only and cannot manufacture a Legacy/shadow comparison.
    const int32 mode=CVarStrictQueryDetailEnabled.GetValueOnAnyThread();
    const int32 start=CVarStrictQueryDetailFrameStart.GetValueOnAnyThread(),end=CVarStrictQueryDetailFrameEnd.GetValueOnAnyThread();
    if(mode<=0||(start>=0&&GStaticWorldAuditFrame.Frame<uint64(start))||(end>=0&&GStaticWorldAuditFrame.Frame>uint64(end)))return;
    if(hit.bHit){++GStaticWorldAuditFrame.StrictHitCount;if(hit.PrimitiveId)GStaticWorldAuditFrame.StrictProviderIds.AddUnique(hit.PrimitiveId);}
    else ++GStaticWorldAuditFrame.StrictMissCount;
    if(mode==1)
    {
        if(!hit.bHit&&!GStaticWorldAuditFrame.bStrictFirstMissCaptured)
        {GStaticWorldAuditFrame.bStrictFirstMissCaptured=true;GStaticWorldAuditFrame.StrictFirstMissAuthorityAttempt=attempt;GStaticWorldAuditFrame.StrictFirstMissQuery=query;}
        return;
    }
    if(mode>1)
        UE_LOG(LogTemp,Display,TEXT("[AnalyticPreparedProbe] Frame=%llu Attempt=%u Site=%s Hit=%d Time=%.17g Source=%016llX Surface=%016llX Primitive=%016llX"),
            GStaticWorldAuditFrame.Frame,attempt,SiteName(site),hit.bHit?1:0,hit.Time,hit.SourceId,hit.SurfaceId,hit.PrimitiveId);
}

void FStaticWorldQueryAudit::RecordLegacySweep()
{
	if (GStaticWorldAuditFrame.bActive)
	{
		++GStaticWorldAuditFrame.LegacySweepCount;
	}
}

void FStaticWorldQueryAudit::RecordSingle(
	const EStaticQuerySite Site,
	const FVector& Start,
	const FVector& End,
	const FQuat& Rotation,
	const FCollisionShape& Shape,
	const uint8 TraceChannel,
	const FCollisionResponseParams& ResponseParams,
	const bool bHit,
	const FHitResult& UnrealHit,
	const uint64 RequiredSourceId,
	const uint64 RequiredSurfaceId,
	const uint64 RequiredCanonicalGroupId)
{
	Record(Site, Start, End, Rotation, Shape, TraceChannel, 0, false,
		&ResponseParams,
		bHit, UnrealHit, RequiredSourceId, RequiredSurfaceId,
		RequiredCanonicalGroupId);
}

void FStaticWorldQueryAudit::RecordMulti(
	const EStaticQuerySite Site,
	const FVector& Start,
	const FVector& End,
	const FQuat& Rotation,
	const FCollisionShape& Shape,
	const uint64 ObjectTypes,
	const TArray<FHitResult>& UnrealHits)
{
	if (!GStaticWorldAuditFrame.bActive)
	{
		return;
	}
	// A multi-hit call counts as one query even when its diagnostic payload
	// is disabled; avoid copying and sorting hits which nobody will inspect.
	if (!IsEnabled())
	{
		++GStaticWorldAuditFrame.QueryCount;
		return;
	}
	TArray<FHitResult> OrderedHits = UnrealHits;
	OrderedHits.Sort([](const FHitResult& A, const FHitResult& B)
	{
		const uint64 SurfaceA = LegacySurfaceId(A);
		const uint64 SurfaceB = LegacySurfaceId(B);
		if (SurfaceA != SurfaceB)
		{
			return SurfaceA < SurfaceB;
		}
		if (A.FaceIndex != B.FaceIndex)
		{
			return A.FaceIndex < B.FaceIndex;
		}
		if (!FMath::IsNearlyEqual(A.Time, B.Time))
		{
			return A.Time < B.Time;
		}
		return A.PenetrationDepth > B.PenetrationDepth;
	});

	FHitResult Representative;
	bool bHit = false;
	for (const FHitResult& Candidate : OrderedHits)
	{
		if (!bHit || Candidate.Time < Representative.Time ||
			(FMath::IsNearlyEqual(Candidate.Time, Representative.Time) &&
				(Candidate.PenetrationDepth > Representative.PenetrationDepth ||
					(FMath::IsNearlyEqual(Candidate.PenetrationDepth,
						Representative.PenetrationDepth) &&
						LegacySurfaceId(Candidate) < LegacySurfaceId(Representative)))))
		{
			Representative = Candidate;
			bHit = true;
		}
	}
	Record(Site, Start, End, Rotation, Shape, 0, ObjectTypes, true, nullptr,
		bHit, Representative);
	if (GStaticWorldAuditFrame.bActive)
	{
		const int32 HitCount = OrderedHits.Num();
		AuditHashValue(GStaticWorldAuditFrame.LegacyHash, HitCount);
		for (const FHitResult& Hit : OrderedHits)
		{
			HashLegacyHit(GStaticWorldAuditFrame.LegacyHash, true, Hit);
		}
	}
}

#if !UE_BUILD_SHIPPING
void FStaticWorldQueryAudit::RecordEstablishedContactQuery(
	const FWorldQuery& Query, const FWorldHit& Hit,
	const uint32 Iteration, const bool bValidation)
{
	if (!GStaticWorldAuditFrame.bActive || CVarStrictQueryDetailEnabled.GetValueOnAnyThread() < 2) return;
	const int32 First = CVarStrictQueryDetailFrameStart.GetValueOnAnyThread();
	const int32 Last = CVarStrictQueryDetailFrameEnd.GetValueOnAnyThread();
	if ((First >= 0 && GStaticWorldAuditFrame.Frame < static_cast<uint64>(First)) ||
		(Last >= 0 && GStaticWorldAuditFrame.Frame > static_cast<uint64>(Last))) return;
	UE_LOG(LogTemp, Display,
		TEXT("[AnalyticEstablishedContact] Frame=%llu Iteration=%u Validation=%d Start=%s Rotation=%s HalfExtent=%s RequiredSource=%016llX RequiredSurface=%016llX RequiredGroup=%016llX ReferenceNormal=%s MinNormalDot=%.17g Hit=%d StartPenetrating=%d Depth=%.17g Point=%s QueryPoint=%s Normal=%s Source=%016llX Surface=%016llX Feature=%016llX Primitive=%016llX CanonicalGroup=%016llX"),
		GStaticWorldAuditFrame.Frame, Iteration, bValidation ? 1 : 0,
		*FVector(Query.Start).ToString(), *FQuat(Query.Rotation).ToString(),
		*FVector(Query.HalfExtent).ToString(), Query.RequiredSourceId,
		Query.RequiredSurfaceId, Query.RequiredCanonicalGroupId,
		*FVector(Query.ReferenceNormal).ToString(), Query.MinimumReferenceNormalDot,
		Hit.bHit ? 1 : 0, Hit.bStartPenetrating ? 1 : 0, Hit.PenetrationDepth,
		*FVector(Hit.Point).ToString(), *FVector(Hit.QueryPoint).ToString(),
		*FVector(Hit.Normal).ToString(), Hit.SourceId, Hit.SurfaceId,
		Hit.FeatureId, Hit.PrimitiveId, Hit.CanonicalGroupId);
}
#endif

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FIAmSpeedEmptySingleAccountingTest,
	"IAmSpeed.ContactDetection.EmptySingleAccounting",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FIAmSpeedEmptySingleAccountingTest::RunTest(const FString& Parameters)
{
	// Keep the private frame fixture in this translation unit; no production
	// setter or UObject subsystem mutation is needed just to exercise accounting.
	FFrameState SavedState = MoveTemp(GStaticWorldAuditFrame);
	GStaticWorldAuditFrame = FFrameState();
	struct FConsoleValue
	{
		IConsoleVariable* Variable;
		int32 Value;
		EConsoleVariableFlags Flags;
	};
	TArray<FConsoleValue> SavedVariables;
	const TCHAR* Names[] = {
		TEXT("p.IAmSpeed.StaticCollision.Backend"),
		TEXT("p.IAmSpeed.AnalyticWorld.CompactAuthority"),
		TEXT("p.IAmSpeed.StaticWorldQuery.Audit"),
		TEXT("p.IAmSpeed.AnalyticWorld.Shadow"),
		TEXT("p.IAmSpeed.AnalyticWorld.StrictQueryDetail"),
		TEXT("p.IAmSpeed.AnalyticWorld.ResidualSelectionAudit"),
		TEXT("p.IAmSpeed.AnalyticWorld.AuthorityChaosShadow")
	};
	for (const TCHAR* Name : Names)
	{
		IConsoleVariable* Variable = IConsoleManager::Get().FindConsoleVariable(Name);
		SavedVariables.Add({Variable, Variable->GetInt(), Variable->GetFlags()});
		Variable->Set(0, ECVF_SetByCode);
	}
	ON_SCOPE_EXIT
	{
		GStaticWorldAuditFrame = MoveTemp(SavedState);
		for (const FConsoleValue& Saved : SavedVariables)
		{
			Saved.Variable->Set(Saved.Value, ECVF_SetByCode);
			Saved.Variable->SetFlags(Saved.Flags);
		}
	};
	SavedVariables[0].Variable->Set(2, ECVF_SetByCode);
	UWorld* World = NewObject<UWorld>();
	UWorld* OtherWorld = NewObject<UWorld>();
	FAnalyticWorldData WorldData;
	FAnalyticStaticCollisionWorld StaticWorld(WorldData);
	FCollisionResponseParams Responses;
	Responses.CollisionResponse.SetAllChannels(ECR_Ignore);
	const auto TryEmpty = [&]() { return FStaticWorldQueryAudit::TryRecordEmptySingle(World, 0, Responses); };
	const auto CheckRejected = [&](const TCHAR* Message)
	{
		const uint32 Before = GStaticWorldAuditFrame.QueryCount;
		TestFalse(Message, TryEmpty());
		TestEqual(TEXT("declined shortcut does not record a query"), GStaticWorldAuditFrame.QueryCount, Before);
	};
	CheckRejected(TEXT("outside a canonical frame uses ordinary path"));
	GStaticWorldAuditFrame.bActive = true;
	GStaticWorldAuditFrame.QueryWorld = World;
	CheckRejected(TEXT("missing static world retains diagnostics"));
	GStaticWorldAuditFrame.StaticWorld = &StaticWorld;
	TestFalse(TEXT("null world uses ordinary path"), FStaticWorldQueryAudit::TryRecordEmptySingle(nullptr, 0, Responses));
	TestFalse(TEXT("other world uses ordinary path"), FStaticWorldQueryAudit::TryRecordEmptySingle(OtherWorld, 0, Responses));
	TestTrue(TEXT("empty filter is a proved miss"), TryEmpty());
	Responses.CollisionResponse.SetAllChannels(ECR_Overlap);
	TestTrue(TEXT("overlaps cannot block a single world query"), TryEmpty());
	for (uint8 Channel = 0; Channel < CollisionResponseChannelCount; ++Channel)
	{
		Responses.CollisionResponse.SetResponse(static_cast<ECollisionChannel>(Channel), ECR_Block);
		CheckRejected(TEXT("any live blocking bit keeps ordinary query"));
		Responses.CollisionResponse.SetResponse(static_cast<ECollisionChannel>(Channel), ECR_Overlap);
	}
	Responses.CollisionResponse.SetAllChannels(ECR_Block);
	TestFalse(TEXT("trace channel 63 is representable"), FStaticWorldQueryAudit::TryRecordEmptySingle(World, 63, Responses));
	TestTrue(TEXT("trace channel 64 has no representable blockers"), FStaticWorldQueryAudit::TryRecordEmptySingle(World, 64, Responses));
	Responses.CollisionResponse.SetAllChannels(ECR_Ignore);
	for (int32 Index = 2; Index < SavedVariables.Num(); ++Index)
	{
		SavedVariables[Index].Variable->Set(1, ECVF_SetByCode);
		CheckRejected(TEXT("enabled diagnostics retain original query path"));
		SavedVariables[Index].Variable->Set(0, ECVF_SetByCode);
	}
	for (int32 Backend = 0; Backend < 2; ++Backend)
	{
		SavedVariables[0].Variable->Set(Backend, ECVF_SetByCode);
		CheckRejected(TEXT("Legacy and Hybrid keep their original authority path"));
	}
	TestEqual(TEXT("one record per proved miss"), GStaticWorldAuditFrame.QueryCount, uint32(3));
	TestEqual(TEXT("authority attempts preserved"), GStaticWorldAuditFrame.AuthorityAttemptCount, uint32(3));
	TestEqual(TEXT("authority coverage preserved"), GStaticWorldAuditFrame.AuthorityCoveredCount, uint32(3));
	TestEqual(TEXT("no legacy sweep introduced"), GStaticWorldAuditFrame.LegacySweepCount, uint32(0));
	TestEqual(TEXT("no fallback introduced"), GStaticWorldAuditFrame.AuthorityFallbackCount, uint32(0));
	return true;
}
#endif
} // namespace Speed::Analytic
