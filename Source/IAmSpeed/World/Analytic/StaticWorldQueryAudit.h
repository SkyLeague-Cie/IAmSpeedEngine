#pragma once

#include "CoreMinimal.h"
#include "CollisionQueryParams.h"
#include "CollisionShape.h"
#include "IAmSpeed/Base/Kinematic.h"

class UWorld;
class USpeedWorldSubsystem;
namespace Speed { class IStaticCollisionWorld; }
struct FHitResult;
namespace Speed::PreparedExecution {class FNativeSphereProjectionScope;}

namespace Speed::Analytic
{
struct FAnalyticWorldData;
struct FWorldHit;
struct FWorldQuery;

/** Values captured from the canonical owner at the current collision substep. */
struct FTorusSweepTrajectory
{
    SKinematic Owner;
    FVector LocalOffset=FVector::ZeroVector;
    FQuat LocalRotation=FQuat::Identity;
    float DeltaSeconds=0.f;
    FTransform PoseAt(double Time) const
    {
        const SKinematic Pose=Owner.Integrate(static_cast<float>(Time*DeltaSeconds));
        return FTransform(Pose.Rotation*LocalRotation,Pose.Location+Pose.Rotation.RotateVector(LocalOffset));
    }
};
struct FStaticWorldQueryCounters
{
	uint32 QueryCount = 0;
	uint32 LegacySweepCount = 0;
	uint32 AuthorityAttemptCount = 0;
	uint32 AuthorityCoveredCount = 0;
    uint32 CanonicalPoseClearCount = 0;
	uint32 AuthorityFallbackCount = 0;
	uint32 StrictMissingWorldCount = 0;
	// Wall-clock time consumed by the generic analytical authority path.  This
	// includes a Hybrid coverage comparison when one is required, so a fast
	// simulation report can distinguish solver work from static-world queries.
	double AuthorityMilliseconds = 0.0;
	double MaximumAuthorityMilliseconds = 0.0;
};

enum class EStaticQuerySite : uint8
{
	SolidSweep = 0,
	SensorSweep,
	SubBodySweep,
	WheelSuspensionProbe,
	WheelEstablishedSupportProbe,
	RayWheelSuspensionProbe,
	RayWheelEstablishedSupportProbe,
	BoxPenetrationProjection,
	SpherePenetrationProjection,
	SpherePenetrationResidual,
	BoxPersistentSupportProbe,
};

class IAMSPEED_API FStaticWorldQueryAudit
{
public:
	static bool IsEnabled();
	static bool IsShadowEnabled();
	static bool IsCompactAuthorityEnabled();
	static bool IsSurfaceAnalyticBackend();
	static bool IsAuthorityChaosShadowEnabled();
	static bool ShouldBuildAnalyticWorld();
	/** Records a proven empty single query without constructing geometry. Returns false
	 * when the ordinary authority/audit path is required; the caller must then use it.
	 * On true, reset the caller's miss output and do not call RecordSingle again. */
	static bool TryRecordEmptySingle(
		UWorld* World, uint8 TraceChannel, const FCollisionResponseParams& ResponseParams);

    // Owner-only pure value construction. No query, counter, hook, or component lookup.
    static FWorldQuery MakeStrictSingleQuery1075(
        const FVector& Start, const FVector& End, const FQuat& Rotation,
        const FCollisionShape& Shape, uint8 TraceChannel,
        const FCollisionResponseParams& ResponseParams);

	static bool TryCompactAuthoritySingle(
		UWorld* World,
		const FVector& Start, const FVector& End, const FQuat& Rotation,
		const FCollisionShape& Shape, uint8 TraceChannel,
		const FCollisionResponseParams& ResponseParams,
		FHitResult& OutHit, bool& bOutHit,
		FWorldHit* OutAnalyticHit = nullptr,
		uint64 RequiredSourceId = 0,
		uint64 RequiredSurfaceId = 0,
		uint64 RequiredCanonicalGroupId = 0,
		const FVector& ReferenceNormal = FVector::ZeroVector,
		float MinimumReferenceNormalDot = -1.0f,
		bool bAllowEstablishedFaceContactAtBoundary = false,
        const FTorusSweepTrajectory* TorusTrajectory = nullptr,
		bool bSolidEdges = false,
		bool bRollingJoints = false);
	/** Stationary object-overlap bridge. Strict mode returns at most the deepest
	 * positive constraint, not all contacts; callers iterate and check residuals.
	 * Hybrid keeps its existing replacement/fallback semantics. */
	static bool TryCompactAuthorityMulti(
		UWorld* World,
		const FVector& Start, const FVector& End, const FQuat& Rotation,
		const FCollisionShape& Shape, uint64 ObjectTypes,
		TArray<FHitResult>& OutHits,
		FWorldHit* OutAnalyticHit = nullptr);
	static bool TryCompactAuthorityMulti(
		UWorld* World,
		const FVector& Start, const FVector& End, const FQuat& Rotation,
		const FCollisionShape& Shape, uint64 ObjectTypes,
		TArray<FHitResult>& OutHits, FWorldHit* OutAnalyticHit,
		const PreparedExecution::FNativeSphereProjectionScope* Projection,
		bool bSolidEdges = false);

	static void BeginFrame(uint64 Frame, const FAnalyticWorldData* WorldData,
		const USpeedWorldSubsystem* RuntimeBridge);
    // Read the published authority of the owner frame without repeating a query.
    static const Speed::IStaticCollisionWorld* ReadStrictProviderForPhysics(
        UWorld* World, uint64 OwnerFrame);

	static FStaticWorldQueryCounters GetCurrentFrameCounters();
#if !UE_BUILD_SHIPPING
    static bool IsQualificationContactTraceFrame(uint64 Frame);
    static bool TryObserveStrictFrame(UWorld* World, uint64& OutFrame, uint64& OutSceneGeneration);
#if WITH_EDITOR
    static const Speed::IStaticCollisionWorld* ReadStrictFrameProviderForObservation(
        UWorld* World, uint64 Frame, uint64 Generation);
#endif
#endif
	static void EndFrame();
	static void RecordLegacySweep();
    // Observe already executed prepared probe values; never resolve a token,
    // replay a query, construct Legacy comparison or grant physical authority.
    static uint32 BeginPreparedProbeQuery(bool FirstQueryInProbe);
    static void EndPreparedProbeQuery(EStaticQuerySite,const FWorldQuery&,const FWorldHit&,
        uint32 Attempt,double ElapsedMilliseconds,bool Completed);

#if !UE_BUILD_SHIPPING
	/** Logs an already evaluated persistent-contact projection; never replays the
	 * query or changes authority counters. Uses the bounded StrictQueryDetail window. */
	static void RecordEstablishedContactQuery(
		const FWorldQuery& Query, const FWorldHit& Hit,
		uint32 Iteration, bool bValidation);
#endif

	static void RecordSingle(
		EStaticQuerySite Site,
		const FVector& Start,
		const FVector& End,
		const FQuat& Rotation,
		const FCollisionShape& Shape,
		uint8 TraceChannel,
		const FCollisionResponseParams& ResponseParams,
		bool bHit,
		const FHitResult& UnrealHit,
		uint64 RequiredSourceId = 0,
		uint64 RequiredSurfaceId = 0,
		uint64 RequiredCanonicalGroupId = 0);

	static void RecordMulti(
		EStaticQuerySite Site,
		const FVector& Start,
		const FVector& End,
		const FQuat& Rotation,
		const FCollisionShape& Shape,
		uint64 ObjectTypes,
		const TArray<FHitResult>& UnrealHits);
};

} // namespace Speed::Analytic
