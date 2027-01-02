// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "IAmSpeed/SubBodies/SSubBody.h"
#include "IAmSpeed/World/Analytic/AnalyticWorldData.h"
#include "IAmSpeed/World/Collision/StaticCollisionWorld.h"
#include "IAmSpeed/World/Simulation/SimulationWorld.h"
#include "SpeedWorldSubsystem.generated.h"

namespace Speed { class FHostedGTStaticWorldLease; class FPreparedExternalLandscape; namespace Analytic::Prepared { class FScene; } }
namespace Speed::PreparedExecution { class FCanonicalFramePreflight; class FStepScope; }
namespace Speed::PreparationPrefix { class FClosedSourceProducer; }
class ASpeedPhysicsSimulation;
class USpeedAnalyticCollisionAsset;
class ISpeedComponent;
#if !UE_BUILD_SHIPPING
namespace Speed { class FFramePointerRegistry; }
#endif
class USolidSubBody;
struct FCanonicalFrameContext;
namespace Speed::Input::V2 { struct FRegistryFrame; struct FInputRegistryView; class FInputSessionRegistry; }

enum class ECanonicalRunControlState : uint8
{
	Uncontrolled,
	WaitingForScenario,
	Ready,
	Complete,
};

struct FSpeedStepDiagnostics
{
	uint64 Serial = 0;
	unsigned int Frame = 0;
	int32 IterationCount = 0;
	int32 ComponentSweepCount = 0;
	int32 ResolvedEventCount = 0;
#if !UE_BUILD_SHIPPING
	bool bObservedRollingPairs = false;
	bool bMovedDuringDynamicProjection = false;
	uint8 SelectedStaticProjectionChecks = 0;
	bool bMovedDuringSelectedStaticProjection = false;
#endif
	uint32 StaticQueryCount = 0;
	uint32 LegacySweepCount = 0;
	uint32 AuthorityAttemptCount = 0;
	double StaticAuthorityMilliseconds = 0.0;
	double MaximumStaticAuthorityMilliseconds = 0.0;
	int32 MaximumIterationCount = 0;
	double PhysicalDeltaTimeMilliseconds = 0.0;
	double TotalMilliseconds = 0.0;
	double ResetMilliseconds = 0.0;
	double SweepMilliseconds = 0.0;
	double IntegrateMilliseconds = 0.0;
	double ResolveMilliseconds = 0.0;
	double ProjectionMilliseconds = 0.0;
	double PostMilliseconds = 0.0;
	bool bIterationLimitReached = false;
	// End of the step that every body crossed without looking for contacts, because the iteration limit was reached.
	double UnsweptMilliseconds = 0.0;
	// Bodies that waited for the end of the step where they stood, after the iteration limit.
	int32 StoppedBodyCount = 0;
	// Even the few more iterations were not enough: every body that still moved stopped at once.
	bool bFinalIterationLimitReached = false;
};

struct FPendingOp
{
    bool bAdd = false;
    ISpeedComponent* Comp = nullptr;
};

/**
 * USpeedWorldSubsystem : Subsystem responsible for managing and updating all speed components in the world.
 */
UCLASS()
class IAMSPEED_API USpeedWorldSubsystem : public UWorldSubsystem
{
	GENERATED_BODY()
    friend class Speed::FHostedGTStaticWorldLease;
    friend class Speed::PreparationPrefix::FClosedSourceProducer;
    friend class Speed::PreparedExecution::FCanonicalFramePreflight;
    friend class Speed::PreparedExecution::FStepScope;
#if WITH_DEV_AUTOMATION_TESTS
	friend struct FLocalNormalCameraFixtureAccess;
	friend class FIAmSpeedCollisionMatrix042Test;
#endif
#if WITH_DEV_AUTOMATION_TESTS
	friend class FIAmSpeedBoxEquilibriumWorldTest;
	friend class FIAmSpeedDestroyedBodyStepTest;
	friend class FIAmSpeedIterationLimitTest;
	friend class FIAmSpeedSphereOwnChannelTest;
	friend class FIAmSpeedBoxCutFloorTest;
	friend class FIAmSpeedBoxUnownedSourceTest;
	friend class FIAmSpeedLiveBoundary01621Test;
	friend class FSkyReplayLiveFreeplayHelpers01621Test;
	friend class FIAmSpeedProducedInputWorkerOrderTest;
	friend class FIAmSpeedNativeCarsCamera1217;
 friend class FIAmSpeedNativeAnalyticContacts1221;
	friend class FIAmSpeedNativeAnalyticGrounded1368;
 friend class FIAmSpeedNativeAnalyticEightCars1534;
	friend class FSkyProducedJumpPowerslideWorkerTest;
	friend class FSkyProducedBooleanV2WorkerTest;
	friend class FSkyCameraWholePhysicalFrameCounterbalancedTest;
	friend class FSkyBumpWholePhysicalFrameDiagnosticTest;
	friend class FSkyCameraPacedPhysicalFrameCounterbalancedTest;
	friend class FSkyWaveDashAirPitchRearmTest;
	friend class FIAmSpeedProducedDeviceLifecycleTest;
	friend class FIAmSpeedControllerInputLifecycleTest;
	friend class FSLBallEpisodeAdmissionOwnerTest; // sole native floor certificate fixture
#endif
public:
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	static bool AreUnilateralRollingPairsEnabled();
	static bool ShouldAcquireUnilateralRollingPair(float RelativeNormalSpeed);
    void RegisterSpeedComponent(ISpeedComponent* Comp);
    void UnregisterSpeedComponent(ISpeedComponent* Comp);
    void ApplyPendingOps();
	#if !UE_BUILD_SHIPPING
	void RegisterFramePointerWitnessForTesting(Speed::FFramePointerRegistry& Registry,int32& ExpectedActors) const;
    void FrameAdapterCensusForTesting(TArray<FString>& OutRows) const;
    void DeclareExpectedFrameAnalogWitnessForTesting() const;
#endif
	void RegisterDynamicContactPair(
		USolidSubBody& BodyA,
		USolidSubBody& BodyB,
		const FVector& ContactPoint,
		const FVector& NormalBToA,
		float ImpactRelativeNormalSpeed);
	void ActivatePendingRollingContactPairAtTOI(
		const USolidSubBody& BodyA,
		const USolidSubBody& BodyB,
		float RemainingDt);
	bool IsDynamicContactPairOwnedByRollingManifold(
		const USolidSubBody& BodyA,
		const USolidSubBody& BodyB) const;
	ERollingManifoldContactState GetRollingManifoldContactState(
		const USolidSubBody& Body) const;

	bool NeutralizeCanonicalInputs(const Speed::Input::V2::FInputRegistryView& View);
	bool RetireInputProcessingOnWorker();
	bool ServiceInputRetirementsAtBoundary();
	bool InstallCanonicalInputs(const Speed::Input::V2::FRegistryFrame& Frame);
	bool StageCanonicalScenarioInputs(const FCanonicalFrameContext& Context,
		Speed::Input::V2::FInputSessionRegistry& Registry);
	bool PrepareCanonicalInputs(const FCanonicalFrameContext& Context);
#if !UE_BUILD_SHIPPING
    bool InspectBodyContactPairsForTesting(const USolidSubBody& Body,uint64 ExpectedPreparingFrame,Speed::FBodyContactPairInspection& Out) const;
#endif
	void PrepareCanonicalFrame(const FCanonicalFrameContext& Context);
	/** Validates every registered adapter before any adapter may prepare a frame. */
	bool ValidateSimulationBindings(FString& OutReason);
	/** Keeps the admitted registry fixed until the canonical frame has ended. */
	bool BeginCanonicalFrame(FString& OutReason);
	void EndCanonicalFrame() { bCanonicalFrameActive = false; }
	ECanonicalRunControlState GetCanonicalRunControlState();
#if !UE_BUILD_SHIPPING
    /** Owner-only observer over the already admitted registry. No pending-op
     * application, sort rebuild, ready-delay update or frame advancement. */
    ECanonicalRunControlState InspectAdmittedCanonicalRunControlForTesting() const;
#endif
	const Speed::Analytic::FAnalyticWorldData* GetAnalyticWorldData() const
	{
		return AnalyticWorldData.Get();
	}
    TSharedPtr<const Speed::Analytic::FAnalyticWorldData> RetainAnalyticWorldDataGT() const
    {
        check(IsInGameThread());
        return AnalyticWorldData;
    }
    /** Register a validated, planes-only course before the standalone world begins.
     * The authored static world must still pass its own normal admission. */
    bool StageAuthoringPlanes(const USpeedAnalyticCollisionAsset& Course, FString& Reason);
    /** Append finite surface providers in a standalone authoring session.
     * The supplied base must still own the live ordinary query world. */
    bool TryAppendAuthoringPlanes(ASpeedPhysicsSimulation& Host,
        const Speed::Analytic::FAnalyticWorldData& Base,
        const Speed::Analytic::FAnalyticWorldData& Addition,
        uint64 NewSourceId, UPrimitiveComponent& Contact, FString& Reason);
	const Speed::IStaticCollisionWorld* GetStaticCollisionWorld() const
	{
		return SimulationWorld.GetStaticCollisionWorld();
	}
    // Preparation publication only. It keeps physical stepping closed until
    // the typed consumer is qualified; no asset eligibility flag is changed.
    bool TryPublishPreparedIntervalWorld(const Speed::FHostedGTStaticWorldLease& Lease,
        const USpeedAnalyticCollisionAsset& Asset,
        TSharedPtr<const Speed::Analytic::Prepared::FScene,ESPMode::ThreadSafe> Scene,FString& Reason);
    TSharedPtr<const Speed::Analytic::Prepared::FScene,ESPMode::ThreadSafe> ReadPreparedIntervalWorldAtBoundary(
        const Speed::FHostedGTStaticWorldLease& Lease) const;
	const FSpeedStepDiagnostics& GetLastStepDiagnostics() const
	{
		return LastStepDiagnostics;
	}
#if WITH_DEV_AUTOMATION_TESTS
	// Lets a test reach the iteration limit with a few bodies. Negative: the limit of the game.
	void SetIterationLimitForTesting(int32 Limit) { IterationLimitForTesting = Limit; }
#endif
#if !UE_BUILD_SHIPPING
	void WatchStaticContactProjectionForTesting(uint64 Frame, uint64 First, uint64 Second)
	{
		StaticProjectionWatchFrame = Frame;
		StaticProjectionWatchFirst = First;
		StaticProjectionWatchSecond = Second;
	}
#endif
	FSimulationSnapshot CaptureSimulationSnapshot(uint64 NumFrame, uint64 InputJournalHash, bool bIncludePresentation = false);
	bool CaptureReplayStateFields(TArray<FSimulationReplayStateRecord>& Out, uint64& UnsupportedStableId) const;
	void NotifyCanonicalFramePublished(uint64 NumFrame);
	ECanonicalPublicationResult PublishCanonicalFrame(uint64 Frame, TFunctionRef<bool()> Publish);
	void AbortCanonicalFrame(uint64 Frame, ECanonicalFrameAbortReason Reason) noexcept;
    // Actual terminal input cancellation for the private preparation purpose.
    // No Complete/Publish, physical rollback or restart is implied.
    // Distinct terminal position purpose. Holds the actual registry lock
    // across Source prediction, paired native copies and post-effect readback.
    bool DispatchPostPrepareInitialPosition(const ASpeedPhysicsSimulation& Host);
    bool RetirePreparationInputTransactions(const FCanonicalFrameContext& Context);
	/** Restores one validated canonical snapshot without advancing simulation time. */
	bool RestoreSimulationSnapshot(
		const FSimulationSnapshot& Snapshot,
		uint64 ExpectedInputJournalHash);
	/** Resolves the address assigned to a registered simulation component. */
	uint64 GetSimulationStableId(const ISpeedComponent& Component);
    ISpeedComponent* FindSimulationAdapter(uint64 StableId) const
    {
        return SimulationWorld.FindAdapterByStableId(StableId);
    }
	/** Applies the sealed input commands for a frame before component preparation. */
	bool ApplySimulationInputs(uint64 NumFrame, const Speed::SimulationBoundary::FInputJournal& Journal);
	TWeakObjectPtr<UPrimitiveComponent> FindAnalyticSourceComponent(
		uint64 SourceId) const;
    void Step(const float& Dt, const float& SimTime, const unsigned int& Frame);
private:
#if !UE_BUILD_SHIPPING
    uint64 TestingPreparingFrame=MAX_uint64;
#endif
#if WITH_DEV_AUTOMATION_TESTS && !UE_BUILD_SHIPPING
    friend struct Speed::FBodyContactPairReadOnlyTestFixture;
#endif
	bool bCanonicalFrameActive = false; // owned by the simulation lane
	Speed::FSimulationWorld SimulationWorld;
	uint64 StepSerial = 0;
#if !UE_BUILD_SHIPPING
	// Steps taken with the end-of-step turn rate, per car. Never read by physics.
	TMap<uint64, uint32> GroundTurnStepsForTesting;
#endif
	FSpeedStepDiagnostics LastStepDiagnostics;
#if WITH_DEV_AUTOMATION_TESTS
	int32 IterationLimitForTesting = -1;
#endif
#if !UE_BUILD_SHIPPING
	uint64 StaticProjectionWatchFrame = MAX_uint64;
	uint64 StaticProjectionWatchFirst = 0;
	uint64 StaticProjectionWatchSecond = 0;
#endif
	mutable bool bLoggedRollingOwnershipState = false;
	bool bLoggedRollingSolveState = false;
	// Runtime data is immutable after validation. Baked assets already return a
	// finalized shared payload, so retaining it avoids a deep copy and a second
	// rebuild of every compact-provider acceleration structure at world start.
	TSharedPtr<const Speed::Analytic::FAnalyticWorldData> AnalyticWorldData;
	// Runtime-only Unreal bridge. The analytical payload retains stable ids;
	// legacy consumers receive their source component without coupling the
	// generic query backend to UObjects.
	TMap<uint64, TWeakObjectPtr<UPrimitiveComponent>> AnalyticSourceComponents;
	// Only count appends made after publication of the immutable world. A city
    // starts with thousands of fixed planes before the first road is drawn.
    TSharedPtr<const Speed::Analytic::FAnalyticWorldData> StagedAuthoringPlanes;
    int32 AuthoringAppendedPlanes = 0;
    uint8 AnalyticWorldBuildAttempt = 0;
	void BuildAnalyticWorldFromLoadedSources();
	// Contact of every analytic surface whose source has no component of its own.
	UPROPERTY(Transient)
	TObjectPtr<UPrimitiveComponent> UnownedSourceContact;
	void BindUnownedSources(UWorld& World, const Speed::Analytic::FAnalyticWorldData& Data,
		TMap<uint64, TWeakObjectPtr<UPrimitiveComponent>>& Bindings);

    void RebuildSortedIfNeeded();
	void AddComponent(ISpeedComponent& Comp);
	void RemoveComponent(ISpeedComponent& Comp);
	void SolveDynamicContactPairs(
		float Dt,
		uint64 PairKeyFilter = 0,
		bool bFilterByPairKey = false,
		bool bSolveFirstSeenFrame = false);
	void ProjectDynamicContactPairs();

    TSharedPtr<const Speed::Analytic::Prepared::FScene,ESPMode::ThreadSafe> PreparedIntervalScene;
    TWeakObjectPtr<USpeedAnalyticCollisionAsset> PreparedIntervalAsset;
    uint32 StaticWorldPublicationDepth=0; // GT only while worker service is acknowledged parked.
    bool bPreparedWorldResetComplete=false;
    bool bPreparedIntervalRouteRequested=false;
    bool ValidatePreparedIntervalSources(const USpeedAnalyticCollisionAsset& Asset,
        const Speed::Analytic::Prepared::FScene& Scene,
        TMap<uint64,TWeakObjectPtr<UPrimitiveComponent>>& Out,FString& Reason,
        const Speed::FPreparedExternalLandscape* ExternalLandscape=nullptr) const;
    mutable FCriticalSection PendingCS;
    TArray<FPendingOp> PendingOps;
};
