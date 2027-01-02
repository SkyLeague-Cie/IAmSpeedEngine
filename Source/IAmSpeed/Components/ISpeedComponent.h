#pragma once

#include "CoreMinimal.h"
#include "Misc/Optional.h"
#include <memory>
namespace Speed::Input::V2 { struct FOwnerInputSnapshot; class FInputSessionRegistry; }
#include "IAmSpeed/Base/PhysicalContactConstraint.h"
#include "IAmSpeed/Base/SHitResult.h"
#include "IAmSpeed/Base/Kinematic.h"
#include "IAmSpeed/Base/KinematicQuantizationCache.h"
#include "IAmSpeed/World/Simulation/SimulationSleepState.h"
class USpeedWheeledComponent;
class USpeedMovementComponent;
struct FSimulationWheelVisual;

#if !UE_BUILD_SHIPPING
/** Native observation boundaries; excluded from published physics state. */
enum class ESpeedPhysicsObservationPhase : uint8
{
	PreForce, PostForcePredictor, PostContact, PostQuantization
};
// Independent declaration of diagnostic consumer coverage, before callbacks.
// Unknown adapters never certify that an unobserved analog consumer is absent.
enum class EFrameAnalogWitnessDeclaration : uint8 { Unknown, NoAnalogConsumer, RequiredAnalogConsumer };
class ISpeedComponent;
/** Fixture-owned observer; installation/removal and dispatch share the canonical lane.
 * The fixture must remove it before its owner retires; no UObject or actor replacement. */
class IAMSPEED_API ISpeedPhysicsPhaseObserver
{
public:
	virtual ~ISpeedPhysicsPhaseObserver() = default;
	virtual void Observe(const ISpeedComponent& Component,
		ESpeedPhysicsObservationPhase Phase, float Delta) = 0;
};
#endif

class USSubBody;
class USolidSubBody;
struct SubBodyConfig;
struct FCanonicalFrameContext;
enum class ECanonicalFrameAbortReason : uint8 { PreparationFailed, SnapshotPublicationFailed, TerminalPreparationRetirement };
namespace Speed { class IStaticCollisionWorld; class FSimulationWorld; }
namespace Speed::PreparedExecution {class FComponentSweepEvidence;}

#if !UE_BUILD_SHIPPING
/** Observation-only record of one sub-body candidate considered by a component sweep. */
struct SSubBodyTOIDiagnostic
{
	int32 SweepOrder = INDEX_NONE;
	float TOI = 0.f;
	TWeakObjectPtr<USSubBody> Sweeper;
	TWeakObjectPtr<USSubBody> Resolver;
	SHitResult Hit;
};
#endif

#if !UE_BUILD_SHIPPING
/** Diagnostic rejection stage; separate from a shape's geometric support certificate. */
enum class EStaticRestingReactionStatus : uint8
{
	NoWorld, Frozen, Moving, Spinning, AngularLoad, NoLoad, NoSupport, Supported
};
#endif

struct SComponentTOI
{
	bool bHit = false;
	float TOI = 0.f;
	TWeakObjectPtr<USSubBody> Resolver;     // SubBody that will resolve the hit at TOI
	SHitResult Hit;                         // Chosen hit result at TOI
	uint64 PairKey = 0;                     // Optional: anti-double resolution
	TSharedPtr<const Speed::PreparedExecution::FComponentSweepEvidence,ESPMode::ThreadSafe> PreparedEvidence;
#if !UE_BUILD_SHIPPING
	// Never consulted by physics; carried only by opt-in diagnostics.
	TArray<SSubBodyTOIDiagnostic, TInlineAllocator<8>> DiagnosticCandidates;
	int32 DiagnosticBestCandidate = INDEX_NONE;
#endif
};

/**
 * ISpeedComponent : Interface for components that own USSubBodies. It allows sub-bodies to query info about their parent component
 * Add this interface to any component that owns USSubBodies
 * (e.g. a car body component that owns wheel sub-bodies or hitbox) and implement
 * the GetRadiusFromSubBody function to return the appropriate radius for each sub-body (e.g. wheel radius)
 */
#if !UE_BUILD_SHIPPING
namespace Speed { struct FCanonicalForeignStateForTesting; }
#endif

#if !UE_BUILD_SHIPPING
namespace Speed { struct FNativeBallMechanicalWitnessForTesting; }
#endif
#if !UE_BUILD_SHIPPING
/**
 * Angular inputs at the endpoints of an actual selected, contact-free canonical
 * advance, in one piece or in the two parts of a step (Speed::FStepArcs).
 * This witness cannot schedule, split, or change an advance.
 */
struct FContactFreeAngularAdvanceForTesting
{
    uint64 Canonical = MAX_uint64;
    uint64 Actor = 0;
    uint64 Epoch = 0;
    uint64 Sequence = 0;
    float Seconds = 0.f;
    FQuat Before = FQuat::Identity;
    FQuat After = FQuat::Identity;
    FVector AngularVelocity = FVector::ZeroVector;
};
#endif

class IAMSPEED_API ISpeedComponent
{
#if !UE_BUILD_SHIPPING
    friend struct Speed::FNativeBallMechanicalWitnessForTesting;
#endif
public:
#if !UE_BUILD_SHIPPING
    // Diagnostic class identity only. Empty means an unclassified native adapter.
    virtual FString FrameWitnessAdapterClassForTesting() const { return {}; }
    virtual EFrameAnalogWitnessDeclaration DeclareFrameAnalogWitnessForTesting() const
    { return EFrameAnalogWitnessDeclaration::Unknown; }
	/** Default-disabled read-only diagnostics. No sleep or force policy changes. */
	virtual bool IsPhysicsPhaseObservationEnabled() const { return PhysicsPhaseObserver != nullptr; }
	/** Receiver reads actual pose and wheel witnesses now, never history.
	 * Repeated predictors in a frame are real transport/CCD stages.
	 * Delta is the actual integration interval, not a reconstructed sample. */
	virtual void ObservePhysicsPhase(ESpeedPhysicsObservationPhase Phase, float Delta)
	{
		if (PhysicsPhaseObserver) PhysicsPhaseObserver->Observe(*this, Phase, Delta);
	}
	/** Return false on a conflicting observer; never replace another fixture. */
	bool TryInstallPhysicsPhaseObserver(ISpeedPhysicsPhaseObserver& Observer)
	{
		if (PhysicsPhaseObserver && PhysicsPhaseObserver != &Observer) return false;
		PhysicsPhaseObserver = &Observer;
		return true;
	}
	/** Remove only this fixture observer, after canonical simulation drains. */
	bool RemovePhysicsPhaseObserver(ISpeedPhysicsPhaseObserver& Observer)
	{
		if (PhysicsPhaseObserver != &Observer) return false;
		PhysicsPhaseObserver = nullptr;
		return true;
	}
    void RequestContactFreeAngularAdvanceForTesting(uint64 Canonical)
    {
        RequestedAngularAdvanceFrameForTesting = Canonical;
        ContactFreeAngularAdvanceForTesting.Reset();
    }

    bool WantsContactFreeAngularAdvanceForTesting(uint64 Canonical) const
    {
        return RequestedAngularAdvanceFrameForTesting == Canonical;
    }

    void ClearContactFreeAngularAdvanceForTesting(uint64 Canonical)
    {
        if (WantsContactFreeAngularAdvanceForTesting(Canonical))
            ContactFreeAngularAdvanceForTesting.Reset();
    }

    const FContactFreeAngularAdvanceForTesting* ReadContactFreeAngularAdvanceForTesting(uint64 Canonical) const
    {
        return WantsContactFreeAngularAdvanceForTesting(Canonical) && ContactFreeAngularAdvanceForTesting.IsSet()
            ? &ContactFreeAngularAdvanceForTesting.GetValue() : nullptr;
    }

    void ObserveSelectedContactFreeAdvanceForTesting(float Seconds, TFunctionRef<void()> Advance);
private:
    uint64 RequestedAngularAdvanceFrameForTesting = MAX_uint64;
    float ObservedContactFreeAdvanceSecondsForTesting = 0.f;
    TOptional<FContactFreeAngularAdvanceForTesting> ContactFreeAngularAdvanceForTesting;
	ISpeedPhysicsPhaseObserver* PhysicsPhaseObserver = nullptr;
public:
#endif
	/** Frame-boundary admission, before inputs, preparation or publication.
	 * Implementations validate their live storage without mutating physics state. */
	virtual bool ValidateSimulationBindings(FString& OutReason) const { return true; }
    /** Opt-in for an owner-only, side-effect-free capture of current origin and
     * native child transforms. Only arithmetic moves to workers; callbacks,
     * inputs and Reset stay in canonical order. Derived adapters default out. */
    virtual bool SupportsJoinedActorKinematicCapture1213() const { return false; }
	/** Input-only admission for every actor before any actor applies velocity,
	 * gravity or gameplay. False rejects the whole canonical frame. */
	/** Worker-only scenario authoring before producer polling. ExactScenario
	 * sessions opt in explicitly; sealed frames cannot be replaced. This hook
	 * must only append fixture input data, never apply physics or gameplay. */
	virtual bool StageCanonicalScenarioInput(const FCanonicalFrameContext& Context,
		Speed::Input::V2::FInputSessionRegistry& Registry) { return true; }
	virtual bool PrepareCanonicalInputs(const FCanonicalFrameContext& Context) { return true; }
	virtual bool NeutralizeCanonicalInputAtBoundary() { return true; }
	/** Retire input processors on their worker before actors can be destroyed. */
	virtual bool RetireInputProcessingOnWorker() { return true; }
	virtual bool ServiceInputRetirementAtBoundary() { return true; }
	/** Retains immutable input for this actor; no gameplay or force application. */
	virtual bool InstallCanonicalInput(uint64 Frame,
		std::shared_ptr<const Speed::Input::V2::FOwnerInputSnapshot> Snapshot) { return false; }
	// Runs component-owned preparation/gameplay for one integer-addressed frame.
	// This virtual dispatch also covers derived components declared by game modules.
	virtual void PrepareCanonicalFrame(const FCanonicalFrameContext& Context) = 0;
	/** Explicit prescribed solids are prepared before ordinary force owners. */
	virtual bool IsPrescribedMotion() const { return false; }
	/** Setup-latched native integration policy; generic components retain the existing
	 * velocity grid. The codec, identity cache and pose/support rules remain unchanged. */
	virtual bool ShouldPreserveNativeVelocitiesForIntegration() const { return false; }
	/** Applies an opaque, frame-latched input payload addressed by FSimulationWorld. */
	virtual bool ApplySimulationInput(TConstArrayView<uint8> Payload) { return false; }
	/** Appends deterministic mechanic state not covered by the common kinematic snapshot. */
	virtual void AppendSimulationSnapshot(TArray<uint8>& OutPayload) const {}
	/** Optional replay-only named state, called on the sole simulation owner after commit.
	 * False means unsupported; an empty/default extension never certifies completeness.
	 * This payload neither changes canonical hashes nor enables live-world restore. */
	virtual bool AppendReplayStateFields(TArray<uint8>& OutPayload) const { return false; }
	/** Optional observer-only copy on the same sole physical owner, after commit.
	 * No GT reads/locks, input inference or UObject lookup. Never canonical state/hash.
	 * False must leave output empty; the recording policy decides completeness. */
	virtual bool AppendReplayObservationFields(TArray<uint8>& OutPayload) const { return false; }
	/** Optional simulation-owned presentation extension; never part of canonical hashes. */
	virtual void AppendPresentationSnapshot(TArray<uint8>& OutPayload) const {}
    /** Owner lane only, opt-in immutable visual data; never canonical state. */
    virtual void AppendWheelPresentationSnapshot(TArray<FSimulationWheelVisual>& Out) const {}
	/** Observation only, after canonical snapshot publication succeeds. */
	virtual void OnCanonicalFramePublished(uint64 NumFrame) {}
	/** Worker-only, side-effect-free validation of every pending reservation. */
	virtual bool ValidateCanonicalFrameCommit(uint64 Frame) const { return true; }
	/** After global publication: prevalidated, allocation-free and non-throwing.
	 * False is an invariant violation; never a recoverable partial commit. */
	virtual bool CommitCanonicalFrame(uint64 Frame) noexcept { return true; }
	/** Terminal cancellation before global publication; must not throw or allocate. */
	virtual void AbortCanonicalFrame(uint64 Frame, ECanonicalFrameAbortReason Reason) noexcept {}
	/** Read-only identity publication; querying this never mutates the world registry. */
	uint64 GetPublishedSimulationStableId() const { return PublishedSimulationStableId.Load(); }
	/** Validates component-specific bytes before an atomic world restore starts. */
	virtual bool CanRestoreSimulationSnapshot(TConstArrayView<uint8> Payload) const
	{
		return Payload.IsEmpty();
	}
	/** Restores the common rigid state, then delegates only component-specific bytes. */
	void RestoreSimulationSnapshot(
		const SKinematic& KinematicState,
		bool bFrozen,
		TConstArrayView<uint8> MechanicPayload);
	// Optional simulation-owned run control. A test/controller seals its complete
	// frame-addressed scenario before FastSimulation starts and marks completion
	// from the canonical lane after publishing the terminal result.
	virtual bool IsCanonicalRunController() const { return false; }
	virtual bool IsCanonicalRunReady() const { return false; }
	virtual bool IsCanonicalRunComplete() const { return false; }
	// overload this function to return the number of frames that have passed since the start of simulation
	virtual unsigned int NumFrame() const = 0;
	// overload this function to return the mass of the component (e.g. for a car body, this would be the mass of the car body without the wheels)
	virtual float GetPhysMass() const = 0;
	// Physical center of mass in world space. The canonical kinematic state is
	// stored at this point and can therefore be read without reconstruction.
	virtual const FVector& GetPhysCOM() const = 0;
	const FVector& GetPhysCOMLocation() const { return GetPhysCOM(); }
	// Center of mass relative to the component/mesh origin. This geometry is
	// fixed for the lifetime of a physics state and is used to derive origin data.
	virtual const FVector& GetPhysCenterOfMassLocal() const = 0;
	// overload this function to return the array of sub-bodies owned by this component
	virtual const TArray<USSubBody*>& GetSubBodies() const = 0;
	// overload this function to create the sub-bodies owned by this component (e.g. for a car body, this would be creating the wheel sub-bodies and the hitbox sub-body)
	virtual TArray<USSubBody*> CreateSubBodies() = 0;

	// Returns true if the movement is currently frozen (e.g. due to the game being paused)
	virtual bool IsFrozen() const = 0;
	/** True only for an unchanged, force-free pose on certified stable support. */
	bool IsPhysicsSleeping() const;
	// Motion of a body that stands still until the end of a step. It lives within that step only.
	struct FMotionAside { FVector Velocity, AngularVelocity, Acceleration, AngularAcceleration; };
	FMotionAside PutMotionAside();
	// What the body received while it stood still is kept.
	void GiveMotionBack(const FMotionAside& Aside);
	// Freezes the Movement. It serves when we want to pause the game
	void FreezeMovement();
	// Unfreezes the Movement. It serves when we want to resume the game after being paused
	void UnFreezeMovement();

	// ==================== SubBody-specific info retrieval functions ====================
	virtual SubBodyConfig GetSubBodyConfig(const USSubBody& SubBody) const = 0;
	// 1 while a wheel stands on static ground, fading to 0 over the last quarter of its suspension drop. 0 without wheels.
	virtual double GetStaticWheelSupportShare() const { return 0.0; }
	// A fresh principal-body contact can belong to a static surface on which a
	// subordinate support manifold is already established.  Components without
	// subordinate supports keep the ordinary free-impact response.
	virtual bool HasCompatibleEstablishedStaticSupport(
		const SHitResult& SurfaceHit) const { return false; }
	//===================================================================================

	// overload this function to return the appropriate kinematic state for SubBody (e.g. wheel kinematics or hitbox kinematics from car body)
	virtual SKinematic GetKinematicsOfSubBody(const USSubBody& SubBody, const unsigned int& NumFrame) const = 0;
	// overload this function to return the appropriate inertia tensor in world space
	virtual FMatrix ComputeWorldInvInertiaTensor() const = 0;
	// overload this function to return the appropriate inertia tensor in world space for the given sub-body (e.g. for a car body, the inertia tensor of the wheel sub-body would be different from the inertia tensor of the hitbox sub-body)
	virtual FMatrix ComputeWorldInvInertiaTensorOfSubBody(const USSubBody& SubBody) const = 0;

	// =========== Kinematics getters and setters =================
	virtual const SKinematic& GetKinematicState() const = 0;
	virtual const SKinematic& GetKinematicStateForFrame(const unsigned int& NumFrame) const = 0;
	// Derives the component/mesh-origin state for rendering and local sub-body geometry.
	SKinematic GetOriginKinematicState() const;
	SKinematic GetOriginKinematicStateForFrame(const unsigned int& NumFrame) const;
	/** Derives only origin position, retaining the same current-frame history lookup as the full state. */
	FVector GetPhysLocation() const;
	void SetPhysCOMLocation(const FVector& NewCOMLocation);
	void SetPhysLocation(const FVector& NewLocation);
	const FQuat& GetPhysRotation() const;
	void SetPhysRotation(const FQuat& NewRotation);
	// Applies an instantaneous orientation correction without teleporting the
	// rigid body's center of mass or changing its COM velocity.
	void SetPhysRotationPreserveCOM(const FQuat& NewRotation);
	/** Derives only origin velocity (COM velocity minus angular transport), without rebuilding acceleration. */
	FVector GetPhysVelocity() const;
	FVector GetPhysVelocityAtPoint(const FVector& Point) const;
	// The stored kinematic velocity is attached to the component origin.
	// Use this when gameplay needs the rigid body's center-of-mass velocity.
	const FVector& GetPhysCOMVelocity() const;
	const FVector& GetPhysAngularVelocity() const;
	virtual float GetPhysMaxSpeed() const = 0;
	virtual float GetPhysMaxAngularSpeed() const = 0;
	/** Spin limit from one step to the next. An owner that lets its body turn faster within a step, then limits it, returns that second limit. */
	virtual float GetPhysKeptAngularSpeed() const { return GetPhysMaxAngularSpeed(); }
	/** Spin in rad/s that the body can still give itself within Seconds, before any spin limit: a manoeuvre that goes on. 0: nothing but contacts turns it.
	 * An answer that looks ahead in time reads here how long its forecast can hold. */
	virtual double GetPhysOwnTurnWithin(double Seconds) const { return 0.0; }
	/** Spin in rad/s that a hit between a sphere and a box of this body reads on top of its spin at the hit. An engine that solves its contacts
	 * once per step reads the spin at the end of that step. Zero: the hit reads the spin it finds. */
	virtual FVector GetTurnAheadOfSphereHit() const { return FVector::ZeroVector; }
	// Sets the rigid body's center-of-mass velocity and clamps that physical
	// velocity, while keeping the stored component-origin velocity coherent.
	void SetPhysCOMVelocity(const FVector& NewCOMVelocity);
	// Sets the velocity of the stored component origin. The speed limit is
	// nevertheless evaluated from the corresponding COM velocity.
	void SetPhysVelocity(const FVector& NewVelocity);
	void SetPhysVelocityAtPoint(const FVector& NewVelocity, const FVector& WorldPoint);
	void SetPhysAngularVelocity(const FVector& NewAngularVelocity);
	const FVector& GetPhysAcceleration() const;
	const FVector& GetPhysAngularAcceleration() const;
	void SetPhysAcceleration(const FVector& NewAcceleration);
	void SetPhysAngularAcceleration(const FVector& NewAngularAcceleration);
	FVector GetPhysAccelerationAtPoint(const FVector& Point) const;
	// =============================================================

	// ====== Kinematics Utils ======
	FVector GetPhysForwardVector() const { return GetPhysRotation().GetForwardVector(); }
	FVector GetPhysRightVector() const { return GetPhysRotation().GetRightVector(); }
	FVector GetPhysUpVector() const { return GetPhysRotation().GetUpVector(); }
	float GetPhysForwardSpeed() const { return FVector::DotProduct(GetPhysCOMVelocity(), GetPhysForwardVector()); }
	bool IsPhysGoingForward() const { return GetPhysForwardSpeed() > 0; }
	// ==============================

	// ===== Kinematics modifiers (e.g. for applying impulses) =======
	FVector AddPhysLocation(const FVector& DeltaLocation);
	FQuat AddPhysRotation(const FQuat& DeltaRotation);
	void AddPhysVelocity(const FVector& DeltaVelocity);
	void AddPhysAngularVelocity(const FVector& DeltaAngularVelocity);
	void AddPhysImpulseAtPoint(const FVector& Impulse, const FVector& WorldPoint, const USolidSubBody* SubBody = nullptr);
	void AddPhysImpulseBatchAtPoints(const TArray<FVector>& Impulses,
		const TArray<FVector>& WorldPoints, const USolidSubBody* SubBody = nullptr);
	void AddPhysAcceleration(const FVector& DeltaAcceleration);
	/**
	 * Acceleration to add along Normal so that this body, taken at its center of mass, does not enter Other during the step.
	 * AlongNormal is the acceleration to answer, negative toward the surface; AlreadyApplied is what was applied before it.
	 * p.IAmSpeed.Collision.ContactAnswersOnlyApproach selects the contacts; the others answer everything.
	 */
	double GetContactReaction(const FVector& Normal, const FVector& ContactPoint, const UPrimitiveComponent* Other,
		double AlongNormal, double AlreadyApplied = 0.0) const;
	void AddPhysAngularAcceleration(const FVector& DeltaAngularAcceleration);
	void AddPhysAngularAccelerationLocal(const FVector& LocalAngularAccel);
	void AddPhysForceAtPoint(const FVector& Force, const FVector& WorldPoint, const USolidSubBody* SubBody = nullptr);
	void AddPhysForceBatchAtPoints(const TArray<FVector>& Forces,
		const TArray<FVector>& WorldPoints, const USolidSubBody* SubBody = nullptr);
	// overload this function to apply an impulse to the parent component at the given world point (e.g. for hitboxes to apply impulse to car body)
	virtual void ApplyImpulse(const FVector& LinearImpulse, const FVector& WorldPoint, const USolidSubBody* SubBody = nullptr);
	// ================================================================

	// This is used to advance the state to the time of impact after a hit is detected
	void IntegrateKinematics(const float& SubDelta);
	// Make already-established static contacts feasible without advancing time.
	// This is also run at the canonical frame boundary so a contact acquired at
	// the final TOI cannot expose a penetrating pose to observers.
	bool ProjectEstablishedStaticContacts(const float& Delta);
	void UpdateSubBodiesKinematics();
	/** Binds immutable query geometry for this frame; cleared at completion/restore, never snapshotted. */
	void SetStaticCollisionWorldForFrame(const Speed::IStaticCollisionWorld* World, float FrameHorizon = 0)
	{
		StaticRestingWorld = World;
		StaticSupportFrameHorizon = World ? FrameHorizon : 0;
	}
	/** Common conservative horizon for support admission in CCD and integration.
	 * It must not shorten just because the sweep returned an earlier impact. */
	float GetStaticSupportFrameHorizon() const { return StaticSupportFrameHorizon; }
	/** Returns a currently feasible resting reaction, or zero; does not mutate physical state. */
	FVector GetStaticRestingReaction(double* StopAfterSeconds = nullptr) const;
	/** True when certified support keeps this whole interval below the speed cap;
	 * do not cap a fictitious free-fall velocity before applying that reaction. */
	bool IsSpeedLimitPreservedByExactSupport(float Delta) const;
	/** Evaluates a shape's continuous contact force/torque without caching it across events. */
	void GetStaticContactAcceleration(FVector& Linear, FVector& Angular) const;
	/** Splits CCD at a certified material stop event, before friction could reverse slip. */
	virtual float GetMaximumCanonicalSupportInterval(float Remaining) const;
	/** Nominal configured load used to certify support geometry, not a prepared frame force. */
	virtual FVector GetNominalGravityAcceleration() const { return FVector::ZeroVector; }
    /** A game may redirect the impulse of an authenticated static sphere impact.
     * The default retains the canonical collision response. */
    virtual TOptional<double> GetStaticSphereReboundAngleDegrees(
        const SHitResult& Hit, const FVector& Normal, float NormalSpeed) const { return {}; }

	/** Certifies the current stationary pose; never relies on a previous contact or sleeping state. */
	bool HasExactStaticRestingSupport() const;
	/** A stationary orientation may translate tangentially when its shape/material
	 * certifies a torque-free support law; this is not complete mechanical rest. */
	bool HasExactStaticFaceSupport() const;
	/** Frame-local immutable geometry, also available during preparation and canonical quantization. */
	const Speed::IStaticCollisionWorld* GetStaticCollisionWorldForFrame() const { return StaticRestingWorld; }

	// Called once per physics frame to reset any cached info in the component or its sub-bodies (e.g. hit info)
	virtual void ResetForFrame(const float& Delta);
	// overload this function to sweep all sub-bodies for the remaining delta time and return the earliest time of impact and the sub-body that should resolve it
	// (e.g. for a car body, if a wheel hits before the hitbox, then the wheel sub-body should resolve first)
	SComponentTOI SweepTOISubBodies(
		const float& RemainingDelta, const float& LastSubDelta
#if !UE_BUILD_SHIPPING
		, bool bCaptureDiagnostics = false
#endif
	);
	// overload this function for the component to perform any necessary updates after the physics state has been updated
	void PostPhysicsUpdate(const float& delta);
	// overload this function to set whether the component is upside down (e.g. for a car body, this would be whether the car is flipped over)
	virtual void SetIsUpsideDown(bool bUpsideDown) = 0;
	// overload this function to return whether the component is upside down (e.g. for a car body, this would be whether the car is flipped over)
	virtual bool IsUpsideDown() const = 0;
	// overload this function to know whether the main SubBody is in auto-recover mode (e.g. for a car body, this would be whether the car is trying to right itself after being flipped over)
	virtual bool IsInAutoRecover() const = 0;
	// overload this function to return whether the sub-bodies are in auto-recover mode (e.g. for a car body, this would be whether the wheels are trying to right themselves after being flipped over)
	virtual bool IsSubBodyInAutoRecoverMode() const = 0;
	virtual void RcvImpactOnSubBody(const USSubBody& SubBody, const FVector& Location) = 0;
	/** Called after this body has answered a contact inside a step. StepShare is the part of the step already gone, from 0 to 1.
	 * A body that limits its spin once per step can use it, so that the same contact just before or just after a step boundary
	 * lets it turn as far. Does nothing by default. */
	virtual void ObserveContactSpin(double SpeedBefore, double SpeedAfter, double StepShare) {}
	/** Change of velocity and spin that the forces of this body will give during the coming Seconds, from its present pose, if a part
	 * that has just hit something did not hold it. False (default): the acceleration of the step is used instead. */
	virtual bool TryGetPushDuringImpact(double Seconds, const FVector& Velocity, const FVector& Spin, FVector& OutVelocity, FVector& OutSpin) const { return false; }

	void AddExternalSubBodies(const TArray<USSubBody*>& ExtSubBodies);
	void RemoveExternalSubBodies(const TArray<USSubBody*>& ExtSubBodies);

	void RegisterPhysicalConstraint(const FPhysicalContactConstraint& Constraint);
	void ClearPhysicalConstraints();
	const TArray<FPhysicalContactConstraint>& GetPhysicalConstraints() const { return PhysicalConstraints; }
	/** Whole steps per second of the frame this owner is simulating. A partial sweep does not change it. */
	double GetFullStepsPerSecond() const;
	/** True when another sub-body supplies a live constraint: an isolated
	 * rigid-body contact response must then defer to the coupled solver. */
	virtual bool HasActivePhysicalConstraintsOtherThan(const USSubBody* Source) const;
	/** As above, but only for constraints that hold the body: those of surfaces that do not move. A body that moves
	 * answers its own contact, so it does not stop an isolated response on the static world. */
	virtual bool HasFixedConstraintsOtherThan(const USSubBody* Source) const;

	virtual ~ISpeedComponent() = default;
    // Lifetime-invariant adapter type, used by values-only snapshot references.
    virtual USpeedWheeledComponent* AsWheeledPhysicsComponent() { return nullptr; }
    virtual USpeedMovementComponent* AsMovementComponent() { return nullptr; }
protected:
#if !UE_BUILD_SHIPPING
	/** Opt-in observer of actual reaction evaluations; no diagnostic dispatch in normal runtime. */
	virtual void ObserveStaticRestingReaction(EStaticRestingReactionStatus Status) const {}
	bool bObserveStaticRestingReaction = false;
#endif
	/** Quantizes in place unless the exact state/reference was already proved a no-op. */
	void QuantizeKinematicState(SKinematic& State, const FQuat& PreviousRotation);
	/** Opt-in support certificate; unsupported component kinds remain awake. */
	virtual bool HasStableSleepSupport() const { return false; }
	// overload this function to advance the physics state of the parent component by `SubDelta` seconds
	// SubDelta is a fraction of delta during which there is NO collision, so the physics state should be advanced by SubDelta seconds without checking for collision.
	// This is used to advance the state to the time of impact after a hit is detected
	void IntegrateKinematicsPrv(const float& SubDelta);
	// overload this function to perform any necessary updates after the physics state has been updated for SubDelta seconds (e.g. for updating the kinematic state of sub-bodies based on the new physics state of the parent component)
	virtual void PostIntegrateKinematics(const float& SubDelta) {};
public:
	// Speed received during this step that an engine reading the speeds once per step would not have seen yet, and the time since. Zero for most bodies.
	virtual FVector GetSpeedGainOfStep(double& OutAge) const { OutAge = 0.0; return FVector::ZeroVector; }
	// Part of that gain, 1 to 0, a contact must ignore: Distance is the space there was between the two bodies when it was received.
	virtual double GetUnseenShareOfGain(double Distance) const { return 0.0; }
protected:

	// overload this function for the component to perform any necessary updates after the physics state has been updated
	virtual void PostPhysicsUpdatePrv(const float& delta) = 0;

	virtual void SetKinematicState(const SKinematic& NewKinematicState) = 0;
	void SetPhysCOMVelocityRaw(const FVector& NewVelocity);
	void SetPhysAngularVelocityRaw(const FVector& NewAngularVelocity);
	bool IsPhysicalConstraintStillRelevant(const FPhysicalContactConstraint& Constraint) const;
	// Same as ProjectLinearDeltaAgainstConstraints for an acceleration, but a sphere that leaves a contact keeps what its own separation absorbs.
	void ProjectAccelerationAgainstConstraints(FVector& DeltaAcceleration) const;
	// Speed at which this body leaves Other along Normal, or 0 when the setting keeps the full answer of that contact.
	double GetAbsorbingSeparation(const FVector& Normal, const FVector& ContactPoint, const UPrimitiveComponent* Other) const;
	void ProjectLinearDeltaAgainstConstraints(FVector& DeltaLinear) const;
	void ProjectAngularDeltaAgainstConstraints(FVector& DeltaAngular) const;
	void ProjectPointDeltaAgainstConstraints(FVector& DeltaLinear, FVector& DeltaAngular) const;
	// Same, but optionally keeps the push and the torque together for a centred sphere on static surfaces.
	void ProjectPointPairAgainstConstraints(FVector& DeltaLinear, FVector& DeltaAngular, bool bCentredSphereKeepsPair, bool bImpulse) const;
	static bool AreSimilarPhysicalConstraints(const FPhysicalContactConstraint& A, const FPhysicalContactConstraint& B);

	virtual void SetIsFrozen(bool bFrozen) = 0;
	/** Applies bytes previously emitted by AppendSimulationSnapshot after validation. */
	virtual void RestoreSimulationSnapshotPayload(TConstArrayView<uint8> Payload)
	{
		check(Payload.IsEmpty());
	}

	TArray<FPhysicalContactConstraint> PhysicalConstraints;
	// Set by ResetForFrame at each step, 0 before the first one. Not a state to save: it follows from the step itself.
	double FrameStepsPerSecond = 0.0;
	Speed::FSimulationSleepState SleepState;
	Speed::FIdentityKinematicQuantizationCache KinematicQuantizationCache;
private:
#if !UE_BUILD_SHIPPING
	friend struct Speed::FCanonicalForeignStateForTesting;
#endif
	friend class Speed::FSimulationWorld;
	TAtomic<uint64> PublishedSimulationStableId = 0;
	// Borrowed only during the world's canonical step; no historical/cache state.
	const Speed::IStaticCollisionWorld* StaticRestingWorld = nullptr;
	float StaticSupportFrameHorizon = 0;
};
