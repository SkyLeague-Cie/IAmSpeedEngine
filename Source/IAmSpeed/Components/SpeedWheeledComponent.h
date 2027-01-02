// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "IAmSpeed/Concurrency/AtomicSharedPtr.h"
namespace Speed::Replay { class FFieldWriter; }
#include "ChaosWheeledVehicleMovementComponent.h"
#include "ISpeedWheeledComponent.h"
#include "Netcode/SpeedPhysicsComponent.h"
#include "Netcode/SpeedWheeledPhysicsComponent.h"
#include <atomic>
#include <memory>
#include "IAmSpeed/World/Subsystem/StepArcs.h"
#include "IAmSpeed/Input/InputStream.h"
#include "IAmSpeed/Input/InputStreamV2.h"
#include "IAmSpeed/Input/SameFrameInputOwner.h"
#include "IAmSpeed/Input/LegacyRemotePreSlew.h"

#include "SpeedWheeledComponent.generated.h"
namespace Speed {struct FPreparedNativeOwnerBinding;struct FNativePrepareGTFields;namespace Analytic::Certified {struct FDistanceBudget;}}


DECLARE_LOG_CATEGORY_EXTERN(WheelNetcodeLog, Log, All);
DECLARE_LOG_CATEGORY_EXTERN(SpeedInputLog, Log, All);

class USphereSubBody;
class UBoxSubBody;
class USpeedWheeledComponent;
class ASpeedCar;
class ASpeedPhysicsSimulation;

class IAMSPEED_API USpeedSimulation : public UChaosWheeledVehicleSimulation
{
public:

	USpeedSimulation() {};
	// void ApplySuspensionForces(float DeltaTime, TArray<FWheelTraceParams>& WheelTraceParams) override;
	bool CanSimulate() const override { return UChaosWheeledVehicleSimulation::CanSimulate(); }
	void ProcessSteering(const FControlInputs& ControlInputs) override {};
	void UpdateState(float DeltaTime, const FChaosVehicleAsyncInput& InputData, Chaos::FRigidBodyHandle_Internal* Handle) override {};
	void UpdateSimulation(float DeltaTime, const FChaosVehicleAsyncInput& InputData, Chaos::FRigidBodyHandle_Internal* Handle) override {};
	void ApplyInput(const FControlInputs& ControlInputs, float DeltaTime) override {};

	USpeedWheeledComponent* SpeedWheeledComponent = nullptr;
};

/**
 *
 */

#if !UE_BUILD_SHIPPING
namespace Speed { struct FCanonicalForeignStateForTesting; }
#endif
UCLASS()
class IAMSPEED_API USpeedWheeledComponent : public UChaosWheeledVehicleMovementComponent, public ISpeedWheeledComponent
{
	GENERATED_BODY()
#if WITH_DEV_AUTOMATION_TESTS
	friend struct FLocalNormalCameraFixtureAccess;
    friend struct FRocketSimGroundHandlingFixtureAccess;
#endif

#if !UE_BUILD_SHIPPING
 friend struct Speed::FCanonicalForeignStateForTesting;
#endif
	
	friend struct FNetworkBaseSpeedState;
	friend struct FNetworkWheeledSpeedState;
	friend struct FNetworkWheeledSpeedInputState;

public:
    // Read-only GT diagnostics; caller retains authenticated lease and pins.
    bool ReadCanonicalPrepareStateForGTInspection(const Speed::FPreparedNativeOwnerBinding& Binding,
        Speed::FNativePrepareGTFields& Out,Speed::Analytic::Certified::FDistanceBudget& Budget,FString& Reason) const;

#if WITH_DEV_AUTOMATION_TESTS
    // Isolated native fixtures have one IAmSpeed owner; suppress the host tick.
    void DisableAsyncPhysicsTickForTesting() { SetAsyncPhysicsTickEnabled(false); }
#endif
#if !UE_BUILD_SHIPPING
    // Joined owner-lane diagnostics only; returns the actual applied input.
    const FWheeledInputState& GetWheeledPhysicalInputForWitness() const { return WheeledPhysicalInput; }
#endif

#if !UE_BUILD_SHIPPING
    /** Exact recorded-slot query for diagnostic fixtures; no state mutation. */
    bool TryGetRecordedStatesForTesting(const int32& LocalFrame,
        FBasePhysicsState& OutBase, FWheeledPhysicsState& OutWheeled) const
    {
        return GetBaseState(LocalFrame, OutBase) && GetWheeledState(LocalFrame, OutWheeled);
    }
#endif

	USpeedWheeledComponent(const FObjectInitializer& ObjectInitializer);
	void OnRegister() override;

	// Set the owner of this component. Call this at begin play
	virtual void SetOwner(AActor* NewOwner);
	void BeginPlay() override;
	bool ValidateSimulationBindings(FString& OutReason) const override;
    bool SupportsJoinedActorKinematicCapture1213() const override
    { return GetClass() == USpeedWheeledComponent::StaticClass(); }
	bool RetireInputProcessingOnWorker() override;
	int32 GetPublishedInputTimelineOrigin() const;
	bool ServiceInputRetirementAtBoundary() override;
	// Transitional network input is forward-only. State restore cannot leave
	// its separate filter running against a corrected/replayed component state.
	bool AllowsExternalNetworkStateRestore() const { return !HasProducedInputAuthority() && !HasLegacyRemoteInputAuthority(); }
protected:
	// Shared arbitration for both native wire payloads. No live input mailbox.
	bool ClaimLegacyRemoteInputAuthority();
	bool HasLegacyRemoteInputAuthority() const { return bLegacyRemoteInputAuthority.load(std::memory_order_acquire); }
	void RejectCanonicalInputFrame() { bInputFrameRejectedV2 = true; }
public:
	ASpeedCar* GetSpeedCarOwner() const;
	/** Used to create any physics engine information for this component */
	bool ShouldCreatePhysicsState() const override;
	virtual void OnCreatePhysicsState() override;
	/** Used to shut down and physics engine structure for this component */
	virtual void OnDestroyPhysicsState() override;
	/** Applies the Speed-specific deterministic suspension setup after Chaos creates the vehicle. */
	virtual void SetupVehicle(TUniquePtr<Chaos::FSimpleWheeledVehicle>& PVehicle) override;
	// Used to create all sub bodies
	virtual TArray<USSubBody*> CreateSubBodies() override;
	// Used to create wheel sub bodies
	virtual TArray<USWheelSubBody*> CreateWheelSubBodies() override;
	// Used to create hitbox sub body
	virtual UBoxSubBody* CreateHitboxSubBody();
	// Used to create one wheel sub body, with the given wheel index
	virtual USWheelSubBody* CreateWheelSubBody(const int& WheelIndex);

	// Number of frames since the start of simulation
	unsigned int NumFrame() const override;
	// Number of frames before the component can move after spawning
	uint16 GetMinNbFramesBeforeCanMove() const;
	// Investigation hook for local deterministic probes that intentionally
	// bypass the network-alignment startup countdown.
	void SetImmediateMovementForTesting();
	// Mass to use for physics simulation
	float GetPhysMass() const override;
	// Center-of-mass state and its fixed local offset from the component origin.
	const FVector& GetPhysCOM() const override;
	const FVector& GetPhysCenterOfMassLocal() const override;
	// Configured COM-local hardpoint span; no live support/pitch sampling.
	float GetConfiguredWheelbaseCm() const;
	// Get array of sub-bodies owned by this component
	const TArray<USSubBody*>& GetSubBodies() const;
	// Get SubBody Config by SubBody
	SubBodyConfig GetSubBodyConfig(const USSubBody& SubBody) const;
	// overload this function to return the array of wheel sub-bodies owned by this component
	WheelSubBodyConfig GetWheelSubBodyConfig(const USWheelSubBody& SubBody) const override;

	// Get appropriate kinematic state for SubBody (e.g. wheel kinematics or hitbox kinematics from car body)
	SKinematic GetKinematicsOfSubBody(const USSubBody& SubBody, const unsigned int& NumFrame) const;
	// overload this function to return the appropriate inertia tensor in world space
	virtual FMatrix ComputeWorldInvInertiaTensor() const;
	// overload this function to return the appropriate inertia tensor in world space for the given sub-body (e.g. for a car body, the inertia tensor of the wheel sub-body would be different from the inertia tensor of the hitbox sub-body)
	virtual FMatrix ComputeWorldInvInertiaTensorOfSubBody(const USSubBody& SubBody) const;

	virtual const SKinematic& GetKinematicState() const;
	virtual const SKinematic& GetKinematicStateForFrame(const unsigned int& NumFrame) const;
	virtual float GetPhysMaxSpeed() const;
	virtual float GetPhysMaxAngularSpeed() const;
	/** Moves this step at the velocity of its end. Once the forces and the limits of the step are known. See Speed::FStepArcs.
	 * bOnlyPushOffSpheres: only for what the wheels that rest on a sphere they let through push. The car also turns this way, as in
	 * free flight, when it touches nothing but such spheres. Everything else keeps the motion of a step in one piece.
	 * False when the step keeps its single acceleration. */
	bool BeginStepArcs(float StepSeconds, bool bTurnToo, bool bOnlyPushOffSpheres = false);
	/** See p.IAmSpeed.WheelSphere.PushFromStepStart. */
	static bool PushesOffSpheresFromStepStart();
	/** Where the first part of the step ends. */
	void TurnStepArcs(float StepSeconds);
	/** Before anything reads the state of the finished step. */
	void EndStepArcs();
	/** This car with and without what the two parts add within the step. */
	struct FStepArcsAside
	{
		SKinematic With, Without;
	};
	/** While another body answers a contact with this car: it must read the motion that the forces gave, not how the step is cut. */
	FStepArcsAside PutStepArcsAside(bool bFirstPart, double TimeInStep, double StepSeconds);
	void PutStepArcsBack(const FStepArcsAside& Aside);

	// overload this function for the component to perform any necessary updates after the physics state has been updated by the physics engine (e.g apply network corrections, quantize the physics state to reduce network bandwidth, etc.)
	virtual void PostPhysicsUpdatePrv(const float& delta);
	// overload this function to set whether the component is upside down (e.g. for a car body, this would be whether the car is flipped over)
	virtual void SetIsUpsideDown(bool bUpsideDown);
	// overload this function to return whether the component is upside down (e.g. for a car body, this would be whether the car is flipped over)
	virtual bool IsUpsideDown() const;
	// overload this function to know whether the main SubBody is in auto-recover mode (e.g. for a car body, this would be whether the car is trying to right itself after being flipped over)
	virtual bool IsInAutoRecover() const;
	// overload this function to return whether the sub-bodies are in auto-recover mode (e.g. for a car body, this would be whether the wheels are trying to right themselves after being flipped over)
	virtual bool IsSubBodyInAutoRecoverMode() const;
	virtual bool IsInWheelAutoRecover() const;
	virtual void RcvImpactOnSubBody(const USSubBody& SubBody, const FVector& Location);

	virtual void SetKinematicState(const SKinematic& NewKinematicState);
    USpeedWheeledComponent* AsWheeledPhysicsComponent() override { return this; }
    bool IsCarBumpInCooldown(const USpeedWheeledComponent& Victim) const;
    bool TryBeginCarBump(USpeedWheeledComponent& Victim);
    void ResetCarBumpCooldown();
    void ForgetCarBumpVictim(const USpeedWheeledComponent& Victim);
    void AppendSimulationSnapshot(TArray<uint8>& OutPayload) const override;
    bool CanRestoreSimulationSnapshot(TConstArrayView<uint8> Payload) const override;
    void RestoreSimulationSnapshotPayload(TConstArrayView<uint8> Payload) override;

	void RegisterTestVelocity(const FVector& InitialVelocity);
	void RegisterTestVelocity(const FVector& InitialVelocity, const FVector& InitialAngularVelocity);
	void ApplyTestVelocity();

	bool IsAffectedByGravity() const;
	FVector GetNominalGravityAcceleration() const override { return bEnableGravity ? FVector(0, 0, GravityZ) : FVector::ZeroVector; }
	void SetIsAffectedByGravity(bool value);
	void EnableGravity();
	bool HasAuthority() const;
	bool IsOwningClient() const;
	bool IsRemoteClient() const;
	FString GetRole() const;

	// overload this function to update the on-ground states of the wheel sub-bodies
	void UpdateWheelOnGroundStates() override;
	// Get throttle input for the current frame (value between -1 and 1)
	float GetPhysThrottleInput() const override;
	// Get brake input for the current frame (value between -1 and 1)
	float GetPhysBrakeInput() const override;
	// Get steering input for the current frame (value between -1 and 1)
	float GetPhysSteeringInput() const override;
	void SetPhysThrottleInput(const float& Throttle);
	void SetPhysBrakeInput(const float& Brake);
	void SetPhysSteeringInput(const float& Steering);
	/** GameThread lifecycle boundary. The worker retains only a values producer. */
	void SetFrameInputStream(std::shared_ptr<Speed::Input::FInputStream> Stream);
	/** Caller owns acknowledged physical quiescence; no accepted token may remain. */
	bool SetFrameInputStreamV2(std::shared_ptr<Speed::Input::V2::FInputStream> Stream);
	bool NeutralizeProducedInputAtBoundary();
	/** Caller has joined the actual IAmSpeed owner; never abort/unlock on GT. */
	bool NeutralizeProducedInputAfterOwnerJoined();
	// Opt-in is lifetime scoped: detaching must not silently restore a legacy
	// physical writer on the same component while cancellation is pending.
	void JoinInputWorkerBeforeStorageDestruction();
	bool HasProducedInputAuthority() const { return bProducedInputAuthority.load(std::memory_order_acquire); }
	/** Opt-in generic camera input; SL keeps its independent legacy input adapter. */
	void EnableGenericCameraInput(bool bEnabled);
	bool SetHeldCameraBack(bool bBack);
	bool SetHeldCameraYaw(float Value);
	bool SetHeldCameraPitch(float Value);
	void ClearHeldCameraInput();
	void AppendPresentationSnapshot(TArray<uint8>& OutPayload) const override;
    void AppendWheelPresentationSnapshot(TArray<FSimulationWheelVisual>& Out) const override;
    /** Presentation only; false preserves existing clients and canonical bytes. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category=Presentation)
    bool bPublishWheelPresentation = false;
    /** Optional sealed V2 action slots. -1 preserves the existing camera queue. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category=Camera, meta=(ClampMin="-1",ClampMax="31"))
    int32 CanonicalCameraYawAction = -1;
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category=Camera, meta=(ClampMin="-1",ClampMax="31"))
    int32 CanonicalCameraPitchAction = -1;
	void OnCanonicalFramePublished(uint64 NumFrame) override;
	bool ValidateCanonicalFrameCommit(uint64 Frame) const override;
	bool CommitCanonicalFrame(uint64 Frame) noexcept override;
	void AbortCanonicalFrame(uint64 Frame, ECanonicalFrameAbortReason Reason) noexcept override;

	void RegisterWheelGroundContact(const SWheelGroundContact& Contact) override;

	float GetForwardFriction() const;
	float GetSideFriction() const;
	virtual float GetLocalForwardFriction() const;
	virtual float GetLocalSideFriction() const;

	// =========== Wheel functions ===========
	bool LeftFrontWheelIsOnGround() const;
	bool RightFrontWheelIsOnGround() const;
	bool LeftRearWheelIsOnGround() const;
	bool RightRearWheelIsOnGround() const;
	bool FrontWheelsAreOnGround() const;
	bool RearWheelsAreOnGround() const;
	bool LeftWheelsAreOnGround() const;
	bool RightWheelsAreOnGround() const;
	unsigned char NumWheelsOnGround() const;
	bool HasPendingWheelContacts() const { return !GetPendingWheelContacts().IsEmpty(); }
	const TArray<TObjectPtr<USWheelSubBody>>& GetWheelSubBodies() const override;
	// update wheel position, angular velocity etc. in Game Thread
	virtual void UpdateWheelVisuals();
	// recover wheel state from network replication
	virtual void RecoverWheelState();
	// register wheel state for network replication
	virtual void RegisterWheelState();
	void ResetWheelTransientStateForCurrentPose(bool bUseGroundContactGeometry = false);
	float GetSuspensionOffset(int WheelIndex) override;

	bool CanMove() const;
	void RequestCanonicalSupportStartupInitialization()
	{
		bCanonicalSupportStartupInitializationRequested = true;
	}
	bool CountdownHasStarted() const;
	void StartConfrontationInSec(const float& TimeSec);
	void StartConfrontationLocal(const float& TimeSec);
	UFUNCTION(reliable, NetMulticast)
	void StartConfrontationMulti(const float& TimeSec);
	void StartTestWithVelocity(const FVector& InitialVelocity);
	void StartTestWithVelocity(const FVector& InitialVelocity, const FVector& InitialAngularVelocity);
	// Restores the handbrake phase when a deterministic scenario starts mid-powerslide.
	void InitializeWheelFrameHandbrakeState(float InitialValue, float InitialActiveTime = 0.0f);
	void StartTestWithVelocityLocal(const FVector& InitialVelocity);
	void StartTestWithVelocityLocal(const FVector& InitialVelocity, const FVector& InitialAngularVelocity);
	UFUNCTION(reliable, NetMulticast)
	void StartTestWithVelocityMulti(const FVector& InitialVelocity);
	UFUNCTION(reliable, NetMulticast)
	void StartTestWithVelocityAndAngularVelocityMulti(const FVector& InitialVelocity, const FVector& InitialAngularVelocity);
	void SetCannotMove();
	void SetCannotMoveLocal();
	UFUNCTION(reliable, NetMulticast)
	void SetCannotMoveMulti();

	// bump methods
	void DemoedBy(ASpeedCar* otherCar);

	void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

	// Returns true if the movement is currently frozen (e.g. due to the game being paused)
	bool IsFrozen() const override;
	bool NeutralizeCanonicalInputAtBoundary() override;
	bool InstallCanonicalInput(uint64 Frame,
		std::shared_ptr<const Speed::Input::V2::FOwnerInputSnapshot> Snapshot) override;
	const std::shared_ptr<const Speed::Input::V2::FOwnerInputSnapshot>& GetCanonicalInputSnapshot() const { return CanonicalInputSnapshot; }
	bool PrepareCanonicalInputs(const FCanonicalFrameContext& Context) override;
	void PrepareCanonicalFrame(const FCanonicalFrameContext& Context) override;
	// Set whether the movement is currently frozen (e.g. due to the game being paused)
	void SetIsFrozen(bool bFrozen) override;
private:
	void AsyncPhysicsTickComponent(float DeltaTime, float SimTime) override final;
	void PhysicsTick(const float& DeltaTime, const float& SimTime);
	void PreparePhysicsFrame(const float& DeltaTime, const float& SimTime);

	void UpdateFrameState();
	void UpdateNumFrame(const float& SimTime);
	bool GetBaseState(const int32& LocalFrame, FBasePhysicsState& OutState) const;
	bool GetWheeledState(const int32& LocalFrame, FWheeledPhysicsState& OutState) const;

	void HandleGravity();
	void HandleDamping(const float& delta);
	void HandleGroundFriction(const float& delta);
	void ApplyWheelFrameLateralFriction(const float& delta);
	void HandleSuspension(const float& delta);

	void applyAccelerationConstraint(const float& delta);
	// Within one step only, never saved or sent.
	FVector VelocityChangeOverLimit = FVector::ZeroVector; // asked by the forces, refused by the speed limit
	struct FPushOffSpheres
	{
		FVector Acceleration = FVector::ZeroVector, SpinAcceleration = FVector::ZeroVector;
		// Of these, what wheels out of their sphere at this instant give. No contact shows it.
		FVector Near = FVector::ZeroVector, NearSpin = FVector::ZeroVector;
	};
	TOptional<FPushOffSpheres> PushOffSpheres; // what the wheels that rest on a sphere they let through give the car; unset without such a wheel
	// Delta: the step that begins, for the wheels that come in and go out before the next one. 0 when they only push again.
	void PushOffNearbySpheres(float Delta);
	Speed::FStepArcs VelocityArcs, SpinArcs;
	// Where a box of this car rests on something that does not move. bLies: a whole face lies there, no impact showed it.
	void ForEachStaticBoxSupport(TFunctionRef<void(const FVector& Point, const FVector& Normal, bool bLies)> Visit) const;
	void applyAngularAccelerationConstraint(const float& delta);

	// Timer method to handle countdown
	void HandleCountdownTimer();
	// Handle wheel timers
	void HandleWheelTimers();
	// End Timer methods
protected:
	virtual void InitChaosVehicle();
	void InitNetwork();
	void SetSubBodies(const TArray<USSubBody*>& NewSubBodies);

	void SetEngineFPS(const unsigned int& FPS);
	float GetEngineFPS() const;
	int32 GetSinceCanMoveFrame() const;
	bool CanBypassCanonicalSupportContactWarmup() const override;
	bool CanPreserveCanonicalSupportNormalRotation() const override;
	unsigned int NbFramesSinceCanMove() const;
	// Get the current frame number for this component (e.g. to be used for network replication)
	unsigned int GetCurrentFrame() const;
	FVector GetAllowedAngularVelocity() const { return WheeledPhysicsState.AllowedAngularVelocity; }
	void SetAllowedAngularVelocity(const FVector& NewAllowedAngularVelocity) { WheeledPhysicsState.AllowedAngularVelocity = NewAllowedAngularVelocity; }

	// Update Inputs
	virtual void UpdateInputs();
	// The physical owner passes the exact immutable frame from its sole Consume.
	// Derived acceptance runs before any completed-input publication. False cancels
	// this source; no live/queued fallback is permitted for that physical frame.
	virtual bool ValidateProducedInputFrame(const Speed::Input::FInputFrame&) const { return true; }
	virtual bool ApplyProducedInputFrame(const Speed::Input::FInputFrame&) { return true; }
	virtual bool ValidateProducedInputFrameV2(const Speed::Input::V2::FInputFrame&) const { return true; }
	virtual bool ApplyProducedInputFrameV2(const Speed::Input::V2::FInputFrame& Frame);
	// Simulation-lane cancellation, never a synthetic gameplay release event.
	virtual void ResetProducedInputState() {}
	virtual bool PublishInputCancellationAtBoundary() { return true; }
	/** Boundary-only inspection, without acquiring a possibly prepared owner lock. */
	virtual bool CanNeutralizeProducedInputStateAtBoundary() const { return true; }
	// Owner-lane only; helpers do not certify an unknown derived adapter.
	void AppendReplayWheeledFields(Speed::Replay::FFieldWriter& Writer) const;
	bool IsProducedInputFrameOwned() const { return bProducedInputFrameOwned; }
	// Vehicle presets may deterministically put an unchanged support manifold to
	// sleep before frame forces are accumulated.
	virtual void UpdateSupportForceSleepState() {}
	virtual bool DisableGravityThisFrame() const { return false; }

public:
	// Legacy fixture admission flag; never writes physical values.
	void SetTestInputOverrideEnabled(bool bEnabled);
	bool IsTestInputOverrideEnabled() const { return bTestInputOverrideEnabled.load(std::memory_order_acquire); }
	// Configuration access for native deterministic vehicle profiles.
	UBoxSubBody* GetHitboxSubBodyForConfiguration() const { return HitboxSubBody.Get(); }

protected:
	// Apply here Gravity, air/ground drag, resting forces and other forces that shoukd be applied before gameplay
	virtual void PreGameplayTick(const float& DeltaTime, const float& SimTime);
	// Apply here gameplay forces (e.g. from player input or AI)
	virtual void GameplayTick(const float& DeltaTime, const float& SimTime);
	// Handle inputs and apply corresponding forces (e.g. from player input or AI)
	virtual void HandleInputs(const float& DeltaTime);
	// Apply here any necessary updates after the gameplay forces have been applied
	virtual void PostGameplayTick(const float& DeltaTime, const float& SimTime);

	void HandleGroundAirState();
	virtual void HandleRestForce();
	virtual void UpdateAutoRecoverState();
	virtual void HandleAngularDamping(const float& delta);
	// Vehicle presets may snapshot the rigid/wheel state immediately before the
	// suspension update without replacing the component tick ordering.
	virtual void BeforeSuspensionUpdate(float DeltaTime) {}
	// Optional vehicle policy. False preserves the generic application exactly.
	virtual bool TryApplyWheelSuspensionForce(const USWheelSubBody& Wheel,
        float Load) { return false; }
	virtual void HandlePhysicsAutoRecover();
	virtual void HandleAcceleration();
	virtual void HandleSteering(const float& delta);
	virtual bool DisableSuspensionThisFrame() const;
	// Handle Timers
	virtual void HandleTimers();

	float ComputeThrottleAccel() const;
	float ComputeBrakeAccel() const;
	float ComputeDriveAccel() const;
	void ApplyDriveAcceleration(float Accel);
    void ApplyRocketSimGroundLateralFriction(float Delta);
	// Call after a sudden change of the body's speed within a step: the lateral tire forces of this step answer the new speed.
	// Does nothing when this step has not applied any.
	void RenewRocketSimGroundLateralFriction();
	/** Same for the wheels on a sphere they let through: their push of this step answers the new velocity, along the normal of the contact.
	 *  Call before the tires are renewed. Does nothing when no such wheel pushed in this step. */
	void RenewPushOffSpheres();
	/** To call when the push of these wheels is taken back in the step that gave it, as by a jump: it then moves nothing. The caller takes
	 *  back what the wheels in contact gave. Wheels that pushed a sphere near them, without a contact, take their push back here. */
	void ForgetPushOffSpheres();
	/** What wheels near a sphere, without a contact, give to the turn of the car in this step. A car that sets its own turn when none of its
	 *  wheels touches anything must add it. Zero without such a wheel. */
	FVector GetSpinAccelerationOffNearbySpheres() const { return PushOffSpheres.IsSet() ? PushOffSpheres->NearSpin : FVector::ZeroVector; }
	/** Same, once the suspension and what the car adds to it are known: the tires read the speed that this support gives in the step. */
	void RenewRocketSimGroundLateralFrictionAfterSupport(float Delta);
    void ApplyRocketSimGroundDriveAcceleration();
	virtual bool IsAcceleratingForWheelFriction() const;
	virtual bool HasDriveInputForGroundFriction() const;
	virtual bool IsHandbrakingForWheelFriction() const;
	virtual bool IsHandbrakingForwardForWheelFriction() const;
	virtual bool TryApplyWheelFramePassiveLongitudinalFriction(
		float DeltaTime,
		float MaxTotalDeceleration);
	virtual bool TryApplyCustomWheelFrameLateralFriction(float DeltaTime);
private:
    void AddRocketSimGroundLateralForces();
	// What the lateral tire forces added on LateralTireFrame, to take it back exactly.
	FVector LateralTireAcceleration = FVector::ZeroVector;
	FVector LateralTireAngularAcceleration = FVector::ZeroVector;
	uint32 LateralTireFrame = MAX_uint32;
	// Acceleration of the step before the suspension, then the speed and spin that the support gives, as the lateral tires read them.
	FVector BeforeSupportAcceleration = FVector::ZeroVector;
	FVector BeforeSupportAngularAcceleration = FVector::ZeroVector;
	FVector LateralTireSupportVelocity = FVector::ZeroVector;
	FVector LateralTireSupportSpin = FVector::ZeroVector;
protected:
	virtual FVector GetWheelFrictionApplicationPoint(
		const USWheelSubBody& Wheel,
		const FVector& ContactPoint,
		const FVector& SurfaceNormal) const;

	virtual void ApplyAccelKinematicsConstraint(const float& delta);
	virtual void TagStateHistoryProxyRole();
	virtual void ApplyNetworkCorrection(const float& delta);
	virtual void QuantizePhysicalState();

	TArray<SWheelGroundContact>& GetPendingWheelContacts() override;
	const TArray<SWheelGroundContact>& GetPendingWheelContacts() const override;
	float GetWheelContactNormalVelocityTimeConstant() const override;

	void SetGroundState();
	void SetAirState();
	/** bWasInAir is the pre-update air-to-ground edge; default behavior remains empty. */
	virtual void SetGroundStatePrv(bool bWasInAir);
	virtual void SetAirStatePrv();

	// =========== Acceleration and steering functions ===========
	// return the acceleration to apply in cm/s^2 based on the throttle/brake input and whether we want to move forward or backward
	virtual float ComputeAccel(const float& InputValue, bool wantToMoveForward) const;
	virtual float ComputeAccelFromSignedThrottle(float SignedThrottle) const;
	// return the maximum speed in cm/s that the component can reach based on steering input with the given input (value between -1 and 1)
	virtual float GetSteeringSpeedCap() const;
	// return the maximum throttle speed in cm/s that the component can reach based on whether it is on the ground or not
	virtual float GetMaxThrottleSpeed() const;

	// return true iff the component is not allowed to steer
	virtual bool NoSteeringAllowed() const;
	virtual bool MustReduceAllowedVelocityForSteering() const;
	virtual float GetSteeringYawCorrectionTimeConstant() const;
	virtual float ComputeSteeringTargetYawRate(float InSteeringInput, float InForwardVelocity, float InAbsTargetYawRate) const;
	virtual float GetSteeringAllowedYawClamp(float InAbsTargetYawRate) const;
	virtual float ComputeSteeringRadius(const float& ForwardVelocity, const float& AbsSteeringInput) const;
	void UpdateWheelFrameHandbrakeValue(const float& Delta);
	float ComputeWheelFrameSteerAngle(const float& AbsForwardSpeed, const float& TargetRadius, const float& Wheelbase) const;
	float AdaptWheelFrameSteerAngleToReferenceGeometry(float ReferenceSteerAngle) const;
	bool TryComputeWheelFrameNormalSteeringInputFraction(float& OutFraction) const;
	bool TryProjectCanonicalWheelSupportPose() override;
	bool UsesRetainedHandbrakeDriveModel() const;
	float ComputeFullHandbrakeGroundEngineAccel() const;
	FVector ComputeTurningForce(const float& SteeringInput, const float& UpDot,
		const float& ForwardVelocity, const float& DesiredRadius, const FVector& WheelRight) const;
	virtual void DampenAngularVelocity(const float& DampingFactor, const FVector& VelocityToDampen, const float& delta);
	virtual void DampenAirAngularVelocity(const FVector& VelocityToDampen, const float& delta);
	void SetDampenedAirAngularVelocity(const FVector& TargetAngularVelocity, const FVector& VelocityToSetNow, const float& delta);

	const TObjectPtr<UBoxSubBody>& GetHitboxSubBody() const { return HitboxSubBody; }

	/** Read current state for simulation */
	void UpdateState(float DeltaTime) override;

	// Netcode methods
	virtual void RecordPhysicsState();
	TObjectPtr<UNetworkPhysicsSettingsDataAsset> NetDataAsset = nullptr;
public:

    // Version 1 selects the pinned RocketSim ground tire/drive law per instance.
    // Zero preserves the pre-existing law; set only at an unadmitted/reset boundary.
    UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0", ClampMax = "1"))
    int32 RocketSimGroundHandlingVersion = 0;
	// Per car: turn a step driven on the wheels at the angular velocity of its end. See p.IAmSpeed.WheelFrame.GroundTurnAtEndOfStepRate.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	bool bGroundTurnAtEndOfStepRate = false;
	// Per car, with the turn above: meet a sphere at the angular velocity of the impact time. See p.IAmSpeed.WheelFrame.GroundTurnContactAtImpactTime.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	bool bGroundTurnContactAtImpactTime = false;
	// Per car: apply the reference ground forces where the suspension axis meets the ground. See p.IAmSpeed.WheelFrame.GroundForceContactAlongSuspension.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	bool bGroundForceContactAlongSuspension = false;
	// Per car, while it drives on its wheels: loss of speed (cm/s) and of angular velocity (rad/s) in a second, on each world axis.
	// See p.IAmSpeed.WheelFrame.GroundSpeedLoss and p.IAmSpeed.WheelFrame.GroundSpinLoss.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0"))
	float GroundSpeedLoss = 0.0f;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0"))
	float GroundSpinLoss = 0.0f;
	// Per car, while it drives on its wheels on flat ground: speed (cm/s) along the ground normal below which it stops creeping.
	// See p.IAmSpeed.WheelFrame.GroundRestSpeed.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0"))
	float GroundRestSpeed = 0.0f;
	// Per car: height (cm) above the mass centre of the point where the reference ground handling measures the slip of each wheel.
	// See p.IAmSpeed.WheelFrame.GroundSlipPointHeight.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float GroundSlipPointHeight = 0.0f;
	// Per car: the wheels only probe spheres. See p.IAmSpeed.WheelSphere.LetThrough and p.IAmSpeed.WheelSphere.RestAcceleration.
	UPROPERTY(BlueprintReadWrite, Category = Suspension, EditDefaultsOnly)
	bool bWheelsLetSpheresThrough = false;
	UPROPERTY(BlueprintReadWrite, Category = Suspension, EditDefaultsOnly, meta = (ClampMin = "0.0"))
	float WheelSphereRestAcceleration = 0.0f;
	bool WheelsLetSpheresThrough() const override;
	float GetWheelSphereRestAcceleration() const override;
	// The body is about to answer a sphere its wheels let through: their suspension brakes the car first, over one step.
	// See p.IAmSpeed.WheelSphere.PushBeforeImpact.
	struct FWheelPushAhead
	{
		FVector Velocity = FVector::ZeroVector, AngularVelocity = FVector::ZeroVector;
		// From the car to the sphere.
		FVector Away = FVector::ZeroVector, Point = FVector::ZeroVector;
		// With value 4 of that setting, how much RecountPushesAfterImpact does: nothing up to 100 cm/s, where the wheels decide whether the
		// body meets the sphere at all, and everything from 400 cm/s.
		double Recount = 0.0;
	};
	// TimePassed: since the start of the step. OutAhead: what the car was given and must give back after the response.
	void PushOffSphereBeforeImpact(const USphereSubBody& Sphere, const FVector& Point, const FVector& Normal, float Delta, float TimePassed, FWheelPushAhead& OutAhead);
	// Never so much that the car closes in on the sphere again. Returns the part given back, 0 to 1.
	double GiveBackPushAhead(const FWheelPushAhead& Ahead, const ISpeedComponent& Met);
	// To call after it. The wheels pushed around their instant as if the sphere kept its speed: takes back what counted time that the
	// sphere, sent away by the body, does not spend in them, under the same limit, and gives what they still owe in this step.
	// It counts on the sphere moving until the end of the step. In a step past its iterations, p.IAmSpeed.Collision.StopAtIterationLimit may
	// stop the sphere or the car at a later contact: the time counted here is then an approximation, for that step only.
	void RecountPushesAfterImpact(const FWheelPushAhead& Ahead, const USphereSubBody& Sphere, float Delta, float TimePassed);
	// Part of the car's velocity that comes from this push while the contact is answered, zero otherwise. For a response that needs
	// the velocity the car had before it.
	const FVector& GetPushAheadVelocity() const { return PushAheadVelocity; }
	FVector PushAheadVelocity = FVector::ZeroVector;
    void ConfigureRocketSimGroundHandlingDefaults();
    // Derived gameplay owners expose their recorded raw boost request and actual fuel.
    virtual bool HasBoostThrottleForRocketSimGroundHandling() const { return false; }
    // True: the lateral tire force stays along the wheel axle, in the body's own plane, and acts where the suspension
    // axis meets the ground. False: the axle is first projected on the ground. Both agree when the body is level.
    virtual bool KeepsLateralTireForceInBodyPlane() const { return false; }
    // Part of the coming step during which a wheel can use its tire: 1 for a wheel on the ground. A car whose suspension
    // is shorter than the swept wheel can say 0 while only the swept wheel touches.
    virtual float GetTireForceShare(const USWheelSubBody& Wheel) const { return 1.f; }

	//=========== Configuration parameters for the movement component ===========
	// Time in seconds before the component can move at the start of the simulation or after being reset (e.g. after a respawn)
	UPROPERTY(BlueprintReadWrite, Category = Base, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float TimeBeforeCanMove = 0.2f;
	// Mass of the component in kg
	UPROPERTY(BlueprintReadWrite, Category = Base, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float PhysMass = 1000.0f;
	// whether to apply gravity to the component
	UPROPERTY(BlueprintReadWrite, Category = Base, EditDefaultsOnly)
	bool bEnableGravity = true;
	// gravity acceleration in cm/s^2 (negative value means gravity is pulling down)
	UPROPERTY(BlueprintReadWrite, Category = Base, EditDefaultsOnly)
	float GravityZ = -980.0f;
	// max speed of the component in cm/s
	UPROPERTY(BlueprintReadWrite, Category = Base, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float PhysMaxSpeed = 1e4;
	// max angular speed of the component in rad/s
	UPROPERTY(BlueprintReadWrite, Category = Base, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float PhysMaxAngularSpeed = 4.f;
	// damping factor of the component (0.0 means no damping, 1.0 means full damping)
	UPROPERTY(BlueprintReadWrite, Category = Base, EditDefaultsOnly,
		meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
	float PhysDamping = 0.0f;
	// center of mass of the actor in local space (relative to the actor's origin)
	UPROPERTY(BlueprintReadWrite, Category = Base, EditDefaultsOnly)
	FVector CenterOfMass = FVector::ZeroVector;

	// Maximum throttle speed in cm/s when the component is on the ground
	UPROPERTY(BlueprintReadWrite, Category = Physics, EditDefaultsOnly)
	float MaxThrottleSpeed = 7000.0f;
	// Friction applied (in cm/s^2) when the component is on the ground (Forward, Side, Up)
	UPROPERTY(BlueprintReadWrite, Category = Physics, EditDefaultsOnly)
	FVector GroundFriction = FVector(510.0, 6120.0, 0.0);
	// Response time, in seconds, used to absorb inward normal velocity on a new
	// wheel contact. Vehicle presets may tune it independently of physics rate.
	UPROPERTY(BlueprintReadWrite, Category = Physics, EditDefaultsOnly,
		meta = (ClampMin = "0.000001", UIMin = "0.000001", Units = "s"))
	float WheelContactNormalVelocityTimeConstant = 0.0075f;
	// Ground angular damping coefficient to dampen angular velocity when car is on the ground (in %)
	UPROPERTY(BlueprintReadWrite, Category = Physics, EditDefaultsOnly,
		meta = (ClampMin = "0.0", ClampMax = "100.0", UIMin = "0.0", UIMax = "100.0"))
	float GroundAngularDamping = 5.0f;
	// Roll drag coefficient to dampen angular velocity (in %)
	UPROPERTY(BlueprintReadWrite, Category = Physics, EditDefaultsOnly,
		meta = (ClampMin = "0.0", ClampMax = "100.0", UIMin = "0.0", UIMax = "100.0"))
	float RollDragCoeff = 5.0f;
	// Pitch drag coefficient to dampen angular velocity (in %)
	UPROPERTY(BlueprintReadWrite, Category = Physics, EditDefaultsOnly,
		meta = (ClampMin = "0.0", ClampMax = "100.0", UIMin = "0.0", UIMax = "100.0"))
	float PitchDragCoeff = 3.0f;
	// Yaw drag coefficient to dampen angular velocity (in %)
	UPROPERTY(BlueprintReadWrite, Category = Physics, EditDefaultsOnly,
		meta = (ClampMin = "0.0", ClampMax = "100.0", UIMin = "0.0", UIMax = "100.0"))
	float YawDragCoeff = 2.0f;
	// forward throttle acceleration in cm/s^2 when the component is in the air
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	float AirForwardThrottle = 0.0f;
	// backward throttleacceleration in cm/s^2 when the component is in the air
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	float AirBackwardThrottle = 0.0f;
	// Throttle acceleration in cm/s^2 when the component is on the ground
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	float ThrottleAccel = 2000.0f;
	// Throttle acceleration in cm/s^2 when the component is on the ground
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	float SubSteeringAccel = 2000.0f;
	// Brake acceleration in cm/s^2 when the component is on the ground
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	float BrakeAccel = 4000.0f;
	// Speed-to-throttle scale curve. X is absolute forward speed in cm/s, Y is acceleration scale.
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	TArray<FVector2D> DriveSpeedAccelScaleCurve;
	// When enabled, longitudinal ground friction is handled by the drive/brake model instead of HandleGroundFriction.
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	bool bUseDriveModelLongitudinalFriction = true;
	// If throttle magnitude is below this value, the car coasts instead of applying engine force.
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	float ThrottleDeadzone = 0.001f;
	// Coasting brake scale applied when neither throttle nor brake is pressed.
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	float CoastingBrakeFactor = 0.0f;
	// Below this speed, coasting applies full brake to settle the car.
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	float StoppingForwardSpeed = 25.0f;
	// Above this speed, applying opposite throttle/brake suppresses engine throttle and applies brake.
	UPROPERTY(BlueprintReadWrite, Category = Acceleration, EditDefaultsOnly)
	float BrakingNoThrottleSpeedThreshold = 0.01f;
	// Speed-to-max-steer-angle curve. X is absolute forward speed in cm/s, Y is wheel steer angle in radians.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> SteerAngleFromSpeedCurve;
	// Speed-to-max-steer-angle curve blended in when handbraking/powersliding.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeSteerAngleFromSpeedCurve;
	// When enabled, lateral ground friction is computed in the wheel frame, so steered wheels naturally slow the car in turns.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	bool bUseWheelFrameLateralFriction = true;
	// Legacy steering helper that applies explicit lateral forces in addition to wheel-frame friction.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	bool bUseExplicitSteeringForce = false;
	// Legacy steering helper that drives AllowedSideVelocity/AllowedAngularVelocity directly.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	bool bUseLegacySteeringVelocityState = false;
	// Global multiplier for the wheel-frame lateral friction model.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameLateralFrictionScale = 1.0f;
	// Optional physical-data normalization for a shared handling reference.
	// Authored per component; one preserves existing tire response exactly.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0"))
	float WheelFrameLateralResponseScale = 1.0f;
	// Optional axle allocation derived from physical tire-response moments.
	// One preserves the shared scalar model; real contact arms/inertia stay intact.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0"))
	float WheelFrameFrontLateralResponseScale = 1.0f;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0"))
	float WheelFrameRearLateralResponseScale = 1.0f;
	// Physical axle allocation inside the existing handbrake tire blend only.
	// Axles stay physical when the directional front/rear tire factors swap.
	// Identity defaults preserve the common law and normal steering exactly.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0001", ClampMax = "16.0"))
	float WheelFrameHandbrakeFrontLateralResponseScale = 1.0f;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0001", ClampMax = "16.0"))
	float WheelFrameHandbrakeRearLateralResponseScale = 1.0f;
	// Optional reverse-direction tire response, still indexed by physical axle.
	// Zero inherits the primary response and preserves existing profiles exactly.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0", ClampMax = "16.0"))
	float WheelFrameHandbrakeReverseFrontLateralResponseScale = 0.0f;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0", ClampMax = "16.0"))
	float WheelFrameHandbrakeReverseRearLateralResponseScale = 0.0f;
	// Response time for the wheel-frame bilateral lateral impulse. This keeps tire response stable across physics tick rates.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameLateralImpulseTimeConstant = 0.037345f;
	// Lateral friction retained at zero steering input, blended to full authority as steering increases.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameZeroSteerLateralFrictionScale = 1.0f;
	// Optional tire self-alignment under high lateral slip with no steering.
	// Zero disables it so IAmSpeed retains a neutral generic default.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameUnsteeredAligningYawMaxRate = 0.0f;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameUnsteeredAligningYawFullSlipSpeed = 600.0f;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameUnsteeredAligningYawMinSlipSpeed = 0.0f;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameUnsteeredAligningYawTimeConstant = 0.025f;
	// Rear lateral friction at full normal steering, blended from one by steering input magnitude.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameSteeringRearLateralFrictionScale = 1.0f;
	// Optional safety cap for each wheel-frame lateral impulse.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	bool bClampWheelFrameLateralImpulse = false;
	// Additional impulse relaxation applied to wheel-frame lateral friction while handbraking.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameHandbrakeLateralImpulseScale = 1.0f;
	// Per-component handling selections; console values >= 0 explicitly override these.
	// Model 0 preserves the contact-arm denominator; model 1 uses application/contact arms.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0", ClampMax = "1"))
	int32 WheelFrameHBContactResponseModel = 0;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0"))
	float WheelFrameHandbrakeDriveForceScale = 1.0f;
	// Negative endpoint fractions preserve inherited handbrake calibration.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "-1.0", ClampMax = "0.60"))
	float WheelFrameHandbrakeHalfInputFraction = -1.0f;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "-1.0", ClampMax = "0.45"))
	float WheelFrameHandbrakeQuarterInputFraction = -1.0f;
	// Optional absolute handbrake impulse scale by lateral slip ratio. Empty preserves the scalar above.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeLateralImpulseScaleCurve;
	// Longitudinal scrub generated by lateral tire force while steering.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameLongitudinalScrubScale = 0.0f;
	// Curvature multiplier for the wheel-frame steering geometry.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameSteeringCurvatureScale = 1.0f;
	// Shared handling curves describe one reference geometry. Zero preserves
	// the existing per-vehicle curve path; positive uses actual hardpoints.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly, meta = (ClampMin = "0.0"))
	float WheelFrameSteeringReferenceWheelbaseCm = 0.0f;
	// Optional normal-steering endpoint fractions. Negative preserves inherited calibration.
	// Console overrides remain available; active/residual handbrake bypasses the normal helper.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameNormalInputFullFraction = -1.0f;
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameNormalHalfInputFraction = -1.0f;
	// Scales the forward/backward component produced by wheel-frame lateral friction.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameLateralForwardLossScale = 1.0f;
	// Speed-to-forward-loss scale curve for wheel-frame lateral friction.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> LateralForwardLossScaleCurve;
	// Slip-to-forward-loss scale curve for wheel-frame lateral friction. X uses the lateral slip ratio.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> LateralForwardLossSlipScaleCurve;
	// Speed-to-forward-loss scale curve used while steering without handbrake.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> SteeringForwardLossSpeedScaleCurve;
	// Lateral friction scale by slip ratio. X is lateral slip / (forward slip + lateral slip), Y is friction scale.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> LateralFrictionScaleCurve;
	// Longitudinal friction scale by slip ratio. X is lateral slip / (forward slip + lateral slip), Y is friction scale.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> LongitudinalFrictionScaleCurve;
	// Friction scale by contact normal Z when the vehicle is not accelerating.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> NonAcceleratingFrictionScaleCurve;

	// Lateral friction factor blended in when handbraking/powersliding for front wheels. X is lateral slip ratio, Y is friction factor.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeFrontLateralFrictionFactorCurve;
	// Lateral friction factor blended in when handbraking/powersliding for rear wheels. X is lateral slip ratio, Y is friction factor.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeRearLateralFrictionFactorCurve;
	// Lateral friction scale blended in when handbraking/powersliding for front wheels. X is absolute forward speed, Y is scale.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeFrontLateralFrictionSpeedScaleCurve;
	// Lateral friction scale blended in when handbraking/powersliding for rear wheels. X is absolute forward speed, Y is scale.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeRearLateralFrictionSpeedScaleCurve;
	// Extra travel-rear grip release at full steering while handbraking. X is planar ground speed, Y is the full-steering scale.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeSteeringRearLateralFrictionScaleCurve;
	// Scales the additional steering-driven travel-rear grip release while handbraking. X is lateral slip ratio, Y is the release alpha.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeSteeringRearLateralFrictionSlipScaleCurve;
	// Scales the handbrake/powerslide front-rear friction imbalance by lateral slip ratio.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeLowSlipYawCorrectionScaleCurve;

	// Longitudinal friction factor blended in when handbraking/powersliding. X is lateral slip ratio, Y is friction factor.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	TArray<FVector2D> HandbrakeLongitudinalFrictionFactorCurve;
	// Duration in seconds where handbrake can temporarily release the travel-rear lateral friction to start a slide.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameHandbrakeEntryDuration = 0.0f;
	// Minimum absolute forward speed for the handbrake entry release to start blending in.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameHandbrakeEntryMinSpeed = 0.0f;
	// Absolute forward speed where the handbrake entry release reaches full speed weight.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameHandbrakeEntryFullSpeed = 1400.0f;
	// Minimum absolute steering input for the handbrake entry release to start blending in.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameHandbrakeEntryMinSteering = 0.8f;
	// Temporary multiplier applied to the travel-rear lateral friction while handbrake entry release is active.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameHandbrakeEntryRearReleaseScale = 1.0f;
	// Rate at which the generic wheel-frame handbrake value rises toward 1.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameHandbrakeRiseRate = 5.0f;
	// Rate at which the generic wheel-frame handbrake value falls toward 0.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameHandbrakeFallRate = 2.0f;
	// Optional faster release on four wheels with centered steering and no drive input.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float WheelFrameHandbrakeNeutralFallRate = 0.0f;
	// Below this point-speed slip, the lateral friction curve input stays at 0.
	UPROPERTY(BlueprintReadWrite, Category = Steering, EditDefaultsOnly)
	float LateralFrictionSlipThreshold = 5.0f;
	float WheelFrameHandbrakeValue = 0.0f;
	float WheelFrameHandbrakeActiveTime = 0.0f;
	int32 LastWheelFrameHandbrakeUpdateFrame = INDEX_NONE;

	//=========== Netcode parameters for the movement component ===========
	// how much of the position error to correct (0.0 means no correction, 1.0 means full correction)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
	float PosStabilityMultiplier = 0.4f;
	// how much of the velocity error to correct (0.0 means no correction, 1.0 means full correction)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
	float VelStabilityMultiplier = 0.8f;
	// how much of the rotation error to correct (0.0 means no correction, 1.0 means full correction)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
	float RotStabilityMultiplier = 0.2f;
	// how much of the angular velocity error to correct (0.0 means no correction, 1.0 means full correction)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
	float AngVelStabilityMultiplier = 0.8f;

	// Limit of the correction to apply on the position per second (to avoid visible jerk)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float MaxPosCorrectionPerSecond = 600.f;     // cm/s
	// Limit of the correction to apply on the velocity per second (to avoid visible jerk)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float MaxVelCorrectionPerSecond = 3600.f;    // cm/s^2
	// Limit of the correction to apply on the angular velocity per second (to avoid visible jerk)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float MaxAngVelCorrectionPerSecond = 9.f;    // rad/s^2
	// Limit of the correction to apply on the rotation per second (to avoid visible jerk)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float MaxRotCorrectionPerSecond = 180.f;     // deg/s

	// Deadzone for the correction to apply on the position in cm (if the error is below this threshold, no correction will be applied)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float PosCorrDeadzone = 0.02f;
	// Deadzone for the correction to apply on the velocity in cm/s (if the error is below this threshold, no correction will be applied)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float VelCorrDeadzone = 0.02f;
	// Deadzone for the correction to apply on the angular velocity in rad/s (if the error is below this threshold, no correction will be applied)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float AngVelCorrDeadzone = 0.0002f;
	// Deadzone for the correction to apply on the rotation in deg (if the error is below this threshold, no correction will be applied)
	UPROPERTY(BlueprintReadWrite, Category = BaseNetcode, EditDefaultsOnly,
		meta = (ClampMin = "0.0", UIMin = "0.0"))
	float RotCorrDeadzone = 0.01f;

	/** Hit Box component */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = Collision, meta = (AllowPrivateAccess = "true"))
	TObjectPtr<UBoxSubBody> HitboxSubBody = nullptr; // pointer to the hitbox sub-body (if any) owned by this component
	/** Wheel Sub Bodies*/
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = Collision, meta = (AllowPrivateAccess = "true"))
	TArray< TObjectPtr<USWheelSubBody>> WheelSubBodies; // array of wheel sub-bodies owned by this component (e.g. for a car body, this would be the wheels)
	/** Network Settings*/
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = Netcode, meta = (AllowPrivateAccess = "true"))
	TObjectPtr<UNetworkPhysicsSettingsComponent> SNetworkSettings = nullptr;

	/** Name of the HitboxSubBody */
	static const FName HitboxName;
	/** Names of the Wheel Subodies*/
	static const TArray<FName> WheelNames;
private:
	USpeedSimulation* SkySimulation = nullptr;
	ASpeedCar* SpeedCarOwner = nullptr;
	virtual TUniquePtr<Chaos::FSimpleWheeledVehicle> CreatePhysicsVehicle() override
	{
		// Make the Vehicle Simulation class that will be updated from the physics thread async callback
		VehicleSimulationPT = MakeUnique<USpeedSimulation>();
		VehicleSimulationPT->RigidHandle = nullptr;
		static_cast<USpeedSimulation*>(VehicleSimulationPT.Get())->SpeedWheeledComponent = this;
		SkySimulation = static_cast<USpeedSimulation*>(VehicleSimulationPT.Get());

		return UChaosVehicleMovementComponent::CreatePhysicsVehicle();
	}

	// Shared fixed-COM authoring rule for initial setup and BeginPlay.
	void ResolveFixedCenterOfMassFromConfiguration();

	void SetupSpeedSuspension(TUniquePtr<Chaos::FSimpleWheeledVehicle>& PVehicle);
	// Rebind wheel sub-bodies whenever Chaos recreates the vehicle. The
	// suspension objects live inside PVehicle and their addresses are not stable
	// across physics-state teardown/recreation.
	void BindWheelSimulationPointers();
	void BindWheelSimulationPointers(Chaos::FSimpleWheeledVehicle* PVehicle);
	void ClearWheelSimulationPointers();
	/** Latches game-thread driving inputs exactly once at a physics-frame boundary. */
	bool ConsumeProducedWheeledInputs(uint64 CanonicalFrame);
	mutable FCriticalSection FrameInputProducerMutex;
	std::shared_ptr<Speed::Input::FInputStream> FrameInputStream;
	// Simulation-lane handle latched for this frame, including in-flight detach.
	std::shared_ptr<Speed::Input::FInputStream> ConsumedFrameInputStream;
	std::shared_ptr<Speed::Input::V2::FInputStream> FrameInputStreamV2;
	std::shared_ptr<Speed::Input::V2::FInputStream> ConsumedFrameInputStreamV2;
	std::optional<Speed::Input::V2::FReservationToken> InputReservationV2;
	std::optional<uint64> ReservedInputFrameV2;
	bool bInputFrameRejectedV2 = false;
	bool ConsumeProducedWheeledInputsV2(uint64 Frame, const std::shared_ptr<Speed::Input::V2::FInputStream>& Stream);
	bool bResetProducedWheeledInputs = false; // Protected by FrameInputProducerMutex.
	bool bProducedInputFrameOwned = false; // Simulation lane only, includes detach/reset frame.
	std::atomic<bool> bProducedInputAuthority{false};
	std::atomic<bool> bLegacyRemoteInputAuthority{false};
	using FLegacyWheeledIngress = Speed::Input::TLegacyRemotePreSlewIngress<FWheeledInputState>;
	using FLegacyWheeledOwner = Speed::Input::TLegacyRemotePreSlewOwner<FWheeledInputState>;
	FCriticalSection LegacyWheeledIngressMutex;
	std::shared_ptr<FLegacyWheeledIngress> LegacyWheeledIngress;
	std::unique_ptr<FLegacyWheeledOwner> LegacyWheeledOwner;
	bool bLegacyWheeledRetired = false;
	bool RetireRemoteInputAtPausedBoundary(uint32 TimeoutMilliseconds);
	std::atomic<bool> bInputRetirementRequested{false};
	std::atomic<bool> bInputRetirementCompleted{false};
	bool bWheeledEndPlayTeardown = false; // GT-only, excludes physics-state recreation.
	bool bSpeedWorldAdapterRetiredForTeardown = false;
	bool bResumeAfterPhysicsRecreation = false; // GT-only, captured before teardown pauses the worker.
	bool bOwnedRecreationBoundary = false;
	TWeakObjectPtr<ASpeedPhysicsSimulation> RecreationDriver;
	bool RetireSpeedWorldAdapterBeforeTeardown();
	Speed::Input::ELegacyRemoteAdmission SubmitLegacyWheeledInput(uint64 SourceFrame, int32 ActivationFrame, const FWheeledInputState& Wire);
	bool PrepareLegacyWheeledInput(uint64 Frame);
	TOptional<uint64> PreparedCanonicalInputFrame;
	std::shared_ptr<const Speed::Input::V2::FOwnerInputSnapshot> CanonicalInputSnapshot;
	bool bCanonicalInputPending = false;
	struct FCompletedWheeledInput
	{
		FWheeledInputState Requested;
		uint32 LocalFrame = 0;
		int32 SinceCanMove = INDEX_NONE;
	};
	mutable std::shared_ptr<const FCompletedWheeledInput> PreparedWheeledNetworkInput;
	Speed::Concurrency::TAtomicSharedPtr<const FCompletedWheeledInput> PublishedWheeledNetworkInput{};
	bool PrepareWheeledNetworkInput(uint64 Frame) const;
	void RestoreWheeledPhysicalInputFromState();
	void SyncWheeledPhysicalInputToState();


	//=========== Internal state variables for the movement component ===========
	SBaseGameState BaseGameState; // current game state of the component
	FBasePhysicsState BasePhysicsState; // current physics state of the component (replicated on network)
	FWheeledGameState WheeledGameState; // current wheeled game state of the component
	FWheeledPhysicsState WheeledPhysicsState; // current wheeled physics state of the component (replicated on network)
	FWheeledInputState WheeledPhysicalInput; // input state used for physics simulation (e.g. after being processed from the user input)
	std::atomic<bool> bGenericCameraInputEnabled{false};
	// One atomic word publishes all version/flags/axis fields coherently.
	std::atomic<uint32> PendingCameraInput{1};
	bool PublishHeldCameraInput(const FSpeedCarCameraPhysicalInput& Input);
	struct FPendingCameraInputCommand
	{
		int32 ActivationFrame = INDEX_NONE;
		FSpeedCarCameraPhysicalInput Input;
	};
	// BuildData is logically const: it captures input without advancing vehicle
	// state. Only this deferred camera mailbox/queue is mutable, never wheel state.
	mutable FCriticalSection PendingCameraInputMutex;
	mutable TArray<FPendingCameraInputCommand> PendingCameraInputCommands;
	mutable int32 LastCameraCaptureHistoryFrame = INDEX_NONE;
	mutable int32 LastCameraCaptureActivationFrame = INDEX_NONE;
	mutable FSpeedCarCameraPhysicalInput LastCapturedCameraInput;
	FSpeedCarCameraPhysicalInput CaptureNetworkCameraInput(int32 HistoryFrame, int32 ActivationFrame) const;
	void QueueCameraInputForFrame(int32 ActivationFrame, const FSpeedCarCameraPhysicalInput& Input) const;
	void QueueCameraInputLocked(int32 ActivationFrame, const FSpeedCarCameraPhysicalInput& Input) const;
	void ConsumeQueuedCameraInputsForFrame(int32 CurrentFrame);
#if WITH_DEV_AUTOMATION_TESTS
	mutable uint64 CameraMailboxReadCount = 0;
	uint64 CameraInputApplyCount = 0;
#endif
	FMatrix CarLocalInvI = FMatrix::Identity; // local inverse inertia tensor of the car body, expressed about the physical COM

	TArray<int32> RecordedBaseFrames;
	TArray<FBasePhysicsState> RecordedBaseStates; // array of recorded states for network correction
	TArray<FWheeledPhysicsState> RecordedWheeledStates; // array of recorded states for network correction

	float EngineFPS = 120.0; // physics simulation FPS (Hz)
	uint16 MinNbFramesBeforeCanMove = 0; // minimal number of frames before the component can move at the start of the simulation or after being reset (e.g. after a respawn)
	TArray<USSubBody*> SubBodies; // array of sub-bodies owned by this component (e.g. for a car body, this would be the hitbox and the wheels)
	TArray<USSubBody*> ExtSubBodies; // array of external sub-bodies

	TArray<SWheelGroundContact> PendingWheelContacts; // array of pending wheel ground contacts to be registered at the end of the frame

	// ========== Netcode variables ==========
	UPROPERTY()
	TObjectPtr<UNetworkPhysicsComponent> SNetworkPhysicsComponent = nullptr;
	UPROPERTY()
	TObjectPtr<UNetworkPhysicsComponent> WheeledNetworkPhysicsComponent = nullptr;
	int32 NetCorr_LastServerFrame = INDEX_NONE;
	int32 NetCorr_LastLocalFrame = INDEX_NONE;
	int32 NetCorr_BaseNumPredictedFrames = 1;
	bool bNetCorrHasTarget = false;
	int32 NetCorrTickCount = 0;
	FNetworkBaseSpeedState NetCorrTarget;
	FNetCorrAccum NetCorrAccum;
	FVector NetCorr_LastContactN = FVector::UpVector;
	uint8 NetCorr_StableNFrames = 0;

	int32 SinceCanMoveFrame = INDEX_NONE;
	bool bCanonicalSupportStartupInitializationRequested = false;
	bool bCanonicalSupportStartupPoseConfirmed = false;
	bool bSimTimelineWasCanMove = false;
	bool bSimTimelineWasGrounded = false;
	bool bSimTimelineHasGroundState = false;

	static constexpr int32 MaxPendingCameraInputs = 256;
#if WITH_DEV_AUTOMATION_TESTS
	friend class FSkycarFlipResetEligibilityTest;
	friend class FIAmSpeedWheeledInputQueueTest;
	friend class FIAmSpeedProducedWheeledInputBoundaryTest;
	friend class FIAmSpeedAdapterRespawnBoundaryTest;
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
	friend class FIAmSpeedWheelSimulationAdmissionTest;
	friend class FIAmSpeedCameraInputBoundaryTest;
	friend class FGenericCameraInputLifecycleTest;
	friend class FIAmSpeedWheeledInertiaCovarianceTest;
	friend class FIAmSpeedStepArcsTest;
	friend class FWheelSuspensionHitProducerTest;
#endif
	std::atomic<bool> bTestInputOverrideEnabled{false};
	int TurnStartFrame = INDEX_NONE;
	int LastTurnSummaryFrame = INDEX_NONE;
};
