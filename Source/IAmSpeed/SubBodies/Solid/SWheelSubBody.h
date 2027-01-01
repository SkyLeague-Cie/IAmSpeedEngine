// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "SphereSubBody.h"
#include "IAmSpeed/Base/EpisodeStateBytesForTesting.h"
#include "SWheelSubBody.generated.h"

namespace Speed::Analytic { struct FAnalyticPrefetchQuery1075; }
namespace Speed {struct FPreparedNativeOwnerBinding;struct FNativePrepareGTFields;namespace Analytic::Certified {struct FDistanceBudget;}}
class ISpeedWheeledComponent;
class UChaosVehicleWheel;
namespace Chaos
{
    class FSimpleWheelSim;
    class FSimpleSuspensionSim;
}

struct SWheelRenderData
{
    FQuat RollRotation = FQuat::Identity;      // Roll rotation (around Right)
    FQuat SteerRotation = FQuat::Identity;     // Steer rotation (around Up)
    FVector WorldPosition = FVector::ZeroVector;   // Final position of the wheel center
    FVector RightAxis = FVector::RightVector;       // Wheel right axis in world space
    FVector UpAxis = FVector::UpVector;
    FVector ForwardAxis = FVector::ForwardVector;
    float SpringOffset = 0.0f;      // Visual suspension offset
};

DECLARE_LOG_CATEGORY_EXTERN(WheelSubBodyLog, Log, All);

/**
 * 
 */
UCLASS()
class IAMSPEED_API USWheelSubBody : public USphereSubBody
{
    GENERATED_UCLASS_BODY()
#if WITH_DEV_AUTOMATION_TESTS && !UE_BUILD_SHIPPING
    friend class FSLBallEpisodeAdmissionOwnerTest; // sole native fixture mutates omitted-field categories
#endif
	
public:
#if !UE_BUILD_SHIPPING
    /** Read-only, same-run owner-state witness; no UObject or array-header copy. */
    void AppendEpisodeStateForTesting(TArray<uint8>& Out) const override
    {
        USphereSubBody::AppendEpisodeStateForTesting(Out);
        using B=Speed::FEpisodeStateBytesForTesting;
        B::Add(Out,WheelComponent);
        B::Add(Out,ChaosWheel);
        B::Add(Out,PWheel);
        B::Add(Out,PSuspension);
        B::Add(Out,WheelMass);
        B::Add(Out,SuspensionSpringRate);
        B::Add(Out,SuspensionDampingCompressionRatio);
        B::Add(Out,SuspensionDampingReboundRatio);
        B::Add(Out,bUseSuspensionForceModelOverride);
        B::Add(Out,bClampSuspensionForceToPositive);
        B::Add(Out,bClampPositiveUntilFirstCompression);
        B::Add(Out,bUseEffectiveSuspensionSweepRadius);
        B::Add(Out,bUseIncreasingDisplacementAsCompression);
        B::Add(Out,bUseCompressionCrossingContactImpulse);
        B::Add(Out,GroundForceApplicationMode);
        B::Add(Out,ContactImpulseApplicationMode);
        B::Add(Out,SuspensionStiffnessForceScale);
        B::Add(Out,SuspensionStiffnessReferenceDisplacement);
        B::Add(Out,SuspensionPreRestCompressionDampingScale);
        B::Add(Out,bClampNegativeSuspensionDisplacement);
        B::Add(Out,bDisableSuspensionBumpStopForce);
        B::Add(Out,SuspensionSpringRateCmOverride);
        B::Add(Out,SuspensionCompressionDampingOverride);
        B::Add(Out,SuspensionReboundDampingOverride);
        B::Add(Out,SuspensionMaxRaiseOverride);
        B::Add(Out,SuspensionMaxDropOverride);
        B::Add(Out,ConfiguredStaticSpringCompression);
        B::Add(Out,SuspensionForce);
        B::Add(Out,bIsJumping);
        B::Add(Out,bJumpUnilateralSupport);
        B::Add(Out,ConsecutiveGroundFrames);
        B::Add(Out,SteeringAngle);
        B::Add(Out,Omega);
        B::Add(Out,RollAngle);
        B::Add(Out,bWasOnGroundPrevFrame);
        B::Add(Out,bCountedGroundFrame);
        B::Add(Out,bContactVelocityLocked);
        B::Add(Out,bCrossedIntoCompressionThisFrame);
        B::Add(Out,ForwardAxis);
        B::Add(Out,RightAxis);
        B::Add(Out,UpAxis);
        B::Add(Out,RenderData.RollRotation);B::Add(Out,RenderData.SteerRotation);B::Add(Out,RenderData.WorldPosition);B::Add(Out,RenderData.RightAxis);B::Add(Out,RenderData.UpAxis);B::Add(Out,RenderData.ForwardAxis);B::Add(Out,RenderData.SpringOffset);
    }
#endif

    // Under the authentic closed GT lease and complete retained owner census.
    // Copies named values only, including private steering/timers/render state.
    bool ReadCanonicalPrepareWheelForGTInspection(const Speed::FPreparedNativeOwnerBinding& Binding,int32 Index,
        Speed::FNativePrepareGTFields& Out,Speed::Analytic::Certified::FDistanceBudget& Budget,FString& Reason) const;

    // Exact expected AIR suspension substep on a real copy only. No live
    // getter/simulate/setter and no owner/frame/physics capability follows.
    // The caller must close the rest of the native preparation separately.
    bool PredictColdAirSuspensionPreparation(const Speed::FPreparedNativeOwnerBinding& Binding,int32 Index,
        float RestoredLastDisplacement,float Delta,Speed::FNativePrepareGTFields& Expected,
        Speed::Analytic::Certified::FDistanceBudget& Budget,FString& Reason) const;
    // Complete stored wheel/render projection of the narrow cold AIR substep;
    // actual owner/control provenance is still the closed producer's obligation.
    bool PredictColdAirWheelPreparation(const Speed::FPreparedNativeOwnerBinding& Binding,int32 Index,
        float RestoredLastDisplacement,uint8 RestoredJump,uint8 RestoredGroundFrames,float Delta,
        Speed::FNativePrepareGTFields& Expected,Speed::Analytic::Certified::FDistanceBudget& Budget,FString& Reason) const;
    // initializer methods
    virtual void Initialize(ISpeedComponent* InParentComponent) override;
    bool TryGetPrescribedSupportVelocity(const FVector& Point,FVector& Velocity) const;

    bool IsOnGround() const; // true if the wheel IS currently on the ground
    // Classify the current stored contact only when it has a live Component.
    // Missing identity/Stationary mobility is unknown: both helpers return false.
    // These queries do not certify contact freshness or a restored support's origin.
    bool IsOnStaticObject() const;
    bool IsOnDynamicObject() const;
    // Whether this wheel is a suspension probe for spheres instead of a solid body, and the push it then gives them.
    bool LetsSpheresThrough() const;
    float SphereRestAcceleration() const;
    bool RestsOnSphereItLetsThrough() const;
    // A sphere this wheel lets through meets the body behind it inside the step, then leaves: remember what the wheel reaches
    // at that instant, its deepest. It supports the wheel at the end of the step only if nothing else does by then.
    void ObserveSphereAtImpact(const USphereSubBody& Sphere, float Delta);
    // To call when a step begins, before any sweep: a step played again has the number of its first play.
    void ForgetSphereAtImpact() { SphereAtImpact.Reset(); }
    // Force of the suspension on the car at this instant, against a sphere this wheel lets through. False when the wheel does not
    // reach the sphere or already stands on something else. Changes nothing in the wheel.
    // OutSteps, when given: how many steps this push must last, TimePassed after the start of the step, for all the pushes of this
    // wheel on the sphere to add up to FirstPushSteps. A wheel that reaches the sphere within half a step then counts too.
    // bAroundStep: when MeasurePushOnSphere was called with it. The pushes then add up to the time in the sphere until half a step later.
    bool TryComputePushOffSphere(const USphereSubBody& Sphere, float Delta, FVector& OutForce, FVector& OutPoint,
        float TimePassed = 0.0f, double* OutSteps = nullptr, bool bAroundStep = false);
    // How many steps the first push of a wheel on a sphere lasts: the time it has been in the sphere plus half a step. The suspension
    // only sees a sphere at the end of a step, so whole pushes would depend on when the sphere arrives inside the step.
    // Depth in the sphere in cm, negative before the wheel reaches it, and what it gains in one step, in cm.
    static double FirstPushSteps(double Depth, double Travel);
    // How much of the span from Before to After around this instant a wheel spends in a sphere, all in steps, if neither changes speed.
    static double StepsInSphere(double Depth, double Travel, double Before = 0.5, double After = 0.5);
    // How much of a whole push a wheel gives in the step centred on this instant, for it to leave the sphere as fast as it came, and to
    // give one whole push at least, whenever it arrives inside a step. Taken: what a whole push takes from Travel in one step, in cm.
    // bTouchedBefore false: the wheel touched nothing one step before. If it does not close in, or is deeper than Travel, the body met the
    // sphere in between, and the wheel then got its due until this instant (see ReadPushRecount): it only pushes for the time still to come.
    static double PushStepsAround(double Depth, double Travel, double Taken, bool bTouchedBefore = true);
    // To call before the suspension is updated: a first push on a sphere then lasts FirstPushSteps in this step. Besides the contact,
    // which every suspension force reads, it only uses what a rewind restores: nothing of its own is kept from the step before.
    // bAroundStep: every push, not only the first, lasts PushStepsAround. A wheel that leaves the sphere no longer pushes for a whole step.
    // One that reaches it in less than half a step already pushes, and one that left it less than half a step ago still does, if it
    // touched one step before: see TryComputePushNearSphere.
    void MeasurePushOnSphere(float Delta, bool bAroundStep = false);
    void ForgetPushOnSphere();
    // Whether this wheel, out of the sphere at this instant, pushes it in this step all the same.
    bool PushesNearbySphere() const;
    // That push, as a force over the whole step: the one of a wheel that just touches, at the velocity the car has now, times the part of
    // the step it lasts. False for any other wheel. Changes nothing in the wheel.
    bool TryComputePushNearSphere(FVector& OutForce, FVector& OutPoint);
    // To call once every wheel has its push, with what all of them give the car. A wheel about to reach the sphere, that they take out of
    // it again before the next step, is never seen in it: it gives at once all that it has to give. True when this changes its push.
    bool PushAllAtOnceIfGoneByNextStep(const FVector& Acceleration, const FVector& SpinAcceleration, float Delta);
    // What the push of this step gives the car. The car tells it once it is applied, for ReadPushRecount.
    void KeepPushOnSphere(const FVector& Acceleration, const FVector& SpinAcceleration);
    // A push around the step counts on a sphere that keeps its speed. A sphere that the body behind the wheel sends back spends less
    // time in the wheel, or never reaches it. To call just before the body answers; ReadPushRecount once it has answered.
    void ObserveSphereBeforeImpact(const USphereSubBody& Sphere, float Delta);
    struct FPushRecount
    {
        // The part, 0 to 1, of the push of this step that counted time out of the wheel, and what that part gave the car.
        double Taken = 0.0;
        FVector Velocity = FVector::ZeroVector, Spin = FVector::ZeroVector;
        // What the wheel still has to give, at Point, for its time in the sphere in the second half of this step. The push of the next
        // step counts that time itself when the spring tells it that the wheel touched something in this one: then, nothing.
        FVector Impulse = FVector::ZeroVector, Point = FVector::ZeroVector;
    };
    // False when there is nothing to change: the sphere was not seen before, or spends in the wheel the time that was counted.
    bool ReadPushRecount(const USphereSubBody& Sphere, float Delta, float TimePassed, FPushRecount& Out);
    // Once the car has changed. Taken: the part of the push of this step that it really gave back. Another impact in this step finds the rest.
    void BookPushRecount(const FPushRecount& Recount, double Taken);
    // The same in steps. The body meets the sphere Passed after the start of the step, this deep in the wheel (negative: before the wheel
    // reaches it), closing in by Closing per step before, leaving by Leaving per step after. OutTaken: as above, nothing when it does not
    // leave. OutLate: for how many steps the sphere is in the wheel between the middle of this step and its end.
    static void RecountSteps(double Depth, double Closing, double Leaving, double Passed, double& OutTaken, double& OutLate);
    // The force of this step once more, at the velocity the car has now: for a wheel on a sphere it lets through, when something
    // changed that velocity at once. The spring does not move. False, and nothing changes, for any other wheel.
    bool RenewPushOnSphere();
    void SetOnGround(const bool& on_ground);
    void SetIsJumping(const uint8 NbFrames);
    uint8 IsJumping() const;
    void SetJumpUnilateralSupport(bool bEnabled);
    bool HasJumpUnilateralSupport() const;
    uint8 GetConsecutiveGroundFrames() const;
    void SetConsecutiveGroundFrames(uint8 Frames);

    // --- overrides SubBody behaviour ---
    virtual void ResetForFrame(const float& Delta) override;
    virtual void UpdateKinematicsFromOwner(const SKinematic& ParentKinematic) override;
    void AcceptHit() override;
    virtual bool SweepTOI(const float& RemainingDelta, float& OutTOI) override;
    virtual SSphere MakeSphere() const override;
    virtual FCollisionShape GetCollisionShape(float Inflation = 0.0f) const override;
    SKinematic GetKinematicsFromOwner(const unsigned int& NumFrame) const;
    // SSphere MakeSphere(const unsigned int& NumFrame, const float& RemainingDelta, const float& TimePassed) const override;
    void ApplyImpulse(const FVector& LinearImpulse, const FVector& WorldPoint) override;

    // --- steering methods ---
    bool IsSteeringEnabled() const;
    float MaxSteeringAngle() const;
    void UpdateSteerAngle(const float& delta);
    void UpdatePhysicsState(const float& delta);

    // --- suspension methods ---
    virtual void UpdateSuspension(const float& delta);
    // sweep for suspension
    virtual void SweepSuspension(const float& delta);
    // Same physical owner after final support processing, before publication.
    bool HasResolvedPrimarySuspensionMiss(uint32 LocalFrame) const;
    // Unknown exact types must explicitly certify that the inherited query
    // construction remains pure; certification never executes on a worker.
    virtual bool IsGroundQueryCaptureCertified1075() const
    { return GetClass() == USWheelSubBody::StaticClass(); }
    /** See p.IAmSpeed.Collision.WheelRollsOverJoints. */
    static bool RollsOverJoints();
    bool TryCaptureGroundQuery1075(float Delta, Speed::Analytic::FAnalyticPrefetchQuery1075& Out) const;
	bool ProbeSuspensionOnGround(SHitResult& OutHit, float Delta) const;
	void GetSuspensionSweepSegment(float Delta, FVector& OutStart, FVector& OutEnd,
        float* ObservedPrediction = nullptr) const;
	virtual bool SweepSuspensionAlongNormal(
		const FVector& Normal, float SearchDistance, float Delta, SHitResult& OutHit) const;

    // Utils methods
    FVector WorldPos() const;
    FVector SteeringPos() const;
    FVector WorldPosFromCarTransform(const FTransform& CarTransform) const;
    FVector GetSuspensionDirectionWS() const;
    float Radius() const;
    float ChaosEffectiveRadius() const;
    const UChaosVehicleWheel* GetChaosWheelConfiguration() const { return ChaosWheel; }
    float AngularVelocity() const;
    void SetAngularVelocity(const float& InOmega);
    float SpringDisplacement() const; // current spring displacement (positive when compressed)
    float ContactSpringDisplacement() const;
    float ContactSpringDisplacement(const SHitResult& ContactHit) const;
    float GetLastDisplacement() const;
    void SetLastDisplacement(const float& displacement);
    float SpringLength() const;
    float MaxLength() const; // max suspension length (rest length + max drop)
    float SuspensionRestLength() const;
    float SuspensionMaxRaise() const;
    float SuspensionMaxDrop() const;
    // Vehicle layers may replace serialized Chaos travel before SetupVehicle.
    // IAmSpeed keeps no game-specific policy for choosing these limits.
    void ConfigureSuspensionTravel(float MaxRaise, float MaxDrop);
    bool HasConfiguredSuspensionTravel() const;
    bool IsAtSuspensionBumpStop() const;
    float SuspensionSpringRateCm() const;
    /** Stores the equilibrium compression derived while the immutable suspension setup is built. */
    void ConfigureStaticSpringCompression(float RestingForce);
    /** Returns configuration data only; it never samples the live Chaos suspension state. */
    float StaticSpringCompression() const;
    float SuspensionCompressionDamping() const;
    float SuspensionReboundDamping() const;
    bool UsesDirectSuspensionDamping() const;
    bool ClampsSuspensionForceToPositive() const;
    void ConfigureSuspensionForceModel(float SpringRateCm, float CompressionDamping,
		float ReboundDamping, bool bClampForceToPositive);
    void SetUseIncreasingDisplacementAsCompression(bool bEnabled);
    void SetClampPositiveUntilFirstCompression(bool bEnabled);
    void SetUseEffectiveSuspensionSweepRadius(bool bEnabled);
    void SetUseCompressionCrossingContactImpulse(bool bEnabled);
	void SetGroundForceApplicationMode(uint8 Mode);
	void SetContactImpulseApplicationMode(uint8 Mode);
	FVector GetSuspensionForceApplicationPoint() const;
	FVector GetContactImpulseApplicationPoint() const;
    void ConfigureSuspensionForceBehavior(float StiffnessScale,
        float StiffnessReferenceDisplacement,
        float PreRestCompressionDampingScale, bool bClampNegativeDisplacement,
        bool bDisableBumpStopForce);
    float GetSuspensionDampingReboundRatio() const;
    float GetSuspensionDampingCompressionRatio() const;
    float GetSuspensionForce() const;
    bool IsContactVelocityLocked() const;
    bool WasOnGroundPreviousFrame() const;
    float GetSuspensionOffset() const;
    FVector GetHitContactNormal() const;
    FVector GetHitContactPoint() const;
    /** Where the suspension axis through the wheel centre meets the contact plane. False without a contact, or when the axis is nearly parallel to the plane. */
    bool TryGetSuspensionAxisContactPoint(FVector& OutPoint) const;
    /** Exact point and normal of the static world where the suspension axis through the wheel centre meets it. On a curve the
     * wheel touches beside its axis, where the surface has another direction. False without a contact or an exact static world. */
    bool TryTraceSuspensionAxis(FVector& OutPoint, FVector& OutNormal) const;
    /** Where the suspension axis crosses the plane of a contact, touching or not. False when the axis is almost along the plane. */
    bool TryGetSuspensionAxisPointOnPlane(const FVector& PlanePoint, const FVector& PlaneNormal, FVector& OutPoint) const;
    /** First static surface along the suspension axis, from the hub and over this length, touching or not. */
    bool TryTraceSuspensionAxisOverLength(double Length, FVector& OutPoint, FVector& OutNormal) const;
    void SetHitContactNormal(const FVector& ImpactNormal);
    const SWheelRenderData& GetRenderData() const;
    void SetRollAngle(const float& angle);
    float GetRollAngle() const;

	void SetChaosWheel(UChaosVehicleWheel* InChaosWheel);
	void SetWheelSim(Chaos::FSimpleWheelSim* InPWheel);
	void SetSuspensionSim(Chaos::FSimpleSuspensionSim* InPSuspension);
	bool HasSuspensionSim() const { return PSuspension != nullptr; }
	const Chaos::FSimpleWheelSim* GetWheelSim() const { return PWheel; }
	const Chaos::FSimpleSuspensionSim* GetSuspensionSim() const { return PSuspension; }
	void SetLocalOffset(const FVector& InLocalOffset);

    void HandleTimers();
private:
    friend class ISpeedWheeledComponent;

    struct FPrimarySuspensionMiss
    {
        const UWorld* World = nullptr;
        const ISpeedComponent* Owner = nullptr;
        uint32 LocalFrame = 0;
        float Delta = 0.0f;
        float Radius = 0.0f;
        FVector Start = FVector::ZeroVector;
        FVector End = FVector::ZeroVector;
        FQuat Rotation = FQuat::Identity;
    };
    void SweepSuspensionWithPrimaryObservation(const float& Delta);
    void ClearPrimarySuspensionMiss() noexcept { PrimarySuspensionMiss.Reset(); }
    bool ProbeSuspensionOnGroundObserved(SHitResult& OutHit, float Delta,
        TOptional<FPrimarySuspensionMiss>* Observation) const;

    // Presentation evidence only; outside canonical state, response and query caches.
    TOptional<FPrimarySuspensionMiss> PrimarySuspensionMiss;
    bool bObservePrimarySuspension = false;

    // Contact kept by ObserveSphereAtImpact, in the frame of the car. It lives inside one step only.
    struct FSphereAtImpact
    {
        SHitResult Hit;
        uint32 LocalFrame = 0;
        FVector LocalPoint = FVector::ZeroVector;
        FVector LocalNormal = FVector::UpVector;
    };
    TOptional<FSphereAtImpact> SphereAtImpact;
    // Sphere this wheel pushes in this step, and for how many steps. It lives inside one step only.
    struct FPushOnSphere
    {
        TWeakObjectPtr<const USphereSubBody> Sphere;
        uint32 LocalFrame = 0;
        double Steps = 1.0;
        TOptional<SHitResult> Near; // for a wheel out of the sphere at this instant: where it meets it, moved into its reach
        // For one about to reach it: how deep it is when the next step begins if no wheel pushes, in cm, and the steps of push that send it back alone.
        double NextDepth = 0.0, StepsAtOnce = 0.0;
        FVector Acceleration = FVector::ZeroVector, SpinAcceleration = FVector::ZeroVector; // see KeepPushOnSphere
    };
    TOptional<FPushOnSphere> PushOnSphere;
    // See ObserveSphereBeforeImpact. It lives during one response only. Both in cm, the second per step, closing in.
    struct FSphereBeforeImpact
    {
        SHitResult Contact;
        double Depth = 0.0, Travel = 0.0;
    };
    TOptional<FSphereBeforeImpact> SphereBeforeImpact;
    bool bLateTimeCounted = false; // an impact of this step already gave FPushRecount::Impulse
    // Whether the spring is shorter than the one of a wheel that touches nothing: such a wheel has it at full length after one step. So the
    // wheel touched something when its suspension was last updated. A rewind restores that length.
    bool TouchedAtLastUpdate(float Delta) const;
    // For how many steps the contact of this wheel pushes, when PushOnSphere is set: not at all if the sphere is only near.
    float LengthOfContactPush() const;
    // From the bottom of the wheel at full spring length up to the contact, along the suspension, in cm.
    double DepthInSphere(const SHitResult& Reached) const;
    // Both along the normal: the depth in cm and what it gains in one step. False when the sphere belongs to nothing that moves.
    bool ReadDepthAndTravel(const SHitResult& Reached, const USphereSubBody& Sphere, float Delta, double& OutDepth, double& OutTravel) const;
    double FirstPushStepsOn(const SHitResult& Reached, const USphereSubBody& Sphere, float Delta) const;
    // StepsInSphere for that sphere as it moves now, from Before until half a step later. OutReached: where the wheel meets it, possibly
    // out of its reach.
    double ReadStepsInSphere(const USphereSubBody& Sphere, float Delta, double Before, SHitResult& OutReached) const;
    // The push that lasts PushStepsAround for that sphere as it moves now. OutReached: as above.
    FPushOnSphere ReadPushAround(const USphereSubBody& Sphere, float Delta, SHitResult& OutReached);
    // What a force along this normal, at this point, changes in one step to the travel of the point along the normal, in cm.
    double TravelTakenBy(double Force, const SHitResult& Contact, float Delta) const;
    // What the sphere covers in two steps along its movement seen from the wheel, in cm: further than the wheel, for a search that must
    // also find a sphere half a step away. Seen along the suspension, one that comes from the side is further away.
    double SearchBeyondWheel(const USphereSubBody& Sphere, float Delta) const;
    // A contact out of reach, moved to where the wheel just touches.
    void MoveIntoReach(SHitResult& Reached) const;
    // What the law of the car gives this wheel against that contact, at the velocity the car has now. It only pushes.
    float ComputePushAgainst(const SHitResult& Contact, float LastDisplacement, float Displacement);
    // Same for a contact that is not the one of this wheel: the spring would be as long as it allows.
    float ComputePushAt(const SHitResult& Contact);
    // Beyond: how much further than the wheel the search goes, in cm.
    bool ProbeSuspensionOnSpheres(SHitResult& OutHit, float Delta, const USphereSubBody* Only = nullptr, double Beyond = 0.0) const;
    bool RecallSphereAtImpact(SHitResult& OutHit) const;

protected:
    virtual bool SweepSuspensionOnGround(SHitResult& OutHit, const float& delta);
    virtual bool SweepSuspensionOnSpheres(SHitResult& OutHit, const float& delta);
    virtual bool SweepSuspensionOnBoxes(SHitResult& OutHit, const float& delta);
    virtual bool SweepSuspensionOnCylinders(SHitResult& OutHit,const float& Delta);

    // Predicts spring displacement / wheel travel
    float PredictNextDisplacement(const float& Delta) const;
    float ComputeNextAirLength(const float& DeltaTime) const;
    void UpdateContactVelocityLock();
    void ResetContactVelocityLock();

protected:
    ISpeedWheeledComponent* WheelComponent = nullptr;

    // --- Wheel configuration ---
    UChaosVehicleWheel* ChaosWheel = nullptr;
    Chaos::FSimpleWheelSim* PWheel = nullptr;
    Chaos::FSimpleSuspensionSim* PSuspension = nullptr;

    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = Wheel, meta = (AllowPrivateAccess = "true", ClampMin = "0.0", UIMin = "0.0"))
    float WheelMass = 18.0f;

    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = Suspension, meta = (AllowPrivateAccess = "true", ClampMin = "0.0", UIMin = "0.0"))
    float SuspensionSpringRate = 2750.0f;

    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = Suspension, meta = (AllowPrivateAccess = "true", ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float SuspensionDampingCompressionRatio = 0.3f;
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = Suspension, meta = (AllowPrivateAccess = "true", ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float SuspensionDampingReboundRatio = 0.5f;

    bool bUseSuspensionForceModelOverride = false;
    bool bClampSuspensionForceToPositive = false;
    bool bClampPositiveUntilFirstCompression = false;
    bool bUseEffectiveSuspensionSweepRadius = false;
    bool bUseIncreasingDisplacementAsCompression = false;
    bool bUseCompressionCrossingContactImpulse = false;
	uint8 GroundForceApplicationMode = 0;
	uint8 ContactImpulseApplicationMode = 0;
    float SuspensionStiffnessForceScale = 1.0f;
    float SuspensionStiffnessReferenceDisplacement = 0.0f;
    float SuspensionPreRestCompressionDampingScale = -1.0f;
    bool bClampNegativeSuspensionDisplacement = false;
    bool bDisableSuspensionBumpStopForce = false;
    float SuspensionSpringRateCmOverride = 0.0f;
    float SuspensionCompressionDampingOverride = 0.0f;
    float SuspensionReboundDampingOverride = 0.0f;
    float SuspensionMaxRaiseOverride = -1.0f;
    float SuspensionMaxDropOverride = -1.0f;
    float ConfiguredStaticSpringCompression = 0.0f;

    // --- State variables ---
    float SuspensionForce = 0.0; // suspension force to apply this frame
    float DisplacementBeforeForce = 0.0f; // of the spring, before the step that gave this force
    uint8 bIsJumping = 0; // 0 = not jumping else countdown of frames before wheel is in max drop position
    bool bJumpUnilateralSupport = false;
    uint8 ConsecutiveGroundFrames = 0; // saturated to 31 for compact gameplay replication
    float SteeringAngle = 0.0f; // radians
    float Omega = 0.0f; // current angular velocity of the wheel (rad/s)
    float RollAngle = 0.0f; // current roll angle of the wheel (for rendering)
    bool bWasOnGroundPrevFrame = false;

    bool bCountedGroundFrame = false;
    bool bContactVelocityLocked = false;
    bool bCrossedIntoCompressionThisFrame = false;

    FVector ForwardAxis = FVector::ForwardVector;
    FVector RightAxis = FVector::RightVector;
    FVector UpAxis = FVector::UpVector;

    SWheelRenderData RenderData;
};
