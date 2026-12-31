// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "SolidSubBody.h"
#include "ShowFlags.h"
#include "IAmSpeed/SubBodies/Common/IBoxSweeper.h"
#include "IAmSpeed/SubBodies/Common/ISolidSweeper.h"
#include "UObject/ObjectMacros.h"
#include "BoxSubBody.generated.h"

class USphereSubBody;
class USWheelSubBody;
namespace Speed { struct FBoxRestingSupport; }
namespace Speed::Analytic { struct FWorldQuery; }
namespace Speed::PreparedExecution { class FComponentSweepScope; struct FNativeBoxPlanarRefinementValues; }

DECLARE_LOG_CATEGORY_EXTERN(BoxSubBodyLog, Log, All);

/**
 * UBoxSubBody : A sub-body representing a box. It provides functionality for collision detection and response specific for each shape.
 */
UCLASS(ClassGroup = "Collision", hidecategories = (Object, LOD, Lighting, TextureStreaming), editinlinenew, meta = (DisplayName = "Box Collision", BlueprintSpawnableComponent))
class IAMSPEED_API UBoxSubBody : public USolidSubBody, public IBoxSweeper, public ISolidSweeper
{
    GENERATED_UCLASS_BODY()
    friend class Speed::PreparedExecution::FComponentSweepScope;
#if WITH_DEV_AUTOMATION_TESTS
    friend class FIAmSpeedSweeperCandidatesTest;
#endif
	
public:
    const USolidSubBody* GetSolidSweepBody() const override { return this; }
#if !UE_BUILD_SHIPPING
    void AppendEpisodeStateForTesting(TArray<uint8>& Out) const override
    {
        USolidSubBody::AppendEpisodeStateForTesting(Out);
        using B=Speed::FEpisodeStateBytesForTesting;
        B::Add(Out,bProductionNonpenetratingSphereContacts);
        B::Add(Out,BoxExtent);
        B::Add(Out,bEdgeSupportLatched);
        B::Add(Out,EdgeSupportLatchFrame);
        B::Add(Out,bRoofSurfaceTraversalLatched);
        B::Add(Out,LastRoofSurfaceContactFrame);
        B::Add(Out,RoofSurfaceComp);
        B::Add(Out,CompositeGroundNormal);
        B::Add(Out,MaxHitsPerComponentPerFrame);
        B::Add(Out,bGroundContactStable);
        B::Add(Out,LastResolvedGroundHitFrame);
        B::Add(Out,bHasGroundContact);
        B::Add(Out,bFreshEdgeRecoverCandidate);
        B::Add(Out,StableTime);
        B::Add(Out,bGroundHitFromSweep);
        B::Add(Out,bGroundPlaneValid);
        B::Add(Out,GroundPlanePointWS);
        B::Add(Out,GroundPlaneN);
        B::Add(Out,GroundPlaneD);
        B::Add(Out,GroundComp);
        B::Add(Out,EstablishedSupportSourceId);
        B::Add(Out,EstablishedSupportSurfaceId);
        B::Add(Out,FreshSupportClampUntilFrame);
        B::Add(Out,FreshSupportClampN);
        B::Add(Out,FreshSupportClampComp);
        B::Add(Out,PrevGroundNormal);
        B::Add(Out,bHadGroundContactPrevFrame);
        B::Add(Out,PrevContactNormal);
        B::Add(Out,bHadContactPrevFrame);
        B::Add(Out,MinSlopCm);
        B::Add(Out,LastWallOrGutterFrame);
        B::Add(Out,LastWallOrGutterN);
        B::Add(Out,LastWallOrGutterUpDot);
        B::Add(Out,LastResolvedSphereHit);
        B::Add(Out,LastResolvedSphereHitFrame);
        B::Array(Out,CurrentGroundContactsWS);
        B::Array(Out,PreviousFrameGroundContactsWS);
        B::Array(Out,CurrentGroundNormalsWS);
        B::Array(Out,PrevGroundContactsLS);
        B::Array(Out,LatchedEdgeContactsLS);
        B::Array(Out,PrevLambdaN);
        B::Add(Out,HitCountThisFrame.Num());
        TArray<TWeakObjectPtr<UPrimitiveComponent>> Keys;HitCountThisFrame.GenerateKeyArray(Keys);
        Keys.Sort([](const auto& A,const auto& Other){return reinterpret_cast<UPTRINT>(A.GetEvenIfUnreachable())<reinterpret_cast<UPTRINT>(Other.GetEvenIfUnreachable());});
        for(const auto& Key:Keys){B::Add(Out,Key);B::Add(Out,HitCountThisFrame.FindChecked(Key));}
    }
#endif
    virtual void Initialize(ISpeedComponent* InParentComponent) override;

    bool ReadCanonicalStepSyncFields(const Speed::FPreparedNativeOwnerBinding& Binding,
        const FString& Prefix,Speed::FNativePrepareGTFields& Out,
        Speed::Analytic::Certified::FDistanceBudget& Budget,FString& Reason) const override;
    // --- USubBody overrides ---
    bool SweepTOI(const float& RemainingDelta, float& OutTOI) override;
    void ResolveCurrentHitPrv(const float& delta, const float& SimTime) override;
    const Speed::FKinematicState& GetKinematicState() const { return USolidSubBody::GetKinematicState(); }
    SKinematic GetKinematicsFromOwner(const unsigned int& NumFrame) const;
    SKinematic GetKinematicsFromOwnerKS(const SKinematic& CarKinematicState) const;
    SSBox MakeBox() const;
    const ISpeedComponent* GetSweptBoxOwner() const { return GetParentComponent(); }
    // Construction-time physical policy; not driven by a test ID or diagnostic.
    void SetProductionNonpenetratingSphereContacts(bool bEnabled) { bProductionNonpenetratingSphereContacts = bEnabled; }
    bool UsesProductionNonpenetratingSphereContacts() const { return bProductionNonpenetratingSphereContacts; }

    SSBox MakeBoxFromKS(const SKinematic& CarKinematicState) const;
    void ResetForFrame(const float& Delta) override;
	/** Publishes independently certified passive support, without an impact callback or pose change. */
	void PostPhysicsUpdate() override;
	FVector GetStaticRestingReaction(const Speed::IStaticCollisionWorld& World,
		double* StopAfterSeconds = nullptr) const override;
	double GetStaticSupportStopTimeCandidate() const override;
	bool TryGetStaticContactAcceleration(FVector& Linear, FVector& Angular) const override;
	bool CanResolveRepeatedContact(const SHitResult& Hit) const override;
	bool CanInitializeRepeatedContact(const SHitResult& Hit) const override;
	bool RequiresUnquantizedContactPose() const override;
	bool CanApplyQuantizedPose(const Speed::IStaticCollisionWorld& World, const SKinematic& OwnerPose) const override;
	/** Evaluates the current box pose/filters against a supplied load, without changing any state. */
	bool EvaluateStaticRestingSupport(const Speed::IStaticCollisionWorld& World,
		const FVector& ExternalAcceleration, Speed::FBoxRestingSupport& OutSupport) const;
	bool HasExactStaticRestingSupport(const Speed::IStaticCollisionWorld& World, const FVector& Load) const override;
	bool ProjectEstablishedStaticContact(const float& Delta) override;
	bool RequiresEstablishedStaticContactTransport() const override;
    void AcceptHit() override;

    static void GetBoxVertices(const FVector& Center, const FQuat& Rot, const FVector& Ext, TArray<FVector>& OutVerts);
    static FVector ComputeBoxSupportPointWS(const FVector& Center, const FQuat& Rot, const FVector& Ext, const FVector& N);
    const TArray<FVector>& GetGroundContacts() const;
    const TArray<FVector>& GetPhysicsTickGroundContacts() const;
    int32 GetLastResolvedGroundHitFrame() const { return LastResolvedGroundHitFrame; }
    /** Lets the static world hold this box while a sphere strikes it. Call after the usual impulse; OwnerBefore is the owner's state before it. */
    void HoldByWorldDuringSphereImpact(USphereSubBody& Sphere, const FVector& ImpactPoint, const FVector& BoxToSphere, const SKinematic& OwnerBefore);
    /** Set by the world around one response only: the rest of the step, once this box has already
     * answered several static contacts in it. 0 answers the arriving corner alone. */
    void SetRestOfStepForResponse(const float Seconds) { RestOfStepForResponse = Seconds; bPushAlreadyInVelocity = false; }
    /** True when that response put the acceleration of the rest of the step into the velocity. */
    bool HasPutPushIntoVelocity() const { return bPushAlreadyInVelocity; }
    /** Rechecks a resolved exact planar provider at the current pose, without publishing contact. */
    bool HasCurrentExactPlanarContact() const;
    bool IsConcaveGroundContact() const;
    FVector GetGroundPlaneNormal() const;
    float GetGroundPlaneD() const;
    bool GetLatchedEdgeWS(FVector& OutA, FVector& OutB) const;
    bool IsPointSupportedByPersistentContact(const FVector& P, float Margin = 2.f) const;

    // Vehicle opt-in; generic boxes and all body/body materials are unchanged.
    UPROPERTY(EditAnywhere, Category="Physics|Material")
    bool bPersistentFloorFrictionOnly = false;
    float GetStaticWorldContactFriction(const Speed::IStaticCollisionWorld* World, const FVector& Normal) const;

    bool HasPersistentGroundContact() const;
    // Diagnostic eligibility: the floor support exists in both completed prior
    // tick cache and currently validated support. New same-tick impacts fail.
    bool HasContinuingFloorContact2778() const
    {
        return PreviousFrameGroundContactsWS.Num()>0 && bHasGroundContact &&
            bGroundPlaneValid && GroundComp.IsValid() && GroundPlaneN.Z>=0.999999;
    }

    bool HasPhysicsTickGroundContact() const;
    bool HasRoofSurfaceTraversalSupport() const;
    void UpdatePersistentGroundContact(const float& delta, bool bDirectSupportSolved = false);
    bool HasPersistentEdgeSupport() const;
    bool IsInEdgeBalance() const;
    int GetBestSupportingFace() const;
    int GetLowestFaceIndex() const;
    FVector GetFaceNormalWS(const int& FaceIndex, const FQuat& HitboxRot) const;
    TArray<FVector> GetFaceVerticesWS(const int& FaceIndex) const;
    bool ComputeEdgeLockAxis(const FVector& N, const TArray<FVector>& SupportPts, FVector& OutLockAxis) const;
    void ApplyImpulse(const FVector& LinearImpulse, const FVector& WorldPoint) override;
    FVector GetCOM() const;
	FVector GetBoxExtent() const;
    virtual bool UsesNonclosingBoxBumpResponse() const { return false; }
	float GetSphereSeparation(const FVector& SphereCenter, float SphereRadius) const;
	bool GatherStaticPenetrationHits(TArray<FHitResult>& OutHits) const;
	void SetBoxExtent(const FVector& InBoxExtent);
    FMatrix ComputeChassisLocalInvInertiaTensor() const;
    FMatrix ComputeWorldInvInertiaTensor() const override;

    FPrimitiveSceneProxy* CreateSceneProxy() override;
    FBoxSphereBounds CalcBounds(const FTransform& LocalToWorld) const override;
    void UpdateBodySetup();
protected:
    bool bProductionNonpenetratingSphereContacts = false;
    virtual FCollisionShape GetCollisionShape(float Inflation = 0.0f) const override;
    FMatrix InitInvInertiaTensor() const override;
#if WITH_EDITOR
    FEngineShowFlags GetShowFlags() const { return ShowFlags; }
    void SetShowFlags(const FEngineShowFlags& InShowFlags);
#endif // WITH_EDITOR
    /*
    * Overriden methods
    */
    bool InternalSweep(UWorld* World, const FVector& Start,
        const FVector& End, SHitResult& OutHit, const float& delta) {
        return ISolidSweeper::InternalSweep(World, Start, End, OutHit, delta);
    }
    virtual ECollisionChannel GetCollisionChannel() const { return USolidSubBody::GetCollisionChannel(); }
    virtual const FCollisionResponseParams& GetResponseParams() const { return USolidSubBody::GetResponseParams(); }
    virtual FCollisionQueryParams BuildTraceParams() const { return USolidSubBody::BuildTraceParams(); }
	bool ShouldSkipSphereSweep(const USphereSubBody& Sphere) const override;
	bool ShouldSkipBoxSweep(const UBoxSubBody& Box) const override;
    bool ComponentHasBeenIgnored(const UPrimitiveComponent& OtherComp) const { return USolidSubBody::ComponentHasBeenIgnored(OtherComp); }
    const TArray<TWeakObjectPtr<UBoxSubBody>>& GetExternalBoxSubBodies() const { return USolidSubBody::GetExternalBoxSubBodies(); }
    const TArray<TWeakObjectPtr<USphereSubBody>>& GetExternalSphereSubBodies() const { return USolidSubBody::GetExternalSphereSubBodies(); }
    const TArray<TWeakObjectPtr<USWheelSubBody>>& GetExternalWheelSubBodies() const { return USolidSubBody::GetExternalWheelSubBodies(); }
private:
#if WITH_DEV_AUTOMATION_TESTS
    friend class FIAmSpeedCurvedPersistentSupportTest;
#endif
    /** Expresses the box-local inverse inertia in a frame, preserving quaternion precision. */
    FMatrix RotateLocalInverseInertia(const FQuat& BoxToFrame) const;
    /** Actual box from an owner COM pose, with shared authoritative collision filters. */
    Speed::Analytic::FWorldQuery MakeSupportBoxQuery(const SKinematic& OwnerPose) const;
    /** Revalidates and publishes passive finite face support; never edits motion or emits an impact. */
    bool PublishExactStaticSupport();
    /** Shares query construction; geometry-only diagnostics do not depend on live velocity. */
    bool EvaluateStaticBoxSupport(const Speed::IStaticCollisionWorld& World,
        const FVector& ExternalAcceleration, Speed::FBoxRestingSupport& OutSupport,
        bool bIncludeMotion, double HorizonSeconds = 0) const;
    /** Resolves a certified simultaneous full-face normal impact as one resultant,
     * avoiding corner-order torque. Rejects spinning/sliding or partial support. */
    bool TryResolveExactFaceImpact();
    /** Resolves certified planar vertex/edge/face witnesses simultaneously;
     * geometry acquisition and position feasibility remain separate phases. */
    // True when another part of the owner is held, so that this box cannot answer the static world on its own.
    bool IsExactWorldAnswerBlocked() const;
    bool TryResolveExactPlanarImpact(bool bNotifyImpact = true);
    // Bounce and friction of an impact on a curved static surface, on the plane that touches it there.
    bool TryResolveCurvedImpact();
    // Common answer of the corners that touch a curved surface, on the plane that touches it at Touch.
    bool SolveCurvedContact(const FVector& Touch, const FVector& N, double Bounce, bool* bOutTooEarly = nullptr);
    // Hard hit on a flat wall, all corners together: see WallSqueeze.
    bool TryResolveWallSqueeze(const float& Delta, const float& SimTime);
    /** How far the wall around this point stays flat, in cm, up to MaxReach: until it falls away (an opening) and until it rises (a hollow curve or another face). */
    void MeasureFlatWall(const Speed::IStaticCollisionWorld& World, const FVector& OnFace, const FVector& N, double MaxReach, double& OutToOpening, double& OutToRise) const;
    /** True when the current touch, on a wall, must not hold the box once its push is given: see FreeAfterWallTouch. */
    bool IsFreeAfterThisTouch() const;
    bool bAnswersUnderSqueeze = false; // true only while the usual answer runs for a share of the result
    bool bOlderAnswerWanted = false;   // the same, beside an opening
    // Friction of a box that keeps sliding on a curved surface between two impacts.
    bool SlideOnCurvedSurface(const FVector& Touch, const FVector& N);
    /** Refines a candidate plane against the owner-integrated vertices and
     * already established unilateral support; returns only a new contact. */
    // Arrival of a turning corner on a curved static surface.
    bool RefineCurvedTOI(UWorld* World, SHitResult& Hit, bool bFound, float Delta) const;
    bool RefineExactPlanarTOI(SHitResult& Hit, float Delta,
        Speed::PreparedExecution::FNativeBoxPlanarRefinementValues* Readback = nullptr) const;
    /** Projects only the float-TOI roundoff of an arriving edge/face; never
     * settles a finite tilt or edits the live state before contact validation. */
    void ProjectPlanarEventRoundoff(SKinematic& State, const SHitResult& Hit) const;
    bool RefreshVariableNormalGroundSupport(const float Delta);
    /** A finite analytical provider owns this varying support; cached tangent
     * planes must not translate or attract the body to maintain contact. */
    bool UsesNativeAnalyticEstablishedContact() const;
	bool ProjectEstablishedStaticContactImpl(
		const float& Delta, bool bProjectVelocity);
    void ResolveHitVsGround(const float& delta);
    void ResolveHitVsSphere(USphereSubBody& OtherSphere, const float& delta);
    // void ResolveHitVsWheel(USWheelSubBody& OtherWheel, const float& delta);
    void ResolveHitVsBox(UBoxSubBody& OtherBox, const float& delta);

    // --- Internal helpers ---
    bool SweepVsGround(UWorld* World, SHitResult& OutHit, const float& Delta, float& OutTOI);
    bool SweepVsSpheres(UWorld* World, SHitResult& OutHit, const float& Delta, float& OutTOI);
    bool SweepVsWheels(UWorld* World, SHitResult& OutHit, const float& Delta, float& OutTOI);
    bool SweepVsBoxes(UWorld* World, SHitResult& OutHit, const float& Delta, float& OutTOI);

    void BuildContactPoints(const FVector& Nworld, const FVector& CenterWS, const FQuat& BoxRotWS, const FVector& Ext, TArray<FVector>& OutPointsWS) const;
    FVector BuildCompositeGroundNormal() const;
    bool ShouldPromoteWallHitToSupport(const SHitResult& Hit, const FVector& HitN, float HitUpDot, float Dt, SHitResult& OutSupportHit) const;
    bool TryBuildPersistentSphereContact(bool bHasSweepSphereHit, const SHitResult& SweepSphereHit, SHitResult& OutHit, float& OutTOI) const;
    void ResolveWallOrGutter(const float& Dt, const SHitResult& Hit);
    void ResolveDirectGroundSupport(const float& Dt, const SHitResult& Hit);
    void ApplyPersistentSupportConstraint(const float& Dt);
    bool SolveEdgeSupportConstraint(const FVector& SupportN, const TArray<FVector>& SupportPts, const float Dt, const bool bDoFriction /*= false*/,
        const float Mu /*= 0.0f*/, const bool bAllowTraversalTorque /*= false*/);

    static FORCEINLINE FVector SafeNormal(const FVector& v)
    {
        return v.GetSafeNormal();
    }

    static FORCEINLINE float EffectiveMassAlongDir(
        float InvMass,
        const FMatrix& InvI,
        const FVector& r,          // P - COM
        const FVector& dir)        // N or T (unit)
    {
        // denom = InvMass + ( (r x dir)^T * I^-1 * (r x dir) ) projected back onto dir
        // Standard rigid body effective mass along a direction for point impulse.
        const FVector rxDir = FVector::CrossProduct(r, dir);
        const FVector Iinv_rxDir = InvI.TransformVector(rxDir);
        // scalar = (I^-1 (r x dir)) dot (r x dir)
        const float ang = FVector::DotProduct(Iinv_rxDir, rxDir);
        return InvMass + ang;
    }

    // “Contact set” helper: build manifold from support plane normal.
    static FORCEINLINE void BuildSupportManifoldFromNormal(
        const FVector& N,
        const FVector& CenterWS,
        const FQuat& RotWS,
        const FVector& Ext,
        TArray<FVector>& OutPts,
        float ContactEpsilonCm = 0.5f)
    {
        TArray<FVector> Verts;
        GetBoxVertices(CenterWS, RotWS, Ext, Verts);

        float minProj = FLT_MAX;
        for (const FVector& V : Verts)
        {
            minProj = FMath::Min(minProj, FVector::DotProduct(V, N));
        }

        OutPts.Reset();
        for (const FVector& V : Verts)
        {
            const float d = FVector::DotProduct(V, N);
            if (d <= minProj + ContactEpsilonCm)
            {
                OutPts.Add(V);
            }
        }

        if (OutPts.Num() == 0)
        {
            OutPts.Add(CenterWS);
        }
    }

    static FORCEINLINE FVector FaceLocalNormal(int32 FaceIndex)
    {
        switch (FaceIndex)
        {
        case 0: return FVector(+1, 0, 0); // +X
        case 1: return FVector(-1, 0, 0); // -X
        case 2: return FVector(0, +1, 0); // +Y
        case 3: return FVector(0, -1, 0); // -Y
        case 4: return FVector(0, 0, +1); // +Z
        case 5: return FVector(0, 0, -1); // -Z
        default: return FVector::ZeroVector;
        }
    }

    // Full 4 vertices of the face in LOCAL (centered box), any order
    static FORCEINLINE void FaceLocalVertices(int32 FaceIndex, const FVector& Ext, FVector Out[4])
    {
        const float ex = Ext.X;
        const float ey = Ext.Y;
        const float ez = Ext.Z;

        switch (FaceIndex)
        {
        case 0: // +X : x = +ex, y/z varient
            Out[0] = FVector(+ex, -ey, -ez);
            Out[1] = FVector(+ex, -ey, +ez);
            Out[2] = FVector(+ex, +ey, +ez);
            Out[3] = FVector(+ex, +ey, -ez);
            break;

        case 1: // -X
            Out[0] = FVector(-ex, -ey, -ez);
            Out[1] = FVector(-ex, +ey, -ez);
            Out[2] = FVector(-ex, +ey, +ez);
            Out[3] = FVector(-ex, -ey, +ez);
            break;

        case 2: // +Y
            Out[0] = FVector(-ex, +ey, -ez);
            Out[1] = FVector(-ex, +ey, +ez);
            Out[2] = FVector(+ex, +ey, +ez);
            Out[3] = FVector(+ex, +ey, -ez);
            break;

        case 3: // -Y
            Out[0] = FVector(-ex, -ey, -ez);
            Out[1] = FVector(+ex, -ey, -ez);
            Out[2] = FVector(+ex, -ey, +ez);
            Out[3] = FVector(-ex, -ey, +ez);
            break;

        case 4: // +Z
            Out[0] = FVector(-ex, -ey, +ez);
            Out[1] = FVector(+ex, -ey, +ez);
            Out[2] = FVector(+ex, +ey, +ez);
            Out[3] = FVector(-ex, +ey, +ez);
            break;

        case 5: // -Z
            Out[0] = FVector(-ex, -ey, -ez);
            Out[1] = FVector(-ex, +ey, -ez);
            Out[2] = FVector(+ex, +ey, -ez);
            Out[3] = FVector(+ex, -ey, -ez);
            break;

        default:
            Out[0] = Out[1] = Out[2] = Out[3] = FVector::ZeroVector;
            break;
        }
    }

    static FORCEINLINE FVector SafeDir(const FVector& V)
    {
        const float s2 = V.SizeSquared();
        return (s2 > KINDA_SMALL_NUMBER) ? (V / FMath::Sqrt(s2)) : FVector::ZeroVector;
    }

    static FORCEINLINE float PlaneSignedDist(const FVector& P, const FVector& PlaneN, const FVector& PlanePointWS)
    {
        return FVector::DotProduct(P - PlanePointWS, PlaneN);
    }

public:
    static FORCEINLINE bool IsVertexSupportedByGroundPlane(
        const FVector& V,
        const FVector& GroundN,
        float GroundD)
    {
        // Signed distance to plane
        const float dist = FVector::DotProduct(V, GroundN) - GroundD;

        // Tolerances (IMPORTANT)
        constexpr float SupportTol = 1.5f;   // cm above plane -> still supported
        constexpr float PenTol = -0.5f;  // cm inside plane -> definitely supported

        return (dist <= SupportTol);
    }


protected:
    UPROPERTY(EditAnywhere, BlueprintReadOnly, export, Category = Shape)
    FVector BoxExtent = FVector::ZeroVector;
#if WITH_EDITOR
    /** List of all show flags this box component visualizer should respect. */
    FEngineShowFlags ShowFlags;
#endif // WITH_EDITOR
private:
    TArray<FVector> CurrentGroundContactsWS;
    TArray<FVector> PreviousFrameGroundContactsWS;
    TArray<FVector> CurrentGroundNormalsWS; // per contact point normal
    TArray<FVector> PrevGroundContactsLS; // local hitbox space (COM frame)
    TArray<FVector> LatchedEdgeContactsLS; // size = 2
    bool bEdgeSupportLatched = false;
    int32 EdgeSupportLatchFrame = -1;
    bool bRoofSurfaceTraversalLatched = false;
    int32 LastRoofSurfaceContactFrame = INDEX_NONE;
    TWeakObjectPtr<UPrimitiveComponent> RoofSurfaceComp;
    FVector CompositeGroundNormal; // average normal from all ground contacts this frame
    TMap<TWeakObjectPtr<UPrimitiveComponent>, uint32> HitCountThisFrame;
    uint32 MaxHitsPerComponentPerFrame = 4; // face = 4 corners
    TArray<float> PrevLambdaN;

    bool bGroundContactStable = false; // true if every contact point were stable last frame
    int32 LastResolvedGroundHitFrame = INDEX_NONE;
    float RestOfStepForResponse = 0.f; // never outlives the response it was set for
    bool bPushAlreadyInVelocity = false;
    /** Velocity and spin that the box would have if the push of its forces, for the time set by ImpactPushAhead, had already been given. False when that setting is off. */
    bool GetStateWithPushAhead(const SKinematic& State, double Closing, FVector& OutVelocity, FVector& OutSpin) const;
    /** Speed at which a hollow surface comes towards a point that slides along it, over the given seconds ahead of it, or behind it when negative. Zero on a flat face. */
    double GetSurfaceComingSpeed(const Speed::IStaticCollisionWorld& World, const FVector& Touch, const FVector& N, const FVector& PointVelocity, double Seconds) const;
    /** True where ImpactOnCurves leaves the contact to the older answer: see OlderAnswerOnBulges. */
    bool KeepsOlderAnswerAt(const FVector& Touch, const FVector& N) const;
    /** True when the surface falls away from its tangent plane around the contact, or under the centre of the body. */
    bool SurfaceBulgesAt(const Speed::IStaticCollisionWorld& World, const FVector& Touch, const FVector& N) const;
    double StepSecondsForBounce = 0.; // set at the start of every step
    /** Ends the step: removes from the owner the part of its impacts that the push of its forces makes needless. */
    void TakeBackNeedlessPush();
    FVector NeedlessPush = FVector::ZeroVector; // both are zero between steps
    FVector NeedlessTurn = FVector::ZeroVector;
    bool bHasGroundContact = false; // true if we have at least one ground contact this frame
    bool bFreshEdgeRecoverCandidate = false; // one-frame edge contact kept for car-level auto-recover
    float StableTime = 0.f;

    bool bGroundHitFromSweep = false; // true if ground hit was generated from sweep this frame
    bool bGroundPlaneValid = false;
    FVector GroundPlanePointWS = FVector::ZeroVector;; // a point on the ground plane
    FVector GroundPlaneN = FVector::UpVector;
    float GroundPlaneD = 0.f; // plane equation: dot(X, N) - D = 0
    TWeakObjectPtr<UPrimitiveComponent> GroundComp;
    uint64 EstablishedSupportSourceId = 0;
    uint64 EstablishedSupportSurfaceId = 0;
    int32 FreshSupportClampUntilFrame = INDEX_NONE;
    FVector FreshSupportClampN = FVector::UpVector;
    TWeakObjectPtr<UPrimitiveComponent> FreshSupportClampComp;
    FVector PrevGroundNormal = FVector::UpVector; // normal from previous frame ground plane
    bool bHadGroundContactPrevFrame = false;
    FVector PrevContactNormal = FVector::UpVector; // average contact normal from previous frame
    bool bHadContactPrevFrame = false;
    float MinSlopCm = 0.05f; // Minimum allowed penetration depth in cm, used as slop in the solver to prevent jittering when resolving penetrations

	// ======= Debug Netcode =======
    int32 LastWallOrGutterFrame = INDEX_NONE;
    FVector LastWallOrGutterN = FVector::ZeroVector;
    float LastWallOrGutterUpDot = 0.f;
    SHitResult LastResolvedSphereHit;
    int32 LastResolvedSphereHitFrame = INDEX_NONE;
};
