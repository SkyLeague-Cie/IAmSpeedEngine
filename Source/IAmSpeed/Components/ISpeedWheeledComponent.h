#pragma once

#include "ISpeedComponent.h"

struct WheelSubBodyConfig;
class USWheelSubBody;

struct SWheelGroundContact
{
	USWheelSubBody* Wheel = nullptr;
	TWeakObjectPtr<UPrimitiveComponent> SurfaceComponent;
	FVector SurfacePoint = FVector::ZeroVector;
	int32 SurfaceFaceIndex = INDEX_NONE;
	uint64 SurfaceSourceId = 0;
	uint64 SurfaceId = 0;
	uint64 SurfaceFeatureId = 0;

	FVector WorldPos = FVector::ZeroVector;
	FVector Normal = FVector::ZeroVector;
	FVector r = FVector::ZeroVector;              // WorldPos - COM
	float   vN = 0.f;             // normal velocity at contact
	float   InvMassEff = 0.f;     // inverse effective mass
	float   SpringDisplacement = 0.f; // positive when compressed, negative when over-extended
	bool    bVelocityLocked = false; // true after the wheel has gone through its first contact rebound
	bool    bNewContact = false;
	bool    bAtBumpStop = false;
};

/*
* ISpeedWheeledComponent: interface for speed components that have wheels, such as cars.
* This interface extends ISpeedComponent and adds wheel-specific functionality, such as getting the wheel sub-body config,
* updating the on-ground states of the wheels, and handling wheel-ground contacts.
*/
class IAMSPEED_API ISpeedWheeledComponent : public ISpeedComponent
{
	public:
	// overload this function to return the array of wheel sub-bodies owned by this component
	virtual WheelSubBodyConfig GetWheelSubBodyConfig(const USWheelSubBody& SubBody) const = 0;
	// overload this function to create the wheel sub-bodies owned by this component (e.g. for a car body, this would be creating the 4 wheel sub-bodies)
	virtual TArray<USWheelSubBody*> CreateWheelSubBodies() = 0;

	// overload this function to update the on-ground states of the wheel sub-bodies
	virtual void UpdateWheelOnGroundStates() = 0;
	void NotifyWheelOnGroundStateChanged();
	// Owner-frame lifecycle for presentation-only wheel observations.
	void ClearWheelPrimarySuspensionMisses() noexcept;

	// overload this function to return a value between -1 and 1 representing the throttle input for the current frame
	virtual float GetPhysThrottleInput() const = 0;
	// overload this function to return a value between -1 and 1 representing the brake input for the current frame
	virtual float GetPhysBrakeInput() const = 0;
	// returns a value between -1 and 1 representing the steering input for the current frame
	virtual float GetPhysSteeringInput() const = 0;

	virtual void RegisterWheelGroundContact(const SWheelGroundContact& Contact) = 0;
	/** Wheel support is solved in its own manifold, outside PhysicalConstraints. */
	bool HasActivePhysicalConstraintsOtherThan(const USSubBody* Source) const override;
	bool HasFixedConstraintsOtherThan(const USSubBody* Source) const override;
	double GetStaticWheelSupportShare() const override;
	bool HasCompatibleEstablishedStaticSupport(
		const SHitResult& SurfaceHit) const override;
	// Vehicle presets may replace the per-wheel suspension law while retaining
	// IAmSpeed's geometry, ordering, force application, and contact solver.
	virtual bool TryComputeWheelSuspensionForceOverride(
		const USWheelSubBody& Wheel,
		float LastDisplacement,
		float CurrentDisplacement,
		float NormalVelocity,
		float& OutForce) const;
	// A vehicle whose own law already covers the ceiling keeps its whole force there.
	virtual bool KeepsSuspensionForceOnCeiling() const { return false; }
	// A wheel is swept as a sphere. A vehicle whose suspension is a ray may refuse a hit that its suspension does not reach:
	// the wheel then stays in the air, without drive, brake or support.
	virtual bool DoesWheelReachGround(const USWheelSubBody& Wheel, const SHitResult& Hit) const { return true; }
	// Returns the spring compression represented by the canonical support pose.
	// Vehicle presets may add persistent supported loads without changing the
	// generic suspension law or the contact geometry.
	virtual float GetCanonicalWheelSupportCompression(
		const USWheelSubBody& Wheel) const;
	// Wheels that only probe spheres: the suspension and tires still rest on them, but the sphere meets the solid body behind.
	virtual bool WheelsLetSpheresThrough() const { return false; }
	// Acceleration in cm/s2 that each such wheel gives the sphere it rests on, along the contact normal.
	virtual float GetWheelSphereRestAcceleration() const { return 0.0f; }
	virtual void ResolveGroupedWheelGroundContacts(const float& delta);
	virtual bool ProjectWheelSupportNonPenetration();
	virtual bool ProjectCoupledSubBodyPose(float Delta, bool bStrictHitboxGate = false);
	virtual bool TryProjectCanonicalWheelSupportPose();
	virtual bool CanBypassCanonicalSupportContactWarmup() const { return false; }
	virtual bool CanPreserveCanonicalSupportNormalRotation() const { return false; }

	// =========== Wheel functions ===========
	// overload this function to return every wheel sub-bodies owned by this component (e.g. for a car body, this would be the 4 wheel sub-bodies)
	virtual const TArray<TObjectPtr<USWheelSubBody>>& GetWheelSubBodies() const = 0;
	// overload this function to return the normal of the ground under the wheels (e.g. for a car body, this would be the normal of the ground under the wheels)
	virtual FVector GetNormalFromWheels() const;
	// return true iff every wheel sub-body owned by this component is on the ground (e.g. for a car body, this would be true if all 4 wheels are on the ground)
	bool IsOnTheGround() const;
	// return true iff at least one wheel sub-body owned by this component is on the ground (e.g. for a car body, this would be true if at least 1 wheel is on the ground)
	bool OneWheelOnGround() const;
	bool NoWheelOnGround() const;
	// return true iff the wheel sub-body with the given index is on the ground (e.g. for a car body, this would be true if the wheel with the given index is on the ground)
	bool WheelIdxIsOnGround(const int32& WheelIdx) const;

	void PostIntegrateKinematics(const float& delta) override;

	virtual ~ISpeedWheeledComponent() = default;
protected:
	void BeginDeferredWheelGroundStateUpdate();
	void EndDeferredWheelGroundStateUpdate();
	virtual TArray<SWheelGroundContact>& GetPendingWheelContacts() = 0;
	virtual const TArray<SWheelGroundContact>& GetPendingWheelContacts() const = 0;
	// Negative means that the diagnostic CVar is disabled and the vehicle preset
	// remains authoritative.
	static float GetWheelContactNormalVelocityTimeConstantOverride();
	virtual float GetWheelContactNormalVelocityTimeConstant() const;
	virtual float GetWheelContactNormalVelocityDeadzone() const;
	virtual float GetWheelContactMaxInwardNormalVelocityToSolve() const;
	static FVector QuantizeUnitNormal(const FVector& n, float q = 1e-3f);
	// overload this function for the component to perform any necessary updates after the physics state has been updated
	void PostPhysicsUpdatePrv(const float& delta) override;
	bool bDeferWheelGroundStateUpdate = false;
	FVector LastCertifiedCoupledPoseCOM = FVector::ZeroVector;
	FQuat LastCertifiedCoupledPoseRotation = FQuat::Identity;
	int32 LastCertifiedCoupledPoseFrame = INDEX_NONE;
};
