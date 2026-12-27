#pragma once
#include "ISweeper.h"

class IAMSPEED_API IBoxSweeper : public ISweeper
{
protected:
	bool SweepVsGround(UWorld* World, SHitResult& OutHit, const float& DeltaTime, float& OutTOI) override;
	bool SweepVsBoxes(UWorld* World, SHitResult& OutHit, const float& DeltaTime, float& OutTOI) override;
	bool SweepVsSpheres(UWorld* World, SHitResult& OutHit, const float& Delta, float& OutTOI) override;
	bool SweepVsWheels(UWorld* World, SHitResult& OutHit, const float& Delta, float& OutTOI) override;

	virtual SSBox MakeBox() const;

	virtual FVector GetBoxExtent() const = 0;
	virtual const class ISpeedComponent* GetSweptBoxOwner() const { return nullptr; }
	virtual bool ShouldSkipSphereSweep(const USphereSubBody& Sphere) const { return false; }
	virtual bool ShouldSkipBoxSweep(const UBoxSubBody& Box) const { return false; }
public:
	virtual ~IBoxSweeper() = default;
};
