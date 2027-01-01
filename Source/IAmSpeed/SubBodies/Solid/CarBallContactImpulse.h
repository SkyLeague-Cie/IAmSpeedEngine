#pragma once

#include "CoreMinimal.h"
#include "IAmSpeed/Base/Kinematic.h"
#include "IAmSpeed/Base/SUtils.h"
#include <cfloat>

class ISpeedComponent;

// The bounded Aerial full-stick solve, including the existing angular limits.
// Rejection leaves the original coupled impulse unchanged.
namespace Speed::CarBallContact
{
// p.IAmSpeed.Collision.AerialShotSpinCapCompensation, read by both contact routes.
bool IsSpinCapCompensationEnabled();
// 0 unless the switch is 2: share of the friction limit over which the compensation fades out before the cone rejects it.
double SpinCapConeFadeShare();
// p.IAmSpeed.Collision.AerialShotCorrectionFade: fades the entries of the Aerial correction block instead of cutting them.
bool IsAerialShotCorrectionFadeEnabled();
// p.IAmSpeed.Collision.AerialShotSlipFriction: friction only along the initial slip direction, without compensation or correction.
bool IsAerialShotSlipFrictionEnabled();
// p.IAmSpeed.Collision.CarBallContactSlipFriction: the same friction, for a share of the hits. Share, 0 to 1.
double SlipFrictionShare(const FVector& NormalBoxToSphere, const FVector& BoxUp, const ::ISpeedComponent* BoxOwner);
// p.IAmSpeed.Collision.CarBallContactGapCm: distance at which the ball meets a car hitbox, 0 for every other pair.
// bKeepLeaving false: a ball that leaves the car has no gap, so it is not touched again while it is still inside.
// BoxOwner: a velocity it has just received and that a once-per-step engine has not seen yet does not change the distance.
IAMSPEED_API float ContactGapCm(const SSphere& Sphere, const SBox& Box, const ::ISpeedComponent* BoxOwner, bool bKeepLeaving = true);
// A ball already inside the gap touches where it is. Measured again with the radius raised by that gap, its distance is zero up to the
// rounding of a float, 4e-6 cm at the size of the ball, and the sign of a rounding says nothing: such a hit does not start inside the box.
// A ball that really is inside the box has no gap, so it keeps its depth. Without a gap nothing changes.
inline void TouchInsideGap(const float Gap, SHitResult& Hit)
{
    constexpr float RoundingCm = 1.e-4f;
    if (Gap > 0.0f && Hit.bStartPenetrating && Hit.PenetrationDepth <= RoundingCm)
    {
        Hit.bStartPenetrating = false;
        Hit.PenetrationDepth = 0.0f;
    }
}
// p.IAmSpeed.Collision.CarBallContactStepMean: pose at which a ball-hitbox hit is solved, relative to the hitbox.
struct FStepMeanHit
{
    bool bActive = false;
    FVector Shift = FVector::ZeroVector; // displacement of the ball from the touching pose, hitbox at rest
    FVector Point = FVector::ZeroVector; // nearest hitbox point there
    FVector Normal = FVector::ZeroVector; // hitbox to ball there
};
FStepMeanHit StepMeanHit(const SSphere& Sphere, const FVector& SphereSpin, const SBox& Box, const ::ISpeedComponent* BoxOwner);
// Speed that a turn adds to a point of a box, for a hit with a sphere that reads it ahead of time. A turn that takes the box away from the
// sphere keeps its part along the face and loses its part along the normal: it never cancels a hit, and nothing jumps when it changes side.
// Given as a speed of the point, so that the limits of the spin still see the spin the box really has.
inline FVector TurnAheadAtPoint(const FVector& Turn, const FVector& Arm, const FVector& NormalBoxToSphere)
{
    const FVector Added = FVector::CrossProduct(Turn, Arm), N = NormalBoxToSphere.GetSafeNormal();
    return Added - FMath::Min(0.0, double(FVector::DotProduct(Added, N))) * N;
}
// State of the box that the impulse of a hit reads. False: the state it has.
bool ReadTurnAhead(const SKinematic& Box, const ::ISpeedComponent* BoxOwner, const FVector& Point, const FVector& NormalBoxToSphere, SKinematic& Out);
inline double FadeStep(const double Value)
{
    const double T = FMath::Clamp(Value, 0.0, 1.0);
    return T * T * (3.0 - 2.0 * T);
}
// Distance between a sharp box and the same box with edges rounded by Radius, along a contact normal: 0 on a flat face,
// Radius * (sqrt(2) - 1) in the middle of an edge, Radius * (sqrt(3) - 1) on a corner.
inline double RoundedEdgeLoss(const FVector& Normal, const FQuat& BoxRotation, const double Radius)
{
    const FVector Local = BoxRotation.UnrotateVector(Normal).GetAbs();
    return Radius * FMath::Max(0.0, Local.X + Local.Y + Local.Z - 1.0);
}
// Share of a contact that faces the roof of a hitbox: 1 within 20 degrees of its normal, 0 from 35 degrees.
inline double RoofShare(const FVector& Normal, const FVector& BoxUp)
{
    constexpr double OuterCos = 0.8191520442889918, InnerCos = 0.9396926207859084;
    return FadeStep((FVector::DotProduct(Normal, BoxUp) - OuterCos) / (InnerCos - OuterCos));
}
// 1 for a car that drives, 0 for a car that rises along its own up axis faster than 280 cm/s (a jump), smooth from 100 cm/s.
inline double NotRisingShare(const FVector& CarVelocity, const FVector& BoxUp)
{
    return 1.0 - FadeStep((FVector::DotProduct(CarVelocity, BoxUp) - 100.0) / 180.0);
}

struct FCapAware576Diagnostic
{
    int32 Reason = 0; // 1 no clipping; 2 invalid; 3 nonclosing; 4 singular;
                     // 5 nonconverged; 6 cone; 7 energy; 8 accepted; 9 inertia.
    int32 Iterations = 0;
    double BeforeResidual = -1.0;
    double AfterResidual = -1.0;
    double NumericTolerance = -1.0;
    double EnergyBefore = -1.0;
    double EnergyAfter = -1.0;
    double RequiredMu = -1.0;
    double CarLimitUsed = -1.0;
    double BallLimitUsed = -1.0;
    double Applied = 0.0;    // share of the compensation kept, 0 when rejected
    double ClipShare = 0.0;  // 0 at the onset of clipping, 1 from 0.5 rad/s of clipped spin
};

static bool SolveColumns576(const FVector (&Columns)[3], const FVector& B, FVector& Out)
{
    double A[3][4] = {};
    double Scale = 0.0;
    for (int32 Row = 0; Row < 3; ++Row)
    {
        for (int32 Col = 0; Col < 3; ++Col)
        {
            A[Row][Col] = Columns[Col][Row];
            if (!FMath::IsFinite(A[Row][Col])) return false;
            Scale = FMath::Max(Scale, FMath::Abs(A[Row][Col]));
        }
        A[Row][3] = B[Row];
    }
    if (!(Scale > 0.0) || B.ContainsNaN()) return false;
    for (int32 Col = 0; Col < 3; ++Col)
    {
        int32 Pivot = Col;
        for (int32 Row = Col + 1; Row < 3; ++Row)
            if (FMath::Abs(A[Row][Col]) > FMath::Abs(A[Pivot][Col])) Pivot = Row;
        if (FMath::Abs(A[Pivot][Col]) <= 64.0 * DBL_EPSILON * Scale) return false;
        for (int32 J = Col; J < 4; ++J)
        {
            const double Temp = A[Col][J]; A[Col][J] = A[Pivot][J]; A[Pivot][J] = Temp;
        }
        const double Divisor = A[Col][Col];
        for (int32 J = Col; J < 4; ++J) A[Col][J] /= Divisor;
        for (int32 Row = 0; Row < 3; ++Row)
        {
            if (Row == Col) continue;
            const double Factor = A[Row][Col];
            for (int32 J = Col; J < 4; ++J) A[Row][J] -= Factor * A[Col][J];
        }
    }
    Out = FVector(A[0][3], A[1][3], A[2][3]);
    return !Out.ContainsNaN();
}

static FVector RadialDerivative576(const FVector& Unclipped, const double Limit, const FVector& Delta)
{
    const double Size = Unclipped.Size();
    if (Size <= Limit) return Delta;
    return (Limit / Size) * (Delta - Unclipped * (FVector::DotProduct(Unclipped, Delta) / (Size * Size)));
}

// Rocket League rubs only along the initial slip direction: an off-centre hit gets no side friction from the turn of the car.
// Below 300 cm/s of slip that direction fades to the given full-plane impulse, so it never flips on a small offset.
// The 300 is chosen for smoothness, it is not a Rocket League value.
// InOutBallImpulse is that full-plane impulse on the ball. False leaves it unchanged.
static bool SlipDirectionFriction(
    const SKinematic& Car, const double CarMass, const FMatrix& CarInvI,
    const SKinematic& Ball, const double BallMass, const FMatrix& BallInvI,
    const FVector& Point, const FVector& NormalBoxToSphere,
    const double Restitution, const double Mu, FVector& InOutBallImpulse)
{
    const FVector N = NormalBoxToSphere.GetSafeNormal();
    if (!(CarMass > 0.0 && BallMass > 0.0 && Mu >= 0.0) || Restitution != 0.0 || N.IsNearlyZero()) return false;
    const FVector RC = Point - Car.Location, RB = Point - Ball.Location;
    const FVector Relative = Ball.Velocity + FVector::CrossProduct(Ball.AngularVelocity, RB) -
        Car.Velocity - FVector::CrossProduct(Car.AngularVelocity, RC);
    const double Approach = -FVector::DotProduct(Relative, N);
    const FVector Slip = Relative + N * Approach;
    const double SlipSpeed = Slip.Size();
    if (!(Approach > 0.0) || !(SlipSpeed > 1.e-6)) return false;
    const FVector T = Slip / -SlipSpeed;
    const auto Response = [&](const FVector& J)
    {
        return (1.0 / CarMass + 1.0 / BallMass) * J +
            FVector::CrossProduct(FVector(CarInvI.TransformVector(FVector::CrossProduct(RC, J))), RC) +
            FVector::CrossProduct(FVector(BallInvI.TransformVector(FVector::CrossProduct(RB, J))), RB);
    };
    const FVector Kn = Response(N), Kt = Response(T);
    const double A = FVector::DotProduct(N, Kn), B = FVector::DotProduct(N, Kt), C = FVector::DotProduct(T, Kt);
    const double Det = A * C - B * B;
    if (!(A > 0.0) || !(Det > 1.e-10 * A * C)) return false;
    double Jn = (Approach * C - B * SlipSpeed) / Det;
    double Jt = (A * SlipSpeed - B * Approach) / Det;
    if (!(Jn > 0.0) || FMath::Abs(Jt) > Mu * Jn)
    {
        const double Side = Jt > 0.0 ? Mu : -Mu;
        if (!(A + Side * B > 0.0)) return false;
        Jn = Approach / (A + Side * B);
        Jt = Side * Jn;
    }
    const FVector Result = InOutBallImpulse + FadeStep(SlipSpeed / 300.0) * (N * Jn + T * Jt - InOutBallImpulse);
    if (Result.ContainsNaN()) return false;
    InOutBallImpulse = Result;
    return true;
}

static bool CapAwareFullStick576(
    const SKinematic& Car, const double CarMass, const FMatrix& CarInvI, const double CarLimit,
    const SKinematic& Ball, const double BallMass, const FMatrix& BallInvI, const double BallLimit,
    const FVector& Point, const FVector& NormalBoxToSphere,
    const double Restitution, const double Mu, FVector& InOutBallImpulse, FCapAware576Diagnostic& D)
{
    D.CarLimitUsed = CarLimit; D.BallLimitUsed = BallLimit;
    D.Reason = 2;
    if (!(CarMass > 0.0 && BallMass > 0.0 && CarLimit > 0.0 && BallLimit > 0.0) ||
        !FMath::IsFinite(CarMass) || !FMath::IsFinite(BallMass) ||
        !FMath::IsFinite(CarLimit) || !FMath::IsFinite(BallLimit) ||
        !FMath::IsFinite(Mu) || Mu < 0.0 || Restitution != 0.0 ||
        Point.ContainsNaN() || Car.Location.ContainsNaN() || Ball.Location.ContainsNaN() ||
        NormalBoxToSphere.ContainsNaN() || InOutBallImpulse.ContainsNaN()) return false;
    const FVector N = NormalBoxToSphere.GetSafeNormal();
    if (N.IsNearlyZero()) return false;
    const FVector RC = Point - Car.Location, RB = Point - Ball.Location;
    const FVector PreRelative = Ball.Velocity + FVector::CrossProduct(Ball.AngularVelocity, RB) -
        Car.Velocity - FVector::CrossProduct(Car.AngularVelocity, RC);
    const double PreRelativeSpeed = PreRelative.Size();
    if (PreRelative.ContainsNaN() || !FMath::IsFinite(PreRelativeSpeed)) return false;
    D.Reason = 3;
    if (FVector::DotProduct(PreRelative, N) >= 0.0) return false;
    struct FState576 { FVector VC, VB, WC, WB, UC, UB, Relative; };
    const auto State = [&](const FVector& J)
    {
        FState576 S;
        S.VC = Car.Velocity - J / CarMass; S.VB = Ball.Velocity + J / BallMass;
        S.UC = Car.AngularVelocity - FVector(CarInvI.TransformVector(FVector::CrossProduct(RC, J)));
        S.UB = Ball.AngularVelocity + FVector(BallInvI.TransformVector(FVector::CrossProduct(RB, J)));
        S.WC = S.UC.GetClampedToMaxSize(CarLimit); S.WB = S.UB.GetClampedToMaxSize(BallLimit);
        S.Relative = S.VB + FVector::CrossProduct(S.WB, RB) - S.VC - FVector::CrossProduct(S.WC, RC);
        return S;
    };
    const auto ValidState = [](const FState576& S)
    {
        return !S.VC.ContainsNaN() && !S.VB.ContainsNaN() && !S.WC.ContainsNaN() && !S.WB.ContainsNaN() &&
            !S.UC.ContainsNaN() && !S.UB.ContainsNaN() && !S.Relative.ContainsNaN() && FMath::IsFinite(S.Relative.Size());
    };
    FVector J = InOutBallImpulse;
    FState576 S = State(J);
    if (!ValidState(S)) return false;
    D.BeforeResidual = S.Relative.Size();
    D.AfterResidual = D.BeforeResidual;
    D.Reason = 1;
    // Preserve the old impulse BIT FOR BIT when no angular clipping is predicted.
    if (S.UC.SizeSquared() <= CarLimit * CarLimit && S.UB.SizeSquared() <= BallLimit * BallLimit) return false;
    D.ClipShare = FadeStep(FMath::Max(S.UC.Size() - CarLimit, S.UB.Size() - BallLimit) / 0.5);
    const FVector Axes[3] = { FVector(1,0,0), FVector(0,1,0), FVector(0,0,1) };
    D.NumericTolerance = 256.0 * DBL_EPSILON * FMath::Max(1.0, PreRelativeSpeed);
    for (int32 Iteration = 0; Iteration < 8 && S.Relative.Size() > D.NumericTolerance; ++Iteration)
    {
        FVector Columns[3];
        for (int32 Axis = 0; Axis < 3; ++Axis)
        {
            const FVector DC = RadialDerivative576(S.UC, CarLimit, CarInvI.TransformVector(FVector::CrossProduct(RC, Axes[Axis])));
            const FVector DB = RadialDerivative576(S.UB, BallLimit, BallInvI.TransformVector(FVector::CrossProduct(RB, Axes[Axis])));
            Columns[Axis] = (1.0 / CarMass + 1.0 / BallMass) * Axes[Axis] +
                FVector::CrossProduct(DC, RC) + FVector::CrossProduct(DB, RB);
        }
        FVector Delta;
        D.Reason = 4;
        if (!SolveColumns576(Columns, -S.Relative, Delta)) return false;
        J += Delta; S = State(J); D.Iterations = Iteration + 1;
        if (J.ContainsNaN() || !ValidState(S)) return false;
    }
    D.AfterResidual = S.Relative.Size();
    D.Reason = 5;
    if (!(D.AfterResidual <= D.NumericTolerance)) return false;
    const double JN = FVector::DotProduct(J, N);
    const double JT = (J - JN * N).Size();
    D.Reason = 6;
    if (!FMath::IsFinite(JN) || !FMath::IsFinite(JT) || !(JN > 0.0) || JT > Mu * JN) return false;
    D.RequiredMu = JT / JN;
    const auto AngularEnergy = [&](const FMatrix& InvI, const FVector& W, double& OutEnergy)
    {
        FVector Columns[3];
        for (int32 Axis = 0; Axis < 3; ++Axis) Columns[Axis] = InvI.TransformVector(Axes[Axis]);
        FVector L;
        if (!SolveColumns576(Columns, W, L)) return false;
        OutEnergy = 0.5 * FVector::DotProduct(W, L);
        return FMath::IsFinite(OutEnergy) && OutEnergy >= 0.0;
    };
    double EC0, EB0, EC1, EB1;
    D.Reason = 9;
    if (!AngularEnergy(CarInvI, Car.AngularVelocity, EC0) || !AngularEnergy(BallInvI, Ball.AngularVelocity, EB0) ||
        !AngularEnergy(CarInvI, S.WC, EC1) || !AngularEnergy(BallInvI, S.WB, EB1)) return false;
    const double EnergyBefore = 0.5 * CarMass * Car.Velocity.SizeSquared() + 0.5 * BallMass * Ball.Velocity.SizeSquared() + EC0 + EB0;
    const double EnergyAfter = 0.5 * CarMass * S.VC.SizeSquared() + 0.5 * BallMass * S.VB.SizeSquared() + EC1 + EB1;
    if (!FMath::IsFinite(EnergyBefore) || !FMath::IsFinite(EnergyAfter)) return false;
    D.EnergyBefore = EnergyBefore; D.EnergyAfter = EnergyAfter;
    D.Reason = 7;
    const double EnergyRoundoff = 256.0 * DBL_EPSILON * FMath::Max(1.0, D.EnergyBefore);
    if (!FMath::IsFinite(D.EnergyBefore) || !FMath::IsFinite(D.EnergyAfter) || D.EnergyAfter > D.EnergyBefore + EnergyRoundoff) return false;
    // Only this accepted physical impulse is changed; no body setter is used.
    const double FadeShare = SpinCapConeFadeShare();
    D.Applied = 1.0;
    if (FadeShare > 0.0 && Mu > 0.0)
    {
        // Reaches zero with zero slope at the friction limit, where the test above rejects the compensation.
        D.Applied = 1.0 - FadeStep((D.RequiredMu / Mu - (1.0 - FadeShare)) / FadeShare);
        InOutBallImpulse += D.Applied * (J - InOutBallImpulse);
    }
    else
        InOutBallImpulse = J;
    D.Reason = 8;
    return true;
}

}
