#pragma once

#include <cmath>
#include <optional>

namespace Speed::Netcode
{
// The caller chooses units and limits for each presentation channel. A failure
// tells the caller to clear the residual and use the newly published value.
struct FNetworkPresentationConvergenceLimits
{
    double MaxOffsetMagnitude;
    double MaxRateMagnitude;

    bool Contains(double OffsetMagnitude, double RateMagnitude) const noexcept
    {
        return std::isfinite(MaxOffsetMagnitude) && std::isfinite(MaxRateMagnitude)
            && std::isfinite(OffsetMagnitude) && std::isfinite(RateMagnitude)
            && OffsetMagnitude >= 0.0 && OffsetMagnitude <= MaxOffsetMagnitude
            && RateMagnitude >= 0.0 && RateMagnitude <= MaxRateMagnitude;
    }
};

// Analytic critically damped decay of the difference from a corrected pose.
// The coefficients act on presentation residuals only. The caller supplies
// the response time and chooses when a game discontinuity clears the residual.
struct FNetworkPresentationConvergenceWeights
{
    double PositionFromPosition;
    double PositionFromVelocity;
    double VelocityFromPosition;
    double VelocityFromVelocity;

    static std::optional<FNetworkPresentationConvergenceWeights> ForStep(
        double ElapsedSeconds, double ResponseSeconds) noexcept
    {
        if (!std::isfinite(ElapsedSeconds) || ElapsedSeconds < 0.0
            || !std::isfinite(ResponseSeconds) || ResponseSeconds <= 0.0)
            return {};
        if (ElapsedSeconds == 0.0)
            return FNetworkPresentationConvergenceWeights{1.0, 0.0, 0.0, 1.0};

        const double Frequency = 1.0 / ResponseSeconds;
        if (!std::isfinite(Frequency))
            return {};
        const double Step = ElapsedSeconds * Frequency;
        const double Decay = std::exp(-Step);
        if (Decay == 0.0)
            return FNetworkPresentationConvergenceWeights{0.0, 0.0, 0.0, 0.0};

        const double Scaled = Step * Decay;
        const double VelocityFromPosition = -Frequency * Scaled;
        if (!std::isfinite(VelocityFromPosition))
            return {};
        return FNetworkPresentationConvergenceWeights{
            Decay + Scaled, ElapsedSeconds * Decay, VelocityFromPosition, Decay - Scaled};
    }
};
}
