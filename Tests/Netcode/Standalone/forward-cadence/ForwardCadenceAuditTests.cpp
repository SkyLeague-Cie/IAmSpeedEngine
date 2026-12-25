#include "IAmSpeed/World/Simulation/ForwardCadenceAudit.h"
#include <iostream>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>

using namespace Speed::ForwardCadence;
static unsigned Checks = 0;
#define CHECK(E) do { ++Checks; if (!(E)) throw std::runtime_error(std::string(__func__) + ":" + std::to_string(__LINE__) + " " #E); } while (false)

static bool Near(double A, double B) { return std::abs(A - B) < 1e-6; }

static void CountsEveryFastForwardCommit()
{
    FWindow Window;
    Window.Configure(1);
    Window.AtInputReadiness(0, 0, false);
    for (std::uint64_t Frame = 0; Frame < 300; ++Frame)
    {
        const double Start = double(Frame) * .0032;
        Window.RecordStep(Frame, Start, Start + .0013, true, false);
    }
    Window.Finish(.98);
    CHECK(Window.End == EEnd::WorkerClose && Near(Window.EndSeconds - Window.StartSeconds, .98));
    CHECK(Window.ForwardAttempts == 300 && Window.Step.Count == 300 && !Window.ForwardFailed);
    CHECK(Window.FirstCommittedFrame == 0 && Window.LastCommittedFrame == 299);
    CHECK(Window.CommitGap.Count == 299 && !Window.CommitGap.OverBudget && !Window.InputWait.Count);
    CHECK(Window.Step.Bins[5] == 300 && Window.CommitGap.Bins[12] == 299);
    CHECK(Near(Window.Step.TotalUs, 390000) && Near(Window.CommitGap.MaxUs, 3200));
}

static void InputWaitRoundAndFailureStayDistinct()
{
    FWindow Window;
    Window.Configure(2);
    Window.AtInputReadiness(0, 0, true);
    Window.AtInputReadiness(0, .002, true);
    Window.AtInputReadiness(0, .009, false);
    Window.RecordStep(0, .009, .010, true, false);
    Window.AtInputReadiness(1, .012, true);
    Window.AtInputReadiness(1, .017, false);
    Window.RecordStep(1, .017, .019, true, false);
    CHECK(Window.InputWait.Count == 2 && Near(Window.InputWait.TotalUs, 14000));
    CHECK(Window.Step.Count == 2 && Near(Window.Step.TotalUs, 3000));
    CHECK(Window.CommitGap.Count == 1 && Near(Window.CommitGap.TotalUs, 9000));
    CHECK(Window.CommitGap.OverBudget == 1 && Window.Step.OverBudget == 0);

    Window.AtInputReadiness(2, .024, true);
    Window.Interrupt(.026);
    Window.RecordStep(2, .03, .031, true, true);
    Window.RecordStep(3, .04, .041, true, false);
    Window.RecordStep(4, .05, .051, false, false);
    Window.RecordStep(4, .06, .061, true, false);
    Window.Finish(.062);
    CHECK(Window.NeutralSteps == 1 && Window.ForwardFailed == 1 && Window.Step.Count == 4);
    CHECK(Window.ConsumedStepSamples == 0);
    FWindow Consumed;
    Consumed.Configure(1);
    Consumed.RecordStep(0, .001, .002, true, false, nullptr, nullptr, 0x3C088889u);
    Consumed.RecordStep(1, .003, .004, true, true, nullptr, nullptr, 0x3B5A740Eu);
    Consumed.RecordStep(2, .005, .006, false, false, nullptr, nullptr, 0x3B5A740Eu);
    Consumed.RecordStep(2, .007, .008, true, false, nullptr, nullptr, 0x3C088889u);
    Consumed.RecordStep(3, .009, .010, true, false);
    CHECK(Consumed.Step.Count == 3 && Consumed.ConsumedStepSamples == 2);
    CHECK(Consumed.MinConsumedDeltaBits == 0x3C088889u && Consumed.MaxConsumedDeltaBits == 0x3C088889u);
    Consumed.RecordStep(4, .011, .012, true, false, nullptr, nullptr, 0x3B5A740Eu);
    CHECK(Consumed.ConsumedStepSamples == 3);
    CHECK(Consumed.MinConsumedDeltaBits == 0x3B5A740Eu && Consumed.MaxConsumedDeltaBits == 0x3C088889u);
    CHECK(Window.ForwardAttempts == 5 && Window.CommitGap.Count == 1);
    CHECK(Window.InterruptedWaits == 1 && Near(Window.InterruptedWaitSeconds, .002));
    CHECK(Window.InputWait.Count == 2);
}

static void BoundsAndIncompleteSamples()
{
    FWindow Window;
    Window.Configure(601);
    Window.RecordStep(0, 0, .001, true, false);
    CHECK(!Window.Configured() && !Window.Step.Count);
    Window.Configure(1);
    Window.Interrupt(.3);
    Window.Finish(.9);
    CHECK(Window.End == EEnd::NoObservation);

    Window.Configure(1);
    Window.AtInputReadiness(42, 10.1, false);
    Window.AtInputReadiness(42, 10.4, true);
    Window.AtInputReadiness(42, 11.2, false);
    CHECK(Window.End == EEnd::Deadline && Near(Window.EndSeconds, 11.1));
    CHECK(!Window.InputWait.Count && Window.InterruptedWaits == 1 && Near(Window.InterruptedWaitSeconds, .7));
    Window.RecordStep(42, 11.2, 11.201, true, false);
    CHECK(!Window.Step.Count && !Window.ForwardAttempts);

    Window.Configure(1);
    Window.AtInputReadiness(0, 0, false);
    Window.RecordStep(0, .999, 1, true, false);
    CHECK(Window.End == EEnd::Deadline && Window.ForwardAttempts == 1 && !Window.Step.Count);
    Window.Configure(1);
    Window.AtInputReadiness(0, 1, false);
    Window.RecordStep(0, 1.01, 1.009, true, false);
    CHECK(Window.End == EEnd::InvalidClock && !Window.Step.Count);
    Window.Configure(1);
    Window.AtInputReadiness(0, std::numeric_limits<double>::quiet_NaN(), true);
    CHECK(Window.End == EEnd::InvalidClock && !Window.InputWait.Count);

    FHistogram Histogram;
    Histogram.Add(0.0);
    Histogram.Add(.0085);
    Histogram.Add(2.0);
    CHECK(Histogram.Bins.front() == 1 && Histogram.Bins[FHistogram::LinearBins] == 1 && Histogram.Bins.back() == 1);
    CHECK(std::accumulate(Histogram.Bins.begin(), Histogram.Bins.end(), std::uint64_t{0}) == Histogram.Count);
}

static FPhaseSample StepsByPhase(double Start, double Duration, std::uint64_t CpuNsPerPhase)
{
    FPhaseSample Sample({Start, 0});
    for (std::size_t Index = 1; Index <= PhaseCount; ++Index)
        Sample.Mark(Index, {Start + Duration * (double(Index) / PhaseCount), Index * CpuNsPerPhase});
    return Sample;
}

static void ForwardPhaseCohortsMatchAdmittedSteps()
{
    FWindow Window;
    Window.Configure(1, true);
    CHECK(Window.PhaseEnabled());

    constexpr double StepBudget = 1.0 / Speed::CanonicalPhysicsRateHz;
    constexpr double SlowDuration = StepBudget + .0045;
    const auto AtBudget = StepsByPhase(0, StepBudget, 100000);
    const auto Slow = StepsByPhase(.01, SlowDuration, 200000);
    const auto Neutral = StepsByPhase(.04, .009, 100000);
    const auto Failed = StepsByPhase(.06, .009, 100000);
    const auto AcrossDeadline = StepsByPhase(.999, .0045, 100000);
    Window.RecordStep(0, 0, AtBudget.At(PhaseCount).Wall, true, false, &AtBudget);
    Window.RecordStep(1, .01, Slow.At(PhaseCount).Wall, true, false, &Slow);
    Window.RecordStep(2, .04, Neutral.At(PhaseCount).Wall, true, true, &Neutral);
    Window.RecordStep(3, .06, Failed.At(PhaseCount).Wall, false, false, &Failed);
    Window.RecordStep(3, .999, AcrossDeadline.At(PhaseCount).Wall, true, false, &AcrossDeadline);
    CHECK(Window.End == EEnd::Deadline && !Window.PhaseEnabled());
    CHECK(Window.NeutralSteps == 1 && Window.ForwardFailed == 1);
    CHECK(Window.Step.Count == 2 && Window.Step.OverBudget == 1);

    const auto& Phases = *Window.ReadPhaseAudit();
    CHECK(Phases.Incomplete == 0);
    double TotalWallUs = 0.0;
    for (std::size_t Phase = 0; Phase < PhaseCount; ++Phase)
    {
        const auto& All = Phases.All[Phase];
        const auto& Tail = Phases.Slow[Phase];
        CHECK(All.Wall.Count == 2 && All.ThreadCpu.Count == 2 && All.OffCpuCount == 2);
        CHECK(Tail.Wall.Count == 1 && Tail.ThreadCpu.Count == 1 && Tail.OffCpuCount == 1);
        const double SlowPhaseUs = SlowDuration * 1000000.0 / PhaseCount;
        CHECK(Near(Tail.Wall.TotalUs, SlowPhaseUs) && Near(Tail.ThreadCpu.TotalUs, 200.0));
        CHECK(Near(Tail.OffCpuTotalUs, SlowPhaseUs - 200.0) && Tail.CpuExceedsWall == 0);
        CHECK(Tail.ThreadCpu.Bins.front() == 1);
        TotalWallUs += All.Wall.TotalUs;
    }
    CHECK(Near(Window.Step.TotalUs, TotalWallUs));
    Window.Configure(1);
    CHECK(!Window.PhaseEnabled() && Window.ReadPhaseAudit() == nullptr);
    Window.Configure(601, true);
    CHECK(!Window.PhaseEnabled() && Window.ReadPhaseAudit() == nullptr);
}

static void InvalidCpuAndIncompletePhasesAreReportedSeparately()
{
    FWindow Window;
    Window.Configure(1, true);
    FPhaseSample Sample({0, 0});
    Sample.Mark(1, {.001, std::nullopt});
    Sample.Mark(2, {.002, 0});
    Sample.Mark(3, {.003, 1500000});
    Sample.Mark(4, {.004, 1000000});
    for (std::size_t Index = 5; Index <= PhaseCount; ++Index)
        Sample.Mark(Index, {double(Index) / 1000, std::uint64_t(Index) * 200000});
    Window.RecordStep(0, 0, Sample.At(PhaseCount).Wall, true, false, &Sample);

    FPhaseSample Duplicate({.010, 0});
    Duplicate.Mark(1, {.011, 100000});
    Duplicate.Mark(1, {.011, 100000});
    for (std::size_t Index = 2; Index <= PhaseCount; ++Index)
        Duplicate.Mark(Index, {.010 + double(Index) / 1000, std::uint64_t(Index) * 100000});
    Window.RecordStep(1, .010, .020, true, false, &Duplicate);
    Window.RecordStep(2, .025, .030, true, false);
    const auto WrongEnd = StepsByPhase(.040, .0045, 100000);
    Window.RecordStep(3, .040, .046, true, false, &WrongEnd);
    Window.Finish(.050);

    const auto& Phases = *Window.ReadPhaseAudit();
    CHECK(Window.Step.Count == 4 && Window.End == EEnd::WorkerClose);
    CHECK(Phases.Incomplete == 3 && Phases.All[0].Wall.Count == 1);
    CHECK(Phases.All[0].ThreadCpu.Count == 0 && Phases.All[1].ThreadCpu.Count == 0);
    const auto& Skew = Phases.Slow[2];
    CHECK(Skew.ThreadCpu.Count == 1 && Skew.CpuExceedsWall == 1 && Skew.OffCpuCount == 0);
    CHECK(Phases.All[3].ThreadCpu.Count == 0 && Phases.All[3].OffCpuCount == 0);
    CHECK(Phases.All[8].Wall.Count == 1 && Phases.All[8].ThreadCpu.Count == 1);
}

int main()
{
    try
    {
        CountsEveryFastForwardCommit();
        InputWaitRoundAndFailureStayDistinct();
        BoundsAndIncompleteSamples();
        ForwardPhaseCohortsMatchAdmittedSteps();
        InvalidCpuAndIncompletePhasesAreReportedSeparately();
        std::cout << "PASS forward cadence checks=" << Checks << '\n';
        return 0;
    }
    catch (const std::exception& E)
    {
        std::cerr << "FAIL " << E.what() << '\n';
        return 1;
    }
}
