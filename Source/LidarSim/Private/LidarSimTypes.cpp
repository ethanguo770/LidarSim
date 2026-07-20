#include "LidarSimTypes.h"

#include <limits>

FLidarSimConfiguration::FLidarSimConfiguration()
{
    IgnoredActorTags.Add(TEXT("LidarIgnore"));
}

bool FLidarSimConfiguration::IsValid(FString& OutError) const
{
    constexpr int32 AbsoluteMaxRaysPerFrame = 1000000;
    constexpr int32 AbsoluteMaxTracesPerTick = 100000;
    constexpr int32 AbsoluteMaxSynchronousSnapshotRays = 100000;
    constexpr float MaxRotationsPerSecond = 1000.0f;
    constexpr float MaxRangeMeters = 1000000.0f;
    constexpr double MaxScheduledSamplesPerSecond = 1000000000.0;

    OutError.Reset();

    if (NumberOfChannels < 1 || NumberOfChannels > 65536)
    {
        OutError = TEXT("NumberOfChannels must be in the uint16 ring domain [1, 65536].");
        return false;
    }

    if (MeasurementsPerRotation < 2 || MeasurementsPerRotation > 1000000)
    {
        OutError = TEXT("MeasurementsPerRotation must be in [2, 1000000].");
        return false;
    }

    if (MaxRaysPerFrame < 1 || MaxRaysPerFrame > AbsoluteMaxRaysPerFrame)
    {
        OutError = TEXT("MaxRaysPerFrame must be in [1, 1000000].");
        return false;
    }

    if (MaxSynchronousSnapshotRays < 1
        || MaxSynchronousSnapshotRays > MaxRaysPerFrame
        || MaxSynchronousSnapshotRays > AbsoluteMaxSynchronousSnapshotRays)
    {
        OutError = TEXT("MaxSynchronousSnapshotRays must be in [1, min(MaxRaysPerFrame, 100000)].");
        return false;
    }

    const int64 RaysPerFrame = static_cast<int64>(NumberOfChannels) * MeasurementsPerRotation;
    if (RaysPerFrame > MaxRaysPerFrame)
    {
        OutError = TEXT("NumberOfChannels * MeasurementsPerRotation exceeds MaxRaysPerFrame.");
        return false;
    }

    if (!FMath::IsFinite(RotationsPerSecond)
        || RotationsPerSecond <= 0.0f
        || RotationsPerSecond > MaxRotationsPerSecond)
    {
        OutError = TEXT("RotationsPerSecond must be finite and in (0, 1000].");
        return false;
    }

    if (static_cast<double>(RotationsPerSecond) * MeasurementsPerRotation > MaxScheduledSamplesPerSecond)
    {
        OutError = TEXT("RotationsPerSecond * MeasurementsPerRotation must not exceed 1e9 scheduled samples per second.");
        return false;
    }

    if (!FMath::IsFinite(RangeMeters) || RangeMeters <= 0.0f || RangeMeters > MaxRangeMeters)
    {
        OutError = TEXT("RangeMeters must be finite and in (0, 1000000].");
        return false;
    }

    if (!FMath::IsFinite(HorizontalFOVStartDegrees) || !FMath::IsFinite(HorizontalFOVEndDegrees))
    {
        OutError = TEXT("Horizontal FOV values must be finite.");
        return false;
    }

    const float HorizontalSpan = HorizontalFOVEndDegrees - HorizontalFOVStartDegrees;
    if (HorizontalSpan <= 0.0f || HorizontalSpan > 360.0f + KINDA_SMALL_NUMBER)
    {
        OutError = TEXT("Horizontal FOV must be an increasing interval with a span in (0, 360].");
        return false;
    }

    if (!FMath::IsFinite(VerticalFOVUpperDegrees) || !FMath::IsFinite(VerticalFOVLowerDegrees)
        || VerticalFOVLowerDegrees < -90.0f || VerticalFOVUpperDegrees > 90.0f
        || VerticalFOVLowerDegrees > VerticalFOVUpperDegrees)
    {
        OutError = TEXT("Vertical FOV must be finite, within [-90, 90], and Lower <= Upper.");
        return false;
    }

    if (!FMath::IsFinite(MinNoiseStandardDeviationMeters) || MinNoiseStandardDeviationMeters < 0.0f
        || !FMath::IsFinite(NoiseDistanceScale) || NoiseDistanceScale < 0.0f)
    {
        OutError = TEXT("Noise parameters must be finite and non-negative.");
        return false;
    }

    if (MaxTracesPerTick < NumberOfChannels || MaxTracesPerTick > AbsoluteMaxTracesPerTick)
    {
        OutError = TEXT("MaxTracesPerTick must be in [NumberOfChannels, 100000].");
        return false;
    }

    if (!FMath::IsFinite(IgnoredTagRefreshIntervalSeconds) || IgnoredTagRefreshIntervalSeconds < 0.0f)
    {
        OutError = TEXT("IgnoredTagRefreshIntervalSeconds must be finite and non-negative.");
        return false;
    }

    if (!FMath::IsFinite(DebugPointSize) || DebugPointSize < 0.0f
        || !FMath::IsFinite(DebugPointLifetime) || DebugPointLifetime < 0.0f)
    {
        OutError = TEXT("Debug drawing values must be finite and non-negative.");
        return false;
    }

    return true;
}

void LidarSim::BuildHorizontalAngles(const FLidarSimConfiguration& Configuration, TArray<float>& OutAngles)
{
    OutAngles.Reset(Configuration.MeasurementsPerRotation);
    if (Configuration.MeasurementsPerRotation <= 0)
    {
        return;
    }

    const float Span = Configuration.HorizontalFOVEndDegrees - Configuration.HorizontalFOVStartDegrees;
    const float Step = Span / static_cast<float>(Configuration.MeasurementsPerRotation);
    for (int32 Index = 0; Index < Configuration.MeasurementsPerRotation; ++Index)
    {
        OutAngles.Add(Configuration.HorizontalFOVStartDegrees + Step * Index);
    }
}

void LidarSim::BuildVerticalAngles(const FLidarSimConfiguration& Configuration, TArray<float>& OutAngles)
{
    OutAngles.Reset(Configuration.NumberOfChannels);
    if (Configuration.NumberOfChannels <= 0)
    {
        return;
    }

    if (Configuration.NumberOfChannels == 1)
    {
        OutAngles.Add(Configuration.VerticalFOVUpperDegrees);
        return;
    }

    const float Step = (Configuration.VerticalFOVUpperDegrees - Configuration.VerticalFOVLowerDegrees)
        / static_cast<float>(Configuration.NumberOfChannels - 1);
    for (int32 Ring = 0; Ring < Configuration.NumberOfChannels; ++Ring)
    {
        OutAngles.Add(Configuration.VerticalFOVUpperDegrees - Step * Ring);
    }
}

int64 LidarSim::SecondsToNanoseconds(double Seconds)
{
    if (!FMath::IsFinite(Seconds))
    {
        return 0;
    }

    const long double Nanoseconds = static_cast<long double>(Seconds) * 1000000000.0L;
    if (Nanoseconds >= static_cast<long double>(std::numeric_limits<int64>::max()))
    {
        return std::numeric_limits<int64>::max();
    }
    if (Nanoseconds <= static_cast<long double>(std::numeric_limits<int64>::min()))
    {
        return std::numeric_limits<int64>::min();
    }

    return static_cast<int64>(Nanoseconds >= 0.0L ? Nanoseconds + 0.5L : Nanoseconds - 0.5L);
}

double LidarSim::NanosecondsToSeconds(int64 Nanoseconds)
{
    return static_cast<double>(Nanoseconds) / 1000000000.0;
}

float LidarSim::SampleStandardNormal(FRandomStream& RandomStream)
{
    const float U1 = FMath::Max(RandomStream.GetFraction(), SMALL_NUMBER);
    const float U2 = RandomStream.GetFraction();
    return FMath::Sqrt(-2.0f * FMath::Loge(U1)) * FMath::Cos(2.0f * PI * U2);
}

bool LidarSim::TryConvertRingToUInt16(int32 Ring, uint16& OutRing)
{
    if (Ring < 0 || Ring > MAX_uint16)
    {
        OutRing = 0;
        return false;
    }

    OutRing = static_cast<uint16>(Ring);
    return true;
}
