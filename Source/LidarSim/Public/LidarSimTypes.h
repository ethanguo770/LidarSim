#pragma once

#include "CoreMinimal.h"
#include "Engine/EngineTypes.h"
#include "LidarSimTypes.generated.h"

UENUM(BlueprintType)
enum class ELidarSimClockDomain : uint8
{
    UnixEpoch UMETA(DisplayName = "Unix Epoch"),
    SimulationTime UMETA(DisplayName = "Simulation Time")
};

USTRUCT(BlueprintType)
struct LIDARSIM_API FLidarSimConfiguration
{
    GENERATED_BODY()

    FLidarSimConfiguration();

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Identity")
    FName FrameId = TEXT("lidar");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Scan", meta = (ClampMin = "1", ClampMax = "65536", UIMin = "1", UIMax = "256"))
    int32 NumberOfChannels = 16;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Scan", meta = (ClampMin = "2", ClampMax = "1000000", UIMin = "2", UIMax = "4096"))
    int32 MeasurementsPerRotation = 512;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Scan", meta = (ClampMin = "0.001", UIMin = "0.1", UIMax = "20.0"))
    float RotationsPerSecond = 10.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Scan", meta = (ClampMin = "0.001", Units = "m"))
    float RangeMeters = 100.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Scan", meta = (Units = "deg"))
    float HorizontalFOVStartDegrees = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Scan", meta = (Units = "deg"))
    float HorizontalFOVEndDegrees = 360.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Scan", meta = (ClampMin = "-90.0", ClampMax = "90.0", Units = "deg"))
    float VerticalFOVUpperDegrees = -15.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Scan", meta = (ClampMin = "-90.0", ClampMax = "90.0", Units = "deg"))
    float VerticalFOVLowerDegrees = -45.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision")
    TEnumAsByte<ECollisionChannel> TraceChannel = ECC_Visibility;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision")
    bool bTraceComplex = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision")
    TArray<FName> IgnoredActorTags;

    /** Zero refreshes ignored tags every scan; larger values amortize the world search. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Collision", meta = (ClampMin = "0.0", Units = "s"))
    float IgnoredTagRefreshIntervalSeconds = 1.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise")
    bool bEnableRangeNoise = false;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise", meta = (ClampMin = "0.0", Units = "m"))
    float MinNoiseStandardDeviationMeters = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise", meta = (ClampMin = "0.0"))
    float NoiseDistanceScale = 1.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Noise")
    int32 RandomSeed = 1337;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Performance", meta = (ClampMin = "1", ClampMax = "100000", UIMin = "16", UIMax = "10000"))
    int32 MaxTracesPerTick = 5000;

    /** Hard safety budget for one configured FOV frame. Absolute maximum is 1,000,000 rays. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Performance", meta = (ClampMin = "1", ClampMax = "1000000"))
    int32 MaxRaysPerFrame = 1000000;

    /** ScanOnce is rejected when a frame exceeds this synchronous game-thread budget. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Performance", meta = (ClampMin = "1", ClampMax = "100000"))
    int32 MaxSynchronousSnapshotRays = 100000;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Timing")
    ELidarSimClockDomain TimestampSource = ELidarSimClockDomain::UnixEpoch;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lifecycle")
    bool bAutoStart = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Debug")
    bool bDrawDebugPoints = false;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Debug", meta = (ClampMin = "0.0", Units = "cm"))
    float DebugPointSize = 5.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Debug", meta = (ClampMin = "0.0", Units = "s"))
    float DebugPointLifetime = 0.1f;

    bool IsValid(FString& OutError) const;
};

USTRUCT(BlueprintType)
struct LIDARSIM_API FLidarSimPoint
{
    GENERATED_BODY()

    /** Sensor-local ROS FLU position in metres: +X forward, +Y left, +Z up. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Point")
    FVector PositionMeters = FVector::ZeroVector;

    /** Reserved response-code field. It is explicitly zero and not physically modelled in v1. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Point")
    float Intensity = 0.0f;

    /** Zero-based laser channel. Exposed as int32 for Blueprints; semantic domain is uint16. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Point")
    int32 Ring = 0;

    /** Non-negative acquisition offset relative to the frame start timestamp, in nanoseconds. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Point")
    int64 TimeOffsetNanoseconds = 0;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Point")
    float DistanceMeters = 0.0f;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Point")
    float AzimuthDegrees = 0.0f;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Point")
    float ElevationDegrees = 0.0f;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Point")
    FName HitActorName = NAME_None;
};

USTRUCT(BlueprintType)
struct LIDARSIM_API FLidarSimFrame
{
    GENERATED_BODY()

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    FName FrameId = NAME_None;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    int64 SequenceNumber = 0;

    /** Timestamp of the first scheduled sample in this scan. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    int64 FrameStartTimestampNanoseconds = 0;

    /** Timestamp immediately after the final scheduled sample in this scan. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    int64 FrameEndTimestampNanoseconds = 0;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    ELidarSimClockDomain ClockDomain = ELidarSimClockDomain::UnixEpoch;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    FTransform SensorTransformAtStart = FTransform::Identity;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    FTransform SensorTransformAtEnd = FTransform::Identity;

    /** Valid returns only, ordered by scheduled azimuth sample and then ring. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    TArray<FLidarSimPoint> Points;

    /** All scheduled rays represented by this frame. Scheduled = Emitted + Dropped. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    int32 ScheduledRayCount = 0;

    /** Rays that reached the line-trace path. Emitted = valid returns + Missed. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    int32 EmittedRayCount = 0;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    int32 MissedRayCount = 0;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    int32 DroppedRayCount = 0;

    /** Complete FOV frames skipped in O(1) before this frame because the tick workload was overloaded. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    int64 SkippedFrameCount = 0;

    /** Rays belonging to SkippedFrameCount. They are not included in this frame's per-frame counters. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    int64 SkippedRayCount = 0;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    bool bIntensityValid = false;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Frame")
    bool bStaticSnapshot = false;
};

namespace LidarSim
{
    LIDARSIM_API void BuildHorizontalAngles(const FLidarSimConfiguration& Configuration, TArray<float>& OutAngles);
    LIDARSIM_API void BuildVerticalAngles(const FLidarSimConfiguration& Configuration, TArray<float>& OutAngles);
    LIDARSIM_API int64 SecondsToNanoseconds(double Seconds);
    LIDARSIM_API double NanosecondsToSeconds(int64 Nanoseconds);
    LIDARSIM_API float SampleStandardNormal(FRandomStream& RandomStream);
    LIDARSIM_API bool TryConvertRingToUInt16(int32 Ring, uint16& OutRing);
}
