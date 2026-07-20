#include "LidarSimActor.h"

#include "LidarSimFunctionLibrary.h"
#include "LidarSimModule.h"

#include "Components/ArrowComponent.h"
#include "DrawDebugHelpers.h"
#include "EngineUtils.h"
#include "Engine/World.h"
#include "HAL/PlatformTime.h"
#include "Misc/DateTime.h"

namespace
{
    int64 SaturatingAddNonNegative(int64 Value, int64 Increment)
    {
        if (Increment <= 0)
        {
            return Value;
        }
        return Value > MAX_int64 - Increment ? MAX_int64 : Value + Increment;
    }

    int64 SaturatingMultiplyNonNegative(int64 Left, int64 Right)
    {
        if (Left <= 0 || Right <= 0)
        {
            return 0;
        }
        return Left > MAX_int64 / Right ? MAX_int64 : Left * Right;
    }
}

ALidarSimActor::ALidarSimActor()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.bStartWithTickEnabled = false;
    PrimaryActorTick.TickGroup = TG_PostPhysics;

    SensorOrigin = CreateDefaultSubobject<UArrowComponent>(TEXT("SensorOrigin"));
    SetRootComponent(SensorOrigin);
    SensorOrigin->ArrowSize = 1.0f;
    SensorOrigin->ArrowColor = FColor::Cyan;
}

void ALidarSimActor::BeginPlay()
{
    Super::BeginPlay();

    InitializeTimestampAnchors();

    FString Error;
    if (!ApplyConfigurationInternal(Configuration, Error))
    {
        UE_LOG(LogLidarSim, Error, TEXT("%s cannot start: %s"), *GetName(), *Error);
        return;
    }

    UpdateParentTickPrerequisite();

    if (Configuration.bAutoStart)
    {
        StartScanning();
    }
}

void ALidarSimActor::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    StopScanning();
    if (TickPrerequisiteParent.IsValid())
    {
        RemoveTickPrerequisiteActor(TickPrerequisiteParent.Get());
        TickPrerequisiteParent.Reset();
    }
    FrameReadyNative.Clear();
    Super::EndPlay(EndPlayReason);
}

void ALidarSimActor::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);

    if (!bIsScanning || !bHasValidConfiguration || DeltaSeconds <= 0.0f)
    {
        return;
    }
    if (bIsPublishingFrame)
    {
        UE_LOG(LogLidarSim, Warning, TEXT("%s ignored reentrant Tick during frame publication."), *GetName());
        return;
    }

    UpdateParentTickPrerequisite();

    const int64 DesiredSteps = CalculateDesiredAzimuthSteps(DeltaSeconds);
    if (DesiredSteps <= 0)
    {
        return;
    }
    const int64 MaxStepsThisTick = FMath::Max(1,
        ActiveConfiguration.MaxTracesPerTick / ActiveConfiguration.NumberOfChannels);
    const int64 StepsUntilFrameBoundary = ActiveConfiguration.MeasurementsPerRotation - CurrentHorizontalIndex;
    const int64 StepsToProcess = FMath::Min3(DesiredSteps, MaxStepsThisTick, StepsUntilFrameBoundary);

    for (int64 Step = 0; Step < StepsToProcess; ++Step)
    {
        ProcessAzimuthStep(ConsumeScheduledTimestamp());
    }

    if (bIsScanning)
    {
        DropAzimuthSteps(DesiredSteps - StepsToProcess);
    }
}

void ALidarSimActor::StartScanning()
{
    if (!IsInGameThread())
    {
        UE_LOG(LogLidarSim, Error, TEXT("%s StartScanning must run on the game thread."), *GetName());
        return;
    }
    if (bIsPublishingFrame)
    {
        UE_LOG(LogLidarSim, Warning, TEXT("%s ignored reentrant StartScanning during frame publication."), *GetName());
        return;
    }

    if (bIsScanning)
    {
        return;
    }

    if (!bHasValidConfiguration)
    {
        FString Error;
        if (!ApplyConfigurationInternal(Configuration, Error))
        {
            UE_LOG(LogLidarSim, Error, TEXT("%s cannot start: %s"), *GetName(), *Error);
            return;
        }
    }

    UpdateParentTickPrerequisite();
    ResetScheduledTimestamp();
    bIsScanning = true;
    SetActorTickEnabled(true);
}

void ALidarSimActor::StopScanning()
{
    if (!IsInGameThread())
    {
        UE_LOG(LogLidarSim, Error, TEXT("%s StopScanning must run on the game thread."), *GetName());
        return;
    }

    bIsScanning = false;
    SetActorTickEnabled(false);
    DiscardWorkingFrame();
}

void ALidarSimActor::ResetScan()
{
    if (!IsInGameThread())
    {
        UE_LOG(LogLidarSim, Error, TEXT("%s ResetScan must run on the game thread."), *GetName());
        return;
    }
    if (bIsPublishingFrame)
    {
        UE_LOG(LogLidarSim, Warning, TEXT("%s ignored reentrant ResetScan during frame publication."), *GetName());
        return;
    }

    DiscardWorkingFrame();
    NextSequenceNumber = 1;
    LatestFrame = FLidarSimFrame();
    LatestWorldPoints.Reset();
    PendingSkippedFrameCount = 0;
    PendingSkippedRayCount = 0;
    TotalDroppedRayCount = 0;
    TotalSkippedFrameCount = 0;
    LastIgnoredTagRefreshPlatformSeconds = -1.0;
    ContinuousNoiseStream.Initialize(ActiveConfiguration.RandomSeed);
    ResetScheduledTimestamp();
}

bool ALidarSimActor::ApplyConfiguration(
    const FLidarSimConfiguration& NewConfiguration, FString& OutError)
{
    return ApplyConfigurationInternal(NewConfiguration, OutError);
}

bool ALidarSimActor::ApplyConfigurationInternal(
    const FLidarSimConfiguration& NewConfiguration, FString& OutError)
{
    if (!IsInGameThread())
    {
        OutError = TEXT("ApplyConfiguration must run on the game thread.");
        return false;
    }
    if (bIsPublishingFrame)
    {
        OutError = TEXT("ApplyConfiguration cannot run reentrantly during frame publication.");
        return false;
    }

    if (!NewConfiguration.IsValid(OutError))
    {
        return false;
    }

    if (PlatformAnchorSeconds <= 0.0)
    {
        InitializeTimestampAnchors();
    }

    const bool bWasScanning = bIsScanning;
    bIsScanning = false;
    Configuration = NewConfiguration;
    ActiveConfiguration = NewConfiguration;
    bHasValidConfiguration = true;
    LastIgnoredTagRefreshPlatformSeconds = -1.0;
    BuildScanPattern();
    ResetScan();
    bIsScanning = bWasScanning;
    return true;
}

FLidarSimFrame ALidarSimActor::ScanOnce()
{
    FLidarSimFrame Snapshot;
    FString Error;
    if (!TryScanOnce(Snapshot, Error))
    {
        UE_LOG(LogLidarSim, Error, TEXT("%s cannot take a snapshot: %s"), *GetName(), *Error);
    }
    return Snapshot;
}

bool ALidarSimActor::TryScanOnce(FLidarSimFrame& OutFrame, FString& OutError)
{
    OutFrame = FLidarSimFrame();
    OutError.Reset();

    if (!IsInGameThread())
    {
        OutError = TEXT("ScanOnce must run on the game thread.");
        return false;
    }
    if (bIsPublishingFrame)
    {
        OutError = TEXT("ScanOnce cannot run reentrantly during frame publication.");
        return false;
    }

    if (!bHasValidConfiguration)
    {
        if (!ApplyConfigurationInternal(Configuration, OutError))
        {
            return false;
        }
    }

    const int64 RaysPerFrame = static_cast<int64>(ActiveConfiguration.NumberOfChannels)
        * ActiveConfiguration.MeasurementsPerRotation;
    if (RaysPerFrame > ActiveConfiguration.MaxSynchronousSnapshotRays)
    {
        OutError = FString::Printf(
            TEXT("Snapshot requires %lld rays, exceeding MaxSynchronousSnapshotRays=%d."),
            RaysPerFrame,
            ActiveConfiguration.MaxSynchronousSnapshotRays);
        return false;
    }

    RefreshIgnoredActors(true);

    FLidarSimFrame Snapshot;
    Snapshot.FrameId = ActiveConfiguration.FrameId.IsNone() ? GetFName() : ActiveConfiguration.FrameId;
    Snapshot.SequenceNumber = NextSequenceNumber;
    NextSequenceNumber = SaturatingAddNonNegative(NextSequenceNumber, 1);
    Snapshot.FrameStartTimestampNanoseconds = GetCurrentTimestampNanoseconds();
    Snapshot.FrameEndTimestampNanoseconds = Snapshot.FrameStartTimestampNanoseconds;
    Snapshot.ClockDomain = ActiveConfiguration.TimestampSource;
    Snapshot.SensorTransformAtStart = GetActorTransform();
    Snapshot.SensorTransformAtEnd = Snapshot.SensorTransformAtStart;
    Snapshot.bIntensityValid = false;
    Snapshot.bStaticSnapshot = true;

    Snapshot.Points.Reserve(static_cast<int32>(FMath::Min<int64>(RaysPerFrame, 1000000)));
    TArray<FVector> SnapshotWorldPoints;
    SnapshotWorldPoints.Reserve(static_cast<int32>(FMath::Min<int64>(RaysPerFrame, 1000000)));

    FRandomStream SnapshotNoiseStream(ActiveConfiguration.RandomSeed ^ static_cast<int32>(Snapshot.SequenceNumber));
    for (int32 HorizontalIndex = 0; HorizontalIndex < HorizontalAngles.Num(); ++HorizontalIndex)
    {
        for (int32 Ring = 0; Ring < VerticalAngles.Num(); ++Ring)
        {
            TraceRay(Snapshot, HorizontalIndex, Ring, Snapshot.SensorTransformAtStart, 0,
                SnapshotNoiseStream, ActiveConfiguration.bDrawDebugPoints, SnapshotWorldPoints);
        }
    }

    PublishFrame(MoveTemp(Snapshot), MoveTemp(SnapshotWorldPoints));
    OutFrame = LatestFrame;
    return true;
}

bool ALidarSimActor::GetLatestFrame(FLidarSimFrame& OutFrame) const
{
    OutFrame = LatestFrame;
    return LatestFrame.SequenceNumber > 0;
}

void ALidarSimActor::GetLatestWorldPoints(TArray<FVector>& OutWorldPoints) const
{
    OutWorldPoints = LatestWorldPoints;
}

void ALidarSimActor::BuildScanPattern()
{
    LidarSim::BuildHorizontalAngles(ActiveConfiguration, HorizontalAngles);
    LidarSim::BuildVerticalAngles(ActiveConfiguration, VerticalAngles);
    NanosecondsPerAzimuthStep = 1000000000.0
        / (static_cast<double>(ActiveConfiguration.RotationsPerSecond)
            * ActiveConfiguration.MeasurementsPerRotation);
}

void ALidarSimActor::DiscardWorkingFrame()
{
    CurrentHorizontalIndex = 0;
    FractionalAzimuthSteps = 0.0;
    bFrameInProgress = false;
    WorkingFrame = FLidarSimFrame();
    WorkingWorldPoints.Reset();
    PendingSkippedFrameCount = 0;
    PendingSkippedRayCount = 0;
}

int64 ALidarSimActor::CalculateDesiredAzimuthSteps(float DeltaSeconds)
{
    const double NewlyScheduledSteps = static_cast<double>(DeltaSeconds)
        * ActiveConfiguration.RotationsPerSecond
        * ActiveConfiguration.MeasurementsPerRotation;
    const double TotalScheduledSteps = FractionalAzimuthSteps + NewlyScheduledSteps;

    if (!FMath::IsFinite(TotalScheduledSteps) || TotalScheduledSteps >= static_cast<double>(MAX_int64))
    {
        FractionalAzimuthSteps = 0.0;
        return MAX_int64;
    }

    const int64 WholeSteps = static_cast<int64>(FMath::FloorToDouble(TotalScheduledSteps));
    FractionalAzimuthSteps = TotalScheduledSteps - static_cast<double>(WholeSteps);
    return WholeSteps;
}

void ALidarSimActor::InitializeTimestampAnchors()
{
    const FDateTime Now = FDateTime::UtcNow();
    const int64 WholeSeconds = Now.ToUnixTimestamp();
    const int64 FractionalTicks = Now.GetTicks() % ETimespan::TicksPerSecond;
    UnixEpochAnchorNanoseconds = WholeSeconds * 1000000000LL + FractionalTicks * 100LL;
    PlatformAnchorSeconds = FPlatformTime::Seconds();
}

int64 ALidarSimActor::GetCurrentTimestampNanoseconds() const
{
    if (ActiveConfiguration.TimestampSource == ELidarSimClockDomain::SimulationTime)
    {
        const UWorld* World = GetWorld();
        return LidarSim::SecondsToNanoseconds(World ? World->GetTimeSeconds() : 0.0);
    }

    const double ElapsedSeconds = FPlatformTime::Seconds() - PlatformAnchorSeconds;
    return UnixEpochAnchorNanoseconds + LidarSim::SecondsToNanoseconds(ElapsedSeconds);
}

void ALidarSimActor::ResetScheduledTimestamp()
{
    NextScheduledTimestampNanoseconds = GetCurrentTimestampNanoseconds();
    ScheduledTimestampFractionNanoseconds = 0.0;
}

int64 ALidarSimActor::ConsumeScheduledTimestamp()
{
    const int64 Result = NextScheduledTimestampNanoseconds;
    AdvanceScheduledTimestamps(1);
    return Result;
}

void ALidarSimActor::AdvanceScheduledTimestamps(int64 StepCount)
{
    if (StepCount <= 0 || NextScheduledTimestampNanoseconds == MAX_int64)
    {
        return;
    }

    const long double TotalNanoseconds = static_cast<long double>(ScheduledTimestampFractionNanoseconds)
        + static_cast<long double>(NanosecondsPerAzimuthStep) * static_cast<long double>(StepCount);
    if (!FMath::IsFinite(static_cast<double>(TotalNanoseconds)))
    {
        NextScheduledTimestampNanoseconds = MAX_int64;
        ScheduledTimestampFractionNanoseconds = 0.0;
        return;
    }

    const long double WholeNanoseconds = FMath::FloorToDouble(static_cast<double>(TotalNanoseconds));
    const long double AvailableNanoseconds = static_cast<long double>(MAX_int64 - NextScheduledTimestampNanoseconds);
    if (WholeNanoseconds >= AvailableNanoseconds)
    {
        NextScheduledTimestampNanoseconds = MAX_int64;
        ScheduledTimestampFractionNanoseconds = 0.0;
        return;
    }

    const int64 WholeNanosecondsInt64 = static_cast<int64>(WholeNanoseconds);
    NextScheduledTimestampNanoseconds += WholeNanosecondsInt64;
    ScheduledTimestampFractionNanoseconds = static_cast<double>(
        TotalNanoseconds - static_cast<long double>(WholeNanosecondsInt64));
}

void ALidarSimActor::BeginWorkingFrame(int64 StepTimestampNanoseconds)
{
    WorkingFrame = FLidarSimFrame();
    WorkingFrame.FrameId = ActiveConfiguration.FrameId.IsNone() ? GetFName() : ActiveConfiguration.FrameId;
    WorkingFrame.FrameStartTimestampNanoseconds = StepTimestampNanoseconds;
    WorkingFrame.FrameEndTimestampNanoseconds = StepTimestampNanoseconds;
    WorkingFrame.ClockDomain = ActiveConfiguration.TimestampSource;
    WorkingFrame.SensorTransformAtStart = GetActorTransform();
    WorkingFrame.SensorTransformAtEnd = WorkingFrame.SensorTransformAtStart;
    WorkingFrame.bIntensityValid = false;
    WorkingFrame.bStaticSnapshot = false;
    WorkingFrame.SkippedFrameCount = PendingSkippedFrameCount;
    WorkingFrame.SkippedRayCount = PendingSkippedRayCount;
    PendingSkippedFrameCount = 0;
    PendingSkippedRayCount = 0;

    const int64 RaysPerFrame = static_cast<int64>(ActiveConfiguration.NumberOfChannels)
        * ActiveConfiguration.MeasurementsPerRotation;
    WorkingFrame.Points.Reserve(static_cast<int32>(FMath::Min<int64>(RaysPerFrame, 1000000)));
    WorkingWorldPoints.Reset(static_cast<int32>(FMath::Min<int64>(RaysPerFrame, 1000000)));

    RefreshIgnoredActors(false);
    bFrameInProgress = true;
}

void ALidarSimActor::ProcessAzimuthStep(int64 StepTimestampNanoseconds)
{
    if (!bFrameInProgress)
    {
        BeginWorkingFrame(StepTimestampNanoseconds);
    }

    const FTransform AcquisitionTransform = GetActorTransform();
    const int64 PointOffsetNanoseconds = FMath::Max<int64>(0,
        StepTimestampNanoseconds - WorkingFrame.FrameStartTimestampNanoseconds);

    for (int32 Ring = 0; Ring < VerticalAngles.Num(); ++Ring)
    {
        TraceRay(WorkingFrame, CurrentHorizontalIndex, Ring, AcquisitionTransform,
            PointOffsetNanoseconds, ContinuousNoiseStream, ActiveConfiguration.bDrawDebugPoints,
            WorkingWorldPoints);
    }

    ++CurrentHorizontalIndex;
    if (CurrentHorizontalIndex >= HorizontalAngles.Num())
    {
        CurrentHorizontalIndex = 0;
        CompleteWorkingFrame();
    }
}

void ALidarSimActor::DropAzimuthSteps(int64 StepCount)
{
    if (StepCount <= 0)
    {
        return;
    }

    const int64 Channels = ActiveConfiguration.NumberOfChannels;
    const int64 MeasurementsPerRotation = ActiveConfiguration.MeasurementsPerRotation;
    const int64 RaysPerFrame = Channels * MeasurementsPerRotation;
    int64 RemainingSteps = StepCount;
    if (bFrameInProgress || CurrentHorizontalIndex > 0)
    {
        if (!bFrameInProgress)
        {
            BeginWorkingFrame(NextScheduledTimestampNanoseconds);
        }

        const int64 StepsToBoundary = MeasurementsPerRotation - CurrentHorizontalIndex;
        const int64 StepsInCurrentFrame = FMath::Min(RemainingSteps, StepsToBoundary);
        const int32 RaysInCurrentFrame = static_cast<int32>(StepsInCurrentFrame * Channels);
        TotalDroppedRayCount = SaturatingAddNonNegative(TotalDroppedRayCount, RaysInCurrentFrame);
        WorkingFrame.ScheduledRayCount += RaysInCurrentFrame;
        WorkingFrame.DroppedRayCount += RaysInCurrentFrame;
        CurrentHorizontalIndex += static_cast<int32>(StepsInCurrentFrame);
        AdvanceScheduledTimestamps(StepsInCurrentFrame);
        RemainingSteps -= StepsInCurrentFrame;

        if (CurrentHorizontalIndex >= MeasurementsPerRotation)
        {
            CurrentHorizontalIndex = 0;
            CompleteWorkingFrame();
            if (!bIsScanning)
            {
                return;
            }
        }
    }

    const int64 FullySkippedFrames = RemainingSteps / MeasurementsPerRotation;
    if (FullySkippedFrames > 0)
    {
        const int64 FullySkippedSteps = FullySkippedFrames * MeasurementsPerRotation;
        const int64 FullySkippedRays = SaturatingMultiplyNonNegative(FullySkippedFrames, RaysPerFrame);
        PendingSkippedFrameCount = SaturatingAddNonNegative(PendingSkippedFrameCount, FullySkippedFrames);
        PendingSkippedRayCount = SaturatingAddNonNegative(PendingSkippedRayCount, FullySkippedRays);
        TotalDroppedRayCount = SaturatingAddNonNegative(TotalDroppedRayCount, FullySkippedRays);
        TotalSkippedFrameCount = SaturatingAddNonNegative(TotalSkippedFrameCount, FullySkippedFrames);
        NextSequenceNumber = SaturatingAddNonNegative(NextSequenceNumber, FullySkippedFrames);
        AdvanceScheduledTimestamps(FullySkippedSteps);
        RemainingSteps -= FullySkippedSteps;
    }

    if (RemainingSteps > 0)
    {
        BeginWorkingFrame(NextScheduledTimestampNanoseconds);
        const int32 DroppedRays = static_cast<int32>(RemainingSteps * Channels);
        TotalDroppedRayCount = SaturatingAddNonNegative(TotalDroppedRayCount, DroppedRays);
        WorkingFrame.ScheduledRayCount += DroppedRays;
        WorkingFrame.DroppedRayCount += DroppedRays;
        CurrentHorizontalIndex = static_cast<int32>(RemainingSteps);
        AdvanceScheduledTimestamps(RemainingSteps);
    }
}

void ALidarSimActor::CompleteWorkingFrame()
{
    if (!bFrameInProgress)
    {
        return;
    }

    WorkingFrame.FrameEndTimestampNanoseconds = NextScheduledTimestampNanoseconds;
    WorkingFrame.SensorTransformAtEnd = GetActorTransform();
    WorkingFrame.SequenceNumber = NextSequenceNumber;
    NextSequenceNumber = SaturatingAddNonNegative(NextSequenceNumber, 1);
    bFrameInProgress = false;
    PublishFrame(MoveTemp(WorkingFrame), MoveTemp(WorkingWorldPoints));
    WorkingFrame = FLidarSimFrame();
    WorkingWorldPoints.Reset();
}

bool ALidarSimActor::TraceRay(
    FLidarSimFrame& TargetFrame,
    int32 HorizontalIndex,
    int32 Ring,
    const FTransform& AcquisitionTransform,
    int64 TimeOffsetNanoseconds,
    FRandomStream& NoiseStream,
    bool bDrawDebug,
    TArray<FVector>& TargetWorldPoints)
{
    ++TargetFrame.ScheduledRayCount;
    ++TargetFrame.EmittedRayCount;

    if (!HorizontalAngles.IsValidIndex(HorizontalIndex) || !VerticalAngles.IsValidIndex(Ring) || !GetWorld())
    {
        ++TargetFrame.MissedRayCount;
        return false;
    }

    const float AzimuthDegrees = HorizontalAngles[HorizontalIndex];
    const float ElevationDegrees = VerticalAngles[Ring];
    const float AzimuthRadians = FMath::DegreesToRadians(AzimuthDegrees);
    const float ElevationRadians = FMath::DegreesToRadians(ElevationDegrees);

    float SinAzimuth = 0.0f;
    float CosAzimuth = 1.0f;
    float SinElevation = 0.0f;
    float CosElevation = 1.0f;
    FMath::SinCos(&SinAzimuth, &CosAzimuth, AzimuthRadians);
    FMath::SinCos(&SinElevation, &CosElevation, ElevationRadians);

    const FVector RosLocalDirection(
        CosElevation * CosAzimuth,
        CosElevation * SinAzimuth,
        SinElevation);
    const FVector UnrealLocalDirection(RosLocalDirection.X, -RosLocalDirection.Y, RosLocalDirection.Z);
    const FVector WorldDirection = AcquisitionTransform.TransformVectorNoScale(UnrealLocalDirection).GetSafeNormal();
    const FVector TraceStart = AcquisitionTransform.GetLocation();
    const FVector TraceEnd = TraceStart + WorldDirection * ActiveConfiguration.RangeMeters * 100.0f;

    FCollisionQueryParams QueryParams(SCENE_QUERY_STAT(LidarSimTrace), ActiveConfiguration.bTraceComplex);
    QueryParams.bReturnPhysicalMaterial = false;
    for (const TWeakObjectPtr<AActor>& IgnoredActor : CachedIgnoredActors)
    {
        if (IgnoredActor.IsValid())
        {
            QueryParams.AddIgnoredActor(IgnoredActor.Get());
        }
    }

    FHitResult Hit;
    const bool bHit = GetWorld()->LineTraceSingleByChannel(
        Hit, TraceStart, TraceEnd, ActiveConfiguration.TraceChannel, QueryParams);
    if (!bHit)
    {
        ++TargetFrame.MissedRayCount;
        return false;
    }

    const float DistanceMeters = ApplyRangeNoise(Hit.Distance * 0.01f, NoiseStream);
    const FVector PointWorld = TraceStart + WorldDirection * DistanceMeters * 100.0f;
    const FVector PointUnrealLocalCentimeters = AcquisitionTransform.InverseTransformPositionNoScale(PointWorld);

    FLidarSimPoint Point;
    Point.PositionMeters = ULidarSimFunctionLibrary::UnrealLocalCentimetersToRosMeters(
        PointUnrealLocalCentimeters);
    Point.Intensity = 0.0f;
    Point.Ring = Ring;
    Point.TimeOffsetNanoseconds = FMath::Max<int64>(0, TimeOffsetNanoseconds);
    Point.DistanceMeters = DistanceMeters;
    Point.AzimuthDegrees = AzimuthDegrees;
    Point.ElevationDegrees = ElevationDegrees;
    Point.HitActorName = Hit.GetActor() ? Hit.GetActor()->GetFName() : NAME_None;
    TargetFrame.Points.Add(MoveTemp(Point));
    TargetWorldPoints.Add(PointWorld);

    if (bDrawDebug)
    {
        DrawDebugPoint(GetWorld(), PointWorld, ActiveConfiguration.DebugPointSize, FColor::Green,
            false, ActiveConfiguration.DebugPointLifetime);
    }

    return true;
}

void ALidarSimActor::RefreshIgnoredActors(bool bForceTagRefresh)
{
    const double NowSeconds = FPlatformTime::Seconds();
    const bool bRefreshTaggedActors = bForceTagRefresh
        || LastIgnoredTagRefreshPlatformSeconds < 0.0
        || ActiveConfiguration.IgnoredTagRefreshIntervalSeconds <= 0.0f
        || NowSeconds - LastIgnoredTagRefreshPlatformSeconds
            >= ActiveConfiguration.IgnoredTagRefreshIntervalSeconds;

    if (bRefreshTaggedActors)
    {
        CachedTaggedIgnoredActors.Reset();
        LastIgnoredTagRefreshPlatformSeconds = NowSeconds;

        if (GetWorld() && !ActiveConfiguration.IgnoredActorTags.IsEmpty())
        {
            for (TActorIterator<AActor> ActorIterator(GetWorld()); ActorIterator; ++ActorIterator)
            {
                AActor* Candidate = *ActorIterator;
                if (!IsValid(Candidate))
                {
                    continue;
                }

                for (const FName Tag : ActiveConfiguration.IgnoredActorTags)
                {
                    if (!Tag.IsNone() && Candidate->ActorHasTag(Tag))
                    {
                        CachedTaggedIgnoredActors.Add(Candidate);
                        break;
                    }
                }
            }
        }
    }

    CachedIgnoredActors.Reset();

    auto AddUniqueActor = [this](AActor* Actor)
    {
        if (IsValid(Actor) && !CachedIgnoredActors.Contains(Actor))
        {
            CachedIgnoredActors.Add(Actor);
        }
    };

    AddUniqueActor(this);
    AddUniqueActor(GetOwner());
    for (AActor* Parent = GetAttachParentActor(); Parent; Parent = Parent->GetAttachParentActor())
    {
        AddUniqueActor(Parent);
    }

    for (const TWeakObjectPtr<AActor>& TaggedActor : CachedTaggedIgnoredActors)
    {
        if (TaggedActor.IsValid())
        {
            AddUniqueActor(TaggedActor.Get());
        }
    }
}

void ALidarSimActor::UpdateParentTickPrerequisite()
{
    AActor* NewParent = GetAttachParentActor();
    AActor* PreviousParent = TickPrerequisiteParent.Get();
    if (NewParent == PreviousParent)
    {
        return;
    }

    if (PreviousParent)
    {
        RemoveTickPrerequisiteActor(PreviousParent);
    }
    if (NewParent && NewParent != this)
    {
        AddTickPrerequisiteActor(NewParent);
        TickPrerequisiteParent = NewParent;
    }
    else
    {
        TickPrerequisiteParent.Reset();
    }
}

float ALidarSimActor::ApplyRangeNoise(float DistanceMeters, FRandomStream& NoiseStream) const
{
    if (!ActiveConfiguration.bEnableRangeNoise || ActiveConfiguration.MinNoiseStandardDeviationMeters <= 0.0f)
    {
        return DistanceMeters;
    }

    const float DistanceRatio = FMath::Clamp(DistanceMeters / ActiveConfiguration.RangeMeters, 0.0f, 1.0f);
    const float StandardDeviation = FMath::Max(0.0f,
        ActiveConfiguration.MinNoiseStandardDeviationMeters
        * (1.0f + DistanceRatio * (ActiveConfiguration.NoiseDistanceScale - 1.0f)));
    const float NoisyDistance = DistanceMeters + LidarSim::SampleStandardNormal(NoiseStream) * StandardDeviation;
    return FMath::Clamp(NoisyDistance, 0.0f, ActiveConfiguration.RangeMeters);
}

void ALidarSimActor::PublishFrame(
    FLidarSimFrame&& CompletedFrame,
    TArray<FVector>&& CompletedWorldPoints)
{
    check(IsInGameThread());
    if (bIsPublishingFrame)
    {
        UE_LOG(LogLidarSim, Error, TEXT("%s rejected nested frame publication."), *GetName());
        return;
    }

    TGuardValue<bool> PublishingGuard(bIsPublishingFrame, true);
    LatestFrame = MoveTemp(CompletedFrame);
    LatestWorldPoints = MoveTemp(CompletedWorldPoints);
    const int64 PublishedSequenceNumber = LatestFrame.SequenceNumber;
    FrameReadyNative.Broadcast(this, LatestFrame);
    OnFrameReady.Broadcast(this, PublishedSequenceNumber);
}
