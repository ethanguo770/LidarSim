#if WITH_DEV_AUTOMATION_TESTS

#include "LidarSimActor.h"
#include "LidarSimFunctionLibrary.h"
#include "LidarSimTypes.h"

#include "Components/BoxComponent.h"
#include "Components/ChildActorComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Misc/AutomationTest.h"
#include "UObject/UObjectGlobals.h"

namespace LidarSimTests
{
    constexpr EAutomationTestFlags TestFlags = EAutomationTestFlags::EditorContext
        | EAutomationTestFlags::ProductFilter;

    bool IsNearlyEqual(const FVector& Actual, const FVector& Expected, double Tolerance = KINDA_SMALL_NUMBER)
    {
        return Actual.Equals(Expected, Tolerance);
    }

    class FScopedTestWorld
    {
    public:
        FScopedTestWorld()
        {
            FWorldContext& WorldContext = GEngine->CreateNewWorldContext(EWorldType::Game);
            UWorld::InitializationValues InitializationValues;
            InitializationValues
                .AllowAudioPlayback(false)
                .RequiresHitProxies(false)
                .CreatePhysicsScene(true)
                .CreateNavigation(false)
                .CreateAISystem(false)
                .ShouldSimulatePhysics(false)
                .EnableTraceCollision(true)
                .CreateFXSystem(false)
                .CreateWorldPartition(false);

            const FName WorldName = MakeUniqueObjectName(
                nullptr,
                UWorld::StaticClass(),
                TEXT("LidarSimAutomationWorld"),
                EUniqueObjectNameOptions::GloballyUnique);
            World = UWorld::CreateWorld(
                EWorldType::Game,
                false,
                WorldName,
                GetTransientPackage(),
                true,
                ERHIFeatureLevel::Num,
                &InitializationValues);
            check(World);
            WorldContext.SetCurrentWorld(World);
            World->InitializeActorsForPlay(FURL());
        }

        ~FScopedTestWorld()
        {
            if (World)
            {
                if (World->AreActorsInitialized())
                {
                    for (AActor* Actor : FActorRange(World))
                    {
                        if (Actor)
                        {
                            Actor->RouteEndPlay(EEndPlayReason::LevelTransition);
                        }
                    }
                }
                GEngine->ShutdownWorldNetDriver(World);
                World->DestroyWorld(true);
                World->SetPhysicsScene(nullptr);
                GEngine->DestroyWorldContext(World);
                World->RemoveFromRoot();
            }
        }

        UWorld* Get() const { return World; }

    private:
        UWorld* World = nullptr;
    };

    AActor* SpawnBox(UWorld& World, const FVector& Location, const FVector& Extent, FName Tag = NAME_None)
    {
        AActor* Actor = World.SpawnActor<AActor>();
        UBoxComponent* Box = NewObject<UBoxComponent>(Actor, TEXT("CollisionBox"));
        Actor->AddInstanceComponent(Box);
        Actor->SetRootComponent(Box);
        Box->SetMobility(EComponentMobility::Movable);
        Box->InitBoxExtent(Extent);
        Box->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
        Box->SetCollisionObjectType(ECC_WorldStatic);
        Box->SetCollisionResponseToAllChannels(ECR_Ignore);
        Box->SetCollisionResponseToChannel(ECC_Visibility, ECR_Block);
        Box->RegisterComponent();
        Actor->SetActorLocation(Location, false, nullptr, ETeleportType::TeleportPhysics);
        if (!Tag.IsNone())
        {
            Actor->Tags.Add(Tag);
        }
        return Actor;
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FLidarSimPatternTest,
    "LidarSim.Unit.ScanPatternAndValidation",
    LidarSimTests::TestFlags)

bool FLidarSimPatternTest::RunTest(const FString& Parameters)
{
    FLidarSimConfiguration Configuration;
    Configuration.NumberOfChannels = 4;
    Configuration.MeasurementsPerRotation = 4;
    Configuration.HorizontalFOVStartDegrees = 0.0f;
    Configuration.HorizontalFOVEndDegrees = 360.0f;
    Configuration.VerticalFOVUpperDegrees = 15.0f;
    Configuration.VerticalFOVLowerDegrees = -15.0f;
    Configuration.MaxTracesPerTick = 4;

    FString Error;
    TestTrue(TEXT("Reference configuration is valid"), Configuration.IsValid(Error));

    TArray<float> HorizontalAngles;
    LidarSim::BuildHorizontalAngles(Configuration, HorizontalAngles);
    TestEqual(TEXT("Horizontal sample count"), HorizontalAngles.Num(), 4);
    TestEqual(TEXT("First horizontal angle"), HorizontalAngles[0], 0.0f);
    TestEqual(TEXT("Second horizontal angle"), HorizontalAngles[1], 90.0f);
    TestEqual(TEXT("Last horizontal angle is half-open, not 360 degrees"), HorizontalAngles[3], 270.0f);

    TArray<float> VerticalAngles;
    LidarSim::BuildVerticalAngles(Configuration, VerticalAngles);
    TestEqual(TEXT("Vertical sample count"), VerticalAngles.Num(), 4);
    TestTrue(TEXT("Ring zero is the upper channel"), FMath::IsNearlyEqual(VerticalAngles[0], 15.0f));
    TestTrue(TEXT("Ring one angle"), FMath::IsNearlyEqual(VerticalAngles[1], 5.0f));
    TestTrue(TEXT("Ring two angle"), FMath::IsNearlyEqual(VerticalAngles[2], -5.0f));
    TestTrue(TEXT("Last ring is the lower channel"), FMath::IsNearlyEqual(VerticalAngles[3], -15.0f));

    uint16 ConvertedRing = 0;
    TestTrue(TEXT("Maximum ring value is representable"), LidarSim::TryConvertRingToUInt16(65535, ConvertedRing));
    TestEqual(TEXT("Converted maximum ring"), static_cast<int32>(ConvertedRing), 65535);
    TestFalse(TEXT("Negative ring is rejected"), LidarSim::TryConvertRingToUInt16(-1, ConvertedRing));
    TestFalse(TEXT("Ring above uint16 is rejected"), LidarSim::TryConvertRingToUInt16(65536, ConvertedRing));

    const FLidarSimConfiguration PreviousValidConfiguration = Configuration;
    Configuration.NumberOfChannels = 65537;
    TestFalse(TEXT("Channel count outside uint16 ring domain is rejected"), Configuration.IsValid(Error));
    Configuration = PreviousValidConfiguration;
    Configuration.MaxTracesPerTick = 3;
    TestFalse(TEXT("Per-tick budget must fit a complete azimuth sample"), Configuration.IsValid(Error));
    Configuration.MaxTracesPerTick = 100001;
    TestFalse(TEXT("Per-tick trace work has an absolute safety bound"), Configuration.IsValid(Error));

    Configuration = PreviousValidConfiguration;
    Configuration.MaxRaysPerFrame = 15;
    Configuration.MaxSynchronousSnapshotRays = 15;
    TestFalse(TEXT("Configured frame budget rejects an oversized scan"), Configuration.IsValid(Error));
    Configuration.MaxRaysPerFrame = 16;
    Configuration.MaxSynchronousSnapshotRays = 0;
    TestFalse(TEXT("Synchronous snapshot budget must be positive"), Configuration.IsValid(Error));
    Configuration.MaxSynchronousSnapshotRays = 16;
    Configuration.RotationsPerSecond = 1001.0f;
    TestFalse(TEXT("Unsafe rotation rates are rejected"), Configuration.IsValid(Error));
    Configuration.RotationsPerSecond = 1.0f;
    Configuration.RangeMeters = 1000001.0f;
    TestFalse(TEXT("Ranges that can destabilize world traces are rejected"), Configuration.IsValid(Error));
    Configuration.RangeMeters = 100.0f;
    Configuration.IgnoredTagRefreshIntervalSeconds = -1.0f;
    TestFalse(TEXT("Ignored tag refresh interval must be non-negative"), Configuration.IsValid(Error));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FLidarSimConversionAndTimingTest,
    "LidarSim.Unit.CoordinatesTimingAndNoise",
    LidarSimTests::TestFlags)

bool FLidarSimConversionAndTimingTest::RunTest(const FString& Parameters)
{
    const FVector UnrealCentimeters(100.0, 200.0, 300.0);
    const FVector RosMeters = ULidarSimFunctionLibrary::UnrealLocalCentimetersToRosMeters(UnrealCentimeters);
    TestTrue(TEXT("UE centimeters convert to ROS FLU meters"),
        LidarSimTests::IsNearlyEqual(RosMeters, FVector(1.0, -2.0, 3.0)));
    TestTrue(TEXT("ROS conversion round trips"), LidarSimTests::IsNearlyEqual(
        ULidarSimFunctionLibrary::RosMetersToUnrealLocalCentimeters(RosMeters), UnrealCentimeters));

    const FVector HesaiMeters = ULidarSimFunctionLibrary::RosMetersToHesaiNativeMeters(RosMeters);
    TestTrue(TEXT("ROS FLU converts to documented HESAI native axes"),
        LidarSimTests::IsNearlyEqual(HesaiMeters, FVector(2.0, 1.0, 3.0)));
    TestTrue(TEXT("HESAI mapping round trips"), LidarSimTests::IsNearlyEqual(
        ULidarSimFunctionLibrary::HesaiNativeMetersToRosMeters(HesaiMeters), RosMeters));

    TestEqual(TEXT("Seconds convert to rounded nanoseconds"), LidarSim::SecondsToNanoseconds(1.25), 1250000000LL);
    TestTrue(TEXT("Nanoseconds convert to seconds"),
        FMath::IsNearlyEqual(LidarSim::NanosecondsToSeconds(1250000000LL), 1.25));

    FLidarSimFrame Frame;
    Frame.FrameStartTimestampNanoseconds = 1000000000LL;
    FLidarSimPoint Point;
    Point.TimeOffsetNanoseconds = 25000000LL;
    TestTrue(TEXT("Point timestamp is frame start plus offset"), FMath::IsNearlyEqual(
        ULidarSimFunctionLibrary::GetPointTimestampSeconds(Frame, Point), 1.025));

    FRandomStream FirstStream(12345);
    FRandomStream SecondStream(12345);
    for (int32 Index = 0; Index < 16; ++Index)
    {
        TestEqual(TEXT("Fixed seed produces repeatable Gaussian samples"),
            LidarSim::SampleStandardNormal(FirstStream),
            LidarSim::SampleStandardNormal(SecondStream));
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FLidarSimSnapshotActorTest,
    "LidarSim.Actor.SnapshotHitsAndIgnores",
    LidarSimTests::TestFlags)

bool FLidarSimSnapshotActorTest::RunTest(const FString& Parameters)
{
    LidarSimTests::FScopedTestWorld TestWorld;
    UWorld* World = TestWorld.Get();
    AActor* Wall = LidarSimTests::SpawnBox(*World, FVector(500.0, 0.0, 0.0), FVector(5.0, 1000.0, 1000.0));
    AActor* OwnerObstacle = LidarSimTests::SpawnBox(*World, FVector(200.0, 0.0, 0.0), FVector(5.0, 1000.0, 1000.0));
    AActor* AttachParent = LidarSimTests::SpawnBox(*World, FVector::ZeroVector, FVector(25.0));
    ALidarSimActor* Sensor = World->SpawnActor<ALidarSimActor>(FVector::ZeroVector, FRotator::ZeroRotator);
    Sensor->SetOwner(OwnerObstacle);
    Sensor->AttachToActor(AttachParent, FAttachmentTransformRules::KeepWorldTransform);
    Sensor->StopScanning();

    FLidarSimConfiguration Configuration;
    Configuration.bAutoStart = false;
    Configuration.NumberOfChannels = 1;
    Configuration.MeasurementsPerRotation = 2;
    Configuration.RotationsPerSecond = 1.0f;
    Configuration.RangeMeters = 20.0f;
    Configuration.HorizontalFOVStartDegrees = 0.0f;
    Configuration.HorizontalFOVEndDegrees = 90.0f;
    Configuration.VerticalFOVUpperDegrees = 0.0f;
    Configuration.VerticalFOVLowerDegrees = 0.0f;
    Configuration.MaxTracesPerTick = 1;

    FString Error;
    Configuration.MaxSynchronousSnapshotRays = 1;
    TestTrue(TEXT("Continuous configuration may use a smaller synchronous snapshot budget"),
        Sensor->ApplyConfiguration(Configuration, Error));
    FLidarSimFrame RejectedSnapshot;
    TestFalse(TEXT("Oversized synchronous snapshot is explicitly rejected"),
        Sensor->TryScanOnce(RejectedSnapshot, Error));
    TestTrue(TEXT("Snapshot rejection reports the configured budget"),
        Error.Contains(TEXT("MaxSynchronousSnapshotRays")));

    Configuration.MaxSynchronousSnapshotRays = 2;
    TestTrue(TEXT("Actor accepts snapshot configuration"), Sensor->ApplyConfiguration(Configuration, Error));
    TestFalse(TEXT("Applying a non-autostart configuration preserves stopped state"), Sensor->IsScanning());
    TestFalse(TEXT("Stopped sensors do not consume Actor ticks"), Sensor->IsActorTickEnabled());
    const FLidarSimFrame Snapshot = Sensor->ScanOnce();
    TestTrue(TEXT("Snapshot is marked static"), Snapshot.bStaticSnapshot);
    TestEqual(TEXT("Snapshot schedules every configured ray"), Snapshot.ScheduledRayCount, 2);
    TestEqual(TEXT("Snapshot emits every configured ray"), Snapshot.EmittedRayCount, 2);
    TestEqual(TEXT("Both rays hit the wide wall"), Snapshot.Points.Num(), 2);
    TestEqual(TEXT("Snapshot has no misses"), Snapshot.MissedRayCount, 0);
    TestEqual(TEXT("Snapshot has no dropped rays"), Snapshot.DroppedRayCount, 0);
    TestFalse(TEXT("Placeholder intensity is not advertised as valid"), Snapshot.bIntensityValid);
    TestTrue(TEXT("First point distance matches wall face"), FMath::IsNearlyEqual(Snapshot.Points[0].DistanceMeters, 4.95f, 0.02f));
    TestEqual(TEXT("Self, Owner, and attachment parent are ignored before the wall"),
        Snapshot.Points[0].HitActorName, Wall->GetFName());
    TestEqual(TEXT("Ring starts at zero"), Snapshot.Points[0].Ring, 0);
    TestEqual(TEXT("First point records configured azimuth"), Snapshot.Points[0].AzimuthDegrees, 0.0f);
    TestEqual(TEXT("First point records configured elevation"), Snapshot.Points[0].ElevationDegrees, 0.0f);
    TestEqual(TEXT("Second point records the half-open horizontal sample"), Snapshot.Points[1].AzimuthDegrees, 45.0f);
    TestEqual(TEXT("Static snapshot point offset is zero"), Snapshot.Points[0].TimeOffsetNanoseconds, 0LL);

    TArray<FVector> SnapshotWorldPoints;
    Sensor->GetLatestWorldPoints(SnapshotWorldPoints);
    TestEqual(TEXT("World point helper preserves valid-return count"), SnapshotWorldPoints.Num(), 2);
    TestTrue(TEXT("World point helper returns the actual first hit in UE centimetres"),
        SnapshotWorldPoints[0].Equals(FVector(495.0, 0.0, 0.0), 2.0));

    FLidarSimConfiguration NoiseConfiguration = Configuration;
    NoiseConfiguration.bEnableRangeNoise = true;
    NoiseConfiguration.MinNoiseStandardDeviationMeters = 0.05f;
    NoiseConfiguration.RandomSeed = 2468;
    TestTrue(TEXT("Actor accepts deterministic range noise"), Sensor->ApplyConfiguration(NoiseConfiguration, Error));
    Sensor->ResetScan();
    const FLidarSimFrame FirstNoisySnapshot = Sensor->ScanOnce();
    Sensor->ResetScan();
    const FLidarSimFrame SecondNoisySnapshot = Sensor->ScanOnce();
    TestEqual(TEXT("Fixed seed and reset reproduce frame-level point count"),
        FirstNoisySnapshot.Points.Num(), SecondNoisySnapshot.Points.Num());
    TestEqual(TEXT("Fixed seed and reset reproduce the first noisy range"),
        FirstNoisySnapshot.Points[0].DistanceMeters, SecondNoisySnapshot.Points[0].DistanceMeters);

    TestTrue(TEXT("Actor restores the non-noisy snapshot configuration"),
        Sensor->ApplyConfiguration(Configuration, Error));

    Wall->Tags.Add(TEXT("LidarIgnore"));
    const FLidarSimFrame IgnoredSnapshot = Sensor->ScanOnce();
    TestEqual(TEXT("Tagged actor is omitted"), IgnoredSnapshot.Points.Num(), 0);
    TestEqual(TEXT("Ignored rays are counted as misses"), IgnoredSnapshot.MissedRayCount, 2);
    TestEqual(TEXT("Ignored rays were still emitted"), IgnoredSnapshot.EmittedRayCount, 2);
    TestEqual(TEXT("Ignored snapshot has no dropped rays"), IgnoredSnapshot.DroppedRayCount, 0);

    FLidarSimFrame CopiedFrame;
    TestTrue(TEXT("Blueprint-style latest-frame getter reports data"), Sensor->GetLatestFrame(CopiedFrame));
    TestEqual(TEXT("Latest frame matches published snapshot"), CopiedFrame.SequenceNumber, IgnoredSnapshot.SequenceNumber);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FLidarSimContinuousActorTest,
    "LidarSim.Actor.LifecycleMotionAndBudget",
    LidarSimTests::TestFlags)

bool FLidarSimContinuousActorTest::RunTest(const FString& Parameters)
{
    LidarSimTests::FScopedTestWorld TestWorld;
    UWorld* World = TestWorld.Get();
    AActor* Vehicle = LidarSimTests::SpawnBox(*World, FVector::ZeroVector, FVector(25.0));
    LidarSimTests::SpawnBox(*World, FVector(500.0, 0.0, 0.0), FVector(5.0, 1000.0, 1000.0));
    UChildActorComponent* LidarMount = NewObject<UChildActorComponent>(Vehicle, TEXT("LidarMount"));
    Vehicle->AddInstanceComponent(LidarMount);
    LidarMount->SetupAttachment(Vehicle->GetRootComponent());
    LidarMount->SetChildActorClass(ALidarSimActor::StaticClass());
    LidarMount->RegisterComponent();

    ALidarSimActor* Sensor = Cast<ALidarSimActor>(LidarMount->GetChildActor());
    TestNotNull(TEXT("Child Actor Component creates a LidarSimActor"), Sensor);
    if (!Sensor)
    {
        return false;
    }
    TestEqual(TEXT("LiDAR remains an Actor attached to the moving parent"), Sensor->GetAttachParentActor(), Vehicle);
    TestEqual(TEXT("LiDAR scans after parent and physics movement"), Sensor->PrimaryActorTick.TickGroup, TG_PostPhysics);
    Sensor->StopScanning();
    TestFalse(TEXT("Stop disables the Actor tick"), Sensor->IsActorTickEnabled());

    FLidarSimConfiguration Configuration;
    Configuration.bAutoStart = false;
    Configuration.TimestampSource = ELidarSimClockDomain::SimulationTime;
    Configuration.NumberOfChannels = 1;
    Configuration.MeasurementsPerRotation = 2;
    Configuration.RotationsPerSecond = 1.0f;
    Configuration.RangeMeters = 5.0f;
    Configuration.HorizontalFOVStartDegrees = 0.0f;
    Configuration.HorizontalFOVEndDegrees = 180.0f;
    Configuration.VerticalFOVUpperDegrees = 0.0f;
    Configuration.VerticalFOVLowerDegrees = 0.0f;
    Configuration.MaxTracesPerTick = 1;

    FString Error;
    TestTrue(TEXT("Actor accepts continuous configuration"), Sensor->ApplyConfiguration(Configuration, Error));
    int32 EventCount = 0;
    bool bAttemptedNestedSnapshot = false;
    bool bRejectedNestedSnapshot = false;
    Sensor->OnFrameReadyNative().AddLambda(
        [&EventCount, &bAttemptedNestedSnapshot, &bRejectedNestedSnapshot](
            ALidarSimActor* PublishingSensor,
            const FLidarSimFrame&)
    {
        ++EventCount;
        if (!bAttemptedNestedSnapshot)
        {
            bAttemptedNestedSnapshot = true;
            FLidarSimFrame NestedFrame;
            FString NestedError;
            bRejectedNestedSnapshot = !PublishingSensor->TryScanOnce(NestedFrame, NestedError)
                && NestedError.Contains(TEXT("reentrantly"));
        }
    });

    Sensor->StartScanning();
    Sensor->StartScanning();
    TestTrue(TEXT("StartScanning is idempotent"), Sensor->IsScanning());
    TestTrue(TEXT("StartScanning enables the Actor tick"), Sensor->IsActorTickEnabled());
    Sensor->Tick(0.5f);
    Vehicle->SetActorLocationAndRotation(
        FVector(100.0, 0.0, 0.0),
        FRotator(0.0, 90.0, 0.0),
        false,
        nullptr,
        ETeleportType::TeleportPhysics);
    Sensor->Tick(0.5f);

    const FLidarSimFrame& MovingFrame = Sensor->GetLatestFrameRef();
    TestEqual(TEXT("Continuous scan emits one event per completed FOV"), EventCount, 1);
    TestTrue(TEXT("Nested publication is explicitly rejected"), bRejectedNestedSnapshot);
    TestTrue(TEXT("Continuous frame is not a static snapshot"), !MovingFrame.bStaticSnapshot);
    TestEqual(TEXT("Continuous frame schedules two rays"), MovingFrame.ScheduledRayCount, 2);
    TestEqual(TEXT("Continuous frame emits both scheduled rays"), MovingFrame.EmittedRayCount, 2);
    TestEqual(TEXT("Continuous frame drops no rays"), MovingFrame.DroppedRayCount, 0);
    TestTrue(TEXT("Frame captures sensor transform at scan start"),
        MovingFrame.SensorTransformAtStart.GetLocation().Equals(FVector::ZeroVector));
    TestTrue(TEXT("Frame captures sensor transform at scan end"),
        MovingFrame.SensorTransformAtEnd.GetLocation().Equals(FVector(100.0, 0.0, 0.0)));
    TestTrue(TEXT("Frame captures attached vehicle rotation at scan end"),
        MovingFrame.SensorTransformAtEnd.Rotator().Equals(FRotator(0.0, 90.0, 0.0), 0.1f));
    TestEqual(TEXT("First point is sampled at frame start"), MovingFrame.Points[0].TimeOffsetNanoseconds, 0LL);
    TestEqual(TEXT("Second point records its scheduled half-frame offset"),
        MovingFrame.Points[1].TimeOffsetNanoseconds, 500000000LL);
    TestEqual(TEXT("Continuous frame spans one configured rotation"),
        MovingFrame.FrameEndTimestampNanoseconds - MovingFrame.FrameStartTimestampNanoseconds,
        1000000000LL);

    TArray<FVector> MovingWorldPoints;
    Sensor->GetLatestWorldPoints(MovingWorldPoints);
    TestEqual(TEXT("Moving world-point helper returns both valid hits"), MovingWorldPoints.Num(), 2);
    TestTrue(TEXT("First moving point retains its acquisition-time world hit"),
        MovingWorldPoints[0].Equals(FVector(495.0, 0.0, 0.0), 2.0));
    TestTrue(TEXT("Second moving point retains its acquisition-time world hit"),
        MovingWorldPoints[1].Equals(FVector(495.0, 0.0, 0.0), 2.0));

    const bool bWasScanning = Sensor->IsScanning();
    const int32 EventCountBeforeSnapshot = EventCount;
    const FLidarSimFrame StaticFrame = Sensor->ScanOnce();
    TestEqual(TEXT("ScanOnce does not change continuous scan state"), Sensor->IsScanning(), bWasScanning);
    TestTrue(TEXT("ScanOnce publishes a static frame"), StaticFrame.bStaticSnapshot);
    TestEqual(TEXT("ScanOnce emits exactly one frame event"), EventCount, EventCountBeforeSnapshot + 1);

    Sensor->ResetScan();
    Sensor->ResetScan();
    FLidarSimFrame ResetFrame;
    TestFalse(TEXT("ResetScan is idempotent and clears the latest frame"), Sensor->GetLatestFrame(ResetFrame));

    Configuration.MeasurementsPerRotation = 4;
    TestTrue(TEXT("Actor accepts undersupplied tick-budget scenario"), Sensor->ApplyConfiguration(Configuration, Error));
    Sensor->StartScanning();
    Sensor->Tick(1.0f);
    const FLidarSimFrame& BudgetFrame = Sensor->GetLatestFrameRef();
    TestEqual(TEXT("Scheduled rays include traced and dropped work"), BudgetFrame.ScheduledRayCount, 4);
    TestEqual(TEXT("Only the budgeted ray is emitted"), BudgetFrame.EmittedRayCount, 1);
    TestEqual(TEXT("Excess work is dropped instead of queued"), BudgetFrame.DroppedRayCount, 3);
    TestEqual(TEXT("Cumulative dropped counter records overload"), Sensor->GetTotalDroppedRayCount(), 3LL);

    Sensor->ResetScan();
    Sensor->StartScanning();
    Sensor->Tick(1000.0f);
    TestEqual(TEXT("Large time jumps are bulk-skipped without per-step backlog"),
        Sensor->GetTotalSkippedFrameCount(), 999LL);
    TestEqual(TEXT("Large time jumps retain exact dropped-ray accounting"),
        Sensor->GetTotalDroppedRayCount(), 3999LL);
    Sensor->Tick(1.0f);
    const FLidarSimFrame& PostSkipFrame = Sensor->GetLatestFrameRef();
    TestEqual(TEXT("Next published frame reports bulk-skipped frames"), PostSkipFrame.SkippedFrameCount, 999LL);
    TestEqual(TEXT("Next published frame reports bulk-skipped rays"), PostSkipFrame.SkippedRayCount, 3996LL);

    Sensor->StopScanning();
    Configuration.MaxTracesPerTick = 4;
    TestTrue(TEXT("Actor accepts stop-resume test configuration"), Sensor->ApplyConfiguration(Configuration, Error));
    Sensor->StartScanning();
    Sensor->Tick(0.25f);
    Sensor->StopScanning();
    Sensor->StartScanning();
    Sensor->Tick(1.0f);
    const FLidarSimFrame& RestartedFrame = Sensor->GetLatestFrameRef();
    TestEqual(TEXT("Restart begins a fresh complete frame"), RestartedFrame.ScheduledRayCount, 4);
    TestEqual(TEXT("Restart does not carry a pre-stop partial frame"), RestartedFrame.EmittedRayCount, 4);
    TestEqual(TEXT("Restarted frame contains no inherited drops"), RestartedFrame.DroppedRayCount, 0);

    Sensor->StopScanning();
    Sensor->StopScanning();
    TestFalse(TEXT("StopScanning is idempotent"), Sensor->IsScanning());
    TestFalse(TEXT("Stopped sensor tick remains disabled"), Sensor->IsActorTickEnabled());

    FLidarSimConfiguration InvalidConfiguration = Configuration;
    InvalidConfiguration.RangeMeters = 0.0f;
    TestFalse(TEXT("Invalid configuration is rejected"), Sensor->ApplyConfiguration(InvalidConfiguration, Error));
    TestEqual(TEXT("Rejected configuration preserves the active configuration"),
        Sensor->Configuration.RangeMeters, Configuration.RangeMeters);
    return true;
}

#endif
