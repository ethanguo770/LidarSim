#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "LidarSimTypes.h"
#include "LidarSimActor.generated.h"

class UArrowComponent;
class ALidarSimActor;

DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnLidarSimFrameReady, ALidarSimActor*, Sensor, int64, SequenceNumber);
DECLARE_MULTICAST_DELEGATE_TwoParams(FOnLidarSimFrameReadyNative, ALidarSimActor*, const FLidarSimFrame&);

UCLASS(Blueprintable)
class LIDARSIM_API ALidarSimActor final : public AActor
{
    GENERATED_BODY()

public:
    ALidarSimActor();

    virtual void Tick(float DeltaSeconds) override;

    UFUNCTION(BlueprintCallable, Category = "LidarSim|Lifecycle")
    void StartScanning();

    UFUNCTION(BlueprintCallable, Category = "LidarSim|Lifecycle")
    void StopScanning();

    UFUNCTION(BlueprintCallable, Category = "LidarSim|Lifecycle")
    void ResetScan();

    UFUNCTION(BlueprintPure, Category = "LidarSim|Lifecycle")
    bool IsScanning() const { return bIsScanning; }

    UFUNCTION(BlueprintCallable, Category = "LidarSim|Configuration")
    bool ApplyConfiguration(const FLidarSimConfiguration& NewConfiguration, FString& OutError);

    UFUNCTION(BlueprintCallable, Category = "LidarSim|Scan")
    FLidarSimFrame ScanOnce();

    /** Safe snapshot API with an explicit error when the synchronous ray budget would be exceeded. */
    UFUNCTION(BlueprintCallable, Category = "LidarSim|Scan")
    bool TryScanOnce(FLidarSimFrame& OutFrame, FString& OutError);

    /** Copies the latest frame for Blueprint callers. C++ callers should prefer GetLatestFrameRef. */
    UFUNCTION(BlueprintCallable, Category = "LidarSim|Scan")
    bool GetLatestFrame(FLidarSimFrame& OutFrame) const;

    UFUNCTION(BlueprintCallable, Category = "LidarSim|Scan")
    void GetLatestWorldPoints(TArray<FVector>& OutWorldPoints) const;

    UFUNCTION(BlueprintPure, Category = "LidarSim|Statistics")
    int64 GetTotalDroppedRayCount() const { return TotalDroppedRayCount; }

    UFUNCTION(BlueprintPure, Category = "LidarSim|Statistics")
    int64 GetTotalSkippedFrameCount() const { return TotalSkippedFrameCount; }

    const FLidarSimFrame& GetLatestFrameRef() const { return LatestFrame; }
    FOnLidarSimFrameReadyNative& OnFrameReadyNative() { return FrameReadyNative; }

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim")
    FLidarSimConfiguration Configuration;

    UPROPERTY(BlueprintAssignable, Category = "LidarSim")
    FOnLidarSimFrameReady OnFrameReady;

protected:
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:
    bool ApplyConfigurationInternal(const FLidarSimConfiguration& NewConfiguration, FString& OutError);
    void BuildScanPattern();
    void DiscardWorkingFrame();
    int64 CalculateDesiredAzimuthSteps(float DeltaSeconds);
    void InitializeTimestampAnchors();
    int64 GetCurrentTimestampNanoseconds() const;
    void ResetScheduledTimestamp();
    int64 ConsumeScheduledTimestamp();
    void AdvanceScheduledTimestamps(int64 StepCount);
    void BeginWorkingFrame(int64 StepTimestampNanoseconds);
    void ProcessAzimuthStep(int64 StepTimestampNanoseconds);
    void DropAzimuthSteps(int64 StepCount);
    void CompleteWorkingFrame();
    bool TraceRay(FLidarSimFrame& TargetFrame, int32 HorizontalIndex, int32 Ring,
        const FTransform& AcquisitionTransform, int64 TimeOffsetNanoseconds, FRandomStream& NoiseStream,
        bool bDrawDebug, TArray<FVector>& TargetWorldPoints);
    void RefreshIgnoredActors(bool bForceTagRefresh);
    void UpdateParentTickPrerequisite();
    float ApplyRangeNoise(float DistanceMeters, FRandomStream& NoiseStream) const;
    void PublishFrame(FLidarSimFrame&& CompletedFrame, TArray<FVector>&& CompletedWorldPoints);

private:
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "LidarSim", meta = (AllowPrivateAccess = "true"))
    TObjectPtr<UArrowComponent> SensorOrigin;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Transient, Category = "LidarSim", meta = (AllowPrivateAccess = "true"))
    bool bIsScanning = false;

    bool bHasValidConfiguration = false;
    bool bFrameInProgress = false;
    FLidarSimConfiguration ActiveConfiguration;
    FLidarSimFrame WorkingFrame;
    FLidarSimFrame LatestFrame;
    TArray<FVector> WorkingWorldPoints;
    TArray<FVector> LatestWorldPoints;
    TArray<float> HorizontalAngles;
    TArray<float> VerticalAngles;
    TArray<TWeakObjectPtr<AActor>> CachedIgnoredActors;
    TArray<TWeakObjectPtr<AActor>> CachedTaggedIgnoredActors;
    TWeakObjectPtr<AActor> TickPrerequisiteParent;
    int32 CurrentHorizontalIndex = 0;
    int64 NextSequenceNumber = 1;
    int64 PendingSkippedFrameCount = 0;
    int64 PendingSkippedRayCount = 0;
    int64 TotalDroppedRayCount = 0;
    int64 TotalSkippedFrameCount = 0;
    double FractionalAzimuthSteps = 0.0;
    double NanosecondsPerAzimuthStep = 0.0;
    int64 NextScheduledTimestampNanoseconds = 0;
    double ScheduledTimestampFractionNanoseconds = 0.0;
    double LastIgnoredTagRefreshPlatformSeconds = -1.0;
    int64 UnixEpochAnchorNanoseconds = 0;
    double PlatformAnchorSeconds = 0.0;
    bool bIsPublishingFrame = false;
    FRandomStream ContinuousNoiseStream;
    FOnLidarSimFrameReadyNative FrameReadyNative;
};
