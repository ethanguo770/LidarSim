#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "LidarSimTypes.h"
#include "LidarSimFunctionLibrary.generated.h"

UCLASS()
class LIDARSIM_API ULidarSimFunctionLibrary final : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()

public:
    UFUNCTION(BlueprintPure, Category = "LidarSim|Coordinates")
    static FVector UnrealLocalCentimetersToRosMeters(const FVector& UnrealLocalCentimeters);

    UFUNCTION(BlueprintPure, Category = "LidarSim|Coordinates")
    static FVector RosMetersToUnrealLocalCentimeters(const FVector& RosMeters);

    UFUNCTION(BlueprintPure, Category = "LidarSim|Coordinates")
    static FVector RosMetersToHesaiNativeMeters(const FVector& RosMeters);

    UFUNCTION(BlueprintPure, Category = "LidarSim|Coordinates")
    static FVector HesaiNativeMetersToRosMeters(const FVector& HesaiMeters);

    UFUNCTION(BlueprintPure, Category = "LidarSim|Timing")
    static double GetPointTimestampSeconds(const FLidarSimFrame& Frame, const FLidarSimPoint& Point);
};
