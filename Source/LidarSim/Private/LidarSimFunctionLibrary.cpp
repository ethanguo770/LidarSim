#include "LidarSimFunctionLibrary.h"

FVector ULidarSimFunctionLibrary::UnrealLocalCentimetersToRosMeters(const FVector& UnrealLocalCentimeters)
{
    return FVector(UnrealLocalCentimeters.X, -UnrealLocalCentimeters.Y, UnrealLocalCentimeters.Z) * 0.01;
}

FVector ULidarSimFunctionLibrary::RosMetersToUnrealLocalCentimeters(const FVector& RosMeters)
{
    return FVector(RosMeters.X, -RosMeters.Y, RosMeters.Z) * 100.0;
}

FVector ULidarSimFunctionLibrary::RosMetersToHesaiNativeMeters(const FVector& RosMeters)
{
    return FVector(-RosMeters.Y, RosMeters.X, RosMeters.Z);
}

FVector ULidarSimFunctionLibrary::HesaiNativeMetersToRosMeters(const FVector& HesaiMeters)
{
    return FVector(HesaiMeters.Y, -HesaiMeters.X, HesaiMeters.Z);
}

double ULidarSimFunctionLibrary::GetPointTimestampSeconds(
    const FLidarSimFrame& Frame, const FLidarSimPoint& Point)
{
    return LidarSim::NanosecondsToSeconds(Frame.FrameStartTimestampNanoseconds + Point.TimeOffsetNanoseconds);
}
