// Wire format for RMUE v1, shared by the component and the console probe.
//
// header 24 B  <4s B B H B B H I Q   (magic, ver, type, count, chunk, chunks, res, seq, sim_us)
// body   32 B  <H H 3f 4f            (body_id, flags, pos_cm, quat_xyzw)

#pragma once

#include "CoreMinimal.h"
#include "RMUeWire.generated.h"

/** One body sample as it arrived from the publisher. */
USTRUCT(BlueprintType)
struct FRMUeBodyPose
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "RMUE")
    int32 BodyId = 0;

    uint16 Flags = 0;

    UPROPERTY(BlueprintReadOnly, Category = "RMUE")
    FVector Position = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "RMUE")
    FQuat Rotation = FQuat::Identity;
};

namespace RMUeWire
{
    constexpr int32 HeaderSize = 24;
    constexpr int32 BodySize = 32;
    constexpr uint8 Version = 1;
    constexpr uint8 MsgPoses = 1;

    /** Decode one datagram. Returns false on any framing error. */
    bool Decode(const uint8* Data, int32 NumBytes, uint32& OutSeq, uint8& OutChunk, uint8& OutChunks,
                TArray<FRMUeBodyPose>& OutBodies);
}
