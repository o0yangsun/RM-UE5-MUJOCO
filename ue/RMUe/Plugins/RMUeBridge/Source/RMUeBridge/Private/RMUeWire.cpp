#include "RMUeWire.h"

namespace RMUeWire
{
    namespace
    {
        FORCEINLINE uint16 Read16(const uint8* P)
        {
            return static_cast<uint16>(P[0]) | (static_cast<uint16>(P[1]) << 8);
        }

        FORCEINLINE uint32 Read32(const uint8* P)
        {
            return static_cast<uint32>(P[0]) | (static_cast<uint32>(P[1]) << 8) |
                   (static_cast<uint32>(P[2]) << 16) | (static_cast<uint32>(P[3]) << 24);
        }

        FORCEINLINE float ReadF32(const uint8* P)
        {
            const uint32 Bits = Read32(P);
            float Out;
            FMemory::Memcpy(&Out, &Bits, sizeof(Out));
            return Out;
        }
    }

    bool Decode(const uint8* Data, int32 NumBytes, uint32& OutSeq, uint8& OutChunk, uint8& OutChunks,
                TArray<FRMUeBodyPose>& OutBodies)
    {
        OutBodies.Reset();
        if (Data == nullptr || NumBytes < HeaderSize)
        {
            return false;
        }
        if (FMemory::Memcmp(Data, "RMUE", 4) != 0 || Data[4] != Version || Data[5] != MsgPoses)
        {
            return false;
        }

        const int32 Count = Read16(Data + 6);
        OutChunk = Data[8];
        OutChunks = Data[9];
        OutSeq = Read32(Data + 12);

        if (OutChunks == 0 || OutChunk >= OutChunks || NumBytes != HeaderSize + Count * BodySize)
        {
            return false;
        }

        OutBodies.Reserve(Count);
        for (int32 i = 0; i < Count; ++i)
        {
            const uint8* B = Data + HeaderSize + i * BodySize;
            FRMUeBodyPose Pose;
            Pose.BodyId = Read16(B);
            Pose.Flags = Read16(B + 2);
            Pose.Position = FVector(ReadF32(B + 4), ReadF32(B + 8), ReadF32(B + 12));
            Pose.Rotation = FQuat(ReadF32(B + 16), ReadF32(B + 20), ReadF32(B + 24), ReadF32(B + 28));
            OutBodies.Add(Pose);
        }
        return true;
    }
}
