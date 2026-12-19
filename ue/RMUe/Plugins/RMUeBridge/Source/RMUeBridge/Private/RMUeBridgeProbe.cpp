// Console probe: proves the UE side can bind the RMUE port and decode real
// datagrams, without needing a level or an actor.
//
//   UnrealEditor-Cmd.exe <project>.uproject -nullrhi -unattended \
//       -ExecCmds="RMUE.Probe 3 45100" -abslog=probe.log
//
// Usage: RMUE.Probe [seconds=3] [port=45100]

#include "CoreMinimal.h"
#include "Common/UdpSocketBuilder.h"
#include "HAL/IConsoleManager.h"
#include "Interfaces/IPv4/IPv4Address.h"
#include "Interfaces/IPv4/IPv4Endpoint.h"
#include "RMUeWire.h"
#include "Sockets.h"
#include "SocketSubsystem.h"

namespace
{
    void RMUeProbe(const TArray<FString>& Args, UWorld* World, FOutputDevice& Ar)
    {
        const float Seconds = Args.Num() > 0 ? FCString::Atof(*Args[0]) : 3.0f;
        const int32 Port = Args.Num() > 1 ? FCString::Atoi(*Args[1]) : 45100;

        ISocketSubsystem* Sockets = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM);
        if (Sockets == nullptr)
        {
            Ar.Logf(TEXT("[RMUE] no socket subsystem"));
            return;
        }

        FSocket* Socket = FUdpSocketBuilder(TEXT("RMUeProbeSocket"))
                              .AsNonBlocking()
                              .AsReusable()
                              .BoundToEndpoint(FIPv4Endpoint(FIPv4Address::Any, static_cast<uint16>(Port)))
                              .WithReceiveBufferSize(4 * 1024 * 1024)
                              .Build();
        if (Socket == nullptr)
        {
            Ar.Logf(TEXT("[RMUE] probe failed to bind udp %d"), Port);
            return;
        }

        TSharedRef<FInternetAddr> Source = Sockets->CreateInternetAddr();
        uint8 Buffer[2048];

        int32 Packets = 0;
        int32 Bad = 0;
        int32 Frames = 0;
        int32 Bodies = 0;
        uint32 FirstSeq = 0;
        uint32 LastSeq = 0;
        TMap<int32, FRMUeBodyPose> Seen;

        const double Deadline = FPlatformTime::Seconds() + Seconds;
        while (FPlatformTime::Seconds() < Deadline)
        {
            uint32 Pending = 0;
            if (!Socket->HasPendingData(Pending) || Pending == 0)
            {
                FPlatformProcess::Sleep(0.001f);
                continue;
            }

            int32 Read = 0;
            if (!Socket->RecvFrom(Buffer, sizeof(Buffer), Read, *Source))
            {
                FPlatformProcess::Sleep(0.001f);
                continue;
            }
            ++Packets;

            uint32 Seq = 0;
            uint8 Chunk = 0;
            uint8 Chunks = 0;
            TArray<FRMUeBodyPose> Parsed;
            if (!RMUeWire::Decode(Buffer, Read, Seq, Chunk, Chunks, Parsed))
            {
                ++Bad;
                continue;
            }
            if (Frames == 0)
            {
                FirstSeq = Seq;
            }
            LastSeq = Seq;
            ++Frames;
            Bodies = Parsed.Num();
            for (const FRMUeBodyPose& Pose : Parsed)
            {
                Seen.Add(Pose.BodyId, Pose);
            }
        }

        Socket->Close();
        Sockets->DestroySocket(Socket);

        const int32 Expected = (LastSeq >= FirstSeq && FirstSeq > 0)
                                   ? static_cast<int32>(LastSeq - FirstSeq + 1)
                                   : 0;
        const int32 Lost = Expected > Frames ? Expected - Frames : 0;

        Ar.Logf(TEXT("[RMUE] probe port=%d seconds=%.1f packets=%d frames=%d bad=%d lost=%d"),
                Port, Seconds, Packets, Frames, Bad, Lost);
        Ar.Logf(TEXT("[RMUE] seq %u..%u  bodies_per_frame=%d  unique_bodies=%d"),
                FirstSeq, LastSeq, Bodies, Seen.Num());

        if (Seen.Num() > 0)
        {
            TArray<int32> Ids;
            Seen.GetKeys(Ids);
            Ids.Sort();
            for (int32 i = 0; i < Ids.Num() && i < 4; ++i)
            {
                const FRMUeBodyPose& Pose = Seen.FindChecked(Ids[i]);
                Ar.Logf(TEXT("[RMUE]   body %d  pos_cm=(%.2f, %.2f, %.2f)"),
                        Pose.BodyId, Pose.Position.X, Pose.Position.Y, Pose.Position.Z);
            }
        }
        else
        {
            Ar.Logf(TEXT("[RMUE] no packets decoded - is bridge/mj_publisher.py running?"));
        }
    }

    FAutoConsoleCommandWithWorldArgsAndOutputDevice GRMUeProbe(
        TEXT("RMUE.Probe"),
        TEXT("Listen for RMUE v1 pose datagrams. Usage: RMUE.Probe [seconds] [port]"),
        FConsoleCommandWithWorldArgsAndOutputDeviceDelegate::CreateStatic(&RMUeProbe));
}
