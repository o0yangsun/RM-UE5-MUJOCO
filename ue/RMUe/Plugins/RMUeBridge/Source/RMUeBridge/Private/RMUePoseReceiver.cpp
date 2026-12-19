#include "RMUePoseReceiver.h"

#include "Common/UdpSocketBuilder.h"
#include "Common/UdpSocketReceiver.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "Interfaces/IPv4/IPv4Endpoint.h"
#include "Sockets.h"
#include "SocketSubsystem.h"

URMUePoseReceiver::URMUePoseReceiver()
{
    PrimaryComponentTick.bCanEverTick = true;
    PrimaryComponentTick.TickGroup = TG_PrePhysics;
    // Editor worlds do not call BeginPlay, so without this the component never
    // binds nor applies poses outside PIE/game. (bTickInEditor lives on
    // UActorComponent, not on the tick function.)
    bTickInEditor = true;
}

void URMUePoseReceiver::BeginPlay()
{
    Super::BeginPlay();

    BindTaggedActors();
    StartReceiver();
    bInitialized = true;
}

void URMUePoseReceiver::BindTaggedActors()
{
    BindTaggedActorsInWorld(GetWorld());
}

void URMUePoseReceiver::BindTaggedActorsInWorld(UWorld* World)
{
    if (World == nullptr)
    {
        return;
    }

    BoundActors.Reset();
    BoundWorld = World;
    for (TActorIterator<AActor> It(World); It; ++It)
    {
        AActor* Actor = *It;
        for (const FName& Tag : Actor->Tags)
        {
            const FString Str = Tag.ToString();
            if (!Str.StartsWith(TEXT("RMUE:")))
            {
                continue;
            }
            const int32 Id = FCString::Atoi(*Str.RightChop(5));
            BoundActors.Add(Id, Actor);
        }
    }
    UE_LOG(LogTemp, Display, TEXT("[RMUE] bound %d tagged actors (world=%s, type=%d)"),
           BoundActors.Num(), *World->GetName(), static_cast<int32>(World->WorldType));
}

void URMUePoseReceiver::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    StopReceiver();
    Super::EndPlay(EndPlayReason);
}

void URMUePoseReceiver::StartReceiver()
{
    if (Receiver != nullptr)
    {
        return;
    }

    ISocketSubsystem* Sockets = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM);
    if (Sockets == nullptr)
    {
        UE_LOG(LogTemp, Error, TEXT("[RMUE] no socket subsystem"));
        return;
    }

    // UE 5.7: FUdpSocketBuilder::BoundToAddress takes FIPv4Address, not FInternetAddr.
    FIPv4Address BindAddr;
    if (!FIPv4Address::Parse(BindAddress, BindAddr))
    {
        UE_LOG(LogTemp, Error, TEXT("[RMUE] cannot parse %s as IPv4"), *BindAddress);
        return;
    }

    Socket = FUdpSocketBuilder(TEXT("RMUePoseSocket"))
                 .AsNonBlocking()
                 .AsReusable()
                 .BoundToEndpoint(FIPv4Endpoint(BindAddr, static_cast<uint16>(Port)))
                 .WithReceiveBufferSize(4 * 1024 * 1024)
                 .Build();
    if (Socket == nullptr)
    {
        UE_LOG(LogTemp, Error, TEXT("[RMUE] failed to bind UDP %d"), Port);
        return;
    }

    Receiver = new FUdpSocketReceiver(Socket, FTimespan::FromMilliseconds(100), TEXT("RMUePoseReceiver"));
    Receiver->OnDataReceived().BindUObject(this, &URMUePoseReceiver::HandleDatagram);
    Receiver->Start();
    UE_LOG(LogTemp, Log, TEXT("[RMUE] listening on udp %s:%d"), *BindAddress, Port);
}

void URMUePoseReceiver::StopReceiver()
{
    if (Receiver != nullptr)
    {
        Receiver->Stop();
        delete Receiver;
        Receiver = nullptr;
    }
    if (Socket != nullptr)
    {
        Socket->Close();
        ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->DestroySocket(Socket);
        Socket = nullptr;
    }
}

void URMUePoseReceiver::HandleDatagram(const FArrayReaderPtr& Reader, const FIPv4Endpoint& Endpoint)
{
    if (!Reader.IsValid())
    {
        return;
    }

    // Decoding lives in RMUeWire so the console probe shares the exact same path.
    uint32 Seq = 0;
    uint8 Chunk = 0;
    uint8 Chunks = 0;
    TArray<FRMUeBodyPose> Bodies;
    if (!RMUeWire::Decode(Reader->GetData(), Reader->Num(), Seq, Chunk, Chunks, Bodies))
    {
        return;
    }

    FScopeLock Lock(&FrameLock);

    uint64 Stamp = 0;
    FMemory::Memcpy(&Stamp, Reader->GetData() + 16, sizeof(Stamp));
    const double Now = FPlatformTime::Seconds();
    const double Time = Stamp / 1e6;
    if (LastSeq && (Now - LatestArrivalSeconds > .5 || (Seq <= 2 && LastSeq > 10 && Time < .02)))
    {
        LastSeq = 0;
        Latest.Reset();
        Previous.Reset();
        Partial.Reset();
    }
    if (LastSeq && Seq <= LastSeq) return;
    auto Advance = [&]()
    {
        Previous = MoveTemp(Latest);
        PreviousSim = LatestSim;
        LatestSim = Time;
    };
    if (Chunks == 1)
    {
        if (LastSeq != 0 && Seq > LastSeq + 1)
        {
            LostFrames += static_cast<int32>(Seq - LastSeq - 1);
        }
        LastSeq = Seq;
        Advance();
        LatestSeq = Seq;
        LastBodiesPerFrame = Bodies.Num();
        Latest.Reset();
        for (const FRMUeBodyPose& Pose : Bodies)
        {
            Latest.Add(Pose.BodyId, Pose);
        }
        LatestArrivalSeconds = FPlatformTime::Seconds();
        return;
    }

    TMap<uint8, TArray<FRMUeBodyPose>>& Parts = Partial.FindOrAdd(Seq);
    Parts.Add(Chunk, MoveTemp(Bodies));
    if (Parts.Num() == Chunks)
    {
        if (LastSeq != 0 && Seq > LastSeq + 1)
        {
            LostFrames += static_cast<int32>(Seq - LastSeq - 1);
        }
        LastSeq = Seq;
        Advance();
        LatestSeq = Seq;
        Latest.Reset();
        int32 Total = 0;
        for (const TPair<uint8, TArray<FRMUeBodyPose>>& Pair : Parts)
        {
            for (const FRMUeBodyPose& Pose : Pair.Value)
            {
                Latest.Add(Pose.BodyId, Pose);
                ++Total;
            }
        }
        LastBodiesPerFrame = Total;
        LatestArrivalSeconds = FPlatformTime::Seconds();
        Partial.Remove(Seq);
    }

    // Never let incomplete frames accumulate (publisher restarts, lossy link).
    if (Partial.Num() > 64)
    {
        Partial.Empty();
        ++LostFrames;
    }
}

void URMUePoseReceiver::TickComponent(float DeltaTime, ELevelTick TickType,
                                      FActorComponentTickFunction* ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

    // Editor world: BeginPlay never runs, so do the wiring on the first tick.
    if (!bInitialized)
    {
        bInitialized = true;
        BindTaggedActors();
        StartReceiver();
        UE_LOG(LogTemp, Display, TEXT("[RMUE] lazy init in world type %d, bound=%d"),
               static_cast<int32>(GetWorld() ? GetWorld()->WorldType : -1), BoundActors.Num());
    }

    if (bApplyToActors)
    {
        ApplyLatestNow();
    }
}

void URMUePoseReceiver::ApplyLatestNow()
{
    if (BoundActors.Num() == 0)
    {
        return;
    }

    TMap<int32, FRMUeBodyPose> Snapshot;
    {
        FScopeLock Lock(&FrameLock);
        FrameAge = FPlatformTime::Seconds() - LatestArrivalSeconds;
        if (Latest.Num() == 0)
        {
            return;
        }
        if (FPlatformTime::Seconds() - LatestArrivalSeconds > StaleAfterSeconds)
        {
            return;
        }
        SimSeconds = LatestSim;
        Snapshot = Latest;
        const double Step = LatestSim - PreviousSim;
        if (Step > 0 && Step < .035 && Previous.Num() && Snapshot.Contains(43) && Snapshot.Contains(22) && Snapshot.Contains(1)
            && Previous.Contains(1) && FVector::DistSquared(Previous[1].Position, Snapshot[1].Position) < 625.)
        {
            const double Alpha = FMath::Clamp(FrameAge / Step, 0., 1.);
            SimSeconds = PreviousSim + Step * Alpha;
            for (auto& Pair : Snapshot)
            {
                if (const FRMUeBodyPose* P = Previous.Find(Pair.Key))
                {
                    if ((P->Flags&1)==(Pair.Value.Flags&1))
                    {
                        Pair.Value.Position = FMath::Lerp(P->Position, Pair.Value.Position, Alpha);
                        Pair.Value.Rotation = FQuat::Slerp(P->Rotation, Pair.Value.Rotation, Alpha);
                    }
                }
            }
        }
    }

    if (const FRMUeBodyPose* Rotor = Snapshot.Find(43))
    {
        if (Snapshot.Contains(1) && Snapshot.Contains(22))
        {
            Points[0] = Snapshot[1].Flags >> 1;
            Points[1] = Snapshot[22].Flags >> 1;
            SecondsLeft = (Rotor->Flags >> 1) & 511;
            bRunning = (Rotor->Flags & 1024) != 0;
            if (const auto* Ore = Snapshot.Find(44))
            {
                Station = Ore->Flags;
                const int32 Team=(Station&2)?1:0;
                if (const auto* Mount = Snapshot.Find(70+Team))
                {
                    AssemblyStage=(Mount->Flags>>1)&15;
                    AssemblyCount=Mount->Flags>>5;
                }
                if (const auto* Pin = Snapshot.Find(72+Team))
                {
                    AssemblyDepth=(Pin->Flags>>1)&16383;
                    bAssemblyRejected=(Pin->Flags&32768)!=0;
                }
                if (const auto* Training = Snapshot.Find(74)) TrainingCellState=Training->Flags;
                if (auto* Grip = Snapshot.Find(15))
                {
                    Progress = (Grip->Flags >> 1)&127;
                    CorePhase = Grip->Flags >> 8;
                }
                for (int i=0;i<6;++i)
                    if (auto* Arm = Snapshot.Find(4+2*i))
                        JointAngle[i] = float(Arm->Flags >> 1)*.02f-240.f;
            }
        }
    }

    for (const TPair<int32, TWeakObjectPtr<AActor>>& Pair : BoundActors)
    {
        const FRMUeBodyPose* Pose = Snapshot.Find(Pair.Key);
        AActor* Actor = Pair.Value.Get();
        if (Pose == nullptr || Actor == nullptr)
        {
            continue;
        }
        // Keep the designer's scale: a two-argument FTransform has scale (1,1,1)
        // and would silently resize every driven actor.
        const FTransform Target(Pose->Rotation, Pose->Position, Actor->GetActorScale3D());
        if (Pair.Key==74 || (Pair.Key>=58 && Pair.Key<70) || (Pair.Key>=75 && Pair.Key<87)) Actor->SetActorHiddenInGame((Pose->Flags&1)==0);
        Actor->SetActorTransform(Target, false, nullptr, ETeleportType::TeleportPhysics);
    }

    // Throttled trace so a headless run can prove actors really move.
    const double Now = FPlatformTime::Seconds();
    if (Now - LastApplyLogSeconds > 2.0)
    {
        LastApplyLogSeconds = Now;
        int32 Logged = 0;
        for (const TPair<int32, TWeakObjectPtr<AActor>>& Pair : BoundActors)
        {
            AActor* A = Pair.Value.Get();
            if (A == nullptr)
            {
                continue;
            }
            const FVector L = A->GetActorLocation();
            UE_LOG(LogTemp, Display,
                   TEXT("[RMUE] apply id=%d actor=%s loc_cm=(%.1f, %.1f, %.1f)"),
                   Pair.Key, *A->GetName(), L.X, L.Y, L.Z);
            if (++Logged >= 4)
            {
                break;
            }
        }
    }
}

bool URMUePoseReceiver::TryGetPose(int32 BodyId, FRMUeBodyPose& OutPose) const
{
    FScopeLock Lock(&FrameLock);
    if (const FRMUeBodyPose* Found = Latest.Find(BodyId))
    {
        OutPose = *Found;
        return true;
    }
    return false;
}
