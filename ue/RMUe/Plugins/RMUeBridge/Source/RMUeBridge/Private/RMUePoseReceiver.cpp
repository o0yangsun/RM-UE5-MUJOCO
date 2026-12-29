#include "RMUePoseReceiver.h"

#include "Common/UdpSocketBuilder.h"
#include "Common/UdpSocketReceiver.h"
#include "EngineUtils.h"
#include "Components/MeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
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
    SignalSurfaces.Reset();
    if (SignalMaterials.IsEmpty())
    {
        auto* Parent=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/RMTraining/M_CoreLamp.M_CoreLamp"));
        if (Parent)
        {
            const FLinearColor Colors[]={FLinearColor(.015,.015,.017),FLinearColor(2.2,2.2,2.2),
                FLinearColor(2.8,.04,.018),FLinearColor(.025,.52,2.8),FLinearColor(.018,2.8,.05)};
            for (const FLinearColor& C:Colors)
            {
                auto* MI=UMaterialInstanceDynamic::Create(Parent,this);
                MI->SetVectorParameterValue(TEXT("LampColor"),C);
                SignalMaterials.Add(MI);
            }
        }
    }
    BoundWorld = World;
    for (TActorIterator<AActor> It(World); It; ++It)
    {
        AActor* Actor = *It;
        for (const FName& Tag : Actor->Tags)
        {
            const FString Str = Tag.ToString();
            if (Str.StartsWith(TEXT("RMLAMP:"))||Str.StartsWith(TEXT("RMARMOR:")))
            {
                if (auto* Mesh=Cast<UMeshComponent>(Actor->GetRootComponent()))
                {
                    const bool bArmor=Str.StartsWith(TEXT("RMARMOR:"));
                    const int32 Id=FCString::Atoi(*Str.RightChop(bArmor?8:7));
                    SignalSurfaces.Add({Mesh,Id,-1,bArmor});
                }
                continue;
            }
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
    UE_LOG(LogTemp,Display,TEXT("[RMUE] signal surfaces=%d materials=%d"),SignalSurfaces.Num(),SignalMaterials.Num());
}

void URMUePoseReceiver::UpdateSignals()
{
    if (SignalMaterials.Num()!=5) return;
    const auto Blink=[this](float Hz){return FMath::Frac(SimSeconds*Hz)<.5;};
    for (auto& Signal:SignalSurfaces)
    {
        UMeshComponent* Mesh=Signal.Mesh.Get();
        if (!Mesh) continue;
        int Color=0;
        if (Signal.bArmor)
        {
            const int Team=Signal.Id/4,Plate=Signal.Id%4;
            if (Team<0||Team>1) continue;
            Color=Health[Team]<=0?0:ArmorFlash[Team]==Plate+1?1:bInvulnerable[Team]&&!Blink(3)?0:Team?3:2;
        }
        else
        {
            const int Side=(Signal.Id-200)/38,Segment=(Signal.Id-200)%38;
            if (Side<0||Side>1) continue;
            const int Stage=CoreStage[Side],TeamColor=(SyncOwner>=0?SyncOwner:Side)?2:3;
            const int Goal=FMath::Clamp(FMath::RoundToInt(17.5f+CoreGoal[Side]/5.f),0,35);
            const bool Arc=Segment<36;
            if (bCoreMoving[Side])
                Color=Arc?((Segment+36-FMath::FloorToInt(SimSeconds*18)%36)%36<4?1:0):TeamColor;
            else if (Stage==0||Stage>=7) Color=Arc?0:TeamColor;
            else if (Stage==6) Color=Blink(3)?(Arc?1:TeamColor):0;
            else if (Stage==5) Color=Arc?(Segment==Goal?4:0):TeamColor;
            else if (Stage==4 && FMath::Abs(CoreQ[Side])>2.f)
            {
                const int Current=FMath::Clamp(FMath::RoundToInt(17.5f+CoreQ[Side]/5.f),0,35);
                Color=Arc?(Segment==Goal?TeamColor:Segment==Current?1:0):TeamColor;
            }
            else if (Stage==4) Color=Arc?(Blink(1)?1:0):TeamColor;
            else
            {
                const float Hz=Arc?1.f:Stage==3|| (Stage==2&&Segment==37)?3.f:1.f;
                Color=Blink(Hz)?(Arc?1:TeamColor):0;
            }
        }
        if (Color!=Signal.LastColor)
        {
            for (int Section=0;Section<Mesh->GetNumMaterials();++Section) Mesh->SetMaterial(Section,SignalMaterials[Color]);
            Signal.LastColor=Color;
        }
    }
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
        LastBodiesPerFrame = 0;
        Latest.Reset();
        for (const FRMUeBodyPose& Pose : Bodies)
        {
            Latest.Add(Pose.BodyId, Pose);
            if (Pose.BodyId<100||Pose.BodyId>120) ++LastBodiesPerFrame;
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
                if (Pose.BodyId<100||Pose.BodyId>120) ++Total;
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
                if (Pair.Key>=100&&Pair.Key<=120) continue;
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
    for (int Team=0;Team<2;++Team)
    {
        if (const auto* H=Snapshot.Find(100+Team))
        {
            Health[Team]=FMath::RoundToInt(H->Position.X);MaxHealth[Team]=FMath::RoundToInt(H->Position.Y);
            Damage[Team]=FMath::RoundToInt(H->Position.Z);ArmorFlash[Team]=(H->Flags>>1)&7;
        }
        if (const auto* W=Snapshot.Find(102+Team))
        {
            Shots[Team]=FMath::RoundToInt(W->Position.X);Hits[Team]=FMath::RoundToInt(W->Position.Y);
            Heat[Team]=FMath::RoundToInt(W->Position.Z);bOverheated[Team]=(W->Flags&2)!=0;
            SpeedLock[Team]=(W->Flags&4)?-1:int(W->Flags>>3);
        }
        if (const auto* B=Snapshot.Find(104+Team))
        {
            BaseHealth[Team]=FMath::RoundToInt(B->Position.X);PostHealth[Team]=FMath::RoundToInt(B->Position.Y);
            ControlScore[Team]=FMath::RoundToInt(B->Position.Z);Kills[Team]=B->Flags>>1;
        }
        if (const auto* C=Snapshot.Find(106+Team))
        {
            CoreStage[Team]=(C->Flags>>1)&15;bCoreMoving[Team]=(C->Flags&32)!=0;
            CoreQ[Team]=float(C->Position.X);CoreLevel[Team]=FMath::RoundToInt(C->Position.Y);
            CoreGoal[Team]=float((C->Flags>>6)&255)-90.f;
            Coins[1-Team]=FMath::RoundToInt(C->Position.Z);
        }
        if (const auto* R=Snapshot.Find(109+Team))
        {
            ReviveLeft[Team]=float(R->Position.X);ReviveCost[Team]=FMath::RoundToInt(R->Position.Z);
            bWeak[Team]=(R->Flags&2)!=0;bInvulnerable[Team]=(R->Flags&4)!=0;
        }
        if (Team==0)
        {
            Drill=0;
            if (const auto* Task=Snapshot.Find(120))
            {
                Drill=(Task->Flags>>1)&3;
                DrillState=(Task->Flags>>3)&3;
                DrillTime=Task->Position.X;
                DrillLimit=Task->Position.Y;
                DrillCount=FMath::RoundToInt(Task->Position.Z);
            }
            if (const auto* Buff=Snapshot.Find(118))
            {
                ActiveZone=(Buff->Flags>>1)&7;
                Defense=FMath::RoundToInt(Buff->Position.X);
                Reserve=FMath::RoundToInt(Buff->Position.Y);
                ExtraCooling=FMath::RoundToInt(Buff->Position.Z);
            }
            if (const auto* Stock=Snapshot.Find(116))
            {
                Shop=Stock->Flags;
                Ammo=FMath::RoundToInt(Stock->Position.X);
                AmmoWait=Stock->Position.Y;
                HealWait=Stock->Position.Z;
            }
        }
        if (const auto* Drive=Snapshot.Find(114+Team))
        {
            DriveFlags[Team]=Drive->Flags;
            ChassisWatts[Team]=Drive->Position.X;
            BufferJ[Team]=Drive->Position.Y;
            CapPercent[Team]=Drive->Position.Z;
        }
        if (const auto* A=Snapshot.Find(112+Team))
        {
            SocketOffset[Team]=float(A->Position.X);SocketAngle[Team]=float(A->Position.Y);
        }
    }
    if (const auto* M=Snapshot.Find(108)) MatchResult=(M->Flags>>1)-1;
    if (const auto* S=Snapshot.Find(111))
    {
        SyncOwner=FMath::RoundToInt(S->Position.X);SyncLeft=float(S->Position.Y);bCompetition=S->Position.Z>.5;
        bSyncConfirmed[0]=(S->Flags&2)!=0;bSyncConfirmed[1]=(S->Flags&4)!=0;
        SyncStep=(S->Flags>>3)&7;bSyncFailed=(S->Flags&64)!=0;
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
        if (Pair.Key==74 || (Pair.Key>=58 && Pair.Key<70) || (Pair.Key>=75 && Pair.Key<99))
        {
            const bool Hidden=(Pose->Flags&1)==0;
            if (Actor->IsHidden()!=Hidden) Actor->SetActorHiddenInGame(Hidden);
        }
        if (!Actor->GetActorTransform().Equals(Target,.001)) Actor->SetActorTransform(Target, false, nullptr, ETeleportType::TeleportPhysics);
    }
    UpdateSignals();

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
