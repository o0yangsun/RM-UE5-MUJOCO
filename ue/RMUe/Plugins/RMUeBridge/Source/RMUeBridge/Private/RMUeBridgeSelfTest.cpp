// Self-contained end-to-end test: spawns a tagged actor, drives it from the live
// pose stream, then checks the actor actually landed on the decoded pose.
//
//   UnrealEditor-Cmd.exe <project>.uproject -nullrhi -unattended \
//       -ExecCmds="RMUE.SelfTest 8 45100" -abslog=selftest.log
//
// Usage: RMUE.SelfTest [seconds=8] [port=45100]
//
// This is the headless equivalent of "drop a cube in the level, tag it RMUE:1,
// add the receiver component and watch it move".

#include "CoreMinimal.h"
#include "Containers/Ticker.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "GameFramework/Actor.h"
#include "RMUePoseReceiver.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
    struct FSelfTestState
    {
        TWeakObjectPtr<AActor> Driven;
        TWeakObjectPtr<AActor> Host;
        TWeakObjectPtr<URMUePoseReceiver> Receiver;
        FVector SpawnLocation = FVector::ZeroVector;
        double Elapsed = 0.0;
        double Duration = 8.0;
        int32 BodyId = 1;
        bool bReported = false;
    };
}

static void RMUeSelfTest(const TArray<FString>& Args, UWorld* World, FOutputDevice& Ar)
{
    if (World == nullptr)
    {
        Ar.Logf(TEXT("[RMUE] selftest: no world"));
        return;
    }

    const double Seconds = Args.Num() > 0 ? FCString::Atof(*Args[0]) : 8.0;
    const int32 Port = Args.Num() > 1 ? FCString::Atoi(*Args[1]) : 45100;
    const int32 BodyId = Args.Num() > 2 ? FCString::Atoi(*Args[2]) : 1;

    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    Params.ObjectFlags |= RF_Transient;

    // 1) the actor that should be driven, tagged like the docs tell users to tag
    AActor* Driven = World->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
    if (Driven == nullptr)
    {
        Ar.Logf(TEXT("[RMUE] selftest: failed to spawn target actor"));
        return;
    }
    USceneComponent* DrivenRoot = NewObject<USceneComponent>(Driven, TEXT("Root"));
    Driven->SetRootComponent(DrivenRoot);
    DrivenRoot->RegisterComponent();
    Driven->Tags.Add(FName(*FString::Printf(TEXT("RMUE:%d"), BodyId)));

    // 2) a host actor carrying the receiver, parked far away
    const FTransform HostAt(FRotator::ZeroRotator, FVector(0.f, 0.f, -100000.f));
    AActor* Host = World->SpawnActor<AActor>(AActor::StaticClass(), HostAt, Params);
    URMUePoseReceiver* Receiver = Host ? NewObject<URMUePoseReceiver>(Host, TEXT("PoseReceiver")) : nullptr;
    if (Receiver == nullptr)
    {
        Ar.Logf(TEXT("[RMUE] selftest: failed to create receiver"));
        return;
    }
    Receiver->Port = Port;
    Receiver->bApplyToActors = true;
    Host->AddInstanceComponent(Receiver);
    Receiver->RegisterComponent();
    Receiver->BindTaggedActors();
    Receiver->StartReceiver();

    Ar.Logf(TEXT("[RMUE] selftest start: seconds=%.1f port=%d body=%d"), Seconds, Port, BodyId);

    TSharedPtr<FSelfTestState> State = MakeShared<FSelfTestState>();
    State->Driven = Driven;
    State->Host = Host;
    State->Receiver = Receiver;
    State->SpawnLocation = Driven->GetActorLocation();
    State->Duration = Seconds;
    State->BodyId = BodyId;

    FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateLambda([State, ArPtr = &Ar](float DeltaTime) -> bool
    {
        State->Elapsed += DeltaTime;

        AActor* Target = State->Driven.Get();
        URMUePoseReceiver* Rec = State->Receiver.Get();
        if (Target == nullptr || Rec == nullptr)
        {
            return false;
        }

        const FVector Now = Target->GetActorLocation();
        const double SinceStart = FVector::Dist(Now, State->SpawnLocation);

        if (State->Elapsed < State->Duration)
        {
            // Editor worlds with -nullrhi do not tick actor components, so drive the
            // same apply path the component's TickComponent uses.
            Rec->ApplyLatestNow();
            return true;
        }

        if (State->bReported)
        {
            return false;
        }
        State->bReported = true;

        FRMUeBodyPose Decoded;
        const bool bHavePose = Rec->TryGetPose(State->BodyId, Decoded);
        const double ErrCm = bHavePose ? FVector::Dist(Now, Decoded.Position) : -1.0;
        const int32 Lost = Rec->GetLostFrameCount();
        const int32 PerFrame = Rec->GetBodiesPerFrame();

        const bool bMoved = SinceStart > 20.0;
        const bool bOnPose = bHavePose && ErrCm < 2.0;
        const bool bClean = Lost == 0 && PerFrame > 0;
        const bool bPass = bMoved && bOnPose && bClean;

        UE_LOG(LogTemp, Display,
               TEXT("[RMUE] selftest RESULT %s moved_cm=%.1f actor=(%.2f, %.2f, %.2f) decoded=(%.2f, %.2f, %.2f) err_cm=%.3f bodies=%d lost=%d"),
               bPass ? TEXT("PASS") : TEXT("FAIL"), SinceStart,
               Now.X, Now.Y, Now.Z,
               Decoded.Position.X, Decoded.Position.Y, Decoded.Position.Z,
               ErrCm, PerFrame, Lost);

        Rec->StopReceiver();
        return false;
    }), 0.25f);
}

static FAutoConsoleCommandWithWorldArgsAndOutputDevice GRMUeSelfTest(
    TEXT("RMUE.SelfTest"),
    TEXT("Spawn a tagged actor, drive it from the pose stream, verify the result. "
         "Usage: RMUE.SelfTest [seconds] [port] [body_id]"),
    FConsoleCommandWithWorldArgsAndOutputDeviceDelegate::CreateStatic(&RMUeSelfTest));
