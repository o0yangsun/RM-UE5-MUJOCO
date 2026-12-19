// RMUE.Host -- spawn a receiver host actor into the CURRENT world (works in the
// editor world, where no actor carries the component yet).
//
//   UnrealEditor.exe <project> -ExecCmds="RMUE.Host 45100"
//
// Editor worlds never call BeginPlay, so the component lazily binds/starts on
// its first tick (see URMUePoseReceiver::TickComponent).

#include "CoreMinimal.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Containers/Ticker.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "RMUePoseReceiver.h"

namespace
{
    // PIE 优先：PIE 在跑时把位姿送进 PIE 世界，否则用命令传入的编辑器世界。
    // 不直接用 GEditor->PlayWorld，是为了让插件保持 runtime-only（不依赖 UnrealEd）。
    UWorld* ResolveActiveWorld(UWorld* Fallback)
    {
        if (GEngine != nullptr)
        {
            for (const FWorldContext& Ctx : GEngine->GetWorldContexts())
            {
                if (Ctx.WorldType == EWorldType::PIE && Ctx.World() != nullptr)
                {
                    return Ctx.World();
                }
            }
        }
        return Fallback;
    }

    AActor* FindHost(UWorld* World)
    {
        for (TActorIterator<AActor> It(World); It; ++It)
        {
            if (It->GetActorLabel() == TEXT("RMUeHost"))
            {
                return *It;
            }
        }
        return nullptr;
    }

    void RMUeHost(const TArray<FString>& Args, UWorld* World, FOutputDevice& Ar)
    {
        // 命令自带的世界可能是编辑器世界；PIE 在跑时优先绑 PIE 世界
        World = ResolveActiveWorld(World);
        if (World == nullptr)
        {
            Ar.Logf(TEXT("[RMUE] host: no world"));
            return;
        }
        const int32 Port = Args.Num() > 0 ? FCString::Atoi(*Args[0]) : 45100;

        AActor* Host = FindHost(World);
        if (Host == nullptr)
        {
            FActorSpawnParameters Params;
            Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
            Host = World->SpawnActor<AActor>(AActor::StaticClass(), FTransform::Identity, Params);
        }
        if (Host == nullptr)
        {
            Ar.Logf(TEXT("[RMUE] host: spawn failed"));
            return;
        }

        URMUePoseReceiver* Receiver = Host->FindComponentByClass<URMUePoseReceiver>();
        if (Receiver == nullptr)
        {
            Receiver = NewObject<URMUePoseReceiver>(Host, TEXT("RMUeReceiver"));
            Receiver->Port = Port;
            Receiver->RegisterComponent();
            Host->AddInstanceComponent(Receiver);
        }
        else
        {
            Receiver->Port = Port;
        }
#if WITH_EDITOR
        Host->SetActorLabel(TEXT("RMUeHost"));
#endif

        // Editor worlds do not reliably tick actor components, so wire the
        // receiver up here and drive it from the core ticker (always runs).
        static FTSTicker::FDelegateHandle DriveHandle;
        if (DriveHandle.IsValid())
        {
            FTSTicker::GetCoreTicker().RemoveTicker(DriveHandle);
        }
        Receiver->BindTaggedActors();
        Receiver->StartReceiver();
        TWeakObjectPtr<URMUePoseReceiver> WeakReceiver(Receiver);
        TWeakObjectPtr<UWorld> EditorWorldWeak(World);
        DriveHandle = FTSTicker::GetCoreTicker().AddTicker(
            FTickerDelegate::CreateLambda([WeakReceiver, EditorWorldWeak](float) -> bool
            {
                URMUePoseReceiver* R = WeakReceiver.Get();
                if (R == nullptr)
                {
                    return false;
                }
                // PIE 进出时自动改绑：PIE 启动 -> 绑 PIE 世界；PIE 结束 -> 回到编辑器世界
                UWorld* Desired = ResolveActiveWorld(EditorWorldWeak.Get());
                if (Desired != nullptr && Desired != R->GetBoundWorld())
                {
                    R->BindTaggedActorsInWorld(Desired);
                }
                R->ApplyLatestNow();
                return true;
            }));

        Ar.Logf(TEXT("[RMUE] host ready at port %d (world=%s)"), Port, *World->GetName());
        UE_LOG(LogTemp, Display, TEXT("[RMUE] host ready at port %d (world=%s, type=%d)"),
               Port, *World->GetName(), static_cast<int32>(World->WorldType));
    }

    FAutoConsoleCommandWithWorldArgsAndOutputDevice GRMUeHost(
        TEXT("RMUE.Host"),
        TEXT("Spawn/refresh the pose receiver host actor. Usage: RMUE.Host [port]"),
        FConsoleCommandWithWorldArgsAndOutputDeviceDelegate::CreateStatic(&RMUeHost));
}
