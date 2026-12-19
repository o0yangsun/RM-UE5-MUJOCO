// RMUE.Shot -- delayed screenshots, so automated runs capture real frames.
//
// HighResShot issued from -ExecCmds fires on frame 0, before scene proxies and
// shaders are ready, which yields a black or green image and makes automated
// rendering checks meaningless. This waits until the world has been running for
// N seconds, then asks for a screenshot.
//
// Both editor and -game runs are supported: the editor world is used when no
// game/PIE world exists (an editor session otherwise never fires at all).
//
//   UnrealEditor.exe <project> -ExecCmds="RMUE.Shot 25,35,45 1280 720 cap"
//     -> Saved/Screenshots/WindowsEditor/cap_25.png, cap_35.png, cap_45.png

#include "CoreMinimal.h"
#include "Containers/Ticker.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Misc/Paths.h"
#include "UnrealClient.h"

namespace
{
    static UWorld* RMUePickWorld()
    {
        // Prefer a running game world, then PIE, then the editor world.
        for (const EWorldType::Type Want : {EWorldType::Game, EWorldType::PIE, EWorldType::Editor})
        {
            for (const FWorldContext& Ctx : GEngine->GetWorldContexts())
            {
                if (Ctx.World() && Ctx.WorldType == Want)
                {
                    return Ctx.World();
                }
            }
        }
        return nullptr;
    }

    struct FShotPlan
    {
        TArray<double> Delays;
        TArray<bool> Fired;
        int32 Width = 1280;
        int32 Height = 720;
        FString Base = TEXT("rmue_shot");
    };

    void RMUeShot(const TArray<FString>& Args, UWorld* /*World*/, FOutputDevice& Ar)
    {
        TSharedPtr<FShotPlan> Plan = MakeShared<FShotPlan>();
        Plan->Width = Args.Num() > 1 ? FCString::Atoi(*Args[1]) : 1280;
        Plan->Height = Args.Num() > 2 ? FCString::Atoi(*Args[2]) : 720;
        Plan->Base = Args.Num() > 3 ? Args[3] : TEXT("rmue_shot");

        const FString DelayList = Args.Num() > 0 ? Args[0] : TEXT("20");
        TArray<FString> Parts;
        DelayList.ParseIntoArray(Parts, TEXT(","), true);
        for (const FString& Part : Parts)
        {
            const double D = FCString::Atod(*Part);
            if (D > 0.0)
            {
                Plan->Delays.Add(D);
                Plan->Fired.Add(false);
            }
        }
        if (Plan->Delays.Num() == 0)
        {
            Plan->Delays.Add(20.0);
            Plan->Fired.Add(false);
        }

        Ar.Logf(TEXT("[RMUE] shot armed: %d timepoints, dir=%s"), Plan->Delays.Num(),
                *FPaths::ScreenShotDir());
        UE_LOG(LogTemp, Display, TEXT("[RMUE] shot armed: %d timepoints, dir=%s"), Plan->Delays.Num(),
               *FPaths::ScreenShotDir());

        FTSTicker::GetCoreTicker().AddTicker(
            FTickerDelegate::CreateLambda([Plan](float) -> bool
            {
                UWorld* W = RMUePickWorld();
                if (W == nullptr)
                {
                    return true;
                }

                const double Now = W->GetTimeSeconds();
                int32 Remaining = 0;
                for (int32 i = 0; i < Plan->Delays.Num(); ++i)
                {
                    if (Plan->Fired[i])
                    {
                        continue;
                    }
                    if (Now < Plan->Delays[i])
                    {
                        ++Remaining;
                        continue;
                    }

                    Plan->Fired[i] = true;
                    const FString Name =
                        FString::Printf(TEXT("%s_%d.png"), *Plan->Base, FMath::RoundToInt(Plan->Delays[i]));
                    FScreenshotRequest::RequestScreenshot(Name, false, false);
                    UE_LOG(LogTemp, Display, TEXT("[RMUE] shot '%s' requested at world t=%.2fs"),
                           *Name, Now);
                }
                return Remaining > 0;
            }),
            0.0f);
    }

    FAutoConsoleCommandWithWorldArgsAndOutputDevice GRMUeShot(
        TEXT("RMUE.Shot"),
        TEXT("Delayed screenshots. Usage: RMUE.Shot <delay[,delay...]> [w] [h] [basename]"),
        FConsoleCommandWithWorldArgsAndOutputDeviceDelegate::CreateStatic(&RMUeShot));
}
