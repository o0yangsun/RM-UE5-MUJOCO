#include "RMUeBridge.h"

#include "Containers/Ticker.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "HAL/PlatformFileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Modules/ModuleManager.h"

IMPLEMENT_MODULE(FRMUeBridgeModule, RMUeBridge)

namespace
{
    // File command channel.
    //
    // Typing into the editor console from an external process is unreliable:
    // focus, IME and the console toggle all interfere, and a dropped keystroke
    // looks exactly like "the command did nothing". Writing a file is
    // deterministic, so automation talks to a live editor through this instead:
    //
    //   echo py exec(open(r"D:/RM/ue/x.py").read()) > Saved/rmue_cmd.txt
    //
    // One command per line, executed on the game thread, file deleted after.
    FTSTicker::FDelegateHandle GCmdWatchHandle;

    bool PollCommandFile(float)
    {
        IPlatformFile& Files = FPlatformFileManager::Get().GetPlatformFile();
        const FString Path = FPaths::ProjectDir() / TEXT("Saved/rmue_cmd.txt");
        if (!Files.FileExists(*Path))
        {
            return true;
        }

        FString Text;
        if (!FFileHelper::LoadFileToString(Text, *Path))
        {
            return true;
        }
        Files.DeleteFile(*Path);

        UWorld* World = nullptr;
        for (const FWorldContext& Ctx : GEngine->GetWorldContexts())
        {
            if (Ctx.World() != nullptr && Ctx.WorldType == EWorldType::Editor)
            {
                World = Ctx.World();
                break;
            }
        }
        if (World == nullptr)
        {
            UE_LOG(LogTemp, Warning, TEXT("[RMUE] filecmd: no editor world, %d line(s) dropped"), 1);
            return true;
        }

        TArray<FString> Lines;
        Text.ParseIntoArrayLines(Lines, true);
        for (const FString& Raw : Lines)
        {
            const FString Cmd = Raw.TrimStartAndEnd();
            if (Cmd.IsEmpty() || Cmd.StartsWith(TEXT("#")))
            {
                continue;
            }
            UE_LOG(LogTemp, Display, TEXT("[RMUE] filecmd: %s"), *Cmd);
            GEngine->Exec(World, *Cmd);
        }
        return true;
    }
}

void FRMUeBridgeModule::StartupModule()
{
#if WITH_EDITOR
    GCmdWatchHandle = FTSTicker::GetCoreTicker().AddTicker(
        FTickerDelegate::CreateStatic(&PollCommandFile), 0.5f);
    UE_LOG(LogTemp, Display, TEXT("[RMUE] file command channel: Saved/rmue_cmd.txt"));
#endif
}

void FRMUeBridgeModule::ShutdownModule()
{
    if (GCmdWatchHandle.IsValid())
    {
        FTSTicker::GetCoreTicker().RemoveTicker(GCmdWatchHandle);
        GCmdWatchHandle.Reset();
    }
}
