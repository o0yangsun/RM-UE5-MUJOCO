#include "RMUePosePawn.h"

#include "Camera/CameraComponent.h"
#include "UnrealClient.h"
#include "RenderTimer.h"
#include "DynamicRHI.h"
#include "RMUePoseReceiver.h"
#include "Engine/World.h"
#include "Engine/GameViewportClient.h"

#include "Components/InputComponent.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Sockets.h"
#include "SocketSubsystem.h"

namespace
{
    constexpr int32 kJointCount = 6;
    constexpr int32 kPacketSize = 32;      // <4s I 6f

    // RMC2: 32-bit command flags, followed by six float32 joint targets.
    void PackControl(uint8* Out, int32 Keys, const TArray<float>& Joints)
    {
        FMemory::Memset(Out, 0, kPacketSize);
        FMemory::Memcpy(Out, "RMC2", 4);
        Out[4] = static_cast<uint8>(Keys & 0xFF);
        Out[5] = static_cast<uint8>((Keys >> 8) & 0xFF);
        Out[6] = static_cast<uint8>((Keys >> 16) & 0xFF);
        Out[7] = static_cast<uint8>((Keys >> 24) & 0xFF);
        for (int32 i = 0; i < kJointCount; ++i)
        {
            const float V = i < Joints.Num() ? Joints[i] : 0.0f;
            FMemory::Memcpy(Out + 8 + i * 4, &V, 4);
        }
    }
}

ARMUePosePawn::ARMUePosePawn()
{
    PrimaryActorTick.bCanEverTick = true;
    bTrial = FParse::Param(FCommandLine::Get(),TEXT("RMTrial"));
    bHeavyVehicle = FParse::Param(FCommandLine::Get(),TEXT("RMPlayerHeavy"));
    ViewIndex = FParse::Param(FCommandLine::Get(),TEXT("RMChase"))?1:0;
    bIntroEnabled = FParse::Param(FCommandLine::Get(),TEXT("RMIntro"));

    Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("RMUeCamera"));
    SetRootComponent(Camera);
    Camera->bUsePawnControlRotation = false;
    Camera->PostProcessSettings.bOverride_AutoExposureBias = true;
    Camera->PostProcessSettings.AutoExposureBias = -.7f;
    Camera->PostProcessSettings.bOverride_BloomIntensity = true;
    Camera->PostProcessSettings.BloomIntensity = .14f;

    // 收纳姿态（与源 HTML 关节面板一致）
    Joints = {0.0f, 1.0647f, 2.62f, 0.0f, 0.0f, -1.5708f};
    if (bHeavyVehicle) Joints.Init(0.f,6);
}

void ARMUePosePawn::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
    Super::SetupPlayerInputComponent(PlayerInputComponent);
    if (PlayerInputComponent == nullptr)
    {
        return;
    }
    if (bHeavyVehicle)
    {
        if (auto* PC=Cast<APlayerController>(GetController()))
        {
            PC->SetInputMode(FInputModeGameOnly());
            PC->bShowMouseCursor=false;
        }
        if (auto* Viewport=GetWorld()->GetGameViewport())
            Viewport->SetMouseCaptureMode(EMouseCaptureMode::CapturePermanently_IncludingInitialMouseDown);
    }

    struct FKeyPair { FKey Key; void (ARMUePosePawn::*Down)(); void (ARMUePosePawn::*Up)(); };
    const FKeyPair Pairs[] = {
        {EKeys::W, &ARMUePosePawn::Wdown, &ARMUePosePawn::Wup},
        {EKeys::S, &ARMUePosePawn::Sdown, &ARMUePosePawn::Sup},
        {EKeys::A, &ARMUePosePawn::Adown, &ARMUePosePawn::Aup},
        {EKeys::D, &ARMUePosePawn::Ddown, &ARMUePosePawn::Dup},
        {EKeys::Q, &ARMUePosePawn::Qdown, &ARMUePosePawn::Qup},
        {EKeys::E, &ARMUePosePawn::Edown, &ARMUePosePawn::Eup},
    };
    for (const FKeyPair& P : Pairs)
    {
        PlayerInputComponent->BindKey(P.Key, IE_Pressed, this, P.Down);
        PlayerInputComponent->BindKey(P.Key, IE_Released, this, P.Up);
    }

    if (FParse::Param(FCommandLine::Get(),TEXT("RMTraining")))
    {
        PlayerInputComponent->BindKey(EKeys::F, IE_Pressed, this, &ARMUePosePawn::Core);
        PlayerInputComponent->BindKey(EKeys::SpaceBar, IE_Pressed, this, &ARMUePosePawn::ActivateRune);
        PlayerInputComponent->BindKey(EKeys::B, IE_Pressed, this, &ARMUePosePawn::Armor);
        PlayerInputComponent->BindKey(EKeys::N, IE_Pressed, this, &ARMUePosePawn::StopPost);
        PlayerInputComponent->BindKey(EKeys::Tab, IE_Pressed, this, &ARMUePosePawn::Side);
        PlayerInputComponent->BindKey(EKeys::U, IE_Pressed, this, &ARMUePosePawn::ReleaseUnit);
        PlayerInputComponent->BindKey(EKeys::P, IE_Pressed, this, &ARMUePosePawn::SpawnTrainingCell);
        PlayerInputComponent->BindKey(EKeys::C, IE_Pressed, this, &ARMUePosePawn::ConfirmAssembly);
        PlayerInputComponent->BindKey(EKeys::I, IE_Pressed, this, &ARMUePosePawn::BuyRevive);
        PlayerInputComponent->BindKey(EKeys::Enter, IE_Pressed, this, &ARMUePosePawn::StartMatch);
        PlayerInputComponent->BindKey(EKeys::M, IE_Pressed, this, &ARMUePosePawn::FieldView);
    }
    PlayerInputComponent->BindKey(EKeys::H, IE_Pressed, this, &ARMUePosePawn::Home);
    PlayerInputComponent->BindKey(EKeys::T, IE_Pressed, this, &ARMUePosePawn::ResetRound);
    PlayerInputComponent->BindKey(EKeys::V, IE_Pressed, this, &ARMUePosePawn::CycleView);
    PlayerInputComponent->BindKey(EKeys::F1, IE_Pressed, this, &ARMUePosePawn::ToggleControls);
    PlayerInputComponent->BindKey(EKeys::G, IE_Pressed, this, &ARMUePosePawn::ToggleGrip);
    if (bHeavyVehicle) PlayerInputComponent->BindKey(EKeys::LeftMouseButton, IE_Pressed, this, &ARMUePosePawn::FireHeavy);
    PlayerInputComponent->BindKey(EKeys::One, IE_Pressed, this, &ARMUePosePawn::J1);
    PlayerInputComponent->BindKey(EKeys::Two, IE_Pressed, this, &ARMUePosePawn::J2);
    PlayerInputComponent->BindKey(EKeys::Three, IE_Pressed, this, &ARMUePosePawn::J3);
    PlayerInputComponent->BindKey(EKeys::Four, IE_Pressed, this, &ARMUePosePawn::J4);
    PlayerInputComponent->BindKey(EKeys::Five, IE_Pressed, this, &ARMUePosePawn::J5);
    PlayerInputComponent->BindKey(EKeys::Six, IE_Pressed, this, &ARMUePosePawn::J6);

    UE_LOG(LogTemp, Display, TEXT("[RMUE] pawn input bound (W/S/A/D/Q/E, 1-6)"));
}

AActor* ARMUePosePawn::FindTagged(int32 Id) const
{
    const FName Wanted(*FString::Printf(TEXT("RMUE:%d"), Id));
    UWorld* World = GetWorld();
    if (World == nullptr)
    {
        return nullptr;
    }
    for (TActorIterator<AActor> It(World); It; ++It)
    {
        if (It->ActorHasTag(Wanted))
        {
            return *It;
        }
    }
    return nullptr;
}

void ARMUePosePawn::EnsureSocket()
{
    if (Socket != nullptr)
    {
        return;
    }
    ISocketSubsystem* Sub = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM);
    if (Sub == nullptr)
    {
        return;
    }
    Socket = Sub->CreateSocket(NAME_DGram, TEXT("RMUeControl"), false);
}

void ARMUePosePawn::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);

    // 关节：[ ] 调选中关节（放到 Tick 里做速率控制）
    APlayerController* PC = Cast<APlayerController>(GetController());
    if (PC != nullptr)
    {
        const bool bShift=PC->IsInputKeyDown(EKeys::LeftShift) || PC->IsInputKeyDown(EKeys::RightShift);
        if (PC->WasInputKeyJustPressed(EKeys::J)) PressedSinceSend|=1<<22;
        if (PC->WasInputKeyJustPressed(EKeys::L)) PressedSinceSend|=1<<23;
        Keys = PC->IsInputKeyDown(EKeys::R) ? Keys | (1<<21) : Keys & ~(1<<21);
        Keys = !bHeavyVehicle && PC->IsInputKeyDown(EKeys::K) ? Keys | (1<<20) : Keys & ~(1<<20);
        Keys = bShift ? Keys | 32768 : Keys & ~32768;
        if (bHeavyVehicle)
        {
            Keys=PC->IsInputKeyDown(EKeys::LeftMouseButton)?Keys|262144:Keys&~262144;
            if (!bShowControls && !IsIntroPlaying())
            {
                float DX=0,DY=0;
                PC->GetInputMouseDelta(DX,DY);
                const float Sensitivity=PC->IsInputKeyDown(EKeys::RightMouseButton)?.0016f:.004f;
                Joints[0]+=Sensitivity*DX;
                Joints[1]=FMath::Clamp(Joints[1]-Sensitivity*DY,-.2617994f,.6108652f);
                if (!FMath::IsNearlyZero(DX)||!FMath::IsNearlyZero(DY)) bHoming=false;
            }
        }
        if (PC->IsInputKeyDown(EKeys::RightBracket) || PC->IsInputKeyDown(EKeys::LeftBracket))
        {
            bHoming = false;
            const float Dir = PC->IsInputKeyDown(EKeys::RightBracket) ? 1.0f : -1.0f;
            const int32 J = FMath::Clamp(GetJoint() - 1, 0, kJointCount - 1);
            // HTML firmware bounds transformed to CAD joint coordinates.
            static constexpr float MinJ[] = {-2.4f,-1.052802449f,-.032006122f,-3.14f,-1.570796327f};
            static constexpr float MaxJ[] = {2.4f,1.097197551f,2.667993878f,3.14f,1.570796327f};
            Joints[J] += Dir * (bShift ? .15f : .9f) * FMath::Min(.08f,DeltaSeconds);
            if (bHeavyVehicle)
            {
                if (J==1) Joints[J]=FMath::Clamp(Joints[J],-.2617994f,.6108652f);
            }
            else if (J<5) Joints[J] = FMath::Clamp(Joints[J],MinJ[J],MaxJ[J]);
        }
    }

    if (bHoming)
    {
        const float Targets[] = {0.f,1.0647f,2.62f,0.f,0.f,-1.5708f};
        bHoming = false;
        for (int i=0;i<6;++i)
        {
            const float HomeTarget=bHeavyVehicle?0.f:Targets[i];
            const float Target=((bHeavyVehicle&&i==0)||(!bHeavyVehicle&&i==5)) ? Joints[i]+FMath::FindDeltaAngleRadians(Joints[i],HomeTarget) : HomeTarget;
            Joints[i] = FMath::FInterpConstantTo(Joints[i], Target, DeltaSeconds, .8f);
            bHoming |= !FMath::IsNearlyEqual(Joints[i],Target);
        }
    }
    if (ResetUntil > FPlatformTime::Seconds())
    {
        LastSample = -1;
        Speed = 0;
        bCut = true;
    }
    UpdateView(DeltaSeconds, PC);
    if (bTrial && !IsIntroPlaying()) RunTrial();
    SendControl();

    const double Now = FPlatformTime::Seconds();
    if (LastFrameAt > 0)
    {
        FrameTimes.Add(float((Now-LastFrameAt)*1000));
        if (bTrial)
        {
            GameMs += FPlatformTime::ToMilliseconds(GGameThreadTime);
            RenderMs += FPlatformTime::ToMilliseconds(GRenderThreadTime);
            GpuMs += FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles());
        }
    }
    LastFrameAt = Now;
    if (FrameTimes.Num() >= 300)
    {
        FrameTimes.Sort();
        UE_LOG(LogTemp,Display,TEXT("[RMUE] 300 frames p50=%.2fms p95=%.2fms sim=%.2fs"),
               FrameTimes[149],FrameTimes[284],SimulationTime);
        if (bTrial)
        {
            UE_LOG(LogTemp,Display,TEXT("[RMUE] mean game=%.2fms render=%.2fms gpu=%.2fms focused=%d"),
                   GameMs/300.,RenderMs/300.,GpuMs/300.,FApp::HasFocus()?1:0);
            GameMs = RenderMs = GpuMs = 0;
        }
        FrameTimes.Reset();
    }
    LogAccum += DeltaSeconds;
    if (LogAccum >= 3.0f)
    {
        LogAccum = 0.0f;
        UE_LOG(LogTemp, Display, TEXT("[RMUE] pie keys=%d sel=J%d J=%.2f"),
               Keys, SelectedJoint, Joints[FMath::Clamp(SelectedJoint - 1, 0, kJointCount - 1)]);
    }
}

void ARMUePosePawn::SendControl()
{
    EnsureSocket();
    if (Socket == nullptr)
    {
        return;
    }

    uint8 Buffer[kPacketSize] = {};
    const double Now = FPlatformTime::Seconds();
    const int32 Command = Now < ResetUntil ? 128 :
        (IsIntroPlaying() || bShowControls ? (Keys&64) : (Keys | PressedSinceSend));
    PressedSinceSend = 0;
    PackControl(Buffer, Command, Joints);

    if (!CachedAddr || BridgeAddress != LastAddress || ControlPort != LastPort)
    {
        bool bValid = false;
        auto Addr = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->CreateInternetAddr();
        Addr->SetIp(*BridgeAddress, bValid);
        if (!bValid) return;
        Addr->SetPort(ControlPort);
        CachedAddr = Addr;
        LastAddress = BridgeAddress;
        LastPort = ControlPort;
    }
    int32 Sent = 0;
    Socket->SendTo(Buffer, sizeof(Buffer), Sent, *CachedAddr);
}

void ARMUePosePawn::EndPlay(const EEndPlayReason::Type Reason)
{
    if (Socket)
    {
        PressedSinceSend = 0;
        Keys &= 64;
        SendControl();
        Socket->Close();
        ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->DestroySocket(Socket);
        Socket = nullptr;
    }
    Super::EndPlay(Reason);
}

void ARMUePosePawn::ToggleGrip()
{
    Keys ^= 64;
}

void ARMUePosePawn::Home()
{
    bHoming = true;
}

void ARMUePosePawn::FieldView()
{
    ViewIndex=ViewIndex<4 || ViewIndex==9 ? 4 : ViewIndex+1;
    LookPitch=LookYaw=Zoom=0;
    bCut=true;
}

void ARMUePosePawn::RunTrial()
{
    auto* R=ReceiverRef.Get();
    if (!R || !bConnected) return;
    if (TrialStart<0) TrialStart=SimulationTime;
    const double Time=SimulationTime-TrialStart;
    if (bHeavyVehicle && R->bCompetition)
    {
        if (TrialStage==0 && Time>.25)
        {
            PressedSinceSend|=16384;
            ++TrialStage;
        }
        else if (TrialStage==1 && R->bRunning)
        {
            PressedSinceSend|=1<<22;
            ++TrialStage;
        }
        else if (TrialStage==2 && R->AmmoWait>0)
        {
            UE_LOG(LogTemp,Display,TEXT("[RMUE] ordered ammo wait=%.2f"),R->AmmoWait);
            ++TrialStage;
        }
        else if (TrialStage==3 && R->Ammo==10)
        {
            PressedSinceSend|=262144;
            ++TrialStage;
        }
        else if (TrialStage==4 && R->Ammo==9 && R->Shots[0]==1)
        {
            UE_LOG(LogTemp,Display,TEXT("[RMUE] competition ammo=9 shot=1 drill=%d"),R->Drill);
            FScreenshotRequest::RequestScreenshot(TEXT("MatchDrive"),true,false);
            ++TrialStage;
        }
        if (Time>10.) FPlatformMisc::RequestExit(false);
        return;
    }
    if (bHeavyVehicle)
    {
        if (TrialStage==0 && Time>1.)
        {
            ViewIndex=1; ArmLength=150; LookYaw=42; bCut=true; TrialStage++;
        }
        else if (TrialStage==1 && Time>1.6)
        {
            TrialStage++;
            FScreenshotRequest::RequestScreenshot(TEXT("HeavyChase"),false,false);
        }
        else if (TrialStage==2 && Time>2.2)
        {
            ViewIndex=0; Joints[0]=.22f; Joints[1]=.12f; bCut=true; TrialStage++;
        }
        else if (TrialStage==3 && Time>3.)
        {
            TrialStage++;
            FScreenshotRequest::RequestScreenshot(TEXT("HeavyAim"),false,false);
        }
        else if (TrialStage==4 && Time>3.5)
        {
            PressedSinceSend|=262144; TrialStage++;
        }
        else if (TrialStage==5 && R->Points[0]>=1)
        {
            TrialStage++;
            UE_LOG(LogTemp,Display,TEXT("[RMUE] heavy trial shot=%d hits=%d bodies=%d"),R->Points[0],R->Points[1],R->GetBodiesPerFrame());
            FScreenshotRequest::RequestScreenshot(TEXT("HeavyFire"),false,false);
        }
        else if (TrialStage==6 && Time>5.)
        {
            ViewIndex=8; LookYaw=LookPitch=Zoom=0; bCut=true; PressedSinceSend|=256; TrialStage++;
        }
        else if (TrialStage==7 && R->bCoreMoving[0])
        {
            TrialStage++;
            FScreenshotRequest::RequestScreenshot(TEXT("CoreLampMoving"),false,false);
        }
        else if (TrialStage==8 && R->CoreStage[0]==1 && !R->bCoreMoving[0])
        {
            TrialStage++;
            UE_LOG(LogTemp,Display,TEXT("[RMUE] core lamp trial READY"));
            FScreenshotRequest::RequestScreenshot(TEXT("CoreLampReady"),false,false);
        }
        else if (TrialStage==9 && Time>9.)
        {
            PressedSinceSend|=256|32768; TrialStage++;
        }
        else if (TrialStage==10 && Time>9.4 && R->CoreLevel[0]==2)
        {
            PressedSinceSend|=256|32768; TrialStage++;
        }
        else if (TrialStage==11 && Time>9.8 && R->CoreLevel[0]==3)
        {
            PressedSinceSend|=256|32768; TrialStage++;
        }
        else if (TrialStage==12 && R->SyncOwner==0 && R->CoreStage[0]==1 && R->CoreStage[1]==1 && !R->bCoreMoving[0] && !R->bCoreMoving[1])
        {
            TrialStage++;
            UE_LOG(LogTemp,Display,TEXT("[RMUE] core sync trial READY"));
            FScreenshotRequest::RequestScreenshot(TEXT("CoreSyncReady"),false,false);
        }
        else if (TrialStage==13 && Time>14. && Rival.IsValid())
        {
            ViewIndex=3; LookYaw=LookPitch=Zoom=0; bCut=false;
            const FVector Target=Rival->GetActorLocation()+FVector(0,0,35);
            FreePos=Target+FVector(-145,145,65);
            FreeRot=(Target-FreePos).Rotation();
            TrialStage++;
        }
        else if (TrialStage==14 && Time>14.5)
        {
            TrialStage++;
            FScreenshotRequest::RequestScreenshot(TEXT("OpponentArmor"),false,false);
        }
        if (Time>15.5) FPlatformMisc::RequestExit(false);
        return;
    }
    if (Time>=2.4 && Time<3.08) Keys|=32769;
    else Keys&=~32769;
    struct Step { double At; int View; int Input; const TCHAR* Name; };
    const Step Steps[]={
        {.2,0,0,nullptr},{.45,0,0,TEXT("Controls")},{.7,0,0,nullptr},
        {1,0,0,TEXT("StereoL")},{1.4,2,0,nullptr},{1.8,2,0,TEXT("StereoR")},
        {2.2,1,16384,nullptr},{3,1,0,TEXT("Drive")},{4,4,0,nullptr},{5,4,0,TEXT("Closed")},
        {6,5,0,nullptr},{7,5,0,TEXT("RuneA")},{7.7,5,0,TEXT("RuneB")},
        {8,6,0,nullptr},{9,6,0,TEXT("PostA")},{9.7,6,0,TEXT("PostB")},
        {10,4,1024,nullptr},{12,4,0,TEXT("Open")},{13,7,0,nullptr},{14,7,0,TEXT("Supply")},
        {15,7,8192,nullptr},{16,7,0,TEXT("Taken")},{16.3,9,0,nullptr},{17.3,9,0,TEXT("Cell")},
        {17.5,8,0,nullptr},{18.5,8,0,TEXT("Home")},
        {19,8,256,nullptr},{22,8,0,TEXT("Extended")},{23,8,33024,nullptr},
        {26,8,0,TEXT("Level2")},{26.5,8,40960,nullptr},{28.2,8,0,TEXT("Lift2")},
        {29,8,33024,nullptr},{32,8,0,TEXT("Level3")},{33,8,40960,nullptr},
        {34.7,8,0,TEXT("Lift")},{35,8,40960,nullptr},{36.7,8,0,TEXT("Flip")},
        {37,8,40960,nullptr},{38.7,8,0,TEXT("Rotate")},{39,8,40960,nullptr},
        {42,8,0,TEXT("Recovery")},{43,8,40960,nullptr},
        {46,8,4096,nullptr},{47,8,256,nullptr},{50,8,0,TEXT("RedCore")},
        {51,7,0,nullptr},{52,7,0,TEXT("RedSupply")},{53,4,1024,nullptr},{55,4,0,TEXT("RedBase")},
        {56,1,65536,nullptr},{57,1,0,TEXT("GripCell")},{57.5,1,0,nullptr},
        {60,1,0,TEXT("ArmMoved")},{61,1,64,nullptr},{62,1,0,TEXT("DropCell")}
    };
    if (TrialStage<UE_ARRAY_COUNT(Steps) && Time>=Steps[TrialStage].At)
    {
        const auto& StepNow=Steps[TrialStage++];
        // Never compress the interval between commands and screenshots when
        // the renderer stalls while warming up its resources.
        TrialStart+=Time-StepNow.At;
        ViewIndex=StepNow.View;
        if (StepNow.At==.2) bShowControls=true;
        if (StepNow.At==.7) bShowControls=false;
        if (StepNow.Input==64) Keys|=64;
        else PressedSinceSend|=StepNow.Input;
        if (StepNow.Input==65536) { ArmLength=160; LookYaw=55; bCut=true; }
        if (StepNow.At==57.5) Joints={.65f,.15f,1.3f,.5f,0.f,-1.5708f};
        if (StepNow.Name)
        {
            UE_LOG(LogTemp,Display,TEXT("[RMUE] field %s flags=%d arm=%d bodies=%d training=%d"),StepNow.Name,
                   R->Station,R->Progress,R->GetBodiesPerFrame(),R->TrainingCellState);
            if (StepNow.At==3.)
                UE_LOG(LogTemp,Display,TEXT("[RMUE] drive sample watts=%.2f buffer=%.2f cap=%.2f state=%d"),
                       R->ChassisWatts[0],R->BufferJ[0],R->CapPercent[0],R->DriveFlags[0]);
            FScreenshotRequest::RequestScreenshot(FString(TEXT("Field28"))+StepNow.Name,true,false);
        }
    }
    if (Time>64) FPlatformMisc::RequestExit(false);
}

void ARMUePosePawn::ResetRound()
{
    if (!FParse::Param(FCommandLine::Get(),TEXT("RMTraining"))) return;
    ResetUntil = FPlatformTime::Seconds() + .25;
    PressedSinceSend = 0;
    bHoming = false;
    Keys = 0;
    SelectedJoint = 1;
    Joints = {0.0f, 1.0647f, 2.62f, 0.0f, 0.0f, -1.5708f};
    if (bHeavyVehicle) Joints.Init(0.f,6);
    LookYaw = LookPitch = Zoom = 0;
    bCut = true;
    SendControl();
}

void ARMUePosePawn::CycleView()
{
    ViewIndex = ViewIndex>=4 ? 0 : (ViewIndex + 1) % 4;
    if (bHeavyVehicle && ViewIndex==2) ViewIndex=3;
    bCut = true;
    LookYaw = LookPitch = Zoom = 0.f;
    UE_LOG(LogTemp, Display, TEXT("[RMUE] view=%d"), ViewIndex);
}

void ARMUePosePawn::UpdateView(float Dt, APlayerController* PC)
{
    if (!Base.IsValid()) Base = FindTagged(BaseBodyId);
    if (!Gripper.IsValid()) Gripper = FindTagged(CamBodyId);
    if (!StereoMount.IsValid()) StereoMount = FindTagged(bHeavyVehicle?6:8);
    if (!ReceiverRef.IsValid())
    {
        for (TActorIterator<AActor> It(GetWorld()); It; ++It)
        {
            if (auto* R = It->FindComponentByClass<URMUePoseReceiver>())
            {
                ReceiverRef = R;
                AddTickPrerequisiteComponent(R);
                break;
            }
        }
    }
    if (!Base.IsValid()) return;
    if (!Rival.IsValid() && ReceiverRef.IsValid() && ReceiverRef->GetBodiesPerFrame()>=31)
        Rival = FindTagged(22);
    const FVector P = Base->GetActorLocation();
    const float Yaw = Base->GetActorRotation().Yaw;
    bConnected = ReceiverRef.IsValid() && ReceiverRef->FrameAge < .4;
    if (bConnected)
    {
        SimulationTime = ReceiverRef->SimSeconds;
        const double Span = SimulationTime-LastSample;
        if (Span > .0001 && Span < .3 && ResetUntil < FPlatformTime::Seconds())
            Speed = FMath::FInterpTo(Speed, float(FVector::Dist2D(LastPos, P)/Span*.01), Dt, 10);
        LastPos = P;
        LastSample = SimulationTime;
    }
    else { Speed = 0; LastSample = -1; }

    float DX = 0, DY = 0;
    if (PC)
    {
        if (!bHeavyVehicle && PC->IsInputKeyDown(EKeys::RightMouseButton)) PC->GetInputMouseDelta(DX,DY);
        LookYaw = FRotator::NormalizeAxis(LookYaw + DX*.16f);
        LookPitch = FMath::Clamp(LookPitch - DY*.16f,-55.f,65.f);
        Zoom = FMath::Clamp(Zoom + 4.f*(int(PC->WasInputKeyJustPressed(EKeys::MouseScrollDown))
            - int(PC->WasInputKeyJustPressed(EKeys::MouseScrollUp))),-30.f,22.f);
        if (PC->WasInputKeyJustPressed(EKeys::R)) LookYaw = LookPitch = Zoom = 0;
    }
    FVector Pos = P + FRotator(0,Yaw,0).RotateVector(FVector(18,0,51));
    FRotator Rot(-9+LookPitch,Yaw+LookYaw,0);
    ViewFov = 84;
    if (bHeavyVehicle && ViewIndex==0 && StereoMount.IsValid())
    {
        const FQuat Mount=StereoMount->GetActorQuat();
        const FVector Forward(.39034,0,-.92067),Up(0,1,0);
        Pos=StereoMount->GetActorLocation()+Mount.RotateVector(Forward*27.+Up*8.);
        Rot=FRotationMatrix::MakeFromXZ(Mount.RotateVector(Forward),Mount.RotateVector(Up)).Rotator();
        ViewFov=72;
    }
    else if ((ViewIndex == 0 || ViewIndex == 2) && StereoMount.IsValid())
    {
        // V27 identifies the stereo bar in Link_3. Its lens face points along
        // local +Z and its long axis is Y. The optical offsets are measured
        // from the CAD housing in the reflected MuJoCo frame (centimetres).
        const FQuat Mount = StereoMount->GetActorQuat();
        const FVector Lens(3.3,ViewIndex==0 ? .2 : -9.2,14.5);
        Pos = StereoMount->GetActorLocation()+Mount.RotateVector(Lens);
        Rot = FRotationMatrix::MakeFromXZ(Mount.RotateVector(FVector(0,0,1)),
                                         Mount.RotateVector(FVector(1,0,0))).Rotator();
        ViewFov = 86;
    }
    else if (ViewIndex == 1)
    {
        ViewFov = 69;
        Rot = FRotator(-18+LookPitch,Yaw+LookYaw,0);
        const FVector Pivot = P + FVector(0,0,37);
        Pos = Pivot - Rot.Vector()*ArmLength;
        FCollisionQueryParams Query;
        Query.AddIgnoredActor(this);
        for (int i=0;i<24;++i)
        {
            FHitResult Hit;
            if (!GetWorld()->SweepSingleByChannel(Hit,Pivot,Pos,FQuat::Identity,ECC_Camera,
                    FCollisionShape::MakeSphere(7),Query)) break;
            AActor* A = Hit.GetActor();
            if (A && A->Tags.ContainsByPredicate([](FName N){return N.ToString().StartsWith(TEXT("RMUE:"));}))
            { Query.AddIgnoredActor(A); continue; }
            if (!Hit.bStartPenetrating) Pos = Hit.Location;
            break;
        }
        if (!bCut && FVector::Dist(Camera->GetComponentLocation(),Pos)<400)
            Pos = FMath::VInterpTo(Camera->GetComponentLocation(), Pos, Dt, 13.f);
    }
    else if (ViewIndex == 2 && Gripper.IsValid())
    {
        Pos = Gripper->GetActorLocation()+FRotator(0,Yaw,0).RotateVector(FVector(CamForward,0,CamUp));
        Rot.Pitch = -15+LookPitch;
        ViewFov = 74;
    }
    else if (ViewIndex == 3)
    {
        if (bCut)
        {
            FreePos = P + FVector(-290,350,340);
            FreeRot = (P+FVector(110,0,0)-FreePos).Rotation();
        }
        Rot = FreeRot + FRotator(LookPitch,LookYaw,0);
        if (PC)
        {
            auto Axis = [PC](FKey A,FKey B){ return int(PC->IsInputKeyDown(A))-int(PC->IsInputKeyDown(B)); };
            FreePos += Dt*420*(Rot.Vector()*Axis(EKeys::Up,EKeys::Down)
                + FRotator(0,Rot.Yaw,0).RotateVector(FVector::RightVector)*Axis(EKeys::Right,EKeys::Left)
                + FVector::UpVector*Axis(EKeys::PageUp,EKeys::PageDown));
            FreePos.Z = FMath::Clamp(FreePos.Z, 25., 545.);
        }
        Pos = FreePos;
        ViewFov = 70;
    }
    else if (ViewIndex==9)
    {
        const bool bRed=ReceiverRef.IsValid() && (ReceiverRef->Station&2);
        if (const auto* Cell=FindTagged(bRed?64:58))
        {
            const FVector Center=Cell->GetActorLocation();
            const FVector Axis=Cell->GetActorQuat().RotateVector(FVector(0,bRed?.025:-.025,.9996875));
            const FVector Side=FVector::CrossProduct(Axis,FVector::UpVector).GetSafeNormal();
            // Inspect the open socket end of the removable energy unit.
            Pos=Center-27*Axis+11*Side+FVector(0,0,9);
            Pos.Z=FMath::Max(Pos.Z,Center.Z-8.);
            Rot=(Center-4*Axis-Pos).Rotation()+FRotator(LookPitch,LookYaw,0);
            ViewFov=58;
        }
    }
    else if (ViewIndex>=4)
    {
        const double Sign=ReceiverRef.IsValid() && (ReceiverRef->Station&2)?-1.:1.;
        const FVector Aim[]={{1162,0,87},{0,0,212},{310,-389,101},{1320,-655,53},{20,20,96}};
        const FVector Eye[]={{915,0,119},{315,315,194},{85,-319,147},{1215,-655,59},{135,135,173}};
        const int i=ViewIndex-4;
        const FVector Mirror(Sign,Sign,1);
        Pos=Eye[i]*Mirror;
        Rot=(Aim[i]*Mirror-Pos).Rotation()+FRotator(LookPitch,LookYaw,0);
        ViewFov=i==1 ? 74.f : i==4 ? 73.f : 62.f;
    }
    // A short in-engine arrival shot follows the vehicle into the selected
    // live camera. Only advance after a complete physics snapshot arrives.
    if (IsIntroPlaying() && bConnected)
    {
        IntroElapsed=FMath::Min(IntroDuration,IntroElapsed+FMath::Min(Dt,.08f));
        const float T=IntroProgress();
        const float A=T*T*(3.f-2.f*T);
        const FVector Start=P+FVector(-760,520,470);
        const FVector Mid=P+FVector(-180,120,170);
        const FVector Aim=P+FVector(0,0,40);
        const FQuat From=(Aim-Start).Rotation().Quaternion();
        const FQuat To=Rot.Quaternion();
        Pos=(1-A)*(1-A)*Start+2*A*(1-A)*Mid+A*A*Pos;
        Rot=FQuat::Slerp(From,To,A).Rotator();
        ViewFov=FMath::Lerp(74.f,ViewFov,A);
        if (bTrial && !bIntroCaptured && IntroElapsed>=1.1f)
        {
            bIntroCaptured=true;
            FScreenshotRequest::RequestScreenshot(TEXT("Field28Intro"),false,false);
        }
        if (!IsIntroPlaying()) UE_LOG(LogTemp,Display,TEXT("[RMUE] intro completed"));
        bCut=true;
    }
    else bCut = false;
    Camera->SetFieldOfView(ViewFov+Zoom);
    Camera->SetWorldLocationAndRotation(Pos,Rot);
}
