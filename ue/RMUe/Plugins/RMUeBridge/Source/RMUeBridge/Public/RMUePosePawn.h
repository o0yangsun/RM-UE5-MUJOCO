#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "RMUePosePawn.generated.h"

class UCameraComponent;
class FSocket;
class URMUePoseReceiver;

UCLASS()
class RMUEBRIDGE_API ARMUePosePawn : public APawn
{
    GENERATED_BODY()

public:
    ARMUePosePawn();

    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    int32 ViewIndex = 0;
    float ViewFov = 84.f;
    float Speed = 0;
    float LookYaw = 0, LookPitch = 0;
    float ArmLength = 245;
    bool bConnected = false;
    double SimulationTime = 0;
    int32 GetJoint() const { return bHeavyVehicle ? FMath::Min(SelectedJoint,2) : SelectedJoint; }
    bool IsHeavyVehicle() const { return bHeavyVehicle; }
    bool IsGripOpen() const { return (Keys & 64) != 0; }
    bool IsSprinting() const { return (Keys & 32768) != 0; }
    bool IsIntroPlaying() const { return bIntroEnabled && IntroElapsed<IntroDuration; }
    float IntroProgress() const { return FMath::Clamp(IntroElapsed/IntroDuration,0.f,1.f); }
    bool ShowControls() const { return bShowControls; }
    TWeakObjectPtr<AActor> Base, Gripper, Rival;
    TWeakObjectPtr<AActor> StereoMount;
    TWeakObjectPtr<URMUePoseReceiver> ReceiverRef;
    virtual void Tick(float DeltaSeconds) override;

    /** 相机挂载的 body id（16 = gripper） */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    int32 CamBodyId = 16;

    /** 底盘 body id（用于取偏航） */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    int32 BaseBodyId = 1;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    float CamForward = -100.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    float CamUp = 53.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    FString BridgeAddress = TEXT("127.0.0.1");

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    int32 ControlPort = 45101;

protected:
    virtual void SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) override;

private:
    UPROPERTY(VisibleAnywhere, Category = "RMUE")
    TObjectPtr<UCameraComponent> Camera;

    void SendControl();
    void CycleView();
    void ResetRound();
    double ResetUntil = 0;
    void ToggleGrip();
    void FieldView();
    void Core() { PressedSinceSend |= 256; }
    void BuyRevive() { PressedSinceSend |= 1<<19; }
    void ActivateRune() { PressedSinceSend |= 512; }
    void Armor() { PressedSinceSend |= 1024; }
    void StopPost() { PressedSinceSend |= 2048; }
    void Side() { PressedSinceSend |= 4096; }
    void ReleaseUnit() { PressedSinceSend |= 8192; }
    void StartMatch()
    {
        if (IsIntroPlaying()) { IntroElapsed=IntroDuration; bCut=true; }
        else PressedSinceSend |= 16384;
    }
    void ToggleControls() { bShowControls=!bShowControls; }
    void SpawnTrainingCell() { Keys &= ~64; PressedSinceSend |= 65536; }
    void ConfirmAssembly() { PressedSinceSend |= 131072; }
    void FireHeavy() { if (bHeavyVehicle) PressedSinceSend |= 262144; }
    void Home();
    void RunTrial();
    bool bHoming = false;
    double TrialStart = -1;
    int32 TrialStage = 0;
    void UpdateView(float Dt, APlayerController* PC);
    float Zoom = 0;
    bool bCut = true;
    FVector LastPos = FVector::ZeroVector;
    FVector FreePos = FVector::ZeroVector;
    double LastSample = -1;
    FRotator FreeRot = FRotator::ZeroRotator;
    AActor* FindTagged(int32 Id) const;
    void EnsureSocket();

    int32 Keys = 0;
    // Preserve taps that begin and end between two control packets.
    int32 PressedSinceSend = 0;
    void PressMovement(int32 Bit)
    {
        Keys |= 1 << Bit;
        PressedSinceSend |= 1 << Bit;
    }
    int32 SelectedJoint = 1;
    TArray<float> Joints;
    FSocket* Socket = nullptr;
    TSharedPtr<class FInternetAddr> CachedAddr;
    FString LastAddress;
    int32 LastPort = -1;
    bool bTrial = false;
    bool bHeavyVehicle = false;
    bool bIntroEnabled = false;
    bool bIntroCaptured = false;
    bool bShowControls = false;
    float IntroElapsed = 0;
    static constexpr float IntroDuration = 3.6f;
    double GameMs = 0, RenderMs = 0, GpuMs = 0;
    float LogAccum = 0.0f;
    double LastFrameAt = 0;
    TArray<float> FrameTimes;

    // 位操作：每个键 down/up 各一个成员函数（BindKey 只接受无参成员函数）
    void Wdown() { PressMovement(0); }
    void Wup() { Keys &= ~(1 << 0); }
    void Sdown() { PressMovement(1); }
    void Sup() { Keys &= ~(1 << 1); }
    void Adown() { PressMovement(2); }
    void Aup() { Keys &= ~(1 << 2); }
    void Ddown() { PressMovement(3); }
    void Dup() { Keys &= ~(1 << 3); }
    void Qdown() { PressMovement(4); }
    void Qup() { Keys &= ~(1 << 4); }
    void Edown() { PressMovement(5); }
    void Eup() { Keys &= ~(1 << 5); }

    void J1() { SelectedJoint = 1; }
    void J2() { SelectedJoint = 2; }
    void J3() { SelectedJoint = 3; }
    void J4() { SelectedJoint = 4; }
    void J5() { SelectedJoint = 5; }
    void J6() { SelectedJoint = 6; }
};
