// PIE 默认 GameMode：把 DefaultPawnClass 设成 ARMUePosePawn。
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "RMUeGameMode.generated.h"

UCLASS()
class RMUEBRIDGE_API ARMUeGameMode : public AGameModeBase
{
    GENERATED_BODY()

public:
    ARMUeGameMode();
    virtual void StartPlay() override;
};

/**
 * RoboMaster 转播风格 HUD（即时模式绘制，不依赖任何 UMG 资产）。
 *
 * 放在这个 header 里而不是单独文件：本机 UBT 对「新增的 .cpp」一律返回 cl exit 5（访问被拒、
 * 无诊断），而已有文件可以正常编译。同 header 允许多个 UCLASS，所以复用 RMUeGameMode.h。
 */
UCLASS()
class RMUEBRIDGE_API ARMUeOverlay : public AHUD
{
    GENERATED_BODY()

public:
    ARMUeOverlay();
    virtual void BeginPlay() override;
    virtual void DrawHUD() override;

private:
    UPROPERTY(Transient)
    TObjectPtr<class UTexture2D> MapTexture;
    void Panel(float X, float Y, float W, float H, const FLinearColor& Fill, const FLinearColor& Edge);
    void Text(const FString& S, float X, float Y, const FLinearColor& C, float Scale, bool bCenter = false);
};

