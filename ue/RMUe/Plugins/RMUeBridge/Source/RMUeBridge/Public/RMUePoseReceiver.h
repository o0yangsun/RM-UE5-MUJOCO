// RMUE v1 pose receiver for Unreal Engine 5.
//
// Drop this component on any actor, set Port to match bridge/mj_publisher.py,
// then tag the actors that should be driven with "RMUE:<body_id>".
// The wire format and FRMUeBodyPose live in RMUeWire.h.

#pragma once

#include "CoreMinimal.h"
#include "Common/UdpSocketReceiver.h" // FArrayReaderPtr + the OnDataReceived delegate
#include "Components/ActorComponent.h"
#include "HAL/CriticalSection.h"
#include "RMUeWire.h"
#include "RMUePoseReceiver.generated.h"

class FSocket;
class FUdpSocketReceiver;
class UMeshComponent;
class UMaterialInstanceDynamic;
struct FIPv4Endpoint;

UCLASS(ClassGroup = (RMUE), meta = (BlueprintSpawnableComponent))
class RMUEBRIDGE_API URMUePoseReceiver : public UActorComponent
{
    GENERATED_BODY()

public:
    URMUePoseReceiver();

    /** UDP port the MuJoCo publisher targets. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    int32 Port = 45100;

    /** Bind address; 0.0.0.0 accepts any interface. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    FString BindAddress = TEXT("0.0.0.0");

    /** Apply the newest frame every tick. Disable to inspect raw packets only. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    bool bApplyToActors = true;

    /** Skip interpolation if the newest frame is older than this. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "RMUE")
    float StaleAfterSeconds = 1.0f;

    UFUNCTION(BlueprintCallable, Category = "RMUE")
    void StartReceiver();

    UFUNCTION(BlueprintCallable, Category = "RMUE")
    void StopReceiver();

    /** Bind every actor tagged "RMUE:<body_id>" in the current world. Called from BeginPlay. */
    UFUNCTION(BlueprintCallable, Category = "RMUE")
    void BindTaggedActors();

    /** Bind against an explicit world (editor world / PIE world). */
    UFUNCTION(BlueprintCallable, Category = "RMUE")
    void BindTaggedActorsInWorld(UWorld* World);

    /** World the actors are currently bound in (nullptr before first bind). */
    UWorld* GetBoundWorld() const { return BoundWorld.Get(); }

    /** Push the newest frame onto the bound actors. Called from TickComponent every frame;
     *  exposed so headless tests can drive it without relying on editor-world ticking. */
    UFUNCTION(BlueprintCallable, Category = "RMUE")
    void ApplyLatestNow();

    UFUNCTION(BlueprintPure, Category = "RMUE")
    int32 GetBodiesPerFrame() const { return LastBodiesPerFrame; }

    UFUNCTION(BlueprintPure, Category = "RMUE")
    int32 GetLostFrameCount() const { return LostFrames; }

    /** Latest pose for a body id, if one has arrived. */
    UFUNCTION(BlueprintPure, Category = "RMUE")
    bool TryGetPose(int32 BodyId, FRMUeBodyPose& OutPose) const;

    double SimSeconds = 0.;
    // Game-thread snapshot of the optional training fields.
    int32 Points[2] = {0, 0};
    int32 SecondsLeft = 420;
    bool bRunning = false;
    uint16 Station = 0;
    int32 Progress = 0;
    int32 CorePhase = 0;
    int32 AssemblyStage = 0;
    int32 AssemblyCount = 0;
    int32 AssemblyDepth = 0;
    bool bAssemblyRejected = false;
    uint16 TrainingCellState = 0;
    uint16 DriveFlags[2]={0,0};
    float ChassisWatts[2]={0,0},BufferJ[2]={60,60},CapPercent[2]={100,100};
    float JointAngle[6] = {};
    int32 Health[2]={400,400},MaxHealth[2]={400,400},Damage[2]={0,0};
    int32 Shots[2]={0,0},Hits[2]={0,0},Heat[2]={0,0},Kills[2]={0,0};
    int32 BaseHealth[2]={10000,10000},PostHealth[2]={1000,1000},ControlScore[2]={0,0};
    int32 CoreStage[2]={0,0},CoreLevel[2]={1,1},Coins[2]={0,0};
    int32 ArmorFlash[2]={0,0};
    int32 Drill=0,DrillState=0,DrillCount=0;
    float DrillTime=0,DrillLimit=0;
    int32 ActiveZone=0,Defense=0,Reserve=0,ExtraCooling=0;
    int32 Ammo=0,Shop=0;
    float AmmoWait=0,HealWait=0;
    int32 SpeedLock[2]={0,0};
    bool bOverheated[2]={false,false},bCoreMoving[2]={false,false};
    float CoreQ[2]={0,0};
    float CoreGoal[2]={30,30},ReviveLeft[2]={0,0};
    float SocketOffset[2]={-1,-1},SocketAngle[2]={0,0};
    int32 ReviveCost[2]={0,0},SyncOwner=-1,SyncStep=0;
    float SyncLeft=0;
    bool bCompetition=false;
    bool bSyncFailed=false;
    bool bWeak[2]={false,false},bInvulnerable[2]={false,false},bSyncConfirmed[2]={false,false};
    int32 MatchResult=-1;

    double FrameAge = 1e6;

protected:
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
    virtual void TickComponent(float DeltaTime, ELevelTick TickType,
                               FActorComponentTickFunction* ThisTickFunction) override;

private:
    struct FSignalSurface
    {
        TWeakObjectPtr<UMeshComponent> Mesh;
        int32 Id=0;
        int32 LastColor=-1;
        bool bArmor=false;
    };
    TArray<FSignalSurface> SignalSurfaces;
    UPROPERTY(Transient)
    TArray<TObjectPtr<UMaterialInstanceDynamic>> SignalMaterials;
    void UpdateSignals();
    void HandleDatagram(const FArrayReaderPtr& Reader, const FIPv4Endpoint& Endpoint);

    FSocket* Socket = nullptr;
    FUdpSocketReceiver* Receiver = nullptr;

    mutable FCriticalSection FrameLock;
    TMap<int32, FRMUeBodyPose> Latest;
    TMap<int32, FRMUeBodyPose> Previous;
    double PreviousSim = 0., LatestSim = 0.;
    uint32 LatestSeq = 0;
    uint32 LastSeq = 0;
    double LatestArrivalSeconds = 0.0;
    int32 LostFrames = 0;
    int32 LastBodiesPerFrame = 0;

    bool bInitialized = false;
    double LastApplyLogSeconds = 0.0;
    TMap<uint32, TMap<uint8, TArray<FRMUeBodyPose>>> Partial;
    TMap<int32, TWeakObjectPtr<AActor>> BoundActors;
    TWeakObjectPtr<UWorld> BoundWorld;
};
