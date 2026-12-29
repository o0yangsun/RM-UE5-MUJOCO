#include "RMUeGameMode.h"
#include "ProceduralMeshComponent.h"
#include "Serialization/MemoryReader.h"
#include "RMUePosePawn.h"
#include "RMUePoseReceiver.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/Texture2D.h"
#include "Misc/FileHelper.h"
#include "Engine/DirectionalLight.h"
#include "Engine/RectLight.h"
#include "Components/RectLightComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/TextRenderComponent.h"
#include "Materials/MaterialInterface.h"
#include "GameFramework/PlayerController.h"
#include "EngineUtils.h"
#include "Engine/World.h"

namespace
{
    const FLinearColor Ink(.008,.016,.028,.86), White(.94,.96,1), Dim(.50,.66,.73);
    const FLinearColor Red(1,.19,.13), Blue(.13,.53,1), Mint(.12,.95,.77), Gold(1,.63,.12);

    void Paint(UStaticMeshComponent* C, UMaterialInterface* Material)
    {
        if (Material) for (int i=0; i<C->GetNumMaterials(); ++i) C->SetMaterial(i,Material);
    }

    void InstallMeshes(UWorld* World,const TArray<UMaterialInterface*>& Materials,
                       const FString& Relative,int32 IdOffset=0,bool bArena=true)
    {
        TArray<uint8> Bytes;
        if (!FFileHelper::LoadFileToArray(Bytes,*(FPaths::ProjectContentDir()/Relative)))
        {
            UE_LOG(LogTemp,Error,TEXT("Missing procedural mesh asset %s"),*Relative);
            return;
        }
        FMemoryReader File(Bytes);
        int32 Version=0,NS=0,NB=0;
        File << Version << NS << NB;
        if ((Version!=2501 && Version!=2502) || NS<0 || NS>255 || NB<1 || NB>512) return;
        const bool bIndexed=Version==2502;
        TSet<int32> Sources;
        for (int i=0;i<NS;i++) { int32 Id; File << Id; Sources.Add(Id); }
        TMap<int32,UProceduralMeshComponent*> Comps;
        for (int Batch=0;Batch<NB;Batch++)
        {
            int32 Id,M,N,IndexCount;
            File << Id << M << N;
            if (bIndexed) File << IndexCount;
            else IndexCount=N;
            const int64 ByteCount=bIndexed?24LL*N+4LL*IndexCount:12LL*N;
            if (File.IsError() || N<3 || N>6000000 || IndexCount<3 || IndexCount%3 || IndexCount>6000000 ||
                !Materials.IsValidIndex(M) || File.Tell()+ByteCount>File.TotalSize()) return;
            if (Id) Id+=IdOffset;
            auto*& Mesh=Comps.FindOrAdd(Id);
            if (!Mesh)
            {
                auto* A=World->SpawnActor<AActor>();
                Mesh=NewObject<UProceduralMeshComponent>(A);
                Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                Mesh->SetMobility(EComponentMobility::Movable);
                A->SetRootComponent(Mesh);
                A->AddInstanceComponent(Mesh);
                if (Id)
                {
                    A->Tags.Add(FName(*FString::Printf(TEXT("%s:%d"),Id>=200?TEXT("RMLAMP"):TEXT("RMUE"),Id)));
                    A->SetActorLocation(FVector(0,0,-5000));
                }
            }
            FProcMeshSection Section;
            Section.bEnableCollision=false;
            Section.ProcVertexBuffer.SetNum(N);
            Section.ProcIndexBuffer.SetNumUninitialized(IndexCount);
            const FVector3f* Pos=reinterpret_cast<const FVector3f*>(Bytes.GetData()+File.Tell());
            if (bIndexed)
            {
                for (int i=0;i<N;++i)
                {
                    auto& V=Section.ProcVertexBuffer[i];
                    V.Position=FVector(Pos[2*i]);
                    V.Normal=FVector(Pos[2*i+1]).GetSafeNormal();
                    Section.SectionLocalBox+=V.Position;
                }
                const uint32* Indices=reinterpret_cast<const uint32*>(Bytes.GetData()+File.Tell()+24LL*N);
                for (int i=0;i<IndexCount;++i)
                {
                    if (Indices[i]>=uint32(N)) return;
                    Section.ProcIndexBuffer[i]=Indices[i];
                }
            }
            else for(int i=0;i<N;i+=3)
            {
                const FVector P(Pos[i]),Q(Pos[i+1]),R(Pos[i+2]);
                const FVector Normal=FVector::CrossProduct(R-P,Q-P).GetSafeNormal();
                for(int k=i;k<i+3;k++)
                {
                    auto& V=Section.ProcVertexBuffer[k];
                    V.Position=FVector(Pos[k]);
                    V.Normal=Normal;
                    Section.SectionLocalBox+=V.Position;
                    Section.ProcIndexBuffer[k]=k;
                }
            }
            File.Seek(File.Tell()+ByteCount);
            const int SectionId=Mesh->GetNumSections();
            Mesh->SetProcMeshSection(SectionId,Section);
            Mesh->SetMaterial(SectionId,Materials[M]);
        }
        int Hidden=0;
        if (bArena) for (TActorIterator<AStaticMeshActor> It(World); It; ++It)
        {
            auto* C=It->GetStaticMeshComponent();
            if (!C || !C->GetStaticMesh()) continue;
            const FString Name=C->GetStaticMesh()->GetName();
            if (!Name.StartsWith(TEXT("vis_")) || !Name.Contains(TEXT("_visual_"))) continue;
            if (Sources.Contains(FCString::Atoi(*Name.Right(3))))
            {
                It->SetActorHiddenInGame(true);
                It->SetActorEnableCollision(false);
                ++Hidden;
            }
        }
        for (auto& Pair:Comps) Pair.Value->RegisterComponent();
        int Lamps=0;
        for (const auto& Pair:Comps)
        {
            if (Pair.Key<200) continue;
            const int Side=(Pair.Key-200)/38,Segment=(Pair.Key-200)%38;
            const int ParentId=Segment==37?72+Side:52+3*Side;
            if (UProceduralMeshComponent* const* Parent=Comps.Find(ParentId))
            {
                Pair.Value->SetCastShadow(false);
                Pair.Value->GetOwner()->AttachToActor((*Parent)->GetOwner(),FAttachmentTransformRules::SnapToTargetNotIncludingScale);
                ++Lamps;
            }
        }
        if (bArena)
        {
            UE_LOG(LogTemp,Display,TEXT("[RMUE] field groups=%d lamps=%d replaced=%d/%d"),Comps.Num()-Lamps,Lamps,Hidden,NS);
        }
        else
        {
            UE_LOG(LogTemp,Display,TEXT("[RMUE] heavy groups=%d offset=%d"),Comps.Num(),IdOffset);
        }
    }

    void SetupTraining(UWorld* World)
    {
        const bool bPlayerHeavy=FParse::Param(FCommandLine::Get(),TEXT("RMPlayerHeavy"));
        const bool bRivalHeavy=FParse::Param(FCommandLine::Get(),TEXT("RMOpponentHeavy"));
        auto Mat = [](const TCHAR* Name)
        {
            return LoadObject<UMaterialInterface>(nullptr,*FString::Printf(TEXT("/Game/RMTraining/%s.%s"),Name,Name));
        };
        auto* Day = Mat(TEXT("M_WindowView"));
        auto* Steel = Mat(TEXT("M_Steel"));
        auto* Tire = Mat(TEXT("M_Rubber"));
        auto* Ivory = Mat(TEXT("M_Ivory"));
        auto* Scarlet = Mat(TEXT("M_Vermilion"));
        auto* Azure = Mat(TEXT("M_Cobalt"));
        auto* Cyan = Mat(TEXT("M_Aqua"));
        auto* Track = Mat(TEXT("M_Mat24"));
        auto* Hall = Mat(TEXT("M_Hall24"));
        auto* Line = Mat(TEXT("M_Line24"));
        auto* Satin = Mat(TEXT("M_Satin24"));
        auto* Ore = Mat(TEXT("M_Amber24"));
        TMap<int32,UStaticMeshComponent*> Parts;
        TArray<FTransform> Windows;
        auto* Glass = LoadObject<UStaticMesh>(nullptr,TEXT("/Game/Hall/hall-wall-mod-275ea046/StaticMeshes/hall-wall-module_4.hall-wall-module_4"));
        for (TActorIterator<AStaticMeshActor> It(World); It; ++It)
        {
            auto* C = It->GetStaticMeshComponent();
            if (!C || !C->GetStaticMesh()) continue;
            const FString Name = C->GetStaticMesh()->GetName();
            if (Name.StartsWith(TEXT("vis_")))
            {
                // Training arena GLB groups surfaces by original material.
                const int Surface = FCString::Atoi(*Name.Mid(4));
                switch (Surface)
                {
                    case 1: case 8: Paint(C,Track); break;
                    case 2: Paint(C,Line); break;
                    case 4: case 5: case 12: case 32: case 66: Paint(C,Satin); break;
                    case 9: Paint(C,Cyan); break;
                    case 11: case 31: case 69: Paint(C,Steel); break;
                }
            }
            if (Name.StartsWith(TEXT("hall-wall")) && !Name.EndsWith(TEXT("_3")) && !Name.EndsWith(TEXT("_4")))
                Paint(C,Hall);
            // Let the key light through the ceiling, retaining shadows from the trusses.
            if (Name == TEXT("Cube") && C->Bounds.Origin.Z > 510 && C->Bounds.BoxExtent.X > 1200)
                C->SetCastShadow(false);
            if (Name.Contains(TEXT("wall")) && Name.EndsWith(TEXT("_3")))
            {
                Paint(C,Steel);
                Windows.Add(C->GetComponentTransform());
            }
            if (Name.Contains(TEXT("truss"))) Paint(C,Steel);
            for (const FName& Tag : It->Tags)
            {
                const FString S = Tag.ToString();
                if (S.StartsWith(TEXT("RMUE:")))
                    Parts.Add(FCString::Atoi(*S.RightChop(5)),C);
            }
        }
        // One shadowed light for the hall, with the overhead panels providing soft fill.
        for (TActorIterator<ARectLight> It(World); It; ++It)
        {
            if (auto* Fill = It->FindComponentByClass<URectLightComponent>())
            {
                Fill->SetCastShadows(false);
                Fill->SetIntensity(Fill->Intensity * .87f);
            }
        }
        for (TActorIterator<ADirectionalLight> It(World); It; ++It)
            It->GetLightComponent()->SetVisibility(false);
        auto* Sun = World->SpawnActor<ADirectionalLight>();
        auto* Key = Sun->FindComponentByClass<UDirectionalLightComponent>();
        Key->SetMobility(EComponentMobility::Movable);
        Sun->SetActorRotation(FRotator(-53, 38, 0));
        Key->SetIntensity(.078f);
        Key->SetLightColor(FLinearColor(.91f,.953f,1.f));
        Key->SetCastShadows(true);
        Key->SetShadowBias(.25f);
        Key->SetLightSourceAngle(3.6f);
        Key->SetDynamicShadowDistanceMovableLight(2700.f);
        auto Spawn = [World](UStaticMesh* Mesh, int Id, UMaterialInterface* M, FVector Scale, FVector Loc)
        {
            AStaticMeshActor* A = World->SpawnActor<AStaticMeshActor>();
            auto* C = A->GetStaticMeshComponent();
            C->SetMobility(EComponentMobility::Movable);
            C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            C->SetStaticMesh(Mesh);
            Paint(C,M);
            A->SetActorScale3D(Scale);
            A->SetActorLocation(Loc);
            if (Id>0) A->Tags.Add(FName(*FString::Printf(TEXT("RMUE:%d"), Id)));
            return A;
        };
        if (Glass) for (const FTransform& T : Windows)
        {
            auto* Pane = Spawn(Glass,0,Day,T.GetScale3D(),T.GetLocation());
            Pane->SetActorTransform(T);
            Pane->GetStaticMeshComponent()->SetCastShadow(false);
        }
        for (const auto& Entry: Parts)
        {
            const int Id = Entry.Key;
            auto* C = Entry.Value;
            C->SetCastShadow(true);
            const bool Team = Id==2 || Id==17 || Id==8;
            auto* Common = Id>=18 ? Tire : ((Id==6 || Id==10 || Id==14) ? Ivory : Steel);
            if (bPlayerHeavy)
            {
                AActor* Original=C->GetOwner();
                Original->Tags.Remove(FName(*FString::Printf(TEXT("RMUE:%d"),Id)));
                Original->SetActorHiddenInGame(true);
                Original->SetActorEnableCollision(false);
            }
            else Paint(C,Team ? Scarlet : Common);
            if (!bRivalHeavy) Spawn(C->GetStaticMesh(),Id+21,Team ? Azure : Common,C->GetComponentScale(),FVector(0,0,-3000));
        }
        InstallMeshes(World,{Steel,Satin,Scarlet,Azure,Ivory,Ore,Cyan,Tire},TEXT("RMTraining/field25.bin"));
        if (bPlayerHeavy) InstallMeshes(World,{Steel,Satin,Scarlet,Azure,Ivory,Ore,Cyan,Tire},TEXT("RMTraining/heavy_vehicle.bin"),0,false);
        if (bRivalHeavy) InstallMeshes(World,{Steel,Satin,Azure,Scarlet,Ivory,Ore,Cyan,Tire},TEXT("RMTraining/heavy_vehicle.bin"),21,false);
        if (bPlayerHeavy||bRivalHeavy)
        {
            auto* Ball=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Sphere.Sphere"));
            if (Ball) for (int Team=0;Team<2;++Team)
            {
                if (!(Team?bRivalHeavy:bPlayerHeavy)) continue;
                for (int i=0;i<12;++i)
                {
                    auto* A=Spawn(Ball,75+Team*12+i,Ore,FVector(.042),FVector(0,0,-5000));
                    A->SetActorHiddenInGame(true);
                }
            }
        }
        auto* Armor=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube"));
        for (int Team=0;Team<2;++Team)
        {
            const bool Heavy=Team?bRivalHeavy:bPlayerHeavy;
            InstallMeshes(World,{Steel,Satin,Scarlet,Azure,Ivory,Ore,Cyan,Tire},TEXT("RMTraining/armor_plate.bin"),Team*4,false);
            const FName Tag(*FString::Printf(TEXT("RMUE:%d"),1+21*Team));
            AActor* Chassis=nullptr;
            for (TActorIterator<AActor> It(World);It;++It)
                if (It->ActorHasTag(Tag)) { Chassis=*It;break; }
            if (!Chassis || !Armor) continue;
            const FVector CentersHeavy[]={FVector(27.7459,-.1602,10.5982),FVector(-.0076,-21.8147,8.1982),FVector(-27.6076,-.2148,10.5982),FVector(-.0076,21.3852,8.1982)};
            const FVector CentersEngineer[]={FVector(34.5,6,0),FVector(0,6,30.5),FVector(-30.7,6,0),FVector(0,6,-30.5)};
            const FVector NormalsHeavy[]={FVector(.965924,0,.258825),FVector(0,-.965924,.258825),FVector(-.965926,0,.258818),FVector(0,.965926,.258818)};
            const FVector NormalsEngineer[]={FVector(1,0,0),FVector(0,0,1),FVector(-1,0,0),FVector(0,0,-1)};
            for (int i=0;i<4;++i)
            {
                const FVector Center=Heavy?CentersHeavy[i]:CentersEngineer[i];
                const FVector N=Heavy?NormalsHeavy[i]:NormalsEngineer[i];
                const FRotator Rot=FRotationMatrix::MakeFromXZ(N,Heavy?FVector::UpVector:FVector(0,1,0)).Rotator();
                const FName PlateTag(*FString::Printf(TEXT("RMUE:%d"),120+Team*4+i));
                AActor* Plate=nullptr;
                for (TActorIterator<AActor> It(World);It;++It)
                    if (It->ActorHasTag(PlateTag)) { Plate=*It;break; }
                if (!Plate) continue;
                Plate->Tags.Remove(PlateTag);
                Plate->AttachToActor(Chassis,FAttachmentTransformRules::KeepRelativeTransform);
                Plate->SetActorRelativeLocation(Center);
                Plate->SetActorRelativeRotation(Rot);
                auto* Number=NewObject<UTextRenderComponent>(Plate);
                Number->SetupAttachment(Plate->GetRootComponent());
                Number->SetRelativeLocation(FVector(.15,0,0));
                Number->SetHorizontalAlignment(EHTA_Center);
                Number->SetVerticalAlignment(EVRTA_TextCenter);
                Number->SetWorldSize(10.5f);
                Number->SetText(FText::FromString(Heavy?TEXT("1"):TEXT("2")));
                Number->SetTextRenderColor(FColor(240,240,235));
                Number->SetCastShadow(false);
                Plate->AddInstanceComponent(Number);
                Number->RegisterComponent();
                for (int Strip : {-1,1})
                {
                    auto* Light=Spawn(Armor,0,Team?Azure:Scarlet,FVector(.008,.012,.092),FVector::ZeroVector);
                    Light->AttachToActor(Chassis,FAttachmentTransformRules::KeepRelativeTransform);
                    Light->SetActorRelativeLocation(Center+Rot.RotateVector(FVector(.35,Strip*6.35,0)));
                    Light->SetActorRelativeRotation(Rot);
                    Light->GetStaticMeshComponent()->SetCastShadow(false);
                    Light->Tags.Add(FName(*FString::Printf(TEXT("RMARMOR:%d"),Team*4+i)));
                }
            }
        }
        for (int Team=0;Team<2;++Team)
        {
            const double Sign=Team?-1.:1.;
            const FVector Center(1162.4*Sign,0,0);
            for (int i=0;i<3;++i)
            {
                const FRotator R(0,120*i+(Team?0:180),0);
                for (int j=0;j<2;++j)
                {
                    auto* Plate=Spawn(Armor,0,Team?Scarlet:Azure,FVector(.055,.146,.145),
                        Center+R.Vector()*19+FVector(0,0,66+16*j));
                    Plate->SetActorRotation(R);
                }
            }
        }
        UE_LOG(LogTemp,Display,TEXT("[RMUE] training meshes=%d windows=%d daylight=%d"),Parts.Num(),Windows.Num(),Day && Glass);
    }
}

ARMUeGameMode::ARMUeGameMode()
{
    DefaultPawnClass = ARMUePosePawn::StaticClass();
    HUDClass = ARMUeOverlay::StaticClass();
}

void ARMUeGameMode::StartPlay()
{
    const bool Training = FParse::Param(FCommandLine::Get(),TEXT("RMTraining"));
    if (Training) SetupTraining(GetWorld());
    Super::StartPlay();
    if (Training)
    {
        bool Found = false;
        for (TActorIterator<AActor> It(GetWorld()); It; ++It)
        {
            if (auto* R = It->FindComponentByClass<URMUePoseReceiver>())
            {
                R->BindTaggedActors();
                Found = true;
            }
        }
        if (!Found) GEngine->Exec(GetWorld(),TEXT("RMUE.Host 45100"));
    }
}

ARMUeOverlay::ARMUeOverlay() {}

void ARMUeOverlay::BeginPlay()
{
    Super::BeginPlay();
    TArray<uint8> Elev;
    const FString Path = FPaths::ProjectContentDir()/TEXT("RMTraining/arena_height.u8");
    if (!FFileHelper::LoadFileToArray(Elev,*Path) || Elev.Num()!=224*128) return;
    TArray64<uint8> Pixels;
    Pixels.Reserve(Elev.Num()*4);
    for (int i=0;i<Elev.Num();++i)
    {
        const int H = Elev[i];
        const int Delta = FMath::Max(FMath::Abs(H-Elev[i%224?i-1:i]),FMath::Abs(H-Elev[i>=224?i-224:i]));
        const int L = (H==0 ? 0 : FMath::Clamp((H-18)/2,6,65)) + (Delta>14 ? 38 : 0);
        Pixels.Add(44+L);
        Pixels.Add(31+L);
        Pixels.Add(17+L);
        Pixels.Add(255);
    }
    MapTexture = UTexture2D::CreateTransient(224,128,PF_B8G8R8A8,NAME_None,Pixels);
    if (MapTexture) MapTexture->UpdateResource();
}

void ARMUeOverlay::Panel(float X, float Y, float W, float H, const FLinearColor& Fill, const FLinearColor& Edge)
{
    DrawRect(Fill,X,Y,W,H);
    DrawRect(Edge,X,Y,W,2);
}
void ARMUeOverlay::Text(const FString& S, float X, float Y, const FLinearColor& C, float Scale, bool bCenter)
{
    UFont* Font = GEngine->GetLargeFont();
    if (!Font) return;
    float TW=0, TH=0;
    GetTextSize(S,TW,TH,Font,Scale);
    DrawText(S,C,bCenter ? X-TW/2 : X,Y,Font,Scale);
}

void ARMUeOverlay::DrawHUD()
{
    Super::DrawHUD();
    auto* P = Cast<ARMUePosePawn>(GetOwningPawn());
    if (!Canvas || !P || !P->Base.IsValid()) return;
    const float W = Canvas->ClipX, H = Canvas->ClipY, X = W*.5f, Y = H*.5f;
    const float S = FMath::Clamp(FMath::Min(W/1280,H/720),.46f,1.6f);
    const URMUePoseReceiver* State = P->ReceiverRef.Get();
    if (!State) return;
    if (P->IsIntroPlaying())
    {
        Panel(X-265*S,H-148*S,530*S,110*S,Ink,Blue);
        Text(TEXT("ROBOMASTER 2027"),X,H-134*S,White,1.8f*S,true);
        Text(TEXT("ENTERING THE ARENA"),X,H-99*S,Mint,.9f*S,true);
        DrawRect(FLinearColor(.12,.2,.27,.9),X-220*S,H-72*S,440*S,4*S);
        DrawRect(Mint,X-220*S,H-72*S,440*S*P->IntroProgress(),4*S);
        Text(TEXT("ENTER  SKIP"),X,H-61*S,Dim,.8f*S,true);
        return;
    }
    if (P->ShowControls())
    {
        Panel(X-435*S,Y-235*S,870*S,470*S,Ink,Blue);
        Text(TEXT("CONTROL REFERENCE"),X,Y-218*S,White,1.55f*S,true);
        Text(P->IsHeavyVehicle()?TEXT("F1  CLOSE  /  Heavy vehicle 42 mm training"):TEXT("F1  CLOSE  /  Keyboard grip is active in both input modes"),X,Y-185*S,Mint,.88f*S,true);
        Text(TEXT("MATCH    J   Buy ammo      /      L   Remote heal"),X,Y+196*S,Gold,.84f*S,true);
        const TCHAR* LeftKeys[]={TEXT("W A S D"),TEXT("Q / E"),TEXT("SHIFT / R"),TEXT("G / hold K"),TEXT("P / SHIFT+P"),TEXT("1-6 / [ ]"),TEXT("H")};
        const TCHAR* LeftInfo[]={TEXT("Move chassis"),TEXT("Rotate chassis"),TEXT("Boost / hold to recover"),TEXT("Grip toggle / light grip"),
            TEXT("Cell / assisted cell"),TEXT("Select / jog joint (keyboard)"),TEXT("Home arm (keyboard)")};
        if (P->IsHeavyVehicle())
        {
            LeftKeys[3]=TEXT("MOUSE / RMB"); LeftInfo[3]=TEXT("Aim / hold for precision");
            LeftKeys[4]=TEXT("LMB"); LeftInfo[4]=TEXT("Fire 42 mm projectile");
            LeftKeys[5]=TEXT("1 / 2 [ ]"); LeftInfo[5]=TEXT("Yaw / pitch and jog");
            LeftInfo[6]=TEXT("Center turret");
        }
        const TCHAR* RightKeys[]={TEXT("V / M"),TEXT("TAB"),TEXT("F / SHIFT+F"),TEXT("C"),TEXT("B / N / U"),TEXT("ENTER / T"),TEXT("SHIFT+U / I")};
        const TCHAR* RightInfo[]={TEXT("Camera / field view"),TEXT("Select team"),TEXT("Technology core / level"),TEXT("Confirm seated assembly"),
            TEXT("Armor / outpost / release"),TEXT("Start / reset"),TEXT("Preview / buy revive")};
        for (int i=0;i<7;++i)
        {
            const float Row=Y-140*S+i*48*S;
            DrawRect(FLinearColor(.12,.22,.32,.85),X-405*S,Row,126*S,33*S);
            DrawRect(FLinearColor(.12,.22,.32,.85),X+12*S,Row,139*S,33*S);
            Text(LeftKeys[i],X-342*S,Row+7*S,Mint,.83f*S,true);
            Text(LeftInfo[i],X-264*S,Row+7*S,White,.90f*S);
            Text(RightKeys[i],X+81*S,Row+7*S,Mint,.83f*S,true);
            Text(RightInfo[i],X+163*S,Row+7*S,White,.90f*S);
        }
        return;
    }
    if (P->IsHeavyVehicle() && P->ViewIndex==0 && State->bOverheated[0])
    {
        DrawRect(FLinearColor::Black,0,0,W,H);
        Text(TEXT("VIDEO OFFLINE   /   BARREL OVERHEAT"),X,Y-68*S,Gold,1.2f*S,true);
    }
    if (P->IsHeavyVehicle() && State->SpeedLock[0])
    {
        Text(State->SpeedLock[0]<0 ? FString(TEXT("LAUNCHER DISABLED FOR ROUND")) :
            FString::Printf(TEXT("SPEED LOCK  %.1fs"),State->SpeedLock[0]*.1f),X,Y-100*S,Red,1.f*S,true);
    }
    const int Left = State->SecondsLeft;
    const bool bStarted = State->bRunning;
    const int Flags=State->Station;
    const int Team=Flags&2?1:0;
    const float Sign=Team?-1.f:1.f;
    const FVector A=P->Base->GetActorLocation();
    Panel(X-350*S,12*S,700*S,74*S,Ink,Team?Red:Blue);
    Text(!P->bConnected ? TEXT("OFFLINE") : FString::Printf(TEXT("%02d:%02d"),Left/60,Left%60),
        X,20*S,White,1.32f*S,true);
    for (int i=0;i<2;++i)
    {
        const float Lx=X+(i?96.f:-334.f)*S;
        const FLinearColor C=i?Blue:Red;
        Text(FString::Printf(TEXT("%s   HP %d/%d"),i?TEXT("BLUE"):TEXT("RED"),State->Health[i],State->MaxHealth[i]),Lx,20*S,C,.92f*S);
        DrawRect(Dim,Lx,40*S,238*S,4*S);
        DrawRect(C,Lx,40*S,238*S*FMath::Clamp(float(State->Health[i])/FMath::Max(1,State->MaxHealth[i]),0.f,1.f),4*S);
        Text(FString::Printf(TEXT("BASE %d  POST %d"),State->BaseHealth[i],State->PostHealth[i]),Lx,49*S,White,.76f*S);
        Text(FString::Printf(TEXT("DMG %d  K %d  CTRL %d  $%d"),State->Damage[i],State->Kills[i],State->ControlScore[i],State->Coins[i]),Lx,65*S,Dim,.73f*S);
    }
    Text(P->IsHeavyVehicle()?FString::Printf(TEXT("HITS %d"),State->Hits[0]):FString::Printf(TEXT("CELLS %d/6"),(Flags>>6)&7),X,58*S,Gold,.76f*S,true);
    if (State->Drill)
    {
        const TCHAR* Tasks[]={TEXT(""),State->DrillCount?TEXT("STORE   /   RELEASE FOR 1s"):TEXT("GRIP A CELL"),
            TEXT("ASSEMBLE AND CONFIRM"),State->DrillCount?TEXT("HITS   1 / 2"):TEXT("HITS   0 / 2")};
        const TCHAR* Status[]={TEXT("ENTER TO START"),TEXT("LEFT"),TEXT("COMPLETE"),TEXT("FAILED   /   T RETRY")};
        int Id=State->DrillState;
        float Remain=Id<2 ? State->DrillLimit-State->DrillTime : State->DrillTime;
        const float Dx=W-256*S;
        Panel(Dx,98*S,232*S,63*S,Ink,Id==3?Red:Mint);
        Text(Id==2?TEXT("TASK COMPLETE"):Tasks[State->Drill],Dx+12*S,106*S,White,.9f*S);
        Text(FString::Printf(TEXT("%s    %.1f s"),Status[Id],Remain),Dx+12*S,132*S,Id==3?Red:Gold,.8f*S);
    }
    if (State->MatchResult>=0)
    {
        Panel(X-130*S,Y-42*S,260*S,60*S,Ink,Mint);
        Text(State->MatchResult==0?TEXT("RED WINS"):State->MatchResult==1?TEXT("BLUE WINS"):TEXT("DRAW"),X,Y-32*S,White,1.4f*S,true);
        Text(TEXT("T  RESET"),X,Y-3*S,Dim,.8f*S,true);
    }
    const TCHAR* Modes[]={TEXT("STEREO L"),TEXT("CHASE"),TEXT("STEREO R"),TEXT("OBSERVER"),
        TEXT("BASE"),TEXT("RUNE"),TEXT("OUTPOST"),TEXT("RESOURCE"),TEXT("CORE"),TEXT("CELL SOCKET")};
    const float L=23*S,Top=H-115*S;
    const uint16 Drive=State->DriveFlags[0];
    const int Trip=(Drive>>5)&63;
    const int WattsLimit=(Drive&16)?100:50;
    const bool bOver=State->ChassisWatts[0]>WattsLimit+.01f;
    const FLinearColor DriveColor=Trip?Red:bOver?Gold:Mint;
    const float EnergyTop=Top-(P->IsHeavyVehicle()?84.f:119.f)*S;
    if (State->bCompetition)
    {
        const float YShop=EnergyTop-56*S;
        if (State->ActiveZone || State->Defense)
        {
            const TCHAR* Zones[]={TEXT("TEAM"),TEXT("SUPPLY"),TEXT("BASE"),TEXT("POST"),TEXT("PEAK"),TEXT("CENTER"),TEXT("FORT"),TEXT("ENEMY FORT")};
            FString Buff=State->ActiveZone==7?FString(TEXT("ENEMY FORT    +100% DMG TAKEN")):
                FString::Printf(TEXT("%s   DEF %d%%"),Zones[State->ActiveZone],State->Defense);
            if (State->ActiveZone==6)
                Buff+=FString::Printf(TEXT("   +%d COOL   %d RDS"),State->ExtraCooling,State->Reserve);
            Panel(L,YShop-34*S,245*S,30*S,Ink,Mint);
            Text(Buff,L+10*S,YShop-28*S,Mint,.72f*S);
        }
        Panel(L,YShop,245*S,52*S,Ink,Gold);
        const bool Local=(State->Shop&2)!=0;
        const int Quota=100-(State->Shop>>3);
        const int HealCost=50+(422-State->SecondsLeft)/3;
        const bool Alive=State->Health[0]>0 && State->MatchResult<0;
        const FString Offer=!Alive ? FString(TEXT("LOCKED")) :
            !Local && State->AmmoWait>0 ? FString::Printf(TEXT("IN %.1fs"),State->AmmoWait) :
            Quota<=0 ? TEXT("QUOTA USED") : !Local && Quota<10 ? TEXT("LOCAL ONLY") :
            !Local && !(State->Shop&4) ? TEXT("IN COMBAT") :
            State->Coins[0]<(Local?10:150) ? TEXT("LOW FUNDS") :
            Local ? TEXT("J  +1  $10") : TEXT("J  +10  $150");
        const TCHAR* HealState=!Alive ? TEXT("LOCKED") :
            State->Health[0]>=State->MaxHealth[0] ? TEXT("FULL HP") :
            !(State->Shop&4) ? TEXT("IN COMBAT") : State->Coins[0]<HealCost ? TEXT("LOW FUNDS") : TEXT("READY");
        Text(P->IsHeavyVehicle()?FString::Printf(TEXT("AMMO %d   %s"),State->Ammo,*Offer):FString(TEXT("FIELD MEDICAL")),
             L+12*S,YShop+5*S,White,.8f*S);
        Text(State->HealWait>0?FString::Printf(TEXT("HEAL IN %.1fs"),State->HealWait):
             FString::Printf(TEXT("L  HEAL $%d    %s"),HealCost,HealState),
             L+12*S,YShop+27*S,Gold,.76f*S);
    }
    Panel(L,EnergyTop,245*S,79*S,Ink,DriveColor);
    const FString DriveInfo=Trip ? FString::Printf(TEXT("CUT  %.1fs"),Trip*.1f) :
        (Drive&4096)?TEXT("RESCUE"):(Drive&2048)?TEXT("TIPPED"):(Drive&8192)?TEXT("OFF"):
        (Drive&8)?TEXT("ASSIST"):(Drive&4)?TEXT("CHARGE"):bOver?TEXT("OVER"):TEXT("READY");
    Text(FString::Printf(TEXT("POWER   %.0f / %d W"),State->ChassisWatts[0],WattsLimit),
         L+12*S,EnergyTop+9*S,White,.84f*S);
    Text(DriveInfo,L+163*S,EnergyTop+9*S,DriveColor,.78f*S);
    auto Meter=[&](float Row,const TCHAR* Label,float Value,float Limit,const FString& Units,FLinearColor C)
    {
        const float Ty=EnergyTop+Row*S;
        Text(Label,L+12*S,Ty,Dim,.74f*S);
        DrawRect(FLinearColor(.11,.17,.23,1),L+71*S,Ty+5*S,105*S,5*S);
        DrawRect(C,L+71*S,Ty+5*S,105*S*FMath::Clamp(Value/Limit,0.f,1.f),5*S);
        Text(Units,L+185*S,Ty,White,.75f*S);
    };
    Meter(32,TEXT("BUFFER"),State->BufferJ[0],60,FString::Printf(TEXT("%.1f J"),State->BufferJ[0]),State->BufferJ[0]<15?Red:Gold);
    Meter(54,TEXT("CAP"),State->CapPercent[0],100,FString::Printf(TEXT("%.0f%%"),State->CapPercent[0]),State->CapPercent[0]<12?Gold:Mint);
    Panel(L,Top,245*S,92*S,Ink,Mint);
    const TCHAR* ViewMode=P->IsHeavyVehicle()&&P->ViewIndex==0?TEXT("GUN SIGHT"):Modes[P->ViewIndex];
    Text(FString::Printf(TEXT("%s   /   %.2f m/s%s"),ViewMode,P->Speed,
         (Drive&2)&&!Trip?TEXT("  FAST"):TEXT("")),L+12*S,Top+11*S,White,.88f*S);
    Text(P->IsHeavyVehicle()?FString::Printf(TEXT("YAW %+.1f   PITCH %+.1f"),State->JointAngle[0],State->JointAngle[1]):
        FString::Printf(TEXT("J%d   %+.1f deg     %s"),P->GetJoint(),State->JointAngle[P->GetJoint()-1],Flags&1024?TEXT("OPEN"):TEXT("CLOSED")),L+12*S,Top+37*S,Dim,.85f*S);
    Text(P->IsHeavyVehicle()?FString::Printf(TEXT("HEAT %d/300  %s  SHOTS %d"),State->Heat[0],State->bOverheated[0]?TEXT("LOCK"):TEXT(""),State->Shots[0]):
         FString::Printf(TEXT("CORE L%d  %d%%   %s"),State->CoreLevel[Team],State->Progress,
         Flags&2048?TEXT("BASE OPENING"):Flags&4?TEXT("BASE OPEN"):TEXT("BASE CLOSED")),
         L+12*S,Top+62*S,Gold,.77f*S);
    if (Flags&8192)
    {
        Panel(X-93*S,90*S,186*S,27*S,Ink,Flags&4096?Mint:Red);
        Text(Flags&4096?TEXT("FEETECH  LIVE"):TEXT("FEETECH  HOLD"),X,95*S,
             Flags&4096?Mint:Red,.84f*S,true);
    }
    Panel(X-250*S,H-88*S,500*S,65*S,Ink,Team?Red:Blue);
    Text(P->IsHeavyVehicle()?TEXT("MOUSE AIM   RMB FINE   LMB FIRE   H CENTER   V CAMERA   F1 KEYS"):
        TEXT("G GRIP   P CELL   C CONFIRM   V CAMERA   M FIELD   F CORE   F1 KEYS"),X,H-79*S,White,.76f*S,true);
    FString Info = FString::Printf(TEXT("%s   /   %s   /   %s"),!bStarted?TEXT("ENTER  START"):Left?TEXT("T  RESET"):TEXT("FINISHED"),
          Flags&8?TEXT("OUTPOST STOPPED"):TEXT("N  STOP POST"),Flags&32?TEXT("RUNE ACTIVE"):Flags&512?TEXT("SPACE  BIG RUNE"):TEXT("SMALL RUNE"));
    if (P->ViewIndex==8 && State->CorePhase>0 && State->AssemblyStage<2)
    {
        const int Level=State->CoreLevel[Team];
        const int Phase=State->CorePhase;
        const int Limit=Level==3?3:Level==2?1:0;
        const TCHAR* Stage=Phase>Limit?TEXT("RECOVER"):Phase==3?TEXT("Q  +30 DEG"):
            Phase==2?TEXT("P  90 DEG"):Phase==1?TEXT("LIFT 150 MM"):TEXT("INSERT 100 MM");
        Info=FString::Printf(TEXT("PREVIEW   /   SHIFT+U   /   %s"),Stage);
    }
    const uint16 Grip=State->TrainingCellState;
    if (!P->IsHeavyVehicle() && P->ViewIndex<4)
    {
        Panel(L,Top-35*S,245*S,30*S,Ink,Grip&2?Mint:Dim);
        Text(FString::Printf(TEXT("%s  %d N    L [%s]  R [%s]"),
            Grip&4?TEXT("ASSIST"):Grip&8192?TEXT("LIGHT"):TEXT("GRIP"),
            (Grip>>5)&255,Grip&8?TEXT("X"):TEXT(" " ),Grip&16?TEXT("X"):TEXT(" ")),
            L+12*S,Top-29*S,Grip&2?Mint:White,.81f*S);
    }
    if (P->ViewIndex<4 && (Grip&3))
    {
        Info=Grip&2 ? TEXT("CELL HELD   /   G  RELEASE") :
            Grip&24 ? TEXT("TRAY OCCUPIED   /   G  GRIP AT WAIST") : TEXT("CELL FREE   /   G  REGRIP   /   P  RESPAWN");
    }
    const int Assembly=State->AssemblyStage;
    const int Level=State->CoreLevel[Team];
    if (Assembly==1 && State->CorePhase==0)
        Info=State->SocketOffset[Team]<0?FString::Printf(TEXT("ALIGN SOCKET  /  INSERT %d / 100 MM"),State->AssemblyDepth):
            FString::Printf(TEXT("INSERT %d/100 MM   OFFSET %.1f MM   ANG %.1f DEG"),State->AssemblyDepth,State->SocketOffset[Team],State->SocketAngle[Team]);
    if (Assembly==2) Info=Level==1?TEXT("SEATED   /   G RELEASE   C CONFIRM"):FString::Printf(TEXT("SEATED   /   LIFT CELL %d MM"),State->bCompetition?100:150);
    if (Assembly==3) Info=Level==2?TEXT("LIFT COMPLETE   /   G RELEASE   C CONFIRM"):TEXT("LIFT COMPLETE   /   FLIP P UP 90 DEG");
    if (Assembly==4) Info=FString::Printf(TEXT("P COMPLETE   /   SWEEP Q TO %+.0f DEG"),State->CoreGoal[Team]);
    if (Assembly==5) Info=TEXT("ALIGNED   /   HOLD 2S   G RELEASE   C CONFIRM");
    if (Assembly==6) Info=TEXT("ASSEMBLY ACCEPTED   /   RECOVERING CELL");
    if (Assembly==7) Info=FString::Printf(TEXT("ASSEMBLY SUCCESS   /   COMPLETED %d"),State->AssemblyCount);
    if (Assembly==8) Info=TEXT("CELL REMOVED   /   RETRY INSERTION");
    if (State->bAssemblyRejected) Info=TEXT("NOT READY   /   COMPLETE REQUIRED STEP AND RELEASE GRIP");
    if (State->SyncOwner>=0)
    {
        Panel(X-185*S,121*S,370*S,34*S,Ink,Gold);
        const FString Countdown=State->SyncStep>0?FString::Printf(TEXT("STEP %d / %.1fS"),State->SyncStep,State->SyncLeft):FString::Printf(TEXT("%.1fS"),State->SyncLeft);
        Text(State->bSyncFailed?TEXT("L4 FAILED / RECOVERING"):FString::Printf(TEXT("L4  %s   BLUE %s   RED %s"),*Countdown,
            State->bSyncConfirmed[0]?TEXT("OK"):TEXT("PENDING"),State->bSyncConfirmed[1]?TEXT("OK"):TEXT("PENDING")),X,129*S,State->bSyncFailed?Red:Gold,.9f*S,true);
    }
    if (State->Health[0]<=0)
        Info=FString::Printf(TEXT("DESTROYED  /  REVIVE %.1f  /  I BUY REVIVE $%d"),State->ReviveLeft[0],State->ReviveCost[0]);
    else if (State->bWeak[0]) Info=TEXT("REVIVED  /  RETURN TO FRIENDLY GAIN ZONE");
    Text(Info,X,H-54*S,Assembly==8||State->bAssemblyRejected?Red:Mint,.81f*S,true);
    const float MW=224*S,MH=128*S, MX=W-MW-24*S, MY=H-MH-24*S;
    Panel(MX,MY,MW,MH,Ink,Blue);
    if (MapTexture) DrawTexture(MapTexture,MX,MY+2,MW,MH-2,0,0,1,1,FLinearColor(1,1,1,.92));
    for (int i=1;i<7;++i) DrawRect(FLinearColor(.3,.55,.7,.18),MX+i*MW/7,MY,1,MH);
    for (int i=1;i<4;++i) DrawRect(FLinearColor(.3,.55,.7,.18),MX,MY+i*MH/4,MW,1);
    auto Mark=[&](FVector Pt, FLinearColor C, float Size)
    {
        DrawRect(C,MX+MW*(.5+Pt.X/2800)-Size*S/2,MY+MH*(.5+Pt.Y/1600)-Size*S/2,Size*S,Size*S);
    };
    const FVector B=P->Rival.IsValid()?P->Rival->GetActorLocation():FVector::ZeroVector;
    Mark(FVector(1162*Sign,0,0),Gold,6);
    Mark(FVector(310*Sign,-389*Sign,0),Gold,5);
    Mark(FVector::ZeroVector,Mint,6);
    Mark(FVector(1320*Sign,-655*Sign,0),Gold,6);
    const FVector Forward = P->Base->GetActorForwardVector();
    const float AX = MX+MW*(.5+A.X/2800), AY = MY+MH*(.5+A.Y/1600);
    DrawLine(AX,AY,AX+Forward.X*13*S,AY+Forward.Y*13*S,White,2*S);
    Mark(A,White,10);
    Mark(A,Red,8);
    if (P->Rival.IsValid()) { Mark(B,White,10); Mark(B,Blue,8); }
    if (Trip || (Drive&6144))
    {
        Panel(X-146*S,Y+64*S,292*S,31*S,Ink,Red);
        Text(Trip ? FString::Printf(TEXT("CHASSIS OFF   %.1f s"),Trip*.1f) :
             (Drive&4096)?TEXT("RECOVERING   /   HOLD R"):State->bCompetition?TEXT("VEHICLE TIPPED"):TEXT("TIPPED   /   HOLD R TO RECOVER"),
             X,Y+72*S,White,.86f*S,true);
    }
    if (P->ViewIndex<3)
    {
        DrawRect(Mint,X-1,Y-1,3,3);
        for (int i=-1;i<=1;i+=2)
        {
            DrawRect(Mint,X+i*17*S-5*S,Y,10*S,1.6f*S);
            DrawRect(Mint,X,Y+i*17*S-5*S,1.6f*S,10*S);
        }
    }
}
