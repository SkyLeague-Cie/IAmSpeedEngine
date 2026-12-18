// Fill out your copyright notice in the Description page of Project Settings.

using System.IO;
using UnrealBuildTool;

public class IAmSpeed : ModuleRules
{
	public IAmSpeed(ReadOnlyTargetRules Target) : base(Target)
	{
			PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
			// Canonical publication contains source/publisher C++ exceptions before
			// returning to UE. Module-wide unwind/codegen policy, validated separately
			// on each supported target; not an input-only compiler switch.
			bEnableExceptions = true;
		// Link the OS acquisition API directly; no Unreal input dispatch module
		// or render-frame polling participates in this producer.
		if (Target.Platform == UnrealTargetPlatform.Win64 && Target.Type != TargetType.Server)
		{
			PublicDependencyModuleNames.Add("GameInputLibrary");
			if (Target.Configuration != UnrealTargetConfiguration.Shipping)
			{
				PrivateDefinitions.Add("IAMSPEED_SWITCHCAM_GAMEINPUT_TRACE=1");
			}
		}

		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "InputCore",
			"EnhancedInput", "ChaosVehicles", "PhysicsCore", "Chaos", "ChaosVehiclesCore", "Landscape"});
		if (Target.Platform == UnrealTargetPlatform.Linux && Target.Configuration != UnrealTargetConfiguration.Shipping)
		{
			PrivateDependencyModuleNames.Add("ApplicationCore");
		}
		// Connected PackageMap contract fixture uses only editor test worlds.
		if (Target.bBuildEditor)
		{
			PrivateDependencyModuleNames.Add("EngineSettings");
		}
        PublicIncludePaths.AddRange(new string[] { Path.Combine(ModuleDirectory, "Actors") });
        PublicIncludePaths.AddRange(new string[] { Path.Combine(ModuleDirectory, "Base") });
        PublicIncludePaths.AddRange(new string[] { Path.Combine(ModuleDirectory, "Components") });
        PublicIncludePaths.AddRange(new string[] { Path.Combine(ModuleDirectory, "SubBodies") });
        PublicIncludePaths.AddRange(new string[] { Path.Combine(ModuleDirectory, "World") });
		PublicIncludePaths.AddRange(new string[] { Path.Combine(ModuleDirectory, "World", "Analytic") });
    }
}
