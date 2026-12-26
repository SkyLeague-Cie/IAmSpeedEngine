# Current CI

The repository workflow is `.github/workflows/engine-free.yml`. On every pull request, on `codex/common-*` and on
`main`, it runs the tests listed in `Tests/EngineFree.json` on GitHub's own machines, without Unreal and without
any secret. To add a test, list it there with its recorded number of checks; an unlisted test file makes the run red.

This repository is public, so no job may use a self-hosted machine. The former workflow `physical-contracts.yml`, which
built this host project in a private UE 5.8.2 image, was removed on 25 December 2026 and stays in the Git
history. Its scripts are kept and can still be started by hand. The plugin is built and tested with UE 5.9 in the
private game repository, on the exact commit that the game pins.

# Docker contracts, UE 5.8.2 (manual) — Human512

The Docker launcher runs the exact committed checkout inside an existing
UE5.8.2 Linux Docker image. Configure only IAMSPEED_UE_IMAGE; no host Unreal
installation, physical slot, private UBT manifest or host rules seed is required.
See [Docker CI](DOCKER-CI.md) for invocation, image requirements and strict reports.

The legacy Windows runner description below is historical and does not describe
the current GitHub Actions entry point. Its diagnostic scripts remain preserved.

## Historical Windows runner

# IAmSpeed HostProject

This minimal project belongs to the IAmSpeed repository. It exists only to
compile and execute public IAmSpeed contracts without a demo or product host.
The contract runner creates a temporary link under `ExternalPlugins`, which is
the only `AdditionalPluginDirectories` root. This prevents sibling plugins in a
host checkout from being discovered or enabled. It uses no product-specific
module, content, coefficient, fixture, or vocabulary and removes the link when
the run ends.

The repository workflow `.github/workflows/physical-contracts.yml` builds the
Editor target and runs `IAmSpeed.AnalyticWorld` through `Scripts/RunContracts.ps1`.
The runner requires an explicit physical UE 5.8.2 root at CL 55116800, stages
the host project and all build/UBA/DDC/temp outputs under a fresh private run
directory, and reports success only when the Editor exit code, queue count,
and exported automation report agree on a non-empty, warning-free pass.
`Scripts/TestRunContracts.ps1` exercises the runner's engine pin, bounded build
arguments, and strict queue/report checks without starting Unreal.
The runner first uses UBT `QueryTargets` from a separately pinned rules-seed
slot to emit fresh HostProject/plugin rules under the private run root, then
builds against the selected Engine with `-SkipRulesCompile`. This split is
needed because UBT's skip option suppresses both Engine and project rules;
the source-only preparation must not rewrite either installed Engine's rules
assemblies. The seed assemblies are pinned and freshness-checked before use;
both Engine roots' six rules files are snapshotted by size, SHA-256, and
timestamp before and after the query and target build, with any change failing
the run rather than silently restoring or rebaselining it.
The next harness slice adds a repository-owned
persistent test world per worker and executes sealed FastSimulation cases at a
fixed `PhysicalDeltaTime = 1/300 s`. Workers remain single-lane; no per-case
physics tasks are permitted in this release.

Pure query tests run before Actor/component harness tests. The harness topology
is `Actor -> SpeedComponent -> BoxSubBody/SphereSubBody`, with backend matrix
cells for `UnrealLegacy` and `Analytic`. Backend comparisons classify hit, TOI,
point, normal, feature, transition, semantic end state, determinism, and cost.
Bit identity across backends is required only for exact shared representations.

The host is intentionally not an example game and does not ship.
