# Toolchain

Recorded at the end of Phase 0 (2026-10-15).

| Tool | Version | Location / notes |
|---|---|---|
| Unreal Engine | 5.9.0 (CL 61469031) | Epic launcher install, registered as `5.9` in `HKCU\Software\Epic Games\Unreal Engine\Builds`; the scripts read the path from there (override with `UE_ROOT`). Upgraded from 5.8.3 on 2026-12-14. |
| Visual Studio | 2026 Community 18.13.0 | MSVC compiler 14.52.37032 (folder `14.52.37025`), the one VS installs. The targets set `WindowsPlatform.CompilerVersion = "Latest"`. Replaced VS 2022 on 2026-12-14. |
| Windows SDK | 10.0.26100.0 | UE 5.9's preferred SDK (`Windows11SDK.26100`) |
| Python | 3.13 | numpy, scipy, pandas, matplotlib, pillow (UE's embedded Python is 3.11.8) |
| FFmpeg | 9.0.2 | winget `Gyan.FFmpeg` |
| Archives | WinRAR | |
| Git / Git LFS | 2.55 / 3.7.1 | |

## Rules learned in Phase 0
- **Keep the repo on a short path** (`C:\Dev\DriveSim`). Deep folders push UE's intermediate file paths past Windows' 260-character limit and the build fails.
- **Engine association.** Under 5.8 the editor registered the engine as a machine ID (`{FEF805E2-…}`) and wrote that into `DriveSim.uproject`. Since the 5.9 upgrade the project names `"5.9"`, which the launcher registers under that name. Our scripts find the engine through that registry entry or `UE_ROOT`, so they don't depend on the `.uproject` field. On another machine, right-click the `.uproject` → *Switch Unreal Engine version*.

## Visual Studio 2026 for UE 5.9 (2026-12-15)
UE 5.9 lists the compilers it has tested in `Engine/Config/Windows/Windows_SDK.json`: 14.50 (VS 18.0) and 14.44 (VS 2022). It **bans 14.51** (VS 18.10 to 18.12), which miscompiles. VS 18.13 installs 14.52, which is newer than Epic's list but not banned.

Left alone, UBT prefers a tested compiler. Both targets set `WindowsPlatform.CompilerVersion = "Latest"`, so it takes the newest one installed instead. On 14.52 the project builds without warnings, all 145 tests pass, and the robot manoeuvres match the 14.50 build.

```powershell
winget install --id Microsoft.VisualStudio.Community --exact --override "--quiet --wait --norestart --add Microsoft.VisualStudio.Workload.NativeDesktop --add Microsoft.VisualStudio.Workload.NativeGame --add Microsoft.VisualStudio.Workload.ManagedDesktop --add Microsoft.VisualStudio.Component.VC.Tools.x86.x64 --add Microsoft.VisualStudio.Component.Windows11SDK.26100 --add Microsoft.Net.Component.4.8.TargetingPack --add Microsoft.Component.CodeAnalysis.SDK --add Component.Unreal.Ide --add Component.Unreal.Debugger --includeRecommended"
```
- **If a VS update brings a banned compiler** (as 14.51 was), UBT refuses it. Then pin a version in both targets (`CompilerVersion = "14.52"`) until a fixed one ships.
- The build log's *Toolchain Information* block names the compiler UBT chose.
