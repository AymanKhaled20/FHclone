# Toolchain

Recorded at the end of Phase 0 (2026-10-15).

| Tool | Version | Location / notes |
|---|---|---|
| Unreal Engine | 5.9.0 (CL 61469031) | Epic launcher install, registered as `5.9` in `HKCU\Software\Epic Games\Unreal Engine\Builds`; the scripts read the path from there (override with `UE_ROOT`). Upgraded from 5.8.3 on 2026-12-14. |
| Visual Studio | 2026 Community 18.13.0 | MSVC compiler 14.50.35741 (folder `14.50.35717`), from the pinned component `Microsoft.VisualStudio.Component.VC.14.50.18.0.x86.x64`. Replaced VS 2022 on 2026-12-14. |
| Windows SDK | 10.0.26100.0 | UE 5.9's preferred SDK (`Windows11SDK.26100`) |
| Python | 3.13 | numpy, scipy, pandas, matplotlib, pillow (UE's embedded Python is 3.11.8) |
| FFmpeg | 9.0.2 | winget `Gyan.FFmpeg` |
| Archives | WinRAR | |
| Git / Git LFS | 2.55 / 3.7.1 | |

## Rules learned in Phase 0
- **Keep the repo on a short path** (`C:\Dev\DriveSim`). Deep folders push UE's intermediate file paths past Windows' 260-character limit and the build fails.
- **Engine association.** Under 5.8 the editor registered the engine as a machine ID (`{FEF805E2-…}`) and wrote that into `DriveSim.uproject`. Since the 5.9 upgrade the project names `"5.9"`, which the launcher registers under that name. Our scripts find the engine through that registry entry or `UE_ROOT`, so they don't depend on the `.uproject` field. On another machine, right-click the `.uproject` → *Switch Unreal Engine version*.

## Visual Studio 2026 for UE 5.9 (2026-12-14)
UE 5.9 lists the compilers it accepts in `Engine/Config/Windows/Windows_SDK.json`. **It bans MSVC 14.51** (VS 18.10's default, which miscompiles) and 14.50 builds before 35723. So install the pinned 14.50 toolset next to the default one; UBT then picks 14.50 itself. One command installs everything:

```powershell
winget install --id Microsoft.VisualStudio.Community --exact --override "--quiet --wait --norestart --add Microsoft.VisualStudio.Workload.NativeDesktop --add Microsoft.VisualStudio.Workload.NativeGame --add Microsoft.VisualStudio.Workload.ManagedDesktop --add Microsoft.VisualStudio.Component.VC.Tools.x86.x64 --add Microsoft.VisualStudio.Component.VC.14.50.18.0.x86.x64 --add Microsoft.VisualStudio.Component.VC.14.50.18.0.ATL --add Microsoft.VisualStudio.Component.Windows11SDK.26100 --add Microsoft.Net.Component.4.8.TargetingPack --add Microsoft.Component.CodeAnalysis.SDK --add Component.Unreal.Ide --add Component.Unreal.Debugger --includeRecommended"
```
The build log's *Toolchain Information* block names the compiler UBT chose; check it says 14.50.
