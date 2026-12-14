# Toolchain

Recorded at the end of Phase 0 (2026-10-15).

| Tool | Version | Location / notes |
|---|---|---|
| Unreal Engine | 5.9.0 (CL 61469031) | Epic launcher install, registered as `5.9` in `HKCU\Software\Epic Games\Unreal Engine\Builds`; the scripts read the path from there (override with `UE_ROOT`). Upgraded from 5.8.3 on 2026-12-14. |
| Visual Studio | 2022 Community 17.14.42 | MSVC compiler 14.44.35229 (folder `14.44.35207`) |
| Windows SDK | 10.0.22621.0 | UE 5.8's preferred SDK |
| Python | 3.13 | numpy, scipy, pandas, matplotlib, pillow (UE's embedded Python is 3.11.8) |
| FFmpeg | 9.0.2 | winget `Gyan.FFmpeg` |
| Archives | WinRAR | |
| Git / Git LFS | 2.55 / 3.7.1 | |

## Rules learned in Phase 0
- **Keep the repo on a short path** (`C:\Dev\DriveSim`). Deep folders push UE's intermediate file paths past Windows' 260-character limit and the build fails.
- **Engine association.** Under 5.8 the editor registered the engine as a machine ID (`{FEF805E2-…}`) and wrote that into `DriveSim.uproject`. Since the 5.9 upgrade the project names `"5.9"`, which the launcher registers under that name. Our scripts find the engine through that registry entry or `UE_ROOT`, so they don't depend on the `.uproject` field. On another machine, right-click the `.uproject` → *Switch Unreal Engine version*.
