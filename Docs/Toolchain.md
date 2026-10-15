# Toolchain

Recorded at the end of Phase 0 (2026-10-15).

| Tool | Version | Location / notes |
|---|---|---|
| Unreal Engine | 5.8.3 (CL 58210709) | `C:\Program Files\Epic Games\UE_5.8`, engine source included, no editor debug symbols yet |
| Visual Studio | 2022 Community 17.14.42 | MSVC compiler 14.44.35229 (folder `14.44.35207`) |
| Windows SDK | 10.0.22621.0 | UE 5.8's preferred SDK |
| Python | 3.13 | numpy, scipy, pandas, matplotlib, pillow (UE's embedded Python is 3.11.8) |
| FFmpeg | 9.0.2 | winget `Gyan.FFmpeg` |
| Archives | WinRAR | |
| Git / Git LFS | 2.55 / 3.7.1 | |

## Rules learned in Phase 0
- **Keep the repo on a short path** (`C:\Dev\DriveSim`). Deep folders push UE's intermediate file paths past Windows' 260-character limit and the build fails.
