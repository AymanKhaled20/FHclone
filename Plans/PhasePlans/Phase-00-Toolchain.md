# Phase 0: Toolchain

**Status:** ✅ Done (2026-10-15) · **Depends on:** none · **Unlocks:** Phase 1
**Branches:** none. This is machine setup, so there's no repo yet.

## Goal
A machine that can build UE 5.8 C++ projects, run the editor headless, and run the Python and ffmpeg tooling.

## Starting state (checked 2026-10-15)
| Item | State |
|---|---|
| GPU | GTX 1660 Ti, 6 GB |
| RAM | 16 GB |
| Disk | 404 GB free on C: |
| winget | v1.29 ✅ |
| git / git-lfs | 2.55 / 3.7.1 ✅ |
| Visual Studio | ❌ not installed |
| Epic launcher and UE | ❌ (empty `Epic Games` folder) |
| Python 3.13, FFmpeg 9.0.2, WinRAR | ✅ already installed (7-Zip not needed) |

## Steps

### 0.1 Visual Studio 2022 Community (Claude, running in the background)
```powershell
winget install --id Microsoft.VisualStudio.2022.Community -e --accept-package-agreements --override "--add Microsoft.VisualStudio.Workload.NativeGame --add Microsoft.VisualStudio.Workload.NativeDesktop --add Microsoft.VisualStudio.Component.VC.Tools.x86.x64 --add Microsoft.VisualStudio.Component.Windows11SDK.22621 --add Microsoft.Net.Component.4.8.SDK --includeRecommended --passive --norestart"
```
- 🧑 **You:** approve the UAC prompt. The `--accept-package-agreements` flag is the winget source agreement; you're approving it by approving this plan step, and I'll confirm with you before running it.
- Size is about 15–20 GB, roughly 30–60 minutes.
- Check: `& "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath` prints a path.

### 0.2 Epic Games Launcher (Claude)
```powershell
winget install --id EpicGames.EpicGamesLauncher -e
```

### 0.3 Unreal Engine 5.8 (🧑 you, guided)
1. Open the Epic Games Launcher and **sign in** (and accept the EULA if asked).
2. Go to **Unreal Engine → Library → Engine Versions → +**, choose **5.8.x**, then **Install**.
3. Under **Options**, tick: Core Components, Starter Content, Templates and Feature Packs, **Engine Source**, **Editor symbols for debugging** (about 60 GB extra but needed for readable C++ crash stacks), and Target Platform: Windows only. Untick Android, iOS, Linux and so on.
4. Install location: the default `C:\Program Files\Epic Games\UE_5.8`.
5. Tell me when the download starts. I'll watch the folder until `Engine\Binaries\Win64\UnrealEditor.exe` exists.

### 0.4 Supporting tools (Claude)
```powershell
winget install --id Gyan.FFmpeg -e
py -3.13 -m pip install --user numpy scipy pandas matplotlib pillow
```

### 0.5 Verification (Claude)
| Check | Command | Expected |
|---|---|---|
| MSVC | `vswhere … -property installationPath` | a path |
| UE editor | `"C:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" -help` | exits 0 |
| UBT | `…\Engine\Build\BatchFiles\Build.bat -help` | prints usage |
| Python | `py -3.13 -c "import numpy, scipy, pandas, matplotlib"` | no error |
| ffmpeg | `ffmpeg -version` | prints a version |
| Throwaway C++ build | create a temporary blank C++ project in the scratchpad and build `Development Editor` | build succeeds |

## Risks
| Risk | Mitigation |
|---|---|
| VS install needs a reboot | `--norestart`; we'll ask you to reboot at a convenient moment. |
| UE download is slow | Phase 2's pure C++ physics core and the Python tooling don't need UE, so work starts in parallel. |
| Disk fills up | UE (~60 GB with symbols) + VS (~20 GB) + City Sample (~100 GB later) leaves enough of the 404 GB free. |

## Exit criteria
- [ ] Every verification row passes.
- [ ] Toolchain versions are recorded in `Docs/Toolchain.md` once the repo exists (Phase 1).

## Results (2026-10-15)
| Check | Result |
|---|---|
| Visual Studio | ✅ VS 2022 Community 17.14.42; MSVC toolset folder 14.44.35207 but compiler **14.44.35229** (above UE 5.8's banned range, which ends at 35210) |
| Windows SDK | ✅ 10.0.22621.0 (UE 5.8's preferred version) |
| UE | ✅ 5.8.3 (CL 58210709) at `C:\Program Files\Epic Games\UE_5.8`, engine source included |
| Python / packages | ✅ 3.13 with numpy, scipy, pandas, matplotlib, pillow (UE's embedded Python is 3.11.8) |
| ffmpeg | ✅ 9.0.2 · archives: WinRAR (7-Zip not installed, by choice) |
| Throwaway C++ build | ✅ `TCheckEditor Win64 Development` succeeded |
| Headless editor Python | ✅ `UnrealEditor-Cmd -run=pythonscript` ran a script and logged the engine version |

**Findings**
- **Path length:** the first build failed because intermediate file paths went past 260 characters. **The DriveSim repo must live on a short path** (for example `C:\Dev\DriveSim`).
- **Editor debug symbols aren't installed** (only 3 `.pdb` files). Optional, but C++ crash stacks will be unreadable without them. To add them: Epic launcher → Library → UE 5.8 ▾ → Options → tick "Editor symbols for debugging" (~60 GB).
- Templates and Starter Content aren't installed. We don't need them: the project is created from files in Phase 1.
