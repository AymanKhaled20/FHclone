"""Fails if the pure-math simulation folder pulls in Unreal engine or UObject code.

Source/DriveSimPhysics/Public/Sim/ must stay plain C++ so the vehicle model can be
unit-tested and stepped deterministically outside the engine.

Usage: py -3 Tools/check_header_purity.py   (exit code 1 on violations)
"""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
SIM_DIR = ROOT / "Source" / "DriveSimPhysics" / "Public" / "Sim"

FORBIDDEN = [
    (re.compile(r'#\s*include\s*[<"](Engine|GameFramework|Components|UObject)/'), "engine include"),
    (re.compile(r'#\s*include\s*[<"]CoreMinimal\.h[>"]'), "CoreMinimal.h"),
    (re.compile(r'\.generated\.h'), "generated header"),
    (re.compile(r'\b(UCLASS|USTRUCT|UENUM|UPROPERTY|UFUNCTION|GENERATED_BODY)\s*\('), "reflection macro"),
    (re.compile(r'\bUObject\b'), "UObject"),
]


def main():
    files = sorted(p for p in SIM_DIR.rglob("*") if p.suffix in (".h", ".hpp", ".inl", ".cpp"))
    violations = []
    for path in files:
        for lineno, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            code = line.split("//", 1)[0]
            for pattern, what in FORBIDDEN:
                if pattern.search(code):
                    violations.append(f"{path.relative_to(ROOT)}:{lineno}: {what}: {line.strip()}")
    if violations:
        print("HEADER PURITY FAILED")
        print("\n".join("  " + v for v in violations))
        return 1
    print(f"HEADER PURITY OK ({len(files)} file(s) in {SIM_DIR.relative_to(ROOT)})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
