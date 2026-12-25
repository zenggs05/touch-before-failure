"""Copy and SHA-256 verify the complete W2 suite into tracked evidence folders.

The full generated set is kept together in reports/data/w02 so every relative
filename in w2_suite.json resolves. Selected visual duplicates are also placed
in reports/figures/w02 and media/w02 for convenient report links.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
from datetime import datetime
from pathlib import Path

from touch_before_failure.w1_simulation import write_json

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "reports" / "data" / "w02"
FIGURES = ROOT / "reports" / "figures" / "w02"
MEDIA = ROOT / "media" / "w02"


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=ROOT / "artifacts" / "w02")
    args = parser.parse_args()
    source = args.source.resolve()
    result = json.loads((source / "w2_suite.json").read_text(encoding="utf-8"))
    names = ["w2_suite.json", *result["outputs"]]
    if (source / "validation_log.txt").is_file():
        names.append("validation_log.txt")
    if len(names) != len(set(names)):
        raise ValueError("duplicate output names in W2 manifest")
    if any(Path(name).name != name for name in names):
        raise ValueError("W2 manifest must contain simple filenames only")
    missing = [name for name in names if not (source / name).is_file()]
    if missing:
        raise FileNotFoundError(f"missing generated W2 outputs: {missing}")

    manifest = {
        "published_at_local": datetime.now().astimezone().isoformat(),
        "source_suite_generated_at_local": result["generated_at_local"],
        "layout_note": (
            "All w2_suite.json relative output names resolve in reports/data/w02. "
            "Figures and video are duplicated in report-friendly folders."
        ),
        "files": [],
    }
    for name in names:
        original = source / name
        destinations = [DATA / name]
        if name.endswith(".png"):
            destinations.append(FIGURES / name)
        if name.endswith(".mp4"):
            destinations.append(MEDIA / name)
        source_hash = sha256(original)
        for destination in destinations:
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(original, destination)
            if sha256(destination) != source_hash:
                raise OSError(f"SHA-256 mismatch after copying {name} to {destination}")
        manifest["files"].append(
            {
                "name": name,
                "bytes": original.stat().st_size,
                "sha256": source_hash,
                "published_paths": [path.relative_to(ROOT).as_posix() for path in destinations],
            }
        )
    write_json(DATA / "publication_manifest.json", manifest)
    print(f"Published {len(names)} hash-verified W2 files to {DATA}")
    print(f"Figures: {FIGURES}; video: {MEDIA}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
