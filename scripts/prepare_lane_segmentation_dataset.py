#!/usr/bin/env python3
"""Build a lane segmentation dataset skeleton from captured images."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence


IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
DEFAULT_CLASSES = (
    "background",
    "carpet",
    "lane_line",
    "seam_or_noise",
)


@dataclass(frozen=True)
class Sample:
    source_name: str
    path: Path


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Create a lane segmentation image/mask dataset skeleton.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Default source folders are discovered under training/captures/.\n"
            "Masks are not generated automatically; annotators should create matching\n"
            "grayscale PNG masks under masks/{train,val,test}/.\n\n"
            "Example:\n"
            "  python scripts/prepare_lane_segmentation_dataset.py --reset\n"
        ),
    )
    parser.add_argument(
        "--project-root",
        type=Path,
        default=None,
        help="Project root containing training/. Default: auto-detect from this script path.",
    )
    parser.add_argument(
        "--dataset-root",
        type=Path,
        default=None,
        help="Output dataset root. Default: <project-root>/training/datasets/lane_segmentation.",
    )
    parser.add_argument(
        "--source-dir",
        action="append",
        type=Path,
        default=None,
        help="Image source directory. Can be repeated. Default: lane, obstacle, and follow_car captures.",
    )
    parser.add_argument(
        "--max-per-source",
        type=int,
        default=0,
        help="Maximum images copied from each source. 0 means all images.",
    )
    parser.add_argument("--val-ratio", type=float, default=0.15, help="Validation split ratio.")
    parser.add_argument("--test-ratio", type=float, default=0.10, help="Test split ratio.")
    parser.add_argument(
        "--reset",
        action="store_true",
        help="Delete the dataset root before recreating it.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print what would be created without writing files.",
    )
    return parser.parse_args(argv)


def find_project_root(start: Path) -> Path:
    for candidate in (start, *start.parents):
        if (candidate / "training").is_dir():
            return candidate
    raise RuntimeError(f"could not find project root with training/ above {start}")


def default_source_dirs(project_root: Path) -> list[Path]:
    captures = project_root / "training" / "captures"
    names = (
        "20260707_capture/photos",
        "20260707_obstacle/photos",
        "20260707_follow_car/photos",
    )
    return [captures / name for name in names if (captures / name).is_dir()]


def image_files(root: Path) -> list[Path]:
    return [
        path
        for path in sorted(root.iterdir())
        if path.is_file() and path.suffix.lower() in IMAGE_EXTENSIONS
    ]


def even_sample(paths: list[Path], limit: int) -> list[Path]:
    if limit <= 0 or len(paths) <= limit:
        return paths
    if limit == 1:
        return [paths[len(paths) // 2]]
    last = len(paths) - 1
    indices = sorted({round(idx * last / (limit - 1)) for idx in range(limit)})
    return [paths[idx] for idx in indices]


def stable_split(path: Path, val_ratio: float, test_ratio: float) -> str:
    digest = hashlib.sha1(path.as_posix().encode("utf-8")).hexdigest()
    value = int(digest[:8], 16) / 0xFFFFFFFF
    if value < test_ratio:
        return "test"
    if value < test_ratio + val_ratio:
        return "val"
    return "train"


def collect_samples(source_dirs: Iterable[Path], max_per_source: int) -> list[Sample]:
    samples: list[Sample] = []
    for source_dir in source_dirs:
        files = image_files(source_dir)
        files = even_sample(files, max_per_source)
        source_name = source_dir.parent.name
        samples.extend(Sample(source_name=source_name, path=path) for path in files)
    return samples


def unique_name(sample: Sample) -> str:
    digest = hashlib.sha1(str(sample.path).encode("utf-8")).hexdigest()[:8]
    return f"{sample.source_name}_{sample.path.stem}_{digest}{sample.path.suffix.lower()}"


def write_text(path: Path, text: str, dry_run: bool) -> None:
    if dry_run:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def write_dataset_metadata(dataset_root: Path, dry_run: bool) -> None:
    classes_text = "\n".join(DEFAULT_CLASSES) + "\n"
    write_text(dataset_root / "classes.txt", classes_text, dry_run)
    grayscale_map = {
        "type": "grayscale",
        "colors": {name: idx for idx, name in enumerate(DEFAULT_CLASSES)},
    }
    write_text(
        dataset_root / "mask_grayscale_map.json",
        json.dumps(grayscale_map, ensure_ascii=False, indent=2) + "\n",
        dry_run,
    )

    names_yaml = "\n".join(f"  {idx}: {name}" for idx, name in enumerate(DEFAULT_CLASSES))
    data_yaml = (
        f"path: {dataset_root.as_posix()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "test: images/test\n"
        "mask_train: masks/train\n"
        "mask_val: masks/val\n"
        "mask_test: masks/test\n"
        "names:\n"
        f"{names_yaml}\n"
    )
    write_text(dataset_root / "data.yaml", data_yaml, dry_run)

    readme = """# lane_segmentation

This dataset is for the lane segmentation + geometry-backend experiment.

Classes:

```text
0 background
1 carpet
2 lane_line
3 seam_or_noise
```

Expected layout:

```text
images/{train,val,test}/sample.jpg
masks/{train,val,test}/sample.png
```

Masks must be single-channel PNG files with the same stem and dimensions as
their source images. Pixel values must use the class ids above.

Annotation focus:

- Label only the lower camera region that affects tracking when full-frame
  labeling is too slow.
- Mark white track boundary paint as `lane_line`.
- Mark black drivable mat as `carpet`.
- Mark confusing mat seams, blue tape, marble-floor lines, and bright false
  lane-like edges as `seam_or_noise` when they appear in the tracking ROI.
- Everything else can stay `background`.
"""
    write_text(dataset_root / "README.md", readme, dry_run)


def write_manifest(dataset_root: Path, rows: list[dict[str, str]], dry_run: bool) -> None:
    if dry_run:
        return
    path = dataset_root / "manifest.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=("split", "source", "image", "mask", "original"),
        )
        writer.writeheader()
        writer.writerows(rows)


def ensure_layout(dataset_root: Path, dry_run: bool) -> None:
    for group in ("images", "masks"):
        for split in ("train", "val", "test"):
            path = dataset_root / group / split
            if not dry_run:
                path.mkdir(parents=True, exist_ok=True)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    script_root = Path(__file__).resolve()
    project_root = args.project_root.resolve() if args.project_root else find_project_root(script_root)
    dataset_root = (
        args.dataset_root.resolve()
        if args.dataset_root
        else project_root / "training" / "datasets" / "lane_segmentation"
    )
    source_dirs = [path.resolve() for path in args.source_dir] if args.source_dir else default_source_dirs(project_root)

    missing = [path for path in source_dirs if not path.is_dir()]
    if missing:
        for path in missing:
            print(f"error: source directory not found: {path}", file=sys.stderr)
        return 1
    if not 0.0 <= args.val_ratio < 1.0 or not 0.0 <= args.test_ratio < 1.0:
        print("error: split ratios must be in [0, 1)", file=sys.stderr)
        return 1
    if args.val_ratio + args.test_ratio >= 1.0:
        print("error: val-ratio + test-ratio must be < 1", file=sys.stderr)
        return 1

    samples = collect_samples(source_dirs, args.max_per_source)
    if not samples:
        print("error: no source images found", file=sys.stderr)
        return 1

    print(f"Project root: {project_root}")
    print(f"Dataset root: {dataset_root}")
    print("Sources:")
    for source_dir in source_dirs:
        print(f"  - {source_dir} ({len(image_files(source_dir))} images)")
    print(f"Selected samples: {len(samples)}")

    if args.reset and dataset_root.exists():
        print(f"Reset dataset root: {dataset_root}")
        if not args.dry_run:
            shutil.rmtree(dataset_root)

    ensure_layout(dataset_root, args.dry_run)
    write_dataset_metadata(dataset_root, args.dry_run)

    split_counts = {"train": 0, "val": 0, "test": 0}
    manifest_rows: list[dict[str, str]] = []
    for sample in samples:
        split = stable_split(sample.path, args.val_ratio, args.test_ratio)
        split_counts[split] += 1
        filename = unique_name(sample)
        target = dataset_root / "images" / split / filename
        mask_path = dataset_root / "masks" / split / f"{Path(filename).stem}.png"
        manifest_rows.append(
            {
                "split": split,
                "source": sample.source_name,
                "image": target.relative_to(dataset_root).as_posix(),
                "mask": mask_path.relative_to(dataset_root).as_posix(),
                "original": str(sample.path),
            }
        )
        if args.dry_run:
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(sample.path, target)
    write_manifest(dataset_root, manifest_rows, args.dry_run)

    print("Split summary:")
    for split in ("train", "val", "test"):
        print(f"  {split}: images={split_counts[split]}")
    if args.dry_run:
        print("Dry run only; no files written.")
    else:
        print("Dataset skeleton ready. Add matching masks before training.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
