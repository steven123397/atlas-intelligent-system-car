#!/usr/bin/env python3
"""Validate lane segmentation image/mask dataset structure."""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

import cv2
import numpy as np


SPLITS = ("train", "val", "test")
IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
CLASS_IDS = {0, 1, 2, 3}


@dataclass
class Issue:
    level: str
    path: Path
    message: str


@dataclass
class SplitStats:
    images: int = 0
    masks: int = 0
    missing_masks: int = 0
    checked_masks: int = 0


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Check lane segmentation dataset images and masks.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Expected layout:\n"
            "  dataset_root/images/train/*.jpg\n"
            "  dataset_root/masks/train/*.png\n\n"
            "Example:\n"
            "  python scripts/check_lane_segmentation_dataset.py "
            "../training/datasets/lane_segmentation --require-masks\n"
        ),
    )
    parser.add_argument(
        "dataset_root",
        nargs="?",
        default=None,
        help="Dataset root. Default: auto-detect training/datasets/lane_segmentation.",
    )
    parser.add_argument(
        "--require-masks",
        action="store_true",
        help="Treat missing masks as errors. Without this, missing masks are warnings.",
    )
    parser.add_argument(
        "--allow-extra-mask-values",
        action="store_true",
        help="Do not fail when masks contain class ids outside 0..3.",
    )
    parser.add_argument("--max-issues", type=int, default=200)
    return parser.parse_args(argv)


def find_project_root(start: Path) -> Path:
    for candidate in (start, *start.parents):
        if (candidate / "training").is_dir():
            return candidate
    raise RuntimeError(f"could not find project root with training/ above {start}")


def default_dataset_root() -> Path:
    project_root = find_project_root(Path(__file__).resolve())
    return project_root / "training" / "datasets" / "lane_segmentation"


def add_issue(issues: list[Issue], level: str, path: Path, message: str) -> None:
    issues.append(Issue(level=level, path=path, message=message))


def image_files(root: Path) -> list[Path]:
    if not root.is_dir():
        return []
    return [
        path
        for path in sorted(root.iterdir())
        if path.is_file() and path.suffix.lower() in IMAGE_EXTENSIONS
    ]


def mask_files(root: Path) -> list[Path]:
    if not root.is_dir():
        return []
    return [path for path in sorted(root.iterdir()) if path.is_file() and path.suffix.lower() == ".png"]


def by_stem(paths: Iterable[Path]) -> dict[str, Path]:
    grouped: dict[str, Path] = {}
    for path in paths:
        grouped[path.stem] = path
    return grouped


def check_mask(
    image_path: Path,
    mask_path: Path,
    issues: list[Issue],
    allow_extra_mask_values: bool,
) -> bool:
    image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    mask = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
    if image is None:
        add_issue(issues, "error", image_path, "image cannot be read")
        return False
    if mask is None:
        add_issue(issues, "error", mask_path, "mask cannot be read")
        return False
    if mask.ndim == 3:
        if mask.shape[2] == 1:
            mask = mask[:, :, 0]
        else:
            add_issue(issues, "error", mask_path, "mask must be single-channel indexed PNG")
            return False
    if mask.shape[:2] != image.shape[:2]:
        add_issue(
            issues,
            "error",
            mask_path,
            f"mask size {mask.shape[:2]} does not match image size {image.shape[:2]}",
        )
        return False
    values = set(int(value) for value in np.unique(mask))
    extra_values = values - CLASS_IDS
    if extra_values and not allow_extra_mask_values:
        add_issue(issues, "error", mask_path, f"mask has unexpected class ids: {sorted(extra_values)}")
        return False
    if values <= {0}:
        add_issue(issues, "warning", mask_path, "mask contains only background")
    return True


def check_split(
    dataset_root: Path,
    split: str,
    require_masks: bool,
    allow_extra_mask_values: bool,
    issues: list[Issue],
) -> SplitStats:
    stats = SplitStats()
    image_dir = dataset_root / "images" / split
    mask_dir = dataset_root / "masks" / split
    if not image_dir.is_dir():
        add_issue(issues, "error", image_dir, "missing image split directory")
        return stats
    if not mask_dir.is_dir():
        add_issue(issues, "error", mask_dir, "missing mask split directory")
        return stats

    images = image_files(image_dir)
    masks = mask_files(mask_dir)
    stats.images = len(images)
    stats.masks = len(masks)
    if not images:
        add_issue(issues, "warning", image_dir, "split has no images")

    masks_by_stem = by_stem(masks)
    image_stems = {path.stem for path in images}

    for image_path in images:
        mask_path = masks_by_stem.get(image_path.stem)
        if mask_path is None:
            stats.missing_masks += 1
            level = "error" if require_masks else "warning"
            add_issue(issues, level, image_path, "missing matching mask PNG")
            continue
        if check_mask(image_path, mask_path, issues, allow_extra_mask_values):
            stats.checked_masks += 1

    for mask_path in masks:
        if mask_path.stem not in image_stems:
            add_issue(issues, "error", mask_path, "mask has no matching image")

    return stats


def display_path(path: Path, root: Path) -> str:
    try:
        return str(path.relative_to(root))
    except ValueError:
        return str(path)


def print_issues(issues: list[Issue], root: Path, level: str, max_issues: int) -> None:
    selected = [issue for issue in issues if issue.level == level]
    if not selected:
        return
    print(f"\n{level.capitalize()}s:")
    for issue in selected[:max_issues]:
        print(f"  - {display_path(issue.path, root)}: {issue.message}")
    omitted = len(selected) - max_issues
    if omitted > 0:
        print(f"  ... {omitted} more {level}(s) omitted")


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    dataset_root = Path(args.dataset_root).resolve() if args.dataset_root else default_dataset_root()
    issues: list[Issue] = []
    if not dataset_root.is_dir():
        print(f"error: dataset root not found: {dataset_root}", file=sys.stderr)
        return 1

    print(f"Dataset root: {dataset_root}")
    print("Expected classes:")
    print("  0 background")
    print("  1 carpet")
    print("  2 lane_line")
    print("  3 seam_or_noise")

    stats_by_split = {
        split: check_split(
            dataset_root,
            split,
            args.require_masks,
            args.allow_extra_mask_values,
            issues,
        )
        for split in SPLITS
    }
    print("\nSplit summary:")
    for split, stats in stats_by_split.items():
        print(
            f"  {split}: images={stats.images}, masks={stats.masks}, "
            f"checked_masks={stats.checked_masks}, missing_masks={stats.missing_masks}"
        )

    print_issues(issues, dataset_root, "warning", args.max_issues)
    print_issues(issues, dataset_root, "error", args.max_issues)
    error_count = sum(1 for issue in issues if issue.level == "error")
    warning_count = sum(1 for issue in issues if issue.level == "warning")
    print(f"\nResult: errors={error_count}, warnings={warning_count}")
    if error_count:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
