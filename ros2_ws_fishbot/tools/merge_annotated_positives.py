#!/usr/bin/env python3
from __future__ import annotations

import argparse
import shutil
from pathlib import Path


SUPPORTED_SUFFIXES = {".bmp", ".jpeg", ".jpg", ".png", ".webp"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Copy annotated positive samples from positive_inbox into the "
            "final YOLO images/labels directories."
        )
    )
    parser.add_argument(
        "--prepared-dir",
        default="/project/ros2_ws_fishbot/datasets/yolo_demo_prep",
        help="Prepared dataset directory created by prepare_demo_yolo_dataset.py.",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Overwrite existing image or label files in images/ and labels/.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    prepared_dir = Path(args.prepared_dir).expanduser().resolve()
    positive_inbox = prepared_dir / "positive_inbox"

    if not positive_inbox.is_dir():
        raise FileNotFoundError(f"positive_inbox not found: {positive_inbox}")

    copied = 0
    missing = []

    for split_dir in sorted(positive_inbox.iterdir()):
        if not split_dir.is_dir():
            continue
        split_name = split_dir.name
        images_dir = prepared_dir / "images" / split_name
        labels_dir = prepared_dir / "labels" / split_name
        images_dir.mkdir(parents=True, exist_ok=True)
        labels_dir.mkdir(parents=True, exist_ok=True)

        for class_dir in sorted(split_dir.iterdir()):
            if not class_dir.is_dir():
                continue
            for image_path in sorted(class_dir.iterdir()):
                if (
                    not image_path.is_file()
                    or image_path.suffix.lower() not in SUPPORTED_SUFFIXES
                ):
                    continue
                label_path = image_path.with_suffix(".txt")
                if not label_path.is_file():
                    missing.append(str(image_path))
                    continue

                image_target = images_dir / image_path.name
                label_target = labels_dir / label_path.name

                if not args.overwrite and (
                    image_target.exists() or label_target.exists()
                ):
                    raise FileExistsError(
                        "Target file already exists. Use --overwrite to replace it: "
                        f"{image_target} or {label_target}"
                    )

                shutil.copy2(image_path, image_target)
                shutil.copy2(label_path, label_target)
                copied += 1

    print(f"prepared_dir={prepared_dir}")
    print(f"copied_positive_samples={copied}")
    print(f"missing_label_files={len(missing)}")
    for path in missing[:20]:
        print(f"  missing: {path}")
    if len(missing) > 20:
        print(f"  ... and {len(missing) - 20} more")


if __name__ == "__main__":
    main()
