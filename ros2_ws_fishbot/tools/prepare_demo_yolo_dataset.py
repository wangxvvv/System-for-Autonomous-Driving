#!/usr/bin/env python3
from __future__ import annotations

import argparse
import random
import shutil
from collections import defaultdict
from pathlib import Path


SUPPORTED_SUFFIXES = {".bmp", ".jpeg", ".jpg", ".png", ".webp"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Prepare a small YOLO demo dataset from raw_capture folders. "
            "Negative classes are converted into empty-label YOLO samples, "
            "while positive classes are copied into a separate annotation inbox."
        )
    )
    parser.add_argument(
        "--raw-dir",
        default="/project/ros2_ws_fishbot/datasets/raw_capture",
        help="Directory containing class subdirectories such as stop/decelerate/road.",
    )
    parser.add_argument(
        "--output-dir",
        default="/project/ros2_ws_fishbot/datasets/yolo_demo_prep",
        help="Destination directory for the prepared dataset.",
    )
    parser.add_argument(
        "--val-ratio",
        type=float,
        default=0.2,
        help="Validation split ratio for each class.",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=42,
        help="Random seed used for splitting.",
    )
    parser.add_argument(
        "--positive-labels",
        nargs="+",
        default=["stop", "decelerate"],
        help="Labels that must be manually annotated with boxes.",
    )
    parser.add_argument(
        "--negative-labels",
        nargs="+",
        default=["road"],
        help="Labels treated as pure negative samples with empty YOLO label files.",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Remove the output directory before preparing the dataset.",
    )
    return parser.parse_args()


def collect_images(directory: Path) -> list[Path]:
    if not directory.is_dir():
        return []
    return sorted(
        path
        for path in directory.iterdir()
        if path.is_file() and path.suffix.lower() in SUPPORTED_SUFFIXES
    )


def split_paths(
    paths: list[Path],
    val_ratio: float,
    rng: random.Random,
) -> dict[str, list[Path]]:
    shuffled = list(paths)
    rng.shuffle(shuffled)
    if not shuffled:
        return {"train": [], "val": []}

    val_count = int(round(len(shuffled) * val_ratio))
    if len(shuffled) > 1:
        val_count = max(1, min(val_count, len(shuffled) - 1))
    else:
        val_count = 0
    return {
        "train": shuffled[val_count:],
        "val": shuffled[:val_count],
    }


def safe_name(label: str, image_path: Path) -> str:
    return f"{label}__{image_path.stem}{image_path.suffix.lower()}"


def write_text(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8")


def main() -> None:
    args = parse_args()
    raw_dir = Path(args.raw_dir).expanduser().resolve()
    output_dir = Path(args.output_dir).expanduser().resolve()
    positive_labels = list(dict.fromkeys(args.positive_labels))
    negative_labels = list(dict.fromkeys(args.negative_labels))
    all_labels = positive_labels + [
        label for label in negative_labels if label not in positive_labels
    ]

    if not raw_dir.is_dir():
        raise FileNotFoundError(f"Raw capture directory not found: {raw_dir}")

    if output_dir.exists():
        if not args.overwrite:
            raise FileExistsError(
                f"Output directory already exists: {output_dir}. "
                "Use --overwrite to replace it."
            )
        shutil.rmtree(output_dir)

    rng = random.Random(args.seed)
    summary: dict[str, dict[str, int]] = defaultdict(
        lambda: {"total": 0, "train": 0, "val": 0}
    )

    images_train_dir = output_dir / "images" / "train"
    images_val_dir = output_dir / "images" / "val"
    labels_train_dir = output_dir / "labels" / "train"
    labels_val_dir = output_dir / "labels" / "val"
    inbox_train_dir = output_dir / "positive_inbox" / "train"
    inbox_val_dir = output_dir / "positive_inbox" / "val"

    for label in all_labels:
        image_paths = collect_images(raw_dir / label)
        summary[label]["total"] = len(image_paths)
        split = split_paths(image_paths, args.val_ratio, rng)
        for split_name, paths in split.items():
            summary[label][split_name] = len(paths)
            for source_path in paths:
                prepared_name = safe_name(label, source_path)
                if label in negative_labels:
                    if split_name == "train":
                        image_target = images_train_dir / prepared_name
                        label_target = (
                            labels_train_dir / f"{Path(prepared_name).stem}.txt"
                        )
                    else:
                        image_target = images_val_dir / prepared_name
                        label_target = (
                            labels_val_dir / f"{Path(prepared_name).stem}.txt"
                        )
                    image_target.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(source_path, image_target)
                    write_text(label_target, "")
                else:
                    inbox_root = (
                        inbox_train_dir if split_name == "train" else inbox_val_dir
                    )
                    target_path = inbox_root / label / prepared_name
                    target_path.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(source_path, target_path)

    data_yaml = "\n".join(
        [
            f"path: {output_dir.as_posix()}",
            "train: images/train",
            "val: images/val",
            "",
            "names:",
            *[
                f"  {index}: {label}"
                for index, label in enumerate(positive_labels)
            ],
            "",
        ]
    )
    write_text(output_dir / "data.yaml", data_yaml)

    next_steps = "\n".join(
        [
            "1. Annotate only the images under positive_inbox/train and positive_inbox/val.",
            "2. Export YOLO txt labels into labels/train and labels/val using the same base filename.",
            "3. Keep the road images that are already in images/train and images/val with empty txt labels.",
            "4. Train with data.yaml once stop/decelerate labels are complete.",
            "",
            "Notes:",
            "- road is a negative sample, so it should not be boxed.",
            "- stop and decelerate must have bounding boxes before training.",
            "- The generated data.yaml only contains stop and decelerate classes.",
            "",
        ]
    )
    write_text(output_dir / "NEXT_STEPS.txt", next_steps)

    print(f"raw_dir={raw_dir}")
    print(f"output_dir={output_dir}")
    print("summary:")
    for label in all_labels:
        stats = summary[label]
        print(
            f"  {label}: total={stats['total']} "
            f"train={stats['train']} val={stats['val']}"
        )
    print("")
    print(f"negative_train_images={len(list(images_train_dir.glob('*')))}")
    print(f"negative_val_images={len(list(images_val_dir.glob('*')))}")
    print("positive_inbox:")
    for label in positive_labels:
        train_count = len(list((inbox_train_dir / label).glob("*")))
        val_count = len(list((inbox_val_dir / label).glob("*")))
        print(f"  {label}: train={train_count} val={val_count}")


if __name__ == "__main__":
    main()
