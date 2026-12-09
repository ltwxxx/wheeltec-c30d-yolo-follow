"""Train and test YOLO26n on Crumpled Paper Detection.v12i.yolo26."""

import argparse
import asyncio
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RUN_NAME = "yolo26n-crumpled-paper"
EXPECTED_SPLITS = {"train": 10_999, "val": 1_235, "test": 1_231}


def split_count(spec, extensions):
    paths = [spec] if isinstance(spec, str) else spec
    files = set()
    for entry in paths:
        path = Path(entry)
        if path.is_dir():
            files.update(
                image.resolve()
                for image in path.rglob("*")
                if image.is_file() and image.suffix.lower()[1:] in extensions
            )
        elif path.is_file():
            for line in path.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    image = (path.parent / line.strip()).resolve()
                    if not image.is_file() or image.suffix.lower()[1:] not in extensions:
                        raise ValueError(f"Missing or invalid image listed in {path}: {image}")
                    files.add(image)
        else:
            raise FileNotFoundError(path)
    return len(files)


def run_training(source, weights, output_dir):
    import torch
    from ultralytics import YOLO
    from ultralytics.data.converter import convert_ndjson_to_yolo
    from ultralytics.data.utils import IMG_FORMATS, check_det_dataset

    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable in the training environment")

    run = output_dir / RUN_NAME
    if run.exists():
        raise FileExistsError(f"Run already exists at {run}. Use a new --output-dir for a new run.")

    if source.suffix.lower() == ".ndjson":
        source = asyncio.run(convert_ndjson_to_yolo(source, output_path=output_dir / "datasets"))
    data = check_det_dataset(str(source), autodownload=False)
    if any(not data.get(split) for split in EXPECTED_SPLITS):
        raise ValueError("The dataset must define train, val, and test splits")
    names = data["names"]
    counts = {split: split_count(data[split], IMG_FORMATS) for split in EXPECTED_SPLITS}
    print(f"Classes: {names}\nImage counts: {counts}", flush=True)
    has_paper = any(
        name.lower().replace("-", " ").replace("_", " ").strip() in {"paper", "crumpled paper"}
        for name in names.values()
    )
    if counts != EXPECTED_SPLITS or len(names) != 5 or not has_paper:
        raise ValueError("The dataset does not match the published splits and classes")

    model = YOLO(str(weights), task="detect")
    model.train(
        data=str(source), device=0, imgsz=640, epochs=100, patience=20,
        batch=16, workers=2, seed=42, cache=False, amp=True,
        project=str(output_dir), name=RUN_NAME, exist_ok=False,
        save=True, save_period=10, plots=True,
    )
    best = model.trainer.best
    metrics = YOLO(str(best), task="detect").val(
        data=str(source), split="test", device=0, imgsz=640, batch=16, workers=2,
        project=str(output_dir), name=f"{RUN_NAME}-test", plots=True,
    )
    print(f"Best checkpoint: {best}\nHeld-out test metrics: {metrics.results_dict}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path, help="Ultralytics NDJSON or YOLO dataset YAML")
    parser.add_argument("--weights", type=Path, required=True, help="Path to official yolo26n.pt")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "runs", help="Training output directory")
    args = parser.parse_args()
    source = args.data.resolve()
    weights = args.weights.resolve()
    if not source.is_file() or source.suffix.lower() not in {".ndjson", ".yaml", ".yml"}:
        parser.error("data must be an existing NDJSON or YOLO YAML file")
    if not weights.is_file() or weights.suffix.lower() != ".pt":
        parser.error("--weights must point to an existing YOLO26n .pt file")

    from filelock import FileLock, Timeout

    output_dir = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("YOLO_CONFIG_DIR", str(output_dir / "config"))
    os.environ.setdefault("WANDB_MODE", "disabled")
    os.environ.setdefault("MPLBACKEND", "Agg")
    try:
        with FileLock(output_dir / f".{RUN_NAME}.lock", timeout=0):
            run_training(source, weights, output_dir)
    except Timeout as exc:
        if Path(exc.lock_file) != output_dir / f".{RUN_NAME}.lock":
            raise
        parser.exit(1, f"Training is already active in {output_dir}\n")


if __name__ == "__main__":
    main()
