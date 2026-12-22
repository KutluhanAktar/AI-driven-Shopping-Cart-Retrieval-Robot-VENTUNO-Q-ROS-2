import json
import shutil
from pathlib import Path
from PIL import Image
import yaml
from ultralytics.utils.checks import check_yaml

# ==============================================================================
# 1. CONFIGURATION — Edit these paths and class names to match your setup
# ==============================================================================
EI_EXPORT_DIR = Path("ei_export")          # Folder containing 'training' and 'testing'
OUTPUT_DATASET_DIR = Path("custom_data")   # Output folder for YOLO images & labels

# Custom classes starting at index 80 in coco_expanded.yaml:
#   80: full_cart
#   81: empty_cart
CUSTOM_CLASSES = [
    "full_cart",
    "empty_cart",
]
# ==============================================================================


def build_class_map(custom_classes: list[str]) -> dict[str, int]:
    """Builds a unified label -> ID map: COCO (0-79) + custom classes (80+)."""
    coco_yaml_path = check_yaml("coco.yaml")
    with open(coco_yaml_path, "r", encoding="utf-8") as f:
        coco_names = yaml.safe_load(f)["names"]  # {0: 'person', ..., 79: 'toothbrush'}

    name_to_id = {name: int(idx) for idx, name in coco_names.items()}

    for offset, cls_name in enumerate(custom_classes):
        if cls_name in name_to_id:
            print(f"[INFO] '{cls_name}' is already a COCO class (ID {name_to_id[cls_name]}), keeping COCO ID.")
        else:
            name_to_id[cls_name] = 80 + offset

    return name_to_id


def convert_split(ei_split_dir: Path, out_images_dir: Path, out_labels_dir: Path, name_to_id: dict[str, int]) -> None:
    """Converts one Edge Impulse split ('training' or 'testing') into YOLO format."""
    labels_json = ei_split_dir / "bounding_boxes.labels"
    if not labels_json.exists():
        print(f"[WARN] Skipping {ei_split_dir} — 'bounding_boxes.labels' not found.")
        return

    out_images_dir.mkdir(parents=True, exist_ok=True)
    out_labels_dir.mkdir(parents=True, exist_ok=True)

    with open(labels_json, "r", encoding="utf-8") as f:
        data = json.load(f)

    # Edge Impulse format: {"version": 1, "type": "bounding-box-labels", "boundingBoxes": {fname: [boxes...]}}
    bboxes_by_file = data.get("boundingBoxes", {})
    converted_count = 0
    box_count = 0

    for fname, boxes in bboxes_by_file.items():
        img_path = ei_split_dir / fname
        if not img_path.exists():
            # Fallback if filename is nested in a subfolder
            matches = list(ei_split_dir.rglob(Path(fname).name))
            if matches:
                img_path = matches[0]
            else:
                print(f"[WARN] Missing image file for key '{fname}' in {ei_split_dir}")
                continue

        with Image.open(img_path) as img:
            w_img, h_img = img.size

        yolo_lines = []
        for box in boxes:
            label = box["label"]
            if label not in name_to_id:
                raise ValueError(
                    f"Unknown label '{label}' in {fname}. "
                    f"Add it to CUSTOM_CLASSES in this script and to coco_expanded.yaml."
                )

            cid = name_to_id[label]

            # Convert pixel (top-left x, y, width, height) -> normalized (x_center, y_center, width, height)
            x_center = (box["x"] + box["width"] / 2.0) / w_img
            y_center = (box["y"] + box["height"] / 2.0) / h_img
            w_norm = box["width"] / w_img
            h_norm = box["height"] / h_img

            # Clamp to [0.0, 1.0]
            x_center = min(max(x_center, 0.0), 1.0)
            y_center = min(max(y_center, 0.0), 1.0)
            w_norm = min(max(w_norm, 0.0), 1.0)
            h_norm = min(max(h_norm, 0.0), 1.0)

            yolo_lines.append(f"{cid} {x_center:.6f} {y_center:.6f} {w_norm:.6f} {h_norm:.6f}")
            box_count += 1

        dest_img = out_images_dir / img_path.name
        dest_txt = out_labels_dir / f"{img_path.stem}.txt"

        shutil.copy2(img_path, dest_img)
        dest_txt.write_text("\n".join(yolo_lines), encoding="utf-8")
        converted_count += 1

    print(f"[OK] {ei_split_dir.name}: {converted_count} images, {box_count} bounding boxes -> {out_labels_dir}")


def main() -> None:
    name_to_id = build_class_map(CUSTOM_CLASSES)
    print(f"[INFO] Loaded {len(name_to_id)} total classes (COCO 0-79 + {len(CUSTOM_CLASSES)} custom).")

    convert_split(
        ei_split_dir=EI_EXPORT_DIR / "training",
        out_images_dir=OUTPUT_DATASET_DIR / "images" / "train",
        out_labels_dir=OUTPUT_DATASET_DIR / "labels" / "train",
        name_to_id=name_to_id,
    )
    convert_split(
        ei_split_dir=EI_EXPORT_DIR / "testing",
        out_images_dir=OUTPUT_DATASET_DIR / "images" / "val",
        out_labels_dir=OUTPUT_DATASET_DIR / "labels" / "val",
        name_to_id=name_to_id,
    )


if __name__ == "__main__":
    main()

