from pathlib import Path
import numpy as np
from PIL import Image

IMG_SIZE = 480          # Must match your ONNX input height and width (e.g., 640 or 480)
MAX_SAMPLES = 100       # 50-100 representative images is typically plenty for quantization
IMAGE_DIRS = [
    Path("custom_data/images/val"),
    Path("custom_data/images/train"),
]
OUTPUT_NPY = Path("byom_calibration.npy")

images = []
for img_dir in IMAGE_DIRS:
    if not img_dir.exists():
        continue
    for p in sorted(img_dir.iterdir()):
        if p.suffix.lower() not in {".jpg", ".jpeg", ".png", ".bmp", ".webp"}:
            continue
        with Image.open(p) as im:
            rgb = im.convert("RGB").resize((IMG_SIZE, IMG_SIZE), Image.Resampling.BILINEAR)
        arr = np.asarray(rgb, dtype=np.float32) / 255.0   # Shape: (H, W, 3), range [0.0, 1.0]
        chw = np.transpose(arr, (2, 0, 1))                 # Shape: (3, H, W)
        images.append(chw)
        if len(images) >= MAX_SAMPLES:
            break
    if len(images) >= MAX_SAMPLES:
        break

if not images:
    raise RuntimeError("No images found in IMAGE_DIRS. Check your folder paths.")

dataset = np.stack(images, axis=0).astype(np.float32)     # Shape: (N, 3, H, W)
np.save(OUTPUT_NPY, dataset)
print(f"Saved {OUTPUT_NPY}: shape={dataset.shape}, dtype={dataset.dtype}, min={dataset.min():.3f}, max={dataset.max():.3f}")
