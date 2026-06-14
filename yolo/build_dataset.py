"""
YOLO 数据集构建脚本
1. JSON(LabelMe) → YOLO txt
2. 7:2:1 分割 train/val/test
3. 数据增强 (flip, rotate, brightness, noise, shift)
4. 生成 data.yaml
"""
import json
import os
import shutil
import random
import math
from pathlib import Path
from PIL import Image, ImageEnhance, ImageFilter
import numpy as np

# ─── 配置 ─────────────────────────────────────────────
BASE      = Path(r"C:\Users\超级fufu大王\Desktop\rzks\yolo\dataset")
SRC_PICS  = BASE / "train" / "pics"
OUT_ROOT  = BASE / "yolo_dataset"

CLASSES   = ["er"]                  # 类别列表
SPLIT     = (0.7, 0.2, 0.1)        # train:val:test

# 增强参数：每张原始图生成多少变体
AUG_MAP = {
    "flip":     True,   # 水平翻转
    "rotate":   [-10, 10],  # 旋转角度范围
    "bright":   [0.6, 1.4],  # 亮度调整
    "noise":    True,   # 高斯噪声
    "shift":    0.05,   # 平移比例
    "sat":      [0.7, 1.3],  # 饱和度
}

random.seed(42)   # 固定种子保证可复现
os.makedirs(OUT_ROOT, exist_ok=True)


# ─── 工具函数 ─────────────────────────────────────────

def json_to_bbox(json_path):
    """从 LabelMe JSON 提取边界框 (YOLO 归一化格式)"""
    with open(json_path, 'r', encoding='utf-8') as f:
        data = json.load(f)
    
    img_w = data.get("imageWidth")
    img_h = data.get("imageHeight")
    
    # 也尝试从图像文件获取尺寸
    img_file = Path(str(json_path).replace(".json", ".jpg"))
    if img_file.exists():
        with Image.open(img_file) as im:
            img_w, img_h = im.size
    
    lines = []
    for shape in data.get("shapes", []):
        label = shape["label"]
        if label not in CLASSES:
            continue
        cls_id = CLASSES.index(label)
        pts = shape["points"]
        
        if not pts:
            continue
        
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x_min, x_max = min(xs), max(xs)
        y_min, y_max = min(ys), max(ys)
        
        # YOLO 格式: cls cx cy w h (归一化)
        cx = ((x_min + x_max) / 2) / img_w
        cy = ((y_min + y_max) / 2) / img_h
        w  = (x_max - x_min) / img_w
        h  = (y_max - y_min) / img_h
        
        # 防止越界
        cx, cy, w, h = max(0, cx), max(0, cy), min(1, w), min(1, h)
        if w > 0 and h > 0:
            lines.append(f"{cls_id} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}")
    
    return lines


def yolo_bbox_to_abs(cx, cy, w, h, img_w, img_h):
    """YOLO 归一化 → 像素绝对坐标"""
    x1 = (cx - w / 2) * img_w
    y1 = (cy - h / 2) * img_h
    x2 = (cx + w / 2) * img_w
    y2 = (cy + h / 2) * img_h
    return x1, y1, x2, y2


def bbox_abs_to_yolo(x1, y1, x2, y2, img_w, img_h):
    """像素绝对坐标 → YOLO 归一化"""
    cx = ((x1 + x2) / 2) / img_w
    cy = ((y1 + y2) / 2) / img_h
    w  = (x2 - x1) / img_w
    h  = (y2 - y1) / img_h
    return max(0, cx), max(0, cy), min(1, w), min(1, h)


def clamp_bbox(x1, y1, x2, y2, w, h):
    """将边界框限制在图像范围内"""
    return max(0, x1), max(0, y1), min(w, x2), min(h, y2)


# ─── 数据增强 ─────────────────────────────────────────

def augment_flip(img, labels):
    """水平翻转"""
    img_f = img.transpose(Image.FLIP_LEFT_RIGHT)
    new_labels = []
    for l in labels:
        cls_id, cx, cy, w, h = l
        new_labels.append((cls_id, 1.0 - cx, cy, w, h))
    return img_f, new_labels, "flip"


def augment_rotate(img, labels, angle):
    """旋转 + 调整边界框"""
    img_w, img_h = img.size
    rad = math.radians(angle)
    cos_a, sin_a = math.cos(rad), math.sin(rad)

    img_r = img.rotate(angle, expand=True, fillcolor=(0, 0, 0))
    nw, nh = img_r.size

    new_labels = []
    for l in labels:
        cls_id, cx, cy, w, h = l
        # 转到绝对坐标
        x1, y1, x2, y2 = yolo_bbox_to_abs(cx, cy, w, h, img_w, img_h)

        # 四角坐标
        corners = [(x1, y1), (x2, y1), (x1, y2), (x2, y2)]
        rc = []
        cx0, cy0 = img_w / 2, img_h / 2
        for x, y in corners:
            rx = cos_a * (x - cx0) - sin_a * (y - cy0) + nw / 2
            ry = sin_a * (x - cx0) + cos_a * (y - cy0) + nh / 2
            rc.append((rx, ry))

        xs = [p[0] for p in rc]
        ys = [p[1] for p in rc]
        nx1, ny1, nx2, ny2 = clamp_bbox(min(xs), min(ys), max(xs), max(ys), nw, nh)

        if nx2 - nx1 > 2 and ny2 - ny1 > 2:
            ncx, ncy, nw_, nh_ = bbox_abs_to_yolo(nx1, ny1, nx2, ny2, nw, nh)
            new_labels.append((cls_id, ncx, ncy, nw_, nh_))

    return img_r, new_labels, f"rotate{angle:.0f}"


def augment_brightness(img, labels, factor):
    """亮度调整"""
    enhancer = ImageEnhance.Brightness(img)
    img_b = enhancer.enhance(factor)
    return img_b, labels, f"bright{factor:.1f}"


def augment_noise(img, labels):
    """高斯噪声"""
    arr = np.array(img).astype(np.float32)
    noise = np.random.normal(0, 15, arr.shape).astype(np.float32)
    arr = np.clip(arr + noise, 0, 255).astype(np.uint8)
    img_n = Image.fromarray(arr)
    return img_n, labels, "noise"


def augment_shift(img, labels, ratio):
    """随机平移"""
    img_w, img_h = img.size
    dx = int(img_w * ratio * random.uniform(-1, 1))
    dy = int(img_h * ratio * random.uniform(-1, 1))

    img_s = Image.new("RGB", (img_w, img_h), (0, 0, 0))
    img_s.paste(img, (dx, dy))

    new_labels = []
    for l in labels:
        cls_id, cx, cy, w, h = l
        nx1, ny1, nx2, ny2 = yolo_bbox_to_abs(cx, cy, w, h, img_w, img_h)
        nx1 += dx; nx2 += dx
        ny1 += dy; ny2 += dy
        nx1, ny1, nx2, ny2 = clamp_bbox(nx1, ny1, nx2, ny2, img_w, img_h)
        if nx2 - nx1 > 2 and ny2 - ny1 > 2:
            ncx, ncy, nw_, nh_ = bbox_abs_to_yolo(nx1, ny1, nx2, ny2, img_w, img_h)
            new_labels.append((cls_id, ncx, ncy, nw_, nh_))

    return img_s, new_labels, "shift"


def augment_saturation(img, labels, factor):
    """饱和度调整"""
    enhancer = ImageEnhance.Color(img)
    img_sat = enhancer.enhance(factor)
    return img_sat, labels, f"sat{factor:.1f}"


# ─── 主流程 ─────────────────────────────────────────

def load_all_data():
    """加载所有 JSON 标注, 返回 (image_stems, labels_list)"""
    stems = []
    all_labels = []
    for jf in sorted(SRC_PICS.glob("*.json")):
        stem = jf.stem  # "1"
        if not (SRC_PICS / f"{stem}.jpg").exists():
            continue
        bboxes = json_to_bbox(jf)
        if not bboxes:
            continue
        stems.append(stem)
        parsed = []
        for line in bboxes:
            parts = line.split()
            parsed.append((int(parts[0]), float(parts[1]), float(parts[2]),
                          float(parts[3]), float(parts[4])))
        all_labels.append(parsed)
    return stems, all_labels


def split_data(stems, labels):
    """7:2:1 分割"""
    n = len(stems)
    indices = list(range(n))
    random.shuffle(indices)

    n_train = int(n * SPLIT[0])
    n_val   = int(n * SPLIT[1])

    train_idx = sorted(indices[:n_train])
    val_idx   = sorted(indices[n_train:n_train + n_val])
    test_idx  = sorted(indices[n_train + n_val:])

    return (
        [(stems[i], labels[i]) for i in train_idx],
        [(stems[i], labels[i]) for i in val_idx],
        [(stems[i], labels[i]) for i in test_idx],
    )


def save_split(split_data, split_name):
    """保存分割数据（不增强的原始文件）"""
    img_dir = OUT_ROOT / split_name / "images"
    lbl_dir = OUT_ROOT / split_name / "labels"
    os.makedirs(img_dir, exist_ok=True)
    os.makedirs(lbl_dir, exist_ok=True)

    for stem, labels in split_data:
        src_img = SRC_PICS / f"{stem}.jpg"
        dst_img = img_dir / f"{stem}.jpg"
        shutil.copy2(src_img, dst_img)

        dst_lbl = lbl_dir / f"{stem}.txt"
        with open(dst_lbl, 'w') as f:
            for cls_id, cx, cy, w, h in labels:
                f.write(f"{cls_id} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n")

    print(f"  [{split_name}] {len(split_data)} 张原始图像")


def augment_train_data(train_data):
    """对训练集做数据增强"""
    img_dir = OUT_ROOT / "train" / "images"
    lbl_dir = OUT_ROOT / "train" / "labels"

    aug_count = 0
    for stem, labels in train_data:
        src_img_path = SRC_PICS / f"{stem}.jpg"
        img = Image.open(src_img_path).convert("RGB")

        aug_funcs = []

        if AUG_MAP["flip"]:
            aug_funcs.append(lambda im, lb: augment_flip(im, lb))

        if AUG_MAP["rotate"]:
            r_min, r_max = AUG_MAP["rotate"]
            angle = random.uniform(r_min, r_max)
            aug_funcs.append(lambda im, lb, a=angle: augment_rotate(im, lb, a))

        if AUG_MAP["bright"]:
            b_min, b_max = AUG_MAP["bright"]
            factor = random.uniform(b_min, b_max)
            aug_funcs.append(lambda im, lb, f=factor: augment_brightness(im, lb, f))

        if AUG_MAP["noise"]:
            aug_funcs.append(lambda im, lb: augment_noise(im, lb))

        if AUG_MAP.get("shift"):
            ratio = AUG_MAP["shift"]
            aug_funcs.append(lambda im, lb, r=ratio: augment_shift(im, lb, r))

        if AUG_MAP["sat"]:
            s_min, s_max = AUG_MAP["sat"]
            factor = random.uniform(s_min, s_max)
            aug_funcs.append(lambda im, lb, f=factor: augment_saturation(im, lb, f))

        for aug_fn in aug_funcs:
            try:
                aug_img, aug_labels, suffix = aug_fn(img, labels)
                if not aug_labels:
                    continue

                name = f"{stem}_{suffix}"
                aug_img.save(img_dir / f"{name}.jpg")
                with open(lbl_dir / f"{name}.txt", 'w') as f:
                    for cls_id, cx, cy, w, h in aug_labels:
                        f.write(f"{cls_id} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n")
                aug_count += 1
            except Exception as e:
                pass

    return aug_count


def create_yaml():
    """生成 data.yaml"""
    yaml_path = OUT_ROOT / "data.yaml"

    train_imgs = OUT_ROOT / "train" / "images"
    val_imgs   = OUT_ROOT / "val" / "images"
    test_imgs  = OUT_ROOT / "test" / "images"

    content = f"""# YOLO Dataset Config
# 自动生成 - {__import__('datetime').datetime.now().strftime('%Y-%m-%d %H:%M:%S')}

path: {OUT_ROOT.as_posix()}
train: train/images
val: val/images
test: test/images

nc: {len(CLASSES)}
names:
"""
    for i, cls in enumerate(CLASSES):
        content += f"  {i}: {cls}\n"

    with open(yaml_path, 'w', encoding='utf-8') as f:
        f.write(content)
    print(f"\n  [✓] data.yaml 已生成: {yaml_path}")
    return yaml_path


# ─── 运行 ──────────────────────────────────────────

print("=" * 55)
print("  YOLO 数据集构建")
print("=" * 55)

# 1. 加载
print("\n[1] 加载 JSON 标注...")
stems, labels = load_all_data()
print(f"    共 {len(stems)} 个有效样本")

# 2. 分割
print("\n[2] 7:2:1 分割...")
train, val, test = split_data(stems, labels)
print(f"    训练集: {len(train)}, 验证集: {len(val)}, 测试集: {len(test)}")

# 3. 保存原始文件
print("\n[3] 保存原始文件...")
save_split(train, "train")
save_split(val, "val")
save_split(test, "test")

# 4. 数据增强
print("\n[4] 数据增强 (训练集)...")
aug_count = augment_train_data(train)
print(f"    新增 {aug_count} 张增强图像")

# 5. 计数
train_total = len(list((OUT_ROOT / "train" / "images").glob("*.jpg")))
val_total   = len(list((OUT_ROOT / "val"   / "images").glob("*.jpg")))
test_total  = len(list((OUT_ROOT / "test"  / "images").glob("*.jpg")))

print("\n" + "=" * 55)
print("  数据集统计")
print("=" * 55)
print(f"  训练集: {train_total} 张")
print(f"  验证集: {val_total} 张")
print(f"  测试集: {test_total} 张")
print(f"  总计:   {train_total + val_total + test_total} 张")
print(f"  类别数: {len(CLASSES)} ({', '.join(CLASSES)})")

# 6. data.yaml
create_yaml()

print("\n  [✓] 数据集构建完成!")
