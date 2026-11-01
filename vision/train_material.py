"""在开发电脑用独立采集批次训练小型物料网络并导出ONNX；不下载模型或数据，训练完成不代表实地精度已验证。"""

import argparse
import hashlib
import json
import random
from pathlib import Path
import re
import numpy as np


def main():
    import torch
    from torch import nn
    from torchvision import datasets, transforms
    from torch.utils.data import DataLoader

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=Path("material_model"))
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--batch-size", type=int, default=16)
    args = parser.parse_args()
    if args.epochs < 1 or args.batch_size < 1:
        parser.error("epochs and batch-size must be positive")
    random.seed(2026)
    np.random.seed(2026)
    torch.manual_seed(2026)
    common = [transforms.Resize((128, 128)), transforms.ToTensor()]
    train = datasets.ImageFolder(
        args.data / "train",
        transforms.Compose(
            [
                transforms.Resize((128, 128)),
                transforms.RandomRotation(10),
                transforms.ColorJitter(brightness=0.2, contrast=0.2, saturation=0.3),
                transforms.ToTensor(),
            ]
        ),
    )
    val = datasets.ImageFolder(args.data / "val", transforms.Compose(common))
    test = datasets.ImageFolder(args.data / "test", transforms.Compose(common))
    if (
        train.classes != val.classes
        or train.classes != test.classes
        or len(train.classes) < 2
    ):
        parser.error("train/val/test must contain the same classes")
    if "UNKNOWN" not in train.classes:
        parser.error("Include an UNKNOWN class with backgrounds and non-target objects")
    if any(not re.fullmatch("[A-Z0-9_]{1,15}", label) for label in train.classes):
        parser.error("Class names must be UART-safe ASCII labels")
    hashes = set()
    for split, dataset, minimum in [
        ("train", train, 20),
        ("val", val, 5),
        ("test", test, 5),
    ]:
        for label in range(len(train.classes)):
            if dataset.targets.count(label) < minimum:
                parser.error("{} needs at least {} images/class".format(split, minimum))
        current = {
            hashlib.sha256(Path(p).read_bytes()).digest() for p, _ in dataset.samples
        }
        if hashes & current:
            parser.error(
                "Identical images occur across splits; capture separate sessions"
            )
        hashes |= current
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    model = nn.Sequential(
        nn.Conv2d(3, 16, 3, padding=1),
        nn.ReLU(),
        nn.MaxPool2d(2),
        nn.Conv2d(16, 32, 3, padding=1),
        nn.ReLU(),
        nn.MaxPool2d(2),
        nn.Conv2d(32, 64, 3, padding=1),
        nn.ReLU(),
        nn.AdaptiveAvgPool2d((4, 4)),
        nn.Flatten(),
        nn.Linear(1024, 128),
        nn.ReLU(),
        nn.Dropout(0.25),
        nn.Linear(128, len(train.classes)),
    ).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=0.001)
    loss_fn = nn.CrossEntropyLoss()
    args.output.mkdir(parents=True, exist_ok=True)
    best = -1
    best_state = None

    def evaluate(dataset):
        confusion = np.zeros((len(train.classes), len(train.classes)), dtype=int)
        model.eval()
        with torch.no_grad():
            for x, y in DataLoader(dataset, batch_size=args.batch_size):
                predictions = model(x.to(device)).argmax(1).cpu().numpy()
                for truth, prediction in zip(y.numpy(), predictions):
                    confusion[truth, prediction] += 1
        return float(np.trace(confusion) / confusion.sum()), confusion.tolist()

    for epoch in range(args.epochs):
        model.train()
        for x, y in DataLoader(train, batch_size=args.batch_size, shuffle=True):
            optimizer.zero_grad()
            loss = loss_fn(model(x.to(device)), y.to(device))
            loss.backward()
            optimizer.step()
        accuracy, _ = evaluate(val)
        print(
            "epoch={} validation_accuracy={:.4f}".format(epoch + 1, accuracy),
            flush=True,
        )
        if accuracy > best:
            best = accuracy
            best_state = {
                k: v.detach().cpu().clone() for k, v in model.state_dict().items()
            }
    model.load_state_dict(best_state)
    test_accuracy, confusion = evaluate(test)
    model.cpu().eval()
    torch.save(best_state, args.output / "weights.pt")
    example = torch.zeros(1, 3, 128, 128)
    torch.onnx.export(
        model,
        example,
        str(args.output / "material.onnx"),
        opset_version=12,
        input_names=["image"],
        output_names=["logits"],
        dynamo=False,
    )
    config = {
        "model": "material.onnx",
        "labels": train.classes,
        "size": [128, 128],
        "rgb": True,
        "scale": 1 / 255,
        "mean": [0, 0, 0],
        "std": [1, 1, 1],
        "output": "logits",
        "threshold": 0.85,
        "margin": 0.2,
    }
    (args.output / "config.json").write_text(
        json.dumps(config, indent=2), encoding="utf-8"
    )
    # 通过Jetson部署时同一OpenCV推理引擎验证模型导出。
    import cv2

    net = cv2.dnn.readNetFromONNX(str(args.output / "material.onnx"))
    sample, _ = test[0]
    net.setInput(sample.unsqueeze(0).numpy())
    actual = net.forward()
    with torch.no_grad():
        expected = model(sample.unsqueeze(0)).numpy()
    np.testing.assert_allclose(actual, expected, rtol=1e-3, atol=1e-4)
    report = {
        "labels": train.classes,
        "best_validation_accuracy": best,
        "test_accuracy": test_accuracy,
        "test_confusion_rows_true_cols_predicted": confusion,
        "opencv_export_verified": True,
        "field_validated": False,
        "note": "Confidence thresholds are initial values; validate rejection and field performance.",
    }
    (args.output / "metrics.json").write_text(
        json.dumps(report, indent=2), encoding="utf-8"
    )
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
