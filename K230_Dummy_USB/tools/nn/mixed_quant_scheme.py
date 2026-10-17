#!/usr/bin/env python3
"""为 nncase 生成混合量化方案：选中的张量改用 16 位，其余保持导出时的位宽与校准范围。

    # 1) 先导出一份完整的默认方案（全 u8，带校准范围；校准方法要与第 3 步一致）
    .venv-nncase/Scripts/python.exe tools/nn/compile_kmodel.py --onnx runs/nn/smoke/weights/best.onnx \
        --data datasets/nn_cubes/yolo/smoke --out build/nn/export_noclip --calibrate NoClip --export-scheme --no-eval
    # 2) 把框回归分支（cv2 + DFL + 框后处理）的激活改成 16 位，权重仍 8 位
    MSYS_NO_PATHCONV=1 .venv-nncase/Scripts/python.exe tools/nn/mixed_quant_scheme.py \
        --base build/nn/export_noclip/dump/QuantScheme.json --out build/nn/scheme_noclip_boxact16.json --activations \
        --pattern "^/model\\.22/cv2" --pattern "^/model\\.22/dfl" --pattern "^/model\\.22/(Slice|Sub|Add|Div|Concat|Mul)"
    # 3) 按方案编译并比对（加 --export-scheme 会顺带检查有没有卷积落到 CPU）
    .venv-nncase/Scripts/python.exe tools/nn/compile_kmodel.py ... --calibrate NoClip \
        --quant-scheme build/nn/scheme_noclip_boxact16.json

10-17 在 smoke 模型上的结论（验证集平均 IoU，ONNX 0.938）：
* nncase 2.11 的 K230 后端不支持“16 位激活 × 16 位权重”的卷积：这类卷积会留在 CPU 上做 float32，
  整网 a16w16 是 64 个、框分支激活+权重都 16 位是 7 个，板上实测一帧 7.4 s，不能用。
  KPU 上能用的组合是 a8w8、a16w8、a8w16；所以“检测头权重 16 位”只有配 8 位激活才在 KPU 上，而那样
  IoU 不涨（a8w16 0.889）。
* 精度损失的主因是 Kld 校准裁掉了激活范围：改 NoClip 后纯 int8 就到 0.925；再叠加
  框分支激活 16 位 0.934（3.49 MB），或整网 a16w8 0.937（3.64 MB），都全部在 KPU 上。
默认只改权重（名字不以 / 开头的项）；--activations 连同匹配的激活一起改。
在 Git Bash 里传以 / 开头的正则要加 MSYS_NO_PATHCONV=1，否则会被改写成 Windows 路径。
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

DTYPES = {"uint8": "u8", "int8": "i8", "int16": "i16"}


def is_weight(name):
    """导出方案里权重是 ONNX 初始值名（model.22.cv2.0.0.conv.weight），激活是节点输出名（/model.22/...）。"""
    return not name.startswith("/") and name.endswith("weight")


def apply(scheme, patterns, dtype="int16", activations=False):
    regexes = [re.compile(p) for p in patterns]
    changed = []
    for entry in scheme["Outputs"]:
        name = entry["Name"]
        if not any(r.search(name) for r in regexes):
            continue
        if is_weight(name) or activations:
            entry["DataType"] = DTYPES[dtype]
            changed.append(name)
    return changed


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--base", required=True, type=Path, help="compile_kmodel.py --export-scheme 导出的 QuantScheme.json")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--pattern", action="append", required=True,
                        help="张量名正则，可重复；如 ^model\\.22\\.cv2\\.（框分支权重）、model\\.22（整个检测头）")
    parser.add_argument("--dtype", default="int16", choices=tuple(DTYPES))
    parser.add_argument("--activations", action="store_true", help="匹配到的激活也改位宽")
    args = parser.parse_args(argv)
    scheme = json.loads(args.base.read_text(encoding="utf-8"))
    changed = apply(scheme, args.pattern, args.dtype, args.activations)
    if not changed:
        raise SystemExit("没有张量匹配 %s" % args.pattern)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(scheme, indent=1), encoding="utf-8")
    print(json.dumps({"out": str(args.out), "changed": len(changed), "of": len(scheme["Outputs"]),
                      "names": changed}, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
