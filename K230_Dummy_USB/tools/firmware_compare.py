"""逐函数对比自编主控固件（ELF）与机械臂实际刷的二进制（.bin）。

用途：确认“基线版”主控固件与 DummyShare/Core-STM32F4-fw_inverse3_v3.bin 行为一致。
做法：取 ELF 里每个函数的指令序列，把与地址有关的部分（跳转目标、PC 相对取数的偏移）
抹掉后，在原版 .bin 的线性反汇编里找同样的序列；同时比较函数引用的字面量池里的
非地址常量（浮点数、整数）。只读文件，不连接任何硬件。

依赖：capstone（pip install capstone）、工具链里的 arm-none-eabi-nm。

示例：
    python tools/firmware_compare.py build/Core-STM32F4-fw.elf original.bin \
        --nm .../arm-none-eabi-nm.exe --filter Robot/ --filter UserApp/
"""

import argparse
import re
import struct
import subprocess
import sys

import capstone


FLASH_BASE = 0x08000000
_PC_LOAD = re.compile(r"\[pc, #(-?0x[0-9a-f]+|-?\d+)\]")
_BRANCH = ("b", "bl", "blx", "cbz", "cbnz", "bx")


def _is_branch(mnemonic):
    base = mnemonic.split(".")[0]
    return base in _BRANCH or (base.startswith("b") and len(base) <= 4
                               and base not in ("bic", "bics", "bfi", "bfc"))


def _disassembler():
    md = capstone.Cs(capstone.CS_ARCH_ARM,
                     capstone.CS_MODE_THUMB | capstone.CS_MODE_MCLASS)
    md.skipdata = True
    return md


def _literal(data, address, op_str):
    """PC 相对取数指向的 32 位字面量；取不到返回 None。"""
    match = _PC_LOAD.search(op_str)
    if not match:
        return None
    offset = ((address + 4) & ~3) + int(match.group(1), 0) - FLASH_BASE
    if 0 <= offset <= len(data) - 4:
        return struct.unpack_from("<I", data, offset)[0]
    return None


def _token(data, insn):
    """抹掉地址相关部分后的指令记号，以及非地址字面量。"""
    mnemonic, op_str = insn.mnemonic, insn.op_str
    literal = _literal(data, insn.address, op_str)
    if literal is not None:
        op_str = _PC_LOAD.sub("[pc, #LIT]", op_str)
        is_address = 0x08000000 <= literal < 0x08100000 or \
            0x10000000 <= literal < 0x10010000 or \
            0x20000000 <= literal < 0x20020000 or             0x40000000 <= literal < 0x60000000 or             0xE0000000 <= literal < 0xE0100000
        if is_address:
            literal = None
    elif _is_branch(mnemonic) and "#" in op_str:
        op_str = re.sub(r"#0x[0-9a-f]+", "#TGT", op_str)
    elif mnemonic.startswith("adr"):
        op_str = re.sub(r"#0x[0-9a-f]+", "#OFF", op_str)
    return "%s %s" % (mnemonic, op_str), literal


def _tokens(data, start, end):
    """[start, end) 的指令记号；跳过本段代码引用到的字面量池（池里多是地址，两版必然不同）。"""
    insns = list(_disassembler().disasm(data[start:end], FLASH_BASE + start))
    pool = set()
    for insn in insns:
        match = _PC_LOAD.search(insn.op_str)
        if match:
            word = ((insn.address + 4) & ~3) + int(match.group(1), 0)
            width = 8 if insn.mnemonic.startswith(("ldrd", "vldr.64")) or                 re.search(r"d\d+", insn.op_str) else 4
            pool.update(range(word, word + width))
    result = []
    for insn in insns:
        if any(a in pool for a in range(insn.address, insn.address + insn.size)):
            continue
        token, literal = _token(data, insn)
        result.append((insn.address - FLASH_BASE, token, literal))
    return result


def _functions(elf_path, nm):
    out = subprocess.run([nm, "-S", "-l", "--size-sort", "-C", elf_path],
                         check=True, capture_output=True, text=True).stdout
    functions = []
    for line in out.splitlines():
        parts = line.split(None, 3)
        if len(parts) < 4 or parts[2].lower() != "t":
            continue
        address, size = int(parts[0], 16), int(parts[1], 16)
        name_and_file = parts[3]
        name, _, location = name_and_file.partition("\t")
        functions.append((address & ~1, size, name.strip(), location.strip()))
    return functions


def _elf_bin(elf_path, objcopy):
    bin_path = elf_path + ".cmp.bin"
    subprocess.run([objcopy, "-O", "binary", elf_path, bin_path], check=True)
    with open(bin_path, "rb") as handle:
        return handle.read()


def _anchor(built, tokens):
    """函数开头一段与地址无关的原始字节，用来在原版里找候选起点。"""
    start = tokens[0][0]
    length = 0
    for (address, token, _), following in zip(tokens, tokens[1:]):
        if "#LIT" in token or "#TGT" in token or "#OFF" in token:
            break
        length = following[0] - start
        if length >= 8:
            break
    if length < 2:
        return None
    return built[start:start + length]


def _match(original, built, tokens, size, fallback_index, fallback_tokens):
    wanted = [t[1] for t in tokens]
    anchor = _anchor(built, tokens)
    if anchor is not None:
        position = original.find(anchor)
        while position != -1:
            if position % 2 == 0:
                candidate = _tokens(original, position,
                                    min(len(original), position + size + 64))
                if [t[1] for t in candidate[:len(wanted)]] == wanted:
                    return candidate[:len(wanted)]
            position = original.find(anchor, position + 1)
    key = tuple(wanted[:4])
    for position in fallback_index.get(key, ()):
        candidate = fallback_tokens[position:position + len(wanted)]
        if [t[1] for t in candidate] == wanted:
            return candidate
    return None


def compare(elf_path, original_path, nm, objcopy, filters, show):
    built = _elf_bin(elf_path, objcopy)
    with open(original_path, "rb") as handle:
        original = handle.read()
    original_tokens = _tokens(original, 0x188, len(original))
    index = {}
    for position in range(len(original_tokens) - 3):
        key = tuple(t[1] for t in original_tokens[position:position + 4])
        index.setdefault(key, []).append(position)

    summary = {"same": 0, "literal_diff": 0, "missing": 0}
    for address, size, name, location in sorted(_functions(elf_path, nm)):
        if filters and not any(f in location for f in filters):
            continue
        start = address - FLASH_BASE
        tokens = _tokens(built, start, start + size)
        if len(tokens) < 4:
            continue
        found = _match(original, built, tokens, size, index, original_tokens)
        short = location.rsplit("/", 2)[-2:] if location else ["?"]
        label = "%s  (%s)" % (name, "/".join(short))
        if found is None:
            summary["missing"] += 1
            print("未找到  " + label)
            continue
        diffs = [(mine[2], theirs[2]) for mine, theirs in zip(tokens, found)
                 if mine[2] != theirs[2]]
        if diffs:
            summary["literal_diff"] += 1
            pretty = ", ".join("%s→%s" % (_fmt(a), _fmt(b)) for a, b in diffs[:6])
            print("常量不同 %s @%x：本版→原版 %s" % (label, found[0][0], pretty))
        else:
            summary["same"] += 1
            if show:
                print("一致    %s @%x" % (label, found[0][0]))
    print("合计：一致 %(same)d，常量不同 %(literal_diff)d，未找到 %(missing)d" % summary)
    return summary


def _fmt(value):
    if value is None:
        return "地址"
    as_float = struct.unpack("<f", struct.pack("<I", value))[0]
    if 1e-4 < abs(as_float) < 1e6:
        return "%g" % as_float
    return "0x%x" % value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("elf")
    parser.add_argument("original")
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    parser.add_argument("--objcopy", default="arm-none-eabi-objcopy")
    parser.add_argument("--filter", action="append", default=[],
                        help="只比较源文件路径含此字符串的函数，可多次给出")
    parser.add_argument("--show-same", action="store_true")
    args = parser.parse_args(argv)
    summary = compare(args.elf, args.original, args.nm, args.objcopy,
                      args.filter, args.show_same)
    return 0 if summary["missing"] == 0 and summary["literal_diff"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
