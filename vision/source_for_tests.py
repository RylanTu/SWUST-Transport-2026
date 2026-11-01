"""从实际C模块提取完整函数，供仿真测试使用。"""

import re


def read_main(path):
    source = path.read_text(encoding="utf-8")
    return re.sub(r"^static [\w\s*]+\w+\([^;{}]*\);\s*", "", source, flags=re.M)


def c_function(source, name):
    match = re.search(
        r"^[\w *]+\b" + re.escape(name) + r"\([^;{}]*\)\s*\{", source, re.M
    )
    if match is None:
        raise ValueError("Missing function: " + name)
    depth = 1
    index = match.end()
    while depth:
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
        index += 1
    return source[match.start() : index] + "\n"


def read_inline(path, name):
    """读取main.c中的算法分区，供C模拟测试使用。"""
    source = path.read_text(encoding="utf-8")
    return source.split("/* INLINE_BEGIN " + name + " */", 1)[1].split(
        "/* INLINE_END " + name + " */", 1
    )[0]
