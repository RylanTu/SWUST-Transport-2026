"""Rebuild page0 from a user-created TJC donor; never modify the input HMI.

Requires the inspected MIT usarthmi toolchain supplied via --toolchain.
Keeps the original model; extends Program.s globals and optionally replaces font 0.
No GUI automation, firmware flashing or serial-port access is performed.
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import struct
import sys
from pathlib import Path


def serialize_utf8(page):
    """Override the dependency's GBK-first event writer only for this serialization."""
    from usarthmi import page_format

    original_encoder = page_format._encode_event_token
    try:
        page_format._encode_event_token = lambda text: text.encode(
            "utf-8", errors="strict"
        )
        return page.serialize()
    finally:
        page_format._encode_event_token = original_encoder


def verify_utf8_payload(payload, page):
    """Read raw event chunks strictly; never let the parser guess a legacy encoding."""
    for i, block in enumerate(page.blocks):
        relative, size, _ = struct.unpack_from("<III", payload, 0x38 + i * 12)
        raw_block = payload[0x38 + relative : 0x38 + relative + size]
        cursor = 4 + int.from_bytes(raw_block[:4], "little")
        for _ in block.fields:
            cursor += 4 + int.from_bytes(raw_block[cursor : cursor + 4], "little")
        for expected in block.event_tokens:
            count = int.from_bytes(raw_block[cursor : cursor + 4], "little")
            cursor += 4
            assert (
                raw_block[cursor : cursor + count].decode("utf-8", errors="strict")
                == expected
            )
            cursor += count
        assert raw_block[cursor:] == bytes(4)
        text = block.get_field("txt")
        if text is not None:
            text.value.decode("utf-8", errors="strict")
            assert len(text.value) <= int.from_bytes(
                block.get_field("txt_maxl").value, "little"
            )


GLOBAL_NAMES = (
    "cfgseq cfgkind cfgok runlock cfgprobe ackseq ackzone ackmask acknonce ackstate ackpath"
).split()


def panel_simulator(page):
    """Restricted interpreter of persisted events; not the official TJC compiler."""
    blocks = {b.objname: b for b in page.blocks}

    class Panel:
        def __init__(self):
            self.values = dict.fromkeys(["sys0", "sys1", "sys2"] + GLOBAL_NAMES, 0)
            self.enabled = dict.fromkeys(blocks, True)
            self.visible = dict.fromkeys(blocks, True)
            self.tx = bytearray()
            self.writes = []
            for b in page.blocks:
                for f in b.fields:
                    self.values[f"{b.objname}.{f.name}"] = (
                        f.value.decode("utf-8")
                        if f.name == "txt"
                        else int.from_bytes(f.value, "little")
                    )
            self.event("page0", "codesload-", True)
            self.event("page0", "codesloadend-", True)

        def expr(self, source):
            def walk(n):
                if isinstance(n, ast.Constant) and isinstance(n.value, (int, str)):
                    return n.value
                if isinstance(n, ast.Name):
                    return self.values[n.id]
                if isinstance(n, ast.Attribute):
                    return self.values[f"{n.value.id}.{n.attr}"]
                if isinstance(n, ast.BinOp):
                    a, b = walk(n.left), walk(n.right)
                    if isinstance(n.op, ast.Add):
                        return a + b
                    if isinstance(n.op, ast.Sub):
                        return a - b
                    if isinstance(n.op, ast.Div):
                        return a // b
                    if isinstance(n.op, ast.BitAnd):
                        return a & b
                    if isinstance(n.op, ast.BitXor):
                        return a ^ b
                if (
                    isinstance(n, ast.Compare)
                    and len(n.ops) == 1
                    and isinstance(n.ops[0], ast.Eq)
                ):
                    return walk(n.left) == walk(n.comparators[0])
                if (
                    isinstance(n, ast.Compare)
                    and len(n.ops) == 1
                    and isinstance(n.ops[0], ast.NotEq)
                ):
                    return walk(n.left) != walk(n.comparators[0])
                raise ValueError(source)

            return walk(ast.parse(source, mode="eval").body)

        def run(self, lines):
            pos = 0
            while pos < len(lines):
                line = lines[pos]
                if line.startswith("if("):
                    assert lines[pos + 1] == "{"
                    end, depth = pos + 2, 1
                    while depth:
                        if lines[end] == "{":
                            depth += 1
                        elif lines[end] == "}":
                            depth -= 1
                        end += 1
                    if self.expr(line[3:-1]):
                        self.run(lines[pos + 2 : end - 1])
                    pos = end
                    continue
                if line.startswith("printh "):
                    self.tx.extend(bytes.fromhex(line[7:]))
                elif line.startswith("prints "):
                    expr, length = line[7:].split(",")
                    self.tx.extend(
                        int(self.expr(expr)).to_bytes(4, "little")[: int(length)]
                    )
                elif line.startswith("tsw "):
                    name, value = line[4:].split(",")
                    self.enabled[name] = bool(int(value))
                elif line.startswith("vis "):
                    name, value = line[4:].split(",")
                    self.visible[name] = bool(int(value))
                elif line.startswith("click "):
                    name, value = line[6:].split(",")
                    self.event(name, "codesdown-" if value == "1" else "codesup-", True)
                elif "=" in line:
                    name, value = line.split("=", 1)
                    self.values[name] = self.expr(value)
                    self.writes.append(name)
                else:
                    raise ValueError(line)
                pos += 1

        def event(self, name, prefix="codesup-", programmatic=False):
            if not programmatic and (not self.enabled[name] or not self.visible[name]):
                return
            tokens, pos = blocks[name].event_tokens, 0
            while pos < len(tokens):
                header = tokens[pos]
                count = int(header.rsplit("-", 1)[1])
                if header.startswith(prefix):
                    self.run(tokens[pos + 1 : pos + 1 + count])
                    return
                pos += count + 1

        def reply(self, state, nonce=0, sequence=None, zone=None, mask=None, path=0):
            for key, value in dict(
                ackseq=self.values["cfgseq"] if sequence is None else sequence,
                ackzone=self.values["sys0"] if zone is None else zone,
                ackmask=self.values["sys1"] if mask is None else mask,
                acknonce=nonce,
                ackstate=state,
                ackpath=path,
            ).items():
                self.values[key] = value
            self.event("b25", "codesdown-", True)

    return Panel


def verify_events(page):
    import random

    Panel = panel_simulator(page)

    def check_frame(panel, kind):
        import functools

        v = panel.values
        frame = (
            bytes([167, 4, kind])
            + v["cfgseq"].to_bytes(2, "little")
            + v["cfgprobe"].to_bytes(2, "little")
            + bytes([v["sys0"]])
            + v["sys1"].to_bytes(4, "little")
        )
        frame += bytes([functools.reduce(int.__xor__, frame), 122])
        assert panel.tx[-14:] == frame, (panel.tx[-14:], frame)

    rng = random.Random(2026)
    masks = (
        [0, (1 << 21) - 1]
        + [1 << i for i in range(21)]
        + [rng.randrange(1 << 21) for _ in range(256)]
    )
    for zone in (1, 2):
        for mask in masks:
            p = Panel()
            p.event(f"b{zone}")
            for i in range(21):
                if mask & (1 << i):
                    p.event(f"b{i+3}")
            assert (p.values["sys0"], p.values["sys1"]) == (zone, mask)
            check_frame(p, 0)
            p.event("b0")
            check_frame(p, 1)
            assert all(p.enabled[f"b{i}"] for i in range(25))
            p.reply(1, path=((1 << 21) - 1) ^ mask)
            assert p.values["cfgok"] == 1 and p.values["t1.txt"] == "路线就绪"
            assert p.enabled["b29"]
            p.event("b29")
            check_frame(p, 3)
            old = p.values["cfgseq"]
            p.event("b23")
            check_frame(p, 0)
            assert p.values["cfgok"] == 0
            p.reply(1, sequence=old, mask=mask)
            assert p.values["cfgok"] == 0
            p.event("b0")
            p.reply(2)
            assert p.values["cfgok"] == 0
            p.event("b24")
            assert p.values["sys1"] == 0
            p.event("b0")
            p.reply(1)
            p.reply(3, nonce=27)
            check_frame(p, 2)
            assert p.values["runlock"] == 1 and not any(
                p.enabled[f"b{i}"] for i in range(25)
            )
            snapshot = (p.values["sys0"], p.values["sys1"], p.values["cfgseq"])
            for i in range(25):
                p.event(f"b{i}")
            assert snapshot == (p.values["sys0"], p.values["sys1"], p.values["cfgseq"])
            p.reply(3, nonce=27)
            check_frame(p, 2)  # lost frozen frame -> heartbeat resend
            p.reply(5, nonce=26)
            assert p.values["runlock"] == 1
            p.reply(5, nonce=27)
            assert p.values["runlock"] == 0 and p.values["cfgok"] == 0
            p.event("b0")
            p.reply(1)
            p.reply(3, nonce=28)
            p.reply(4, nonce=28)
            assert p.values["runlock"] == 1 and p.values["t1.txt"] == "STARTING"
    p = Panel()
    for i in range(21):
        p.event(f"b{i+3}")
        p.event(f"b{i+3}")
    assert p.values["sys1"] == 0
    p.values["cfgseq"] = 65535
    p.event("b1")
    assert p.values["cfgseq"] == 0
    check_frame(p, 0)
    return dict(
        configuration_samples=len(masks) * 2,
        all_21_bits=True,
        edit_after_confirm=True,
        stale_ack_ignored=True,
        freeze_resend_timeout=True,
        sequence_wrap=True,
        method="saved-event interpreter, not official compile or hardware",
    )


def build(
    source: Path,
    output: Path,
    toolchain: Path,
    font_path: Path | None = None,
    run_tests: bool = True,
) -> None:
    if source.resolve() == output.resolve():
        raise ValueError("The source HMI must not be overwritten")
    sys.path.insert(0, str(toolchain.resolve()))
    from usarthmi.hmi_inspect import inspect_hmi
    from usarthmi.hmi_cfs import (
        parse_native_cfs_table,
        find_native_cfs_record,
        compute_native_cfs_crc,
        refresh_native_cfs_crc,
        rewrite_native_cfs_record,
    )
    from usarthmi.hmi_pagesafe import inspect_page_safe_status, refresh_page_safe_header
    from usarthmi.page_format import parse_page_data
    from usarthmi.zi_font import extract_zi_fonts_from_hmi, ZiFont
    from PIL import Image, ImageDraw

    raw = source.read_bytes()
    donor_sha = hashlib.sha256(raw).hexdigest()
    inspection = inspect_hmi(source)
    entry = next(e for e in inspection.entries if e.name == "0.pa")
    original_page = raw[entry.data_offset : entry.data_offset + entry.length]
    page = parse_page_data(original_page)
    if page.serialize() != original_page and serialize_utf8(page) != original_page:
        raise ValueError("Donor page is not losslessly supported; refusing to rewrite")
    if not inspect_page_safe_status(original_page).safe_ok:
        raise ValueError("Donor page checksum is invalid")
    templates = {b.objname: b for b in page.blocks}
    if (
        int.from_bytes(templates["page0"].get_field("w").value, "little"),
        int.from_bytes(templates["page0"].get_field("h").value, "little"),
    ) != (320, 240):
        raise ValueError("Expected a 320x240 donor")
    fonts = extract_zi_fonts_from_hmi(raw, inspection.entries)
    if 0 not in fonts or fonts[0].character_height != 16:
        raise ValueError("Expected a valid embedded 16px font at ID 0")
    font = fonts[0]
    replacement = None
    font_entry = next(e for e in inspection.entries if e.name == "0.zi")
    if font_path is not None:
        replacement = font_path.read_bytes()
        font = ZiFont.from_bytes(replacement, str(font_path))
        if (
            font.character_height != 16
            or font.encoding_name.lower() != fonts[0].encoding_name.lower()
        ):
            raise ValueError(
                "Replacement font must retain the 16px height and encoding"
            )
        if font_entry.data_offset + font_entry.length != entry.data_offset:
            raise ValueError("Expected font 0 immediately before the last active page")
        for other in inspection.entries:
            if (
                other.name not in ("0.zi", "0.pa")
                and other.data_offset + other.length > font_entry.data_offset
            ):
                raise ValueError("Unexpected resource overlaps the replacement region")
    table = parse_native_cfs_table(raw)
    if table.trailing_crc != compute_native_cfs_crc(raw):
        raise ValueError("Donor native directory checksum is invalid")
    native_page = find_native_cfs_record(table, "0.pa")
    if native_page is None or (native_page.data_offset, native_page.length) != (
        entry.data_offset,
        entry.length,
    ):
        raise ValueError("Donor active page directories disagree")
    native_font = find_native_cfs_record(table, "0.zi")
    if native_font is None or (native_font.data_offset, native_font.length) != (
        font_entry.data_offset,
        font_entry.length,
    ):
        raise ValueError("Donor font directories disagree")
    # The active page is the last resource. Expanding it preserves every other resource offset.
    if entry.data_offset + entry.length != len(raw):
        raise ValueError(
            "Active page is not last; refusing to relocate unrelated resources"
        )

    bg, card, white, muted = 0x1084, 0x2106, 0xFFFF, 0xBDF7
    green, red, blue = 0x240B, 0xC986, 0x049F
    records = []
    root = templates["page0"].clone()
    root.set_int("bco", bg)
    root.set_event(
        "codesload-", ["sys0=1", "sys1=0", "sys2=0"] + [f"{n}=0" for n in GLOBAL_NAMES]
    )
    page.blocks = [root]

    def widget(name, kind, rect, text, color=card, foreground=white, maxlen=24):
        b = templates["b0" if kind == "b" else "t0"].clone()
        b.set_string("objname", name)
        b.set_int("id", len(page.blocks), width=1)
        x, y, w, h = rect
        for key, value in dict(
            x=x, y=y, w=w, h=h, endx=x + w - 1, endy=y + h - 1
        ).items():
            b.set_int(key, value, width=2)
        for key, value in dict(
            font=0,
            sta=1,
            style=0,
            borderw=0,
            sendkey=0,
            bco=color,
            pco=foreground,
            xcen=1,
            ycen=1,
            txt_maxl=maxlen,
            isbr=0,
            spax=0,
            spay=0,
        ).items():
            b.set_int(key, value)
        if kind == "b":
            b.set_int("bco2", blue)
            b.set_int("pco2", white)
            b.set_int("val", 0)
        # This donor's project encoding is UTF-8: attributes AND event source must match.
        b.set_string("txt", text, encoding="utf-8")
        b.set_event("codesdown-", [])
        b.set_event("codesup-", [])
        page.blocks.append(b)
        records.append(
            dict(name=name, kind=kind, rect=rect, text=text, bco=color, pco=foreground)
        )
        return b

    # Course map: junctions 1..9, horizontal midpoints 10..15, vertical 16..21.
    widget("t8", "t", (4, 40, 196, 192), "", 0xCE59, 0, 1)
    for name, rect in (
        ("t4", (49, 84, 37, 37)),
        ("t5", (124, 84, 37, 37)),
        ("t6", (49, 159, 37, 37)),
        ("t7", (124, 159, 37, 37)),
    ):
        widget(name, "t", rect, "", 0xFFFA, 0, 1)
    widget("t9", "t", (80, 22, 48, 18), "原料区", bg, white, 12)
    widget("t10", "t", (2, 113, 16, 48), "暂存区", 0xCE59, 0, 12).set_int("isbr", 1)
    widget("t11", "t", (76, 222, 64, 18), "粗加工区", bg, white, 16)
    widget("t12", "t", (172, 109, 26, 16), "QR", 0xCE59, 0, 4)
    widget("t0", "t", (4, 0, 312, 20), "", bg, white, 32)
    widget("t1", "t", (204, 92, 112, 20), "", bg, 0xFFE0, 24)
    widget("t2", "t", (204, 118, 112, 20), "", bg, muted, 32)
    widget("t3", "t", (204, 144, 112, 20), "", bg, muted, 24)
    for zone, y in ((1, 24), (2, 58)):
        b = widget(
            f"b{zone}",
            "b",
            (204, y, 112, 28),
            f"起点{zone}",
            blue if zone == 1 else card,
            white,
            12,
        )
        b.set_event(
            "codesup-", ["if(runlock==0)", "{", f"sys0={zone}", "click b27,1", "}"]
        )
    centers = [((30, 104, 178)[i % 3], (62, 136, 210)[i // 3]) for i in range(9)]
    centers += [(x, y) for y in (62, 136, 210) for x in (67, 141)]
    centers += [(x, y) for y in (99, 173) for x in (30, 104, 178)]
    for i, (x, y) in enumerate(centers):
        name, bit = f"b{i+3}", 1 << i
        w, h = (22, 22) if i < 9 else (26, 20)
        b = widget(
            name, "b", (x - w // 2, y - h // 2, w, h), str(i + 1), 0x8410, white, 4
        )
        b.set_event(
            "codesup-", ["if(runlock==0)", "{", f"sys1=sys1^{bit}", "click b27,1", "}"]
        )
    confirm = widget("b0", "b", (204, 178, 112, 26), "确认路线", blue, white, 16)
    clear = widget("b24", "b", (204, 210, 54, 26), "清空", card, white, 12)
    start = widget("b29", "b", (262, 210, 54, 26), "发车", card, white, 12)
    clear.set_event("codesup-", ["if(runlock==0)", "{", "sys1=0", "click b27,1", "}"])
    start.set_event(
        "codesup-",
        [
            "if(runlock==0)",
            "{",
            "if(cfgok==0)",
            "{",
            't1.txt="请先确认"',
            "}",
            "if(cfgok==1)",
            "{",
            "cfgkind=3",
            'b29.txt="请求中"',
            't1.txt="START REQUEST"',
            "click b26,1",
            "}",
            "}",
        ],
    )
    # Hidden callbacks: receive / transmit / edit / repaint; never physical start.
    helpers = {}
    for i in range(25, 29):
        # TJC editor requires width and height >=2, including hidden callbacks.
        helpers[i] = widget(f"b{i}", "b", (0, 0, 2, 2), "", bg, white, 1)
        records[-1]["hidden"] = True
    root.set_event(
        "codesloadend-", [*[f"vis b{i},0" for i in range(25, 29)], "click b28,1"]
    )

    def branch(condition, body):
        return [f"if({condition})", "{", *body, "}"]

    def enable(value):
        return [*[f"tsw b{i},{value}" for i in range(25)], f"tsw b29,{value}"]

    increment = [
        "cfgseq=cfgseq+1",
        "cfgseq=cfgseq&65535",
        "cfgok=0",
        "cfgprobe=0",
        "ackpath=0",
    ]
    helpers[27].set_event(
        "codesdown-",
        increment
        + [
            "cfgkind=0",
            'b0.txt="确认路线"',
            'b29.txt="发车"',
            "b29.bco=8454",
            't1.txt="已修改"',
            't2.txt=""',
            't3.txt=""',
            "click b28,1",
            "click b26,1",
        ],
    )
    confirm.set_event(
        "codesup-",
        branch(
            "runlock==0",
            increment
            + [
                "cfgkind=1",
                'b0.txt="确认路线"',
                'b29.txt="发车"',
                "b29.bco=8454",
                't1.txt="计算中"',
                't2.txt=""',
                't3.txt=""',
                "click b28,1",
                "click b26,1",
            ],
        ),
    )
    checksum = ["sys2=167", "sys2=sys2^4", "sys2=sys2^cfgkind"]
    for value in ("cfgseq", "cfgprobe", "sys1"):
        # XOR every LE byte using separate operations (TJC evaluates left-to-right).
        checksum += [f"sys2=sys2^{value}"]
        divisors = (256,) if value != "sys1" else (256, 65536, 16777216)
        for divisor in divisors:
            checksum += [f"ackstate={value}/{divisor}", "sys2=sys2^ackstate"]
    checksum += ["sys2=sys2^sys0", "sys2=sys2&255"]
    helpers[26].set_event(
        "codesdown-",
        checksum
        + [
            "printh A7 04",
            "prints cfgkind,1",
            "prints cfgseq,2",
            "prints cfgprobe,2",
            "prints sys0,1",
            "prints sys1,4",
            "prints sys2,1",
            "printh 7A",
        ],
    )
    # Repaint only on edits/valid replies; obsolete ACKs never touch the map.
    paint = ["b1.bco=8454", "b2.bco=8454"]
    paint += branch("sys0==1", ["b1.bco=1183"]) + branch("sys0==2", ["b2.bco=1183"])
    for i in range(21):
        name, bit = f"b{i+3}", 1 << i
        paint += [f"{name}.bco=33808", f"sys2=ackpath&{bit}"]
        paint += branch(f"sys2=={bit}", [f"{name}.bco=9227"])
        paint += [f"sys2=sys1&{bit}"] + branch(f"sys2=={bit}", [f"{name}.bco=51590"])
    helpers[28].set_event("codesdown-", paint)
    replies = []
    replies += branch(
        "ackstate==0",
        [
            "cfgok=0",
            'b0.txt="确认路线"',
            'b29.txt="发车"',
            "b29.bco=8454",
            't1.txt="已修改"',
        ],
    )
    replies += branch(
        "ackstate==1",
        [
            "cfgok=1",
            'b0.txt="重新计算"',
            'b29.txt="发车"',
            "b29.bco=1024",
            't1.txt="路线就绪"',
            't3.txt="点击发车"',
            "click b28,1",
        ],
    )
    replies += branch(
        "ackstate==2",
        [
            "cfgok=0",
            'b0.txt="确认路线"',
            'b29.txt="发车"',
            "b29.bco=8454",
            't1.txt="NO ROUTE"',
            't3.txt="请重新配置"',
            "click b28,1",
        ],
    )
    replies += branch(
        "ackstate==3",
        branch(
            "cfgok==1",
            [
                "runlock=1",
                "cfgprobe=acknonce",
                "cfgkind=2",
                'b29.txt="启动中"',
                *enable(0),
                't1.txt="START CHECK"',
                "click b26,1",
            ],
        ),
    )
    replies += branch(
        "ackstate==4",
        ["runlock=1", 'b29.txt="运行中"', *enable(0), 't1.txt="STARTING"'],
    )
    replies += branch(
        "ackstate==5",
        branch(
            "acknonce==cfgprobe",
            [
                "runlock=0",
                "cfgok=0",
                "cfgprobe=0",
                'b0.txt="确认路线"',
                'b29.txt="发车"',
                "b29.bco=8454",
                *enable(1),
                't1.txt="请重新确认"',
                't3.txt=""',
                "click b28,1",
            ],
        ),
    )
    replies += branch(
        "ackstate==6",
        [
            "cfgok=0",
            'b0.txt="确认路线"',
            'b29.txt="发车"',
            "b29.bco=8454",
            't1.txt="请先确认"',
        ],
    )
    helpers[25].set_event(
        "codesdown-",
        branch(
            "ackseq==cfgseq", branch("ackzone==sys0", branch("ackmask==sys1", replies))
        ),
    )
    patched_page = refresh_page_safe_header(serialize_utf8(page))
    if run_tests:
        verify_utf8_payload(patched_page, page)
    program_entry = next(e for e in inspection.entries if e.name == "Program.s")
    native_program = find_native_cfs_record(table, "Program.s")
    assert native_program is not None
    assert (native_program.data_offset, native_program.length) == (
        program_entry.data_offset,
        program_entry.length,
    )
    program = raw[
        program_entry.data_offset : program_entry.data_offset + program_entry.length
    ].decode("utf-8")
    # All integer globals must precede executable startup instructions.
    declarations = "".join(f"int {name}=0\r\n" for name in GLOBAL_NAMES)
    program = (declarations + program).encode("utf-8")
    program_offset = font_entry.data_offset
    font_bytes = fonts[0].raw if replacement is None else replacement
    font_offset = program_offset + len(program)
    page_offset = font_offset + len(font_bytes)
    result = bytearray(raw[:program_offset] + program + font_bytes + patched_page)
    for item, native, offset, length in (
        (program_entry, native_program, program_offset, len(program)),
        (font_entry, native_font, font_offset, len(font_bytes)),
        (entry, native_page, page_offset, len(patched_page)),
    ):
        struct.pack_into("<II", result, item.dir_offset + 16, offset, length)
        result = bytearray(
            rewrite_native_cfs_record(
                result, record_index=native.index, data_offset=offset, length=length
            )
        )
    result = refresh_native_cfs_crc(result)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(result)

    if not run_tests:
        print(
            json.dumps(
                dict(
                    output=str(output),
                    output_sha256=hashlib.sha256(result).hexdigest(),
                    tests_run=False,
                    official_compile_verified=False,
                    hardware_tested=False,
                ),
                ensure_ascii=False,
                indent=2,
            )
        )
        return

    # Independent reload and integrity checks, not an official compiler substitute.
    final = inspect_hmi(output)
    active = next(e for e in final.entries if e.name == "0.pa")
    final_page = parse_page_data(
        result[active.data_offset : active.data_offset + active.length]
    )
    verify_utf8_payload(patched_page, final_page)
    assert serialize_utf8(final_page) == patched_page
    assert [b.event_tokens for b in final_page.blocks] == [
        b.event_tokens for b in page.blocks
    ]
    assert not any(
        token == "else" for b in final_page.blocks for token in b.event_tokens
    )
    final_blocks = {b.objname: b for b in final_page.blocks}
    for record in records:
        decoded = (
            final_blocks[record["name"]]
            .get_field("txt")
            .value.decode("utf-8", errors="strict")
        )
        assert decoded == record["text"]
        record["text"] = (
            decoded  # Render persisted UTF-8 text, not pre-serialization input.
        )
    assert [b.objname for b in final_page.blocks] == [b.objname for b in page.blocks]
    assert len({b.objname for b in final_page.blocks}) == len(final_page.blocks)
    assert [
        int.from_bytes(b.get_field("id").value, "little") for b in final_page.blocks
    ] == list(range(len(page.blocks)))
    assert inspect_page_safe_status(patched_page).safe_ok
    assert parse_native_cfs_table(result).trailing_crc == compute_native_cfs_crc(result)
    final_fonts = extract_zi_fonts_from_hmi(result, final.entries)
    assert final_fonts[0].raw == (
        replacement if replacement is not None else fonts[0].raw
    )
    final_table = parse_native_cfs_table(result)
    for item in final.entries:
        if item.name not in ("0.pa", "0.zi", "Program.s"):
            continue
        native = find_native_cfs_record(final_table, item.name)
        assert (native.data_offset, native.length) == (item.data_offset, item.length)
    for before, after in zip(inspection.entries, final.entries):
        if before.name in ("0.pa", "0.zi", "Program.s"):
            continue
        assert before.to_dict() == after.to_dict()
        assert (
            raw[before.data_offset : before.data_offset + before.length]
            == result[after.data_offset : after.data_offset + after.length]
        )
    assert hashlib.sha256(source.read_bytes()).hexdigest() == donor_sha
    final_program = next(e for e in final.entries if e.name == "Program.s")
    assert (
        result[
            final_program.data_offset : final_program.data_offset + final_program.length
        ]
        == program
    )
    event_tests = verify_events(final_page)
    # Validate dynamic button/status labels as well as initial text.
    widths = {r["name"]: r["rect"][2] for r in records}
    for block in final_page.blocks:
        for line in block.event_tokens:
            if '.txt="' in line and not line.startswith("if("):
                target, literal = line.split("=", 1)
                label = ast.literal_eval(literal)
                assert font.measure_text(label)[0] <= widths[target.split(".")[0]] - 4
                assert all(font._map_char_to_codepoint(c) in font.glyphs for c in label)
    for i, a in enumerate(records):
        if a.get("hidden"):
            continue
        x, y, w, h = a["rect"]
        assert 0 <= x < x + w <= 320 and 0 <= y < y + h <= 240
        assert font.character_height <= h and (
            font.measure_text(a["text"])[0] <= w - 4 or a["name"] == "t10"
        ), (a["name"], "text too wide")
        for c in a["text"]:
            assert font._map_char_to_codepoint(c) in font.glyphs, ("missing glyph", c)
        for b in records[i + 1 :]:
            if b.get("hidden"):
                continue
            xx, yy, ww, hh = b["rect"]
            if a["name"] != "t8" and b["name"] != "t8":
                assert not (
                    x < xx + ww and xx < x + w and y < yy + hh and yy < y + h
                ), ("overlap", a["name"], b["name"])

    def rgb(c):
        return (
            (c >> 11 & 31) * 255 // 31,
            (c >> 5 & 63) * 255 // 63,
            (c & 31) * 255 // 31,
        )

    canvas = Image.new("RGB", (320, 240), rgb(bg))
    draw = ImageDraw.Draw(canvas)
    for r in records:
        if r.get("hidden"):
            continue
        x, y, w, h = r["rect"]
        draw.rectangle((x, y, x + w - 1, y + h - 1), fill=rgb(r["bco"]))
        labels = list(r["text"]) if r["name"] == "t10" else [r["text"]]
        for line_index, label in enumerate(labels):
            text_image = font.render_text(label, rgb(r["pco"]))
            ty = (
                y + line_index * 16
                if len(labels) > 1
                else y + (h - text_image.height) // 2
            )
            canvas.paste(text_image, (x + (w - text_image.width) // 2, ty), text_image)
    canvas.resize((960, 720), Image.Resampling.NEAREST).save(
        output.with_suffix(".preview.png")
    )
    report = dict(
        source=str(source),
        source_sha256=donor_sha,
        output=str(output),
        output_sha256=hashlib.sha256(result).hexdigest(),
        page="page0",
        resolution=[320, 240],
        widget_count=len(records),
        map_node_count=9,
        obstacle_point_count=21,
        protocol="A7 04 kind seqLE16 nonceLE16 zone maskLE32 xor 7A",
        obstacle_model="9 junction closures + 12 independent road closures; conservative topology, not geometric clearance",
        embedded_font=dict(
            id=0,
            height=font.character_height,
            encoding=font.encoding_name,
            glyphs=len(font.glyphs),
        ),
        original_model_preserved=True,
        program_extended_with_globals=True,
        source_unchanged=True,
        replacement_font_source=None if font_path is None else str(font_path),
        replacement_font_sha256=(
            None if replacement is None else hashlib.sha256(replacement).hexdigest()
        ),
        embedded_font_matches_requested_file=replacement is not None,
        page_checksum_valid=True,
        native_directory_checksum_valid=True,
        text_encoding="utf-8",
        raw_utf8_attribute_and_event_checks_passed=True,
        event_branches="nested if; no else; versioned edit-confirm-freeze handshake",
        layout_bounds_and_overlaps_valid=True,
        official_compile_verified=False,
        hardware_tested=False,
        event_tests=event_tests,
        widgets=records,
        events={b.objname: b.event_tokens for b in final_page.blocks},
    )
    output.with_suffix(".check.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(
        json.dumps(
            {k: v for k, v in report.items() if k not in ("widgets", "events")},
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--toolchain", type=Path, required=True)
    parser.add_argument(
        "--font", type=Path, help="Optional 16px .zi replacement for font ID 0"
    )
    parser.add_argument(
        "--no-tests",
        action="store_true",
        help="Write HMI only; skip event, layout and reload tests and reports",
    )
    args = parser.parse_args()
    build(
        args.source, args.output, args.toolchain, args.font, run_tests=not args.no_tests
    )
