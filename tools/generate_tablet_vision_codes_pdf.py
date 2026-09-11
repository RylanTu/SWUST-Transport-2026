from __future__ import annotations

from itertools import permutations
from pathlib import Path

from reportlab.graphics import renderPDF
from reportlab.graphics.barcode import code128
from reportlab.graphics.barcode.qr import QrCodeWidget
from reportlab.graphics.shapes import Drawing
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output" / "pdf" / "2026四川智能搬运_平板视觉联调码_12组.pdf"
FONT_PATH = Path(r"C:\Windows\Fonts\msyh.ttc")
PAGE_SIZE = landscape(A4)
INK = colors.HexColor("#13283A")
MUTED = colors.HexColor("#5B6B78")
ACCENT = colors.HexColor("#087EA4")


def all_codes() -> list[str]:
    positions = ["".join(p) for p in permutations("123")]
    result: list[str] = []
    for first in permutations("123456", 3):
        a = "".join(first)
        for pos_a in positions:
            for second in permutations(first):
                b = "".join(second)
                for pos_b in positions:
                    result.append(f"{a}+{pos_a}+{b}+{pos_b}")
    return sorted(result)


def select_codes(codes: list[str]) -> list[tuple[int, str]]:
    # Twelve evenly distributed first-batch blocks; all six colors occur repeatedly.
    blocks = [0, 11, 20, 31, 40, 51, 60, 71, 80, 91, 100, 111]
    selected: list[tuple[int, str]] = []
    for order, block in enumerate(blocks):
        offset = (order * 53 + 17) % 216
        index = block * 216 + offset
        selected.append((index + 1, codes[index]))
    return selected


def qr_drawing(value: str, size: float) -> Drawing:
    widget = QrCodeWidget(value=value, barLevel="M")
    x0, y0, x1, y1 = widget.getBounds()
    width = x1 - x0
    height = y1 - y0
    drawing = Drawing(
        size,
        size,
        transform=[size / width, 0, 0, size / height, -x0, -y0],
    )
    drawing.add(widget)
    return drawing


def page_frame(pdf: canvas.Canvas, section: str, sequence: int, total: int) -> None:
    width, height = PAGE_SIZE
    pdf.setFillColor(INK)
    pdf.setFont("MicrosoftYaHei", 11)
    pdf.drawString(12 * mm, height - 11 * mm, f"2026四川智能搬运 · {section}")
    pdf.setFont("Helvetica", 9)
    pdf.setFillColor(MUTED)
    pdf.drawRightString(width - 12 * mm, height - 11 * mm, f"{sequence:02d} / {total:02d}")
    pdf.setStrokeColor(colors.HexColor("#D5DEE5"))
    pdf.setLineWidth(0.6)
    pdf.line(12 * mm, height - 15 * mm, width - 12 * mm, height - 15 * mm)


def task_footer(pdf: canvas.Canvas, number: int, code: str, note: str) -> None:
    width, _ = PAGE_SIZE
    pdf.setFillColor(INK)
    pdf.setFont("Helvetica-Bold", 12)
    pdf.drawCentredString(width / 2, 20 * mm, f"NO.{number:05d}")
    pdf.setFont("Courier-Bold", 18)
    pdf.drawCentredString(width / 2, 12 * mm, code)
    pdf.setFont("MicrosoftYaHei", 8)
    pdf.setFillColor(MUTED)
    pdf.drawCentredString(width / 2, 6 * mm, note)


def draw_cover(pdf: canvas.Canvas, selected: list[tuple[int, str]]) -> None:
    width, height = PAGE_SIZE
    pdf.setFillColor(INK)
    pdf.setFont("MicrosoftYaHei", 25)
    pdf.drawString(18 * mm, height - 29 * mm, "智能搬运视觉联调码")
    pdf.setFont("MicrosoftYaHei", 13)
    pdf.setFillColor(ACCENT)
    pdf.drawString(18 * mm, height - 41 * mm, "平板查看版 · 12组代表任务")

    pdf.setFont("MicrosoftYaHei", 10)
    pdf.setFillColor(MUTED)
    lines = [
        "正式比赛任务：以二维码为准；条形码与纯数字页用于验证视觉识别能力。",
        "每组依次提供二维码、Code128条形码和12位纯数字，翻页即可切换测试方式。",
        "二维码在PDF中按80×80 mm绘制；平板全屏显示时实际尺寸由屏幕和缩放比例决定。",
    ]
    for i, line in enumerate(lines):
        pdf.drawString(18 * mm, height - (57 + i * 8) * mm, line)

    start_y = height - 89 * mm
    pdf.setFont("MicrosoftYaHei", 9)
    pdf.setFillColor(INK)
    pdf.drawString(18 * mm, start_y, "任务目录")
    for i, (number, code) in enumerate(selected):
        col = i // 6
        row = i % 6
        x = 18 * mm + col * 130 * mm
        y = start_y - (10 + row * 12) * mm
        pdf.setFont("Helvetica-Bold", 8.5)
        pdf.drawString(x, y, f"{i + 1:02d}  NO.{number:05d}")
        pdf.setFont("Courier", 8.5)
        pdf.drawString(x + 29 * mm, y, code)
    pdf.setFont("MicrosoftYaHei", 8)
    pdf.setFillColor(MUTED)
    pdf.drawRightString(width - 18 * mm, 8 * mm, "后续页面顺序：二维码 1-12 → 条形码 1-12 → 数字 1-12")
    pdf.showPage()


def draw_qr_pages(pdf: canvas.Canvas, selected: list[tuple[int, str]]) -> None:
    width, height = PAGE_SIZE
    size = 80 * mm
    for i, (number, value) in enumerate(selected, 1):
        page_frame(pdf, "正式二维码", i, len(selected))
        renderPDF.draw(qr_drawing(value, size), pdf, (width - size) / 2, (height - size) / 2 + 7 * mm)
        task_footer(pdf, number, value, "正式任务码测试；建议单页全屏显示")
        pdf.showPage()


def draw_barcode_pages(pdf: canvas.Canvas, selected: list[tuple[int, str]]) -> None:
    width, height = PAGE_SIZE
    for i, (number, value) in enumerate(selected, 1):
        page_frame(pdf, "Code128条形码联调", i, len(selected))
        barcode = code128.Code128(value, barHeight=46 * mm, barWidth=0.62 * mm, humanReadable=False)
        scale = min(1.0, (width - 34 * mm) / barcode.width)
        pdf.saveState()
        pdf.translate((width - barcode.width * scale) / 2, height / 2 - 16 * mm)
        pdf.scale(scale, 1)
        barcode.drawOn(pdf, 0, 0)
        pdf.restoreState()
        task_footer(pdf, number, value, "辅助联调页；比赛正式任务码仍以二维码为准")
        pdf.showPage()


def draw_number_pages(pdf: canvas.Canvas, selected: list[tuple[int, str]]) -> None:
    width, height = PAGE_SIZE
    for i, (number, value) in enumerate(selected, 1):
        page_frame(pdf, "纯数字识别联调", i, len(selected))
        compact = value.replace("+", "")
        grouped = " ".join(compact[j:j + 3] for j in range(0, 12, 3))
        pdf.setFillColor(colors.black)
        pdf.setFont("Helvetica-Bold", 46)
        pdf.drawCentredString(width / 2, height / 2 + 7 * mm, grouped)
        pdf.setFont("MicrosoftYaHei", 11)
        pdf.setFillColor(ACCENT)
        pdf.drawCentredString(width / 2, height / 2 - 10 * mm, "每3位为一组；等价任务码见页底")
        task_footer(pdf, number, value, "辅助OCR联调页；加号未作为识别字符显示")
        pdf.showPage()


def main() -> None:
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    pdfmetrics.registerFont(TTFont("MicrosoftYaHei", str(FONT_PATH), subfontIndex=0))
    selected = select_codes(all_codes())
    pdf = canvas.Canvas(str(OUTPUT), pagesize=PAGE_SIZE, pageCompression=1)
    pdf.setTitle("2026四川智能搬运平板视觉联调码（12组）")
    pdf.setAuthor("赛前视觉联调")
    draw_cover(pdf, selected)
    draw_qr_pages(pdf, selected)
    draw_barcode_pages(pdf, selected)
    draw_number_pages(pdf, selected)
    pdf.save()
    print(OUTPUT)
    print(f"tasks={len(selected)} pages={1 + len(selected) * 3}")
    for i, (number, code) in enumerate(selected, 1):
        print(f"{i:02d} NO.{number:05d} {code}")


if __name__ == "__main__":
    main()
