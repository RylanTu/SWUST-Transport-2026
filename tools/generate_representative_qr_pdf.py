from __future__ import annotations

from itertools import permutations
from pathlib import Path

from reportlab.graphics import renderPDF
from reportlab.graphics.barcode.qr import QrCodeWidget
from reportlab.graphics.shapes import Drawing
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output" / "pdf" / "2026四川智能搬运_代表任务二维码_120张_80mm.pdf"
FONT_PATH = Path(r"C:\Windows\Fonts\msyh.ttc")
QR_SIZE = 80 * mm


def all_codes() -> list[str]:
    positions = ["".join(p) for p in permutations("123")]
    result: list[str] = []
    for first in permutations("123456", 3):
        first_code = "".join(first)
        for first_position in positions:
            for second in permutations(first):
                second_code = "".join(second)
                for second_position in positions:
                    result.append(
                        f"{first_code}+{first_position}+{second_code}+{second_position}"
                    )
    return sorted(result)


def representative_codes(codes: list[str]) -> list[tuple[int, str]]:
    # There are exactly 216 legal variants for each ordered first-batch color code.
    # Pick one varied offset from every block, covering all 120 first-batch orders.
    selected = []
    for block in range(120):
        offset = (block * 37 + 17) % 216
        index = block * 216 + offset
        selected.append((index + 1, codes[index]))
    if len(selected) != 120 or len({code[:3] for _, code in selected}) != 120:
        raise RuntimeError("Representative selection did not cover every first-batch order")
    return selected


def qr_drawing(value: str) -> Drawing:
    widget = QrCodeWidget(value=value, barLevel="M")
    x0, y0, x1, y1 = widget.getBounds()
    width = x1 - x0
    height = y1 - y0
    drawing = Drawing(
        QR_SIZE,
        QR_SIZE,
        transform=[QR_SIZE / width, 0, 0, QR_SIZE / height, -x0, -y0],
    )
    drawing.add(widget)
    return drawing


def main() -> None:
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    pdfmetrics.registerFont(TTFont("MicrosoftYaHei", str(FONT_PATH), subfontIndex=0))
    selected = representative_codes(all_codes())
    page_width, page_height = landscape(A4)
    pdf = canvas.Canvas(str(OUTPUT), pagesize=(page_width, page_height), pageCompression=1)
    pdf.setTitle("2026四川智能搬运代表任务二维码（120张，80mm）")
    pdf.setAuthor("赛前训练任务二维码生成")

    margin_x = 7.5 * mm
    margin_y = 7.5 * mm
    header_h = 7 * mm
    grid_top = page_height - margin_y - header_h
    cell_w = (page_width - 2 * margin_x) / 3
    cell_h = (grid_top - margin_y) / 2
    total_pages = 20

    for page_index in range(total_pages):
        start = page_index * 6
        pdf.setFillColor(colors.HexColor("#15324A"))
        pdf.setFont("MicrosoftYaHei", 8.5)
        pdf.drawString(margin_x, page_height - 5.2 * mm, "2026四川智能搬运 - 代表任务二维码（实际尺寸80×80mm）")
        pdf.setFont("Helvetica", 8)
        pdf.drawRightString(page_width - margin_x, page_height - 5.2 * mm, f"{start + 1:03d}-{start + 6:03d} / 120")

        for local_index in range(6):
            sample_index = start + local_index
            task_number, code = selected[sample_index]
            column = local_index % 3
            row = local_index // 3
            cell_x = margin_x + column * cell_w
            cell_y = grid_top - (row + 1) * cell_h

            pdf.saveState()
            pdf.setStrokeColor(colors.HexColor("#AAB7C1"))
            pdf.setLineWidth(0.35)
            pdf.setDash(2, 2)
            pdf.rect(cell_x, cell_y, cell_w, cell_h, fill=0, stroke=1)
            pdf.restoreState()

            qr_x = cell_x + (cell_w - QR_SIZE) / 2
            qr_y = cell_y + 10.5 * mm
            renderPDF.draw(qr_drawing(code), pdf, qr_x, qr_y)

            label_y = cell_y + 6.2 * mm
            pdf.setFillColor(colors.black)
            pdf.setFont("Helvetica-Bold", 7.4)
            pdf.drawCentredString(cell_x + cell_w / 2, label_y, f"NO.{task_number:05d}")
            pdf.setFont("Courier", 7.2)
            pdf.drawCentredString(cell_x + cell_w / 2, label_y - 3.4 * mm, code)

        pdf.setFillColor(colors.HexColor("#51606B"))
        pdf.setFont("MicrosoftYaHei", 6.8)
        pdf.drawRightString(page_width - margin_x, 2.7 * mm, f"第 {page_index + 1} / {total_pages} 页")
        pdf.showPage()

    pdf.save()
    print(OUTPUT)
    print(f"samples={len(selected)} pages={total_pages}")
    print(f"first={selected[0][0]:05d} {selected[0][1]}")
    print(f"last={selected[-1][0]:05d} {selected[-1][1]}")


if __name__ == "__main__":
    main()
