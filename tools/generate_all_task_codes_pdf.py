from __future__ import annotations

from itertools import permutations
from math import ceil
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output" / "pdf" / "2026四川智能搬运_全部任务代码_25920项.pdf"
FONT_PATH = Path(r"C:\Windows\Fonts\msyh.ttc")


def all_codes() -> list[str]:
    position_orders = ["".join(p) for p in permutations("123")]
    codes: list[str] = []
    for first in permutations("123456", 3):
        first_code = "".join(first)
        for first_position in position_orders:
            for second in permutations(first):
                second_code = "".join(second)
                for second_position in position_orders:
                    codes.append(
                        f"{first_code}+{first_position}+{second_code}+{second_position}"
                    )
    codes.sort()
    if len(codes) != 25920 or len(set(codes)) != 25920:
        raise RuntimeError("Task-code enumeration is incomplete or contains duplicates")
    return codes


def draw_cover(pdf: canvas.Canvas, total_pages: int) -> None:
    width, height = landscape(A4)
    navy = colors.HexColor("#15324A")
    blue = colors.HexColor("#277DA1")
    pale = colors.HexColor("#EAF3F7")

    pdf.setFillColor(navy)
    pdf.rect(0, height - 48 * mm, width, 48 * mm, fill=1, stroke=0)
    pdf.setFillColor(colors.white)
    pdf.setFont("MicrosoftYaHei", 24)
    pdf.drawString(16 * mm, height - 25 * mm, "2026 四川智能搬运 - 全部合法任务代码")
    pdf.setFont("MicrosoftYaHei", 11)
    pdf.drawString(16 * mm, height - 37 * mm, "顺序编号 00001-25920 | A4 横向打印版")

    y = height - 65 * mm
    pdf.setFillColor(navy)
    pdf.setFont("MicrosoftYaHei", 14)
    pdf.drawString(16 * mm, y, "编码依据")
    y -= 9 * mm
    pdf.setFont("MicrosoftYaHei", 10)
    lines = [
        "任务码由四组三位数组成：第一批颜色顺序 + 第一批放置位置 + 第二批颜色顺序 + 第二批放置位置。",
        "颜色编号：红1、黄2、蓝3、绿4、黑5、浅蓝6。每批三种颜色互不重复；第二批使用与第一批相同的三种颜色。",
        "放置位置均为 1、2、3 的全排列。按上述约束共有 120 x 6 x 6 x 6 = 25,920 个合法任务码。",
    ]
    for line in lines:
        pdf.drawString(16 * mm, y, line)
        y -= 7 * mm

    y -= 3 * mm
    pdf.setFillColor(pale)
    pdf.roundRect(16 * mm, y - 35 * mm, width - 32 * mm, 39 * mm, 3 * mm, fill=1, stroke=0)
    pdf.setFillColor(navy)
    pdf.setFont("MicrosoftYaHei", 12)
    pdf.drawString(22 * mm, y - 8 * mm, "编号说明")
    pdf.setFont("MicrosoftYaHei", 9.5)
    pdf.drawString(22 * mm, y - 17 * mm, "本文件编号按任务码文本的字典序生成，用于训练、测试、记录和检索，不是组委会公布的官方抽签编号。")
    pdf.drawString(22 * mm, y - 25 * mm, "每一行均为完整二维码内容；例如规则中的 156+123+516+231 可直接作为二维码文本。")

    pdf.setStrokeColor(blue)
    pdf.setLineWidth(1.2)
    pdf.line(16 * mm, 26 * mm, width - 16 * mm, 26 * mm)
    pdf.setFillColor(colors.HexColor("#51606B"))
    pdf.setFont("MicrosoftYaHei", 8.5)
    pdf.drawString(16 * mm, 17 * mm, "依据：2026年四川省大学生工程实践与创新能力大赛 项目II-1 智能搬运命题和比赛规则，第6页“任务编码”。")
    pdf.drawRightString(width - 16 * mm, 17 * mm, f"第 1 / {total_pages} 页")
    pdf.showPage()


def draw_catalog(pdf: canvas.Canvas, codes: list[str], total_pages: int) -> None:
    width, height = landscape(A4)
    left = 8 * mm
    right = 8 * mm
    top = 12 * mm
    bottom = 10 * mm
    columns = 4
    rows = 60
    per_page = columns * rows
    col_width = (width - left - right) / columns
    row_height = (height - top - bottom - 10 * mm) / (rows + 1)
    navy = colors.HexColor("#15324A")
    grid = colors.HexColor("#AAB7C1")
    alternate = colors.HexColor("#F2F6F8")
    pages = ceil(len(codes) / per_page)

    for page_index in range(pages):
        first = page_index * per_page
        last = min(first + per_page, len(codes))
        pdf.setFillColor(navy)
        pdf.setFont("MicrosoftYaHei", 10)
        pdf.drawString(left, height - 7 * mm, "2026四川智能搬运 - 全部任务代码")
        pdf.setFont("Helvetica", 8)
        pdf.drawRightString(width - right, height - 7 * mm, f"{first + 1:05d}-{last:05d}")

        table_top = height - top
        for column in range(columns):
            x0 = left + column * col_width
            num_width = 15 * mm
            pdf.setFillColor(navy)
            pdf.rect(x0, table_top - row_height, col_width, row_height, fill=1, stroke=0)
            pdf.setFillColor(colors.white)
            pdf.setFont("MicrosoftYaHei", 7.2)
            pdf.drawCentredString(x0 + num_width / 2, table_top - row_height + 2.1, "编号")
            pdf.drawCentredString(x0 + num_width + (col_width - num_width) / 2, table_top - row_height + 2.1, "任务代码")

            for row in range(rows):
                item_index = first + column * rows + row
                y0 = table_top - (row + 2) * row_height
                if row % 2:
                    pdf.setFillColor(alternate)
                    pdf.rect(x0, y0, col_width, row_height, fill=1, stroke=0)
                if item_index < last:
                    pdf.setFillColor(colors.black)
                    pdf.setFont("Helvetica", 6.8)
                    pdf.drawCentredString(x0 + num_width / 2, y0 + 2.0, f"{item_index + 1:05d}")
                    pdf.setFont("Courier", 7.0)
                    pdf.drawString(x0 + num_width + 1.5 * mm, y0 + 1.9, codes[item_index])

            pdf.setStrokeColor(grid)
            pdf.setLineWidth(0.25)
            pdf.rect(x0, table_top - (rows + 1) * row_height, col_width, (rows + 1) * row_height, fill=0, stroke=1)
            pdf.line(x0 + num_width, table_top, x0 + num_width, table_top - (rows + 1) * row_height)
            for row in range(1, rows + 1):
                y = table_top - row * row_height
                pdf.line(x0, y, x0 + col_width, y)

        page_number = page_index + 2
        pdf.setFillColor(colors.HexColor("#51606B"))
        pdf.setFont("MicrosoftYaHei", 7.5)
        pdf.drawCentredString(width / 2, 4.5 * mm, f"第 {page_number} / {total_pages} 页")
        pdf.showPage()


def main() -> None:
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    pdfmetrics.registerFont(TTFont("MicrosoftYaHei", str(FONT_PATH), subfontIndex=0))
    codes = all_codes()
    pages = 1 + ceil(len(codes) / (4 * 60))
    pdf = canvas.Canvas(str(OUTPUT), pagesize=landscape(A4), pageCompression=1)
    pdf.setTitle("2026四川智能搬运全部任务代码（25920项）")
    pdf.setAuthor("赛前训练任务代码生成")
    pdf.setSubject("2026四川省大学生工程实践与创新能力大赛智能搬运任务代码")
    draw_cover(pdf, pages)
    draw_catalog(pdf, codes, pages)
    pdf.save()
    print(OUTPUT)
    print(f"codes={len(codes)} pages={pages} first={codes[0]} last={codes[-1]}")


if __name__ == "__main__":
    main()
