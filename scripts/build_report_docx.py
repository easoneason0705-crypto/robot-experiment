"""Build native Word headings, bordered tables and embedded figures from Markdown."""
from pathlib import Path
import re
from docx import Document
from docx.shared import Inches, Pt, RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

ROOT = Path(__file__).resolve().parents[1]

def main():
    doc = Document()
    section = doc.sections[0]
    section.top_margin = section.bottom_margin = Inches(.8)
    section.left_margin = section.right_margin = Inches(.8)
    for name in ('Normal', 'Title', 'Heading 1', 'Heading 2', 'Caption'):
        style = doc.styles[name]
        style.font.name = 'Times New Roman'
        style.font.size = Pt(11 if name == 'Normal' else 10 if name == 'Caption' else 16)
        style.element.get_or_add_rPr().rFonts.set(qn('w:eastAsia'), '宋体' if name == 'Normal' else '微软雅黑')
        style.paragraph_format.line_spacing = 1.15
        style.paragraph_format.space_after = Pt(6)
    def table(rows):
        t = doc.add_table(rows=0, cols=len(rows[0]))
        t.style = 'Table Grid'
        for i, row in enumerate(rows):
            cells = t.add_row().cells
            no_split = OxmlElement('w:cantSplit')
            t.rows[-1]._tr.get_or_add_trPr().append(no_split)
            for cell, value in zip(cells, row):
                cell.text = value
                for p in cell.paragraphs:
                    if i == 0:p.paragraph_format.keep_with_next = True
                    for run in p.runs:
                        run.font.size = Pt(9)
                        run.bold = i == 0
                if i == 0:
                    shade = OxmlElement('w:shd');shade.set(qn('w:fill'), 'DEEAF6');cell._tc.get_or_add_tcPr().append(shade)
            if i == 0:
                repeat = OxmlElement('w:tblHeader');t.rows[0]._tr.get_or_add_trPr().append(repeat)
        doc.add_paragraph()
    lines = (ROOT/'report/实验报告.md').read_text(encoding='utf-8').splitlines()
    i = 0; code = False
    while i < len(lines):
        line = lines[i]
        if line.startswith('```'):
            code = not code;i += 1;continue
        if line.startswith('|'):
            rows = []
            while i < len(lines) and lines[i].startswith('|'):
                row = [x.strip() for x in lines[i].strip('|').split('|')]
                if not all(re.fullmatch(r':?-+:?', x) for x in row):rows.append(row)
                i += 1
            table(rows);continue
        match = re.fullmatch(r'!\[(.*?)\]\((.*?)\)', line)
        if match:
            caption, path = match.groups()
            doc.add_picture(str((ROOT/'report'/path).resolve()), width=Inches(5.7))
            doc.add_paragraph(caption, 'Caption')
        elif line.startswith('[截图框：'):
            t = doc.add_table(rows=1, cols=1);t.style='Table Grid'
            t.cell(0,0).text = line.strip('[]')+'\n\n\n\n请在此粘贴实机与电脑端同框照片'
        elif line.startswith('# '):doc.add_paragraph(line[2:], 'Title')
        elif line.startswith('## '):doc.add_heading(line[3:], 1)
        elif line.startswith('### '):doc.add_heading(line[4:], 2)
        elif line.strip():
            p = doc.add_paragraph(line)
            if code:
                p.paragraph_format.space_after=Pt(1)
                for r in p.runs:r.font.name='Consolas';r.font.size=Pt(9)
        i += 1
    footer=section.footer.paragraphs[0];footer.alignment=1
    fld=OxmlElement('w:fldSimple');fld.set(qn('w:instr'),'PAGE');footer._p.append(fld)
    path=ROOT/'report/实验报告.docx';doc.save(path)
    check=Document(path)
    print(f'{path}: {path.stat().st_size} bytes; images={len(check.inline_shapes)} tables={len(check.tables)}')

if __name__ == '__main__':main()
