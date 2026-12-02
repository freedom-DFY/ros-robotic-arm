"""Build the photo-based operator guide; no hardware connection is made."""
from pathlib import Path

from docx import Document
from docx.shared import Cm, Pt, RGBColor
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

HERE = Path(__file__).resolve().parent
PHOTO = HERE.parent/'hardware/figures/f710_controls_annotated_2026-12-02.png'
OUTPUT = HERE/'F710手柄操作说明.docx'
doc = Document()
sec = doc.sections[0]
sec.page_width, sec.page_height = Cm(21), Cm(29.7)
sec.top_margin, sec.bottom_margin = Cm(1.8), Cm(1.8)
sec.left_margin, sec.right_margin = Cm(2), Cm(2)


def style_font(style, size, bold=False):
    style.font.name = 'Noto Sans CJK SC'
    style.font.size = Pt(size)
    style.font.bold = bold
    style.font.italic = False
    style.font.color.rgb = RGBColor(0, 0, 0)
    style._element.get_or_add_rPr().rFonts.set(qn('w:eastAsia'), 'Noto Sans CJK SC')
    style.paragraph_format.space_after = Pt(6)


for name, size, bold in [('Normal', 10.5, False), ('Title', 23, True),
                          ('Subtitle', 10, False), ('Heading 1', 15, True),
                          ('Heading 2', 12, True), ('Caption', 9, False),
                          ('List Number', 10.5, False)]:
    style_font(doc.styles[name], size, bold)
for style in doc.styles:
    for border in list(style._element.iter(qn('w:pBdr'))):
        border.getparent().remove(border)
doc.styles['Normal'].paragraph_format.line_spacing = 1.2
doc.styles['Title'].paragraph_format.space_after = Pt(8)
doc.styles['Heading 1'].paragraph_format.space_before = Pt(12)
doc.styles['Heading 1'].paragraph_format.space_after = Pt(7)
doc.styles['Heading 2'].paragraph_format.space_before = Pt(10)
doc.styles['Heading 2'].paragraph_format.space_after = Pt(5)


def para(text, style=None):
    return doc.add_paragraph(text, style)


doc.add_paragraph('F710手柄操作说明', 'Title')
doc.add_paragraph('六轴机械臂及独立夹爪　　更新日期 2026年12月2日', 'Subtitle')
para('运动前先使能机械臂，再启用手柄输入。运动时按住 LB，持续推住摇杆或按住十字键即可连续运动；松开 LB 或让控件回中后停止并保持。')
pic = doc.add_paragraph()
pic.alignment = WD_ALIGN_PARAGRAPH.CENTER
pic.paragraph_format.space_after = Pt(3)
inline = pic.add_run().add_picture(str(PHOTO), width=Cm(17))
inline._inline.docPr.set('descr', 'F710照片按键标注，包括LB、左右摇杆、十字键、A、B及MODE，功能详见下一页操作表。')
caption = doc.add_paragraph('图1　当前机械臂使用的按键功能', 'Caption')
caption.alignment = WD_ALIGN_PARAGRAPH.CENTER

doc.add_paragraph('开始操作', 'Heading 1')
steps = [
    '连接 F710 接收器，将手柄背面的 D/X 开关拨到 X；MODE 保持采集映射时的状态，不在操作中切换。',
    '确认机械臂控制节点已连接，在电脑控制面板点击“使能保持”，等待显示已使能保持。',
    '松开全部按键，让摇杆和十字键回中；在手柄窗口点击“启用手柄输入”。该按钮不会自动使能电机或回原点。',
    '按住 LB，再操作一个摇杆方向或十字键上／下。首次操作小幅推杆，确认运动方向。',
    '需要暂停时松开 LB 或让控件回中；需要结束本次手柄操作时按 B。'
]
for text in steps:
    p = para(text, 'List Number')
    p.paragraph_format.space_after = Pt(5)

doc.add_page_break()
doc.add_paragraph('操作方法', 'Heading 1')
para('坐标以机械臂基座为准：X、Y 位于基座水平面，Z 沿底座法线向上。手柄的上／下不直接等同于机械臂升／降，升降需要同时按住 A。')

rows = [
    ('水平 X 平移', '按住 LB，左摇杆上推沿 X 正向，下推沿 X 负向。'),
    ('水平 Y 平移', '按住 LB，左摇杆右推沿 Y 正向，左推沿 Y 负向。'),
    ('Z 方向升降', '同时按住 LB 和 A，左摇杆上推升高、下推降低；左右输入忽略。'),
    ('夹爪持续开合', '按住 LB，右摇杆上推张开、下推闭合。保持推住就持续运动，回中或松开 LB 即停止；推得越多速度越快。'),
    ('选择腕关节', '松开 LB，摇杆和十字键回中，短按并松开 A。初始选 J6，此后依次选 J4、J5、J6；以窗口显示为准。'),
    ('腕关节持续转动', '按住 LB，持续按十字键上键，所选 J4／J5／J6 沿正方向连续转动；下键沿负方向连续转动。松开十字键或 LB 即停止。'),
    ('暂停并保持', '松开 LB，或将当前控件回中。电机继续保持扭矩，手柄会话保留，可继续换向或切换动作。'),
    ('停止并关闭输入', '按 B。当前运动停止，手柄输入关闭；再次操作前松开控件并重新点击“启用手柄输入”。电机不会因此自动断扭矩。'),
]
table = doc.add_table(rows=1, cols=2)
table.alignment = WD_TABLE_ALIGNMENT.CENTER
table.autofit = False
table.columns[0].width, table.columns[1].width = Cm(3.4), Cm(13.6)
table.rows[0].cells[0].text = '操作'
table.rows[0].cells[1].text = '按键与实际动作'
for row in rows:
    cells = table.add_row().cells
    cells[0].text, cells[1].text = row
for row_index, row in enumerate(table.rows):
    # Keep each operation and its description together on one page.
    pr = row._tr.get_or_add_trPr()
    pr.append(OxmlElement('w:cantSplit'))
    if row_index == 0:
        pr.append(OxmlElement('w:tblHeader'))
    for col, cell in enumerate(row.cells):
        cell.width = Cm(3.4 if col == 0 else 13.6)
        cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
        tcpr = cell._tc.get_or_add_tcPr()
        margins = OxmlElement('w:tcMar')
        for side in ('top', 'left', 'bottom', 'right'):
            item = OxmlElement(f'w:{side}')
            item.set(qn('w:w'), '95')
            item.set(qn('w:type'), 'dxa')
            margins.append(item)
        tcpr.append(margins)
        borders = OxmlElement('w:tcBorders')
        for side in ('top', 'left', 'bottom', 'right'):
            item = OxmlElement(f'w:{side}')
            item.set(qn('w:val'), 'single')
            item.set(qn('w:sz'), '4')
            item.set(qn('w:color'), 'D9D9D9')
            borders.append(item)
        tcpr.append(borders)
        shading = OxmlElement('w:shd')
        shading.set(qn('w:fill'), 'DAE6F2' if row_index == 0 else ('F5F8FB' if row_index % 2 == 0 else 'FFFFFF'))
        tcpr.append(shading)
        for p in cell.paragraphs:
            p.paragraph_format.space_after = Pt(0)
            p.paragraph_format.line_spacing = 1.08
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER if col == 0 else WD_ALIGN_PARAGRAPH.LEFT
            for run in p.runs:
                run.font.size = Pt(10)
                run.font.bold = row_index == 0
                run.font.color.rgb = RGBColor(0, 0, 0)

doc.add_paragraph('持续操作示例', 'Heading 2')
para('夹爪张开：按住 LB，再持续上推右摇杆；达到需要的开口后回中。闭合时向下推，到已标定端点或受阻时停止。')
para('转动 J5：松开 LB，短按并松开 A，直到窗口显示 J5；再按住 LB 和十字键上键持续转动，需要停止时松开。J4／J5／J6 分别对应电机 ID5／ID4／ID11。')

doc.add_paragraph('停止与恢复', 'Heading 2')
para('每次只操作平移、夹爪或腕关节中的一种；冲突输入会停止。XY 平移仅驱动前三轴，腕关节角度保持，但夹爪朝向可能随前三轴转动而改变；Z 升降保持末端姿态。')
para('到限位、夹爪受阻或通信中断时会停止。夹爪闭合受阻后不要持续加力，上推右摇杆可松开。短暂掉线恢复后让控件回中，再继续操作；故障或断扭矩后先在电脑面板恢复使能。')
para('电脑面板“停止并保持”也可停止手柄运动。正常停止保留扭矩；“断扭矩”会失去电机支撑，使用前先托稳机械臂。X／Y、BACK／START、右摇杆左右及十字键左右未绑定机械臂动作。')

doc.core_properties.title = 'F710手柄操作说明'
doc.core_properties.subject = '六轴机械臂与独立夹爪的手柄操作'
doc.core_properties.author = ''
doc.core_properties.last_modified_by = ''
doc.save(OUTPUT)
print(OUTPUT)
