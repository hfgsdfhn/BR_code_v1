import os, struct, threading, time, tkinter as tk
from tkinter import ttk, messagebox
try:
    from pyocd.core.helpers import ConnectHelper
    from elftools.elf.elffile import ELFFile
except ImportError:
    ConnectHelper = None
    ELFFile = None

ROOT = os.path.dirname(__file__)
AXF = os.path.join(ROOT, '..', '..', 'MDK-ARM', 'H723VGT6', 'H723VGT6', 'H723VGT6.axf')
XLSX = os.path.join(ROOT, '数据', '姿态数据集.xlsx')


def find_symbol(name):
    with open(AXF, 'rb') as stream:
        elf = ELFFile(stream)
        for section in elf.iter_sections():
            if not hasattr(section, 'iter_symbols'):
                continue
            for symbol in section.iter_symbols():
                if symbol.name == name:
                    return int(symbol['st_value'])
    raise RuntimeError('AXF 中找不到符号：' + name)


def write_xlsx(rows, path):
    import zipfile, html
    sheets = [
        ('底盘', ['时间', '雷达X', '雷达Y', '雷达Z', '底盘yaw角', '底盘VX', '底盘VY'], [1, 2, 3, 4, 5, 6]),
        ('左机械臂', ['时间', '根部电机反馈角', '肩部', '肘部', '腕部', '旋转'], [7, 8, 9, 10, 11]),
        ('右机械臂', ['时间', '根部电机反馈角', '肩部', '肘部', '腕部', '旋转'], [12, 13, 14, 15, 16])]
    def sheet_xml(headers, indexes):
        out = ['<?xml version="1.0" encoding="UTF-8" standalone="yes"?><worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main"><sheetData>']
        values = [headers] + [[time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(row[0] / 1000))] + [row[i] for i in indexes] for row in sorted(rows, key=lambda x: x[0], reverse=True)]
        for ri, row in enumerate(values, 1):
            out.append('<row r="%d">' % ri)
            for ci, value in enumerate(row, 1):
                col = chr(64 + ci)
                if isinstance(value, (int, float)):
                    out.append('<c r="%s%d"><v>%s</v></c>' % (col, ri, value))
                else:
                    out.append('<c r="%s%d" t="inlineStr"><is><t>%s</t></is></c>' % (col, ri, html.escape(str(value))))
            out.append('</row>')
        out.append('</sheetData></worksheet>')
        return ''.join(out)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml', '<?xml version="1.0"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/><Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/><Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/><Override PartName="/xl/worksheets/sheet2.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/><Override PartName="/xl/worksheets/sheet3.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/></Types>')
        z.writestr('_rels/.rels', '<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="xl/workbook.xml"/></Relationships>')
        z.writestr('xl/workbook.xml', '<?xml version="1.0"?><workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"><sheets><sheet name="底盘" sheetId="1" r:id="rId1"/><sheet name="左机械臂" sheetId="2" r:id="rId2"/><sheet name="右机械臂" sheetId="3" r:id="rId3"/></sheets></workbook>')
        z.writestr('xl/_rels/workbook.xml.rels', '<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet1.xml"/><Relationship Id="rId2" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet2.xml"/><Relationship Id="rId3" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet3.xml"/></Relationships>')
        for index, (_, headers, indexes) in enumerate(sheets, 1):
            z.writestr('xl/worksheets/sheet%d.xml' % index, sheet_xml(headers, indexes))


class App:
    def __init__(self, root):
        self.root = root
        self.root.title('CMSIS-DAP SWD 姿态数据采集')
        self.root.geometry('620x180')
        self.session = None
        self.running = False
        self.rows = []
        self.status = ttk.Label(root, text='未连接')
        self.status.pack(pady=12)
        self.button = ttk.Button(root, text='连接并开始采集', command=self.start)
        self.button.pack()
        ttk.Label(root, text='读取 AXF 符号 arm_feedback_angle、g_br_pose，写入姿态数据集.xlsx').pack(pady=12)

    def start(self):
        if ConnectHelper is None or ELFFile is None:
            messagebox.showerror('缺少依赖', '请安装 pyocd 和 pyelftools：\n真实Python路径 -m pip install pyocd pyelftools')
            return
        self.button['state'] = 'disabled'
        self.status['text'] = '正在连接 CMSIS-DAP...'
        threading.Thread(target=self.worker, daemon=True).start()

    def worker(self):
        try:
            arm = find_symbol('arm_feedback_angle')
            pose = find_symbol('g_br_pose')
            self.session = ConnectHelper.session_with_chosen_probe(options={'frequency': 1000000})
            self.session.open()
            target = self.session.board.target
            self.root.after(0, lambda: self.status.config(text='SWD 已连接，正在采集'))
            while self.running or not self.rows:
                arm_data = bytes(target.read_memory_block8(arm, 40))
                pose_data = bytes(target.read_memory_block8(pose, 28))
                angles = struct.unpack('<10f', arm_data)
                x, y, z, yaw = struct.unpack_from('<4i', pose_data, 12)
                row = [time.time() * 1000, x / 1000.0, y / 1000.0, z / 1000.0, yaw / 1000000.0, 0.0, 0.0] + list(angles)
                self.rows.append(row)
                write_xlsx(self.rows, XLSX)
                self.root.after(0, lambda n=len(self.rows): self.status.config(text='SWD 已连接，已保存 %d 帧' % n))
                time.sleep(0.1)
        except Exception as exc:
            self.root.after(0, lambda: messagebox.showerror('SWD 连接或读取失败', str(exc)))
            self.root.after(0, lambda: self.status.config(text='未连接'))
        finally:
            if self.session:
                self.session.close()
            self.root.after(0, lambda: self.button.config(state='normal'))

    def close(self):
        self.running = False
        if self.session:
            self.session.close()
        self.root.destroy()


root = tk.Tk()
app = App(root)
app.running = True
root.protocol('WM_DELETE_WINDOW', app.close)
root.mainloop()