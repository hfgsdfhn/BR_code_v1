import os,struct,threading,queue,time,datetime,tkinter as tk,zipfile,html
from tkinter import ttk,messagebox
try: import serial,serial.tools.list_ports
except ImportError: serial=None
F=['time_ms','radar_x','radar_y','radar_z','yaw','vx','vy','left_root','left_shoulder','left_elbow','left_wrist','left_rotate','right_root','right_shoulder','right_elbow','right_wrist','right_rotate']
DATA_DIR=os.path.join(os.path.dirname(__file__),'数据')
def write_xlsx(rows,path):
 def sheet(name,headers,indices):
  widths=[22]+[16]*(len(headers)-1)
  cols=''.join('<col min="%d" max="%d" width="%d" customWidth="1"/>'%(i,i,w) for i,w in enumerate(widths,1))
  out=['<?xml version="1.0" encoding="UTF-8" standalone="yes"?><worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main"><cols>'+cols+'</cols><sheetData>']
  vals=[headers]+[[datetime.datetime.fromtimestamp(float(r[0])/1000).strftime('%Y-%m-%d %H:%M:%S')]+[r[i] for i in indices] for r in sorted(rows,key=lambda z:float(z[0]),reverse=True)]
  for ri,row in enumerate(vals,1):
   out.append('<row r="%d">'%ri)
   for ci,v in enumerate(row,1):
    col=''; n=ci
    while n: n,rem=divmod(n-1,26); col=chr(65+rem)+col
    if isinstance(v,(int,float)): out.append('<c r="%s%d"><v>%s</v></c>'%(col,ri,v))
    else: out.append('<c r="%s%d" t="inlineStr"><is><t>%s</t></is></c>'%(col,ri,html.escape(str(v))))
   out.append('</row>')
  out.append('</sheetData><autoFilter ref="A1:%s%d"/></worksheet>'%(chr(64+len(headers)),len(vals)))
  return ''.join(out)
 sheets=[('底盘',["时间","雷达X","雷达Y","雷达Z","底盘yaw角","底盘VX","底盘VY"],[1,2,3,4,5,6]),('左机械臂',["时间","根部电机反馈角","肩部","肘部","腕部","旋转"],[7,8,9,10,11]),('右机械臂',["时间","根部电机反馈角","肩部","肘部","腕部","旋转"],[12,13,14,15,16])]
 os.makedirs(os.path.dirname(path),exist_ok=True)
 with zipfile.ZipFile(path,'w',zipfile.ZIP_DEFLATED) as z:
  z.writestr('[Content_Types].xml','<?xml version="1.0"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/><Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/><Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/><Override PartName="/xl/worksheets/sheet2.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/><Override PartName="/xl/worksheets/sheet3.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/></Types>')
  z.writestr('_rels/.rels','<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="xl/workbook.xml"/></Relationships>')
  z.writestr('xl/workbook.xml','<?xml version="1.0"?><workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"><sheets><sheet name="底盘" sheetId="1" r:id="rId1"/><sheet name="左机械臂" sheetId="2" r:id="rId2"/><sheet name="右机械臂" sheetId="3" r:id="rId3"/></sheets></workbook>')
  z.writestr('xl/_rels/workbook.xml.rels','<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet1.xml"/><Relationship Id="rId2" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet2.xml"/><Relationship Id="rId3" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet3.xml"/></Relationships>')
  for i,x in enumerate(sheets,1): z.writestr('xl/worksheets/sheet%d.xml'%i,sheet(*x))
class App:
 def __init__(s,r):
  s.r=r;r.title('底盘与机械臂姿态数据集上位机');r.geometry('1100x700');s.q=queue.Queue();s.b=bytearray();s.ser=None;s.rows=[];s.port_map={};s.pong=threading.Event()
  t=ttk.Frame(r);t.pack(fill='x',padx=8,pady=6);ttk.Label(t,text='串口').pack(side='left');s.p=ttk.Combobox(t,width=14);s.p.pack(side='left');s.refresh();ttk.Button(t,text='刷新',command=s.refresh).pack(side='left');ttk.Label(t,text='波特率').pack(side='left');s.ba=ttk.Entry(t,width=8);s.ba.insert(0,'921600');s.ba.pack(side='left');s.bt=ttk.Button(t,text='打开串口',command=s.toggle);s.bt.pack(side='left',padx=8);s.st=ttk.Label(t,text='未连接');s.st.pack(side='left');s.fn=ttk.Label(t);s.fn.pack(side='right')
  s.nb=ttk.Notebook(r);s.nb.pack(fill='both',expand=True,padx=8);s.cs=[]
  for title,n in [('底盘窗口',['radar_x','radar_y','radar_z','yaw','vx','vy']),('左臂窗口',['left_root','left_shoulder','left_elbow','left_wrist','left_rotate']),('右臂窗口',['right_root','right_shoulder','right_elbow','right_wrist','right_rotate'])]:
   f=ttk.Frame(s.nb);s.nb.add(f,text=title);c=tk.Canvas(f,bg='#10151d',highlightthickness=0);c.pack(fill='both',expand=True);s.cs.append((c,n))
  s.msg=ttk.Label(r,text='等待姿态帧');s.msg.pack(anchor='w');r.after(50,s.tick)
 def refresh(s):
  if serial:
   s.port_map={};values=[]
   for x in serial.tools.list_ports.comports():
    info=' '.join(str(v or '') for v in (x.description,x.manufacturer,x.hwid)).lower()
    kind='蓝牙' if ('bluetooth' in info or '蓝牙' in info) else ('USB' if ('usb' in info or 'daplink' in info or 'cmsis-dap' in info or 'stlink' in info) else '未知')
    label='%s（%s）'%(x.device,kind);values.append(label);s.port_map[label]=x.device
   s.p['values']=values
 def toggle(s):
  if s.ser:s.close();return
  if not serial:return messagebox.showerror('缺少依赖','请安装 pyserial')
  if not s.p.get():return messagebox.showwarning('串口未选择','请先选择串口')
  try:
   s.ser=serial.Serial(s.port_map.get(s.p.get(),s.p.get()),int(s.ba.get()),timeout=.2)
   s.pong.clear();s.bt['text']='检测中';s.st['text']='检测连接中';s.bt['state']='disabled'
   threading.Thread(target=s.read,daemon=True).start();threading.Thread(target=s.handshake,daemon=True).start()
  except Exception as e:messagebox.showerror('串口错误',str(e))
 def handshake(s):
  try:
   if s.ser:s.ser.write(b'PING\n')
   ok=s.pong.wait(1.0)
  except Exception:ok=False
  s.r.after(0,lambda:s.finish_handshake(ok))
 def finish_handshake(s,ok):
  if ok and s.ser:
   s.bt['state']='normal';s.bt['text']='关闭串口';s.st['text']='已连接'
  else:
   s.close();s.st['text']='未连接'
 def close(s):
  if s.ser:
   try:s.ser.close()
   except:pass
  s.ser=None;s.bt['state']='normal';s.bt['text']='打开串口';s.st['text']='未连接'
 def read(s):
  while s.ser:
   try:
    d=s.ser.read(256)
    if b'PONG\n' in d:s.pong.set()
    s.b.extend(d) if d else None;s.parse()
   except:break
 def parse(s):
  while 1:
   # Dataset frame: DST1, tick, 17 float values, CRC16
   if len(s.b)>=78 and s.b[:4]==b'1TSD':
    fr=bytes(s.b[:78]);del s.b[:78]
    try:
     vals=struct.unpack('<17f',fr[8:76]);s.q.put([struct.unpack('<I',fr[4:8])[0]]+list(vals[:6])+list(vals[7:]))
    except struct.error: pass
    continue
   nl=s.b.find(b'\n')
   if nl>=0 and not s.b.startswith(b'\xaa\x55'):
    try:
     p=s.b[:nl].decode().replace('POSE,','').split(',');s.q.put([float(x) for x in p[:17]]) if len(p)>=17 else None
    except:pass
    del s.b[:nl+1];continue
   if len(s.b)>=10 and s.b[:2]==b'\xaa\x55':
    ln=s.b[6];total=9+ln
    if len(s.b)<total:return
    fr=bytes(s.b[:total]);del s.b[:total]
    if ln==36:s.q.put([time.time()*1000]+[v/100 for v in struct.unpack('<18h',fr[7:43])])
    continue
   if len(s.b)>4096:del s.b[:-64]
   return
 def tick(s):
  while not s.q.empty():s.add(s.q.get())
  s.r.after(50,s.tick)
 def add(s,row):
  if len(row)!=17:return
  if not s.rows:
   s.xlsx=os.path.join(DATA_DIR,'姿态数据集.xlsx');s.fn['text']=os.path.basename(s.xlsx)
  s.rows.append(row);write_xlsx(s.rows,s.xlsx);s.msg['text']=f'已接收 {len(s.rows)} 帧';s.draw()
 def draw(s):
  for c,n in s.cs:
   c.delete('all');w=max(c.winfo_width(),400);h=max(c.winfo_height(),250);c.create_rectangle(45,10,w-10,h-30,outline='#667080')
   for j,x in enumerate(n):
    a=[z[F.index(x)] for z in s.rows[-500:]];lo,hi=min(a),max(a);sp=max(hi-lo,1e-6);p=[]
    for i,v in enumerate(a):p += [45+i*max(1,(w-60)/max(1,len(a)-1)),h-30-(v-lo)/sp*(h-45)]
    c.create_line(*p,fill=('cyan','orange','lime','magenta','yellow','white')[j%6]);c.create_text(55+j*90,18,text=x,fill='white',anchor='w')
 def quit(s):
  s.close();s.r.destroy()
r=tk.Tk();a=App(r);r.protocol('WM_DELETE_WINDOW',a.quit);r.mainloop()
