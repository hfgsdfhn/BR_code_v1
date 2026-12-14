import csv,os,struct,threading,queue,time,datetime,tkinter as tk
from tkinter import ttk,messagebox
try: import serial,serial.tools.list_ports
except ImportError: serial=None
F=['time_ms','radar_x','radar_y','radar_z','yaw','vx','vy','left_root','left_shoulder','left_elbow','left_wrist','left_rotate','right_root','right_shoulder','right_elbow','right_wrist','right_rotate']
class App:
 def __init__(s,r):
  s.r=r;r.title('底盘与机械臂姿态数据集上位机');r.geometry('1100x700');s.q=queue.Queue();s.b=bytearray();s.ser=None;s.rows=[]
  t=ttk.Frame(r);t.pack(fill='x',padx=8,pady=6);ttk.Label(t,text='串口').pack(side='left');s.p=ttk.Combobox(t,width=14);s.p.pack(side='left');s.refresh();ttk.Button(t,text='刷新',command=s.refresh).pack(side='left');ttk.Label(t,text='波特率').pack(side='left');s.ba=ttk.Entry(t,width=8);s.ba.insert(0,'115200');s.ba.pack(side='left');s.bt=ttk.Button(t,text='打开串口',command=s.toggle);s.bt.pack(side='left',padx=8);s.st=ttk.Label(t,text='未连接');s.st.pack(side='left');s.fn=ttk.Label(t);s.fn.pack(side='right')
  s.nb=ttk.Notebook(r);s.nb.pack(fill='both',expand=True,padx=8);s.cs=[]
  for title,n in [('底盘窗口',['radar_x','radar_y','radar_z','yaw','vx','vy']),('左臂窗口',['left_root','left_shoulder','left_elbow','left_wrist','left_rotate']),('右臂窗口',['right_root','right_shoulder','right_elbow','right_wrist','right_rotate'])]:
   f=ttk.Frame(s.nb);s.nb.add(f,text=title);c=tk.Canvas(f,bg='#10151d',highlightthickness=0);c.pack(fill='both',expand=True);s.cs.append((c,n))
  s.msg=ttk.Label(r,text='等待姿态帧');s.msg.pack(anchor='w');r.after(50,s.tick)
 def refresh(s):
  if serial:s.p['values']=[x.device for x in serial.tools.list_ports.comports()]
 def toggle(s):
  if s.ser:s.close();return
  if not serial:return messagebox.showerror('缺少依赖','请安装 pyserial')
  try:s.ser=serial.Serial(s.p.get(),int(s.ba.get()),timeout=.2);s.bt['text']='关闭串口';s.st['text']='已连接';threading.Thread(target=s.read,daemon=True).start()
  except Exception as e:messagebox.showerror('串口错误',str(e))
 def close(s):
  if s.ser:
   try:s.ser.close()
   except:pass
  s.ser=None;s.bt['text']='打开串口';s.st['text']='未连接'
 def read(s):
  while s.ser:
   try:d=s.ser.read(256);s.b.extend(d) if d else None;s.parse()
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
   fn=os.path.join(os.path.dirname(__file__),'数据','姿态_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv');s.f=open(fn,'w',newline='',encoding='utf-8');s.w=csv.writer(s.f);s.w.writerow(F);s.fn['text']=os.path.basename(fn)
  s.rows.append(row);s.w.writerow(row);s.f.flush();s.msg['text']=f'已接收 {len(s.rows)} 帧';s.draw()
 def draw(s):
  for c,n in s.cs:
   c.delete('all');w=max(c.winfo_width(),400);h=max(c.winfo_height(),250);c.create_rectangle(45,10,w-10,h-30,outline='#667080')
   for j,x in enumerate(n):
    a=[z[F.index(x)] for z in s.rows[-500:]];lo,hi=min(a),max(a);sp=max(hi-lo,1e-6);p=[]
    for i,v in enumerate(a):p += [45+i*max(1,(w-60)/max(1,len(a)-1)),h-30-(v-lo)/sp*(h-45)]
    c.create_line(*p,fill=('cyan','orange','lime','magenta','yellow','white')[j%6]);c.create_text(55+j*90,18,text=x,fill='white',anchor='w')
 def quit(s):
  s.close();getattr(s,'f',None) and s.f.close();s.r.destroy()
r=tk.Tk();a=App(r);r.protocol('WM_DELETE_WINDOW',a.quit);r.mainloop()
