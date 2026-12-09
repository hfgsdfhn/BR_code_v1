from pathlib import Path
p=Path(r'C:\Users\24280\.codex\attachments\04c57a54-77f8-4f8f-ac47-f93685715c23\已粘贴的文本.txt')
bs=bytes(int(x,16) for x in p.read_text(encoding='utf-8-sig').split())
print('bytes',len(bs),'first',bs[:20].hex(' ').upper())
hs=[i for i in range(len(bs)-3) if bs[i:i+4]==b'\xaa'*4]
print('headers',hs)
for i in hs:
 if len(bs[i:i+195])==195:
  f=bs[i:i+195]; calc=(0xBA+sum(f[10:194]))&255
  print(i, (f[4],f[5],int.from_bytes(f[6:8],'little'),int.from_bytes(f[8:10],'little')), f[194],calc, f[194]==calc)