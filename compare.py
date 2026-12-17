import subprocess
for p in ['Master/User/Task/cup_task.c','Master/User/Task/arm_task.c']:
 cur=open(p,encoding='utf-8').read()
 old=subprocess.check_output(['git','show','b84805c8965a637838d17fdd8ebfe10615669df5:'+p],encoding='utf-8')
 for label,s in [('cur',cur),('old',old)]:
  a=s.find('static void SuctionCup_ProcessRemote' if 'cup_task' in p else 'static void Arm_ProcessRemote')
  b=s.find('void SuctionCup_Task' if 'cup_task' in p else 'void Arm_Task',a)
  open(('CUR_' if label=='cur' else 'OLD_')+('CUP' if 'cup_task' in p else 'ARM')+'.txt','w',encoding='utf-8').write(s[a:b])
