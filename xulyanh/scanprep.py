import sqlite3,struct,glob,math,bisect,statistics
from PIL import Image,ImageDraw
db=sqlite3.connect('file:'+glob.glob('*.db3')[0]+'?mode=ro',uri=True)
def stamp(b):
 s,n=struct.unpack_from('<II',b,4);return s+n*1e-9
def rows(i):
 return [(j,stamp(b)) for j,b in db.execute('select id,substr(data,1,12) from messages where topic_id=? order by timestamp',(i,))]
def blob(j):return db.execute('select data from messages where id=?',(j,)).fetchone()[0]
d=rows(3);c=rows(5);ct=[t for j,t in c];ims=Image.new('RGB',(800,480))
for k in range(16):
 im=Image.frombytes('RGB',(640,480),blob(c[k*(len(c)-1)//15][0])[72:]);ims.paste(im.resize((200,120)),(k%4*200,k//4*120))
ims.save('/tmp/scancontact.jpg')
for i in [4,6]:
 b=db.execute('select data from messages where topic_id=? limit 1',(i,)).fetchone()[0];print(struct.unpack_from('<9d',b,116))
b=db.execute('select data from messages where topic_id=2').fetchone()[0];p=b.index(b'camera_color_frame')+len('camera_color_frame')+1;p=4+(p-4+7)//8*8;print('extr',struct.unpack_from('<7d',b,p))
imu=[]
for b, in db.execute('select data from messages where topic_id=1 order by timestamp'):
 imu.append((stamp(b),*struct.unpack_from('<3d',b,148),*struct.unpack_from('<3d',b,244)))
open('/tmp/scanimu','wb').write(b''.join(struct.pack('<7d',*row) for row in imu))
with open('/tmp/scanframes','wb') as f:
 for k,(j,t) in enumerate(d):
  if k%3:continue
  i=bisect.bisect_left(ct,t); m=min(range(max(0,i-1),min(len(c),i+1)),key=lambda n:abs(ct[n]-t))
  f.write(struct.pack('<d',t));f.write(blob(j)[72:]);f.write(blob(c[m][0])[72:])
print('frames',len(d),'imu',imu[:1],flush=True)
