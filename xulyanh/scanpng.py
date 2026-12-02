from PIL import Image,ImageDraw,ImageFont
import struct,math,collections
from pathlib import Path
out=Path('ban_do')
def font(n):return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',n)
cells={}
for l in open('/tmp/scangrid'):
 x,y,h,f=map(int,l.split())
 if h>=3 and h>.4*f:cells[x,y]=0
 elif f>=3 and f>2*h:cells[x,y]=254
x0=min(x for x,y in cells)-3;x1=max(x for x,y in cells)+3
y0=min(y for x,y in cells)-3;y1=max(y for x,y in cells)+3
g=Image.new('L',(x1-x0+1,y1-y0+1),205)
for (x,y),b in cells.items():g.putpixel((x-x0,y1-y),b)
g.save(out/'ban_do_2d.pgm')
(out/'ban_do_2d.yaml').write_text(f'image: ban_do_2d.pgm\nmode: trinary\nresolution: 0.05\norigin: [{x0*.05:.3f}, {y0*.05:.3f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
s=max(2,min(6,1050//max(g.size))); w,h=g.size
im=Image.new('RGB',(max(780,w*s+64),h*s+170),'#f4f2ed');draw=ImageDraw.Draw(im)
draw.text((32,18),'Bản đồ 2D',font=font(30),fill='#18282f')
p=g.convert('RGB')
colors={0:'#253942',205:'#d5d6d2',254:'#ffffff'}
rgb={v:tuple(bytes.fromhex(c[1:])) for v,c in colors.items()};p.putdata([rgb[b] for b in g.getdata()]);im.paste(p.resize((w*s,h*s),Image.Resampling.NEAREST),(32,70))
y=h*s+88
for x,num,txt in [(32,0,'Vật cản'),(200,254,'Vùng trống'),(404,205,'Chưa xác định')]:
 draw.rectangle((x,y+3,x+19,y+22),fill=colors[num],outline='#90938f');draw.text((x+29,y),txt,font=font(18),fill='#18282f')
draw.line((32,y+49,32+20*s,y+49),fill='#253942',width=3);draw.text((42+20*s,y+36),'1 m',font=font(17),fill='#18282f')
im.save(out/'ban_do_2d.png')
with open(out/'ban_do_3d.ply','rb') as f:
 hdr=[]
 while (l:=f.readline())!=b'end_header\n':hdr.append(l)
 n=int(next(l for l in hdr if l.startswith(b'element vertex')).split()[-1]);raw=f.read();assert len(raw)==n*15
points=[]
for x,y,z,r,g,b in struct.iter_unpack('<fffBBB',raw):
 assert all(math.isfinite(v) for v in [x,y,z])
 u=.83*x-.558*y;front=.558*x+.83*y
 points.append((front*.82+z*.57,u,.57*front-.82*z,r,g,b))
points.sort();lo=min(p[1] for p in points);hi=max(p[1] for p in points);top=min(p[2] for p in points);bottom=max(p[2] for p in points)
s=min(1230/(hi-lo),790/(bottom-top));w=int((hi-lo)*s)+80;h=int((bottom-top)*s)+135;im=Image.new('RGB',(w,h),'#f4f2ed');draw=ImageDraw.Draw(im);draw.text((32,18),'Bản đồ 3D',font=font(30),fill='#18282f')
rad=max(1,round(.014*s))
for _,u,v,r,g,b in points:
 x=round(40+(u-lo)*s);y=round(76+(v-top)*s);draw.ellipse((x-rad,y-rad,x+rad,y+rad),fill=(r,g,b))
im.save(out/'ban_do_3d.png')
print('points',n,'grid',w,h,'cells',collections.Counter(cells.values()),'size',x1-x0+1,y1-y0+1,'pixel',s)
