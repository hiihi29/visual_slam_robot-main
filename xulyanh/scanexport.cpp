#include <bits/stdc++.h>
using namespace std;
struct V{double x=0,y=0,z=0;int r=0,g=0,b=0,n=0,last=-1,views=0;}; struct Tile{int hit=0,free=0;};
using Key=pair<int,int>;
int main(){ifstream f("/tmp/scanframes",ios::binary),ps("/tmp/scanposes");vector<uint16_t>d(640*480);vector<unsigned char>c(640*480*3);map<tuple<int,int,int>,V> cloud;map<Key,Tile> grid;int n,m;double tx,ty,a,t;
 while(ps>>n>>tx>>ty>>a>>m){f.read((char*)&t,8);f.read((char*)d.data(),614400);f.read((char*)c.data(),921600);if(n%2)continue;
 double co=cos(a),si=sin(a);set<Key>occ,free;array<double,161> near,far;near.fill(99);far.fill(0);
 for(int v=4;v<476;v+=4)for(int u=4;u<636;u+=4){int k=v*640+u;int mm=d[k];if(mm<240||mm>4800||abs(d[k-2]-mm)>65||abs(d[k+2]-mm)>65||abs(d[k+1280]-mm)>65||abs(d[k-1280]-mm)>65)continue;
 double Z=.001*mm,X=(u-320.77072)*Z/385.37494,Y=(v-236.118)*Z/385.37494,wx=tx+co*Z+si*X,wy=ty+si*Z-co*X,h=.17-Y;
 int bin=u/4;if(h>.07&&h<1.5){near[bin]=min(near[bin],Z);occ.emplace(floor(wx/.05),floor(wy/.05));}
 if(h>-.06&&h<1.5)far[bin]=max(far[bin],Z);
 double x=X+.0150602,y=Y+.00015166,z=Z+.00009919,cx=x+.003491*y-.002948*z,cy=y-.003491*x+.0002264*z,cz=z+.002948*x-.0002264*y;
 int j=lround(609.5073*cx/cz+323.2661),i=lround(608.9793*cy/cz+252.6817);if(j<0||j>=640||i<0||i>=480||h<-.06)continue;
 auto &b=cloud[{floor(wx/.03),floor(wy/.03),floor(h/.03)}];if(b.last!=n){b.last=n;b.views++;}if(b.n>=8000)continue;
 b.x+=wx;b.y+=wy;b.z+=h;int idx=3*(i*640+j);b.r+=c[idx];b.g+=c[idx+1];b.b+=c[idx+2];b.n++;}
 for(int j=1;j<159;j++){double end=min(far[j],near[j]-.035),ratio=(4*j-320.77072)/385.37494;for(double z=.02;z<end;z+=.035){double x=z*ratio;free.emplace(floor((tx+co*z+si*x)/.05),floor((ty+si*z-co*x)/.05));}}
 for(auto p:free)if(!occ.count(p))grid[p].free++;for(auto p:occ)grid[p].hit++;
 }
 size_t count=0;for(auto &e:cloud)if(e.second.views>=3)count++;ofstream ply("ban_do/ban_do_3d.ply",ios::binary);ply<<"ply\nformat binary_little_endian 1.0\ncomment coordinates in meters, Z up\nelement vertex "<<count<<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
 for(auto &e:cloud){auto b=e.second;if(b.views<3)continue;float p[3]={(float)(b.x/b.n),(float)(b.y/b.n),(float)(b.z/b.n)};unsigned char rgb[3]={(unsigned char)(b.r/b.n),(unsigned char)(b.g/b.n),(unsigned char)(b.b/b.n)};ply.write((char*)p,12);ply.write((char*)rgb,3);}
 ofstream gr("/tmp/scangrid");for(auto [key,b]:grid)gr<<key.first<<" "<<key.second<<" "<<b.hit<<" "<<b.free<<"\n";cout<<count<<" points\n";}
