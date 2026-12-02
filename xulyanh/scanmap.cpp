#include <bits/stdc++.h>
using namespace std;
struct P{double x=0,y=0;P operator+(P b)const{return{x+b.x,y+b.y};}P operator-(P b)const{return{x-b.x,y-b.y};}P operator*(double a)const{return{x*a,y*a};}};
P rot(P p,double a){return{cos(a)*p.x-sin(a)*p.y,sin(a)*p.x+cos(a)*p.y};}
double sq(P p){return p.x*p.x+p.y*p.y;}
struct Pose{P p;double a=0;};
struct Im{double t,w[3],a[3];};
struct Feature{int x,y; P p;};
struct Frame{vector<unsigned char> g=vector<unsigned char>(320*240);vector<float> z=vector<float>(320*240); vector<Feature> fs;};
int main(){
 ifstream f("/tmp/scanframes",ios::binary),im("/tmp/scanimu",ios::binary);vector<Im>I;Im row;while(im.read((char*)&row,sizeof row))I.push_back(row);
 vector<uint16_t>D(640*480); vector<unsigned char>C(640*480*3); double t,last=0;int ii=0,n=0;Pose pose;Frame prev;ofstream poses("/tmp/scanposes");poses<<setprecision(13);
 struct Cell{double x=0,y=0;int n=0;};map<tuple<int,int,int>,Cell> cells;
 for(;f.read((char*)&t,8);n++){f.read((char*)D.data(),614400);f.read((char*)C.data(),921600);
 double da=0;while(ii+1<(int)I.size() && I[ii].t<t){double dt=min(t,I[ii+1].t)-max(last?last:t,I[ii].t);da-=max(0.,dt)*(I[ii].w[1]+.0058);if(I[ii+1].t>t)break;ii++;}last=t;
 Frame cur;
 for(int y=0;y<240;y++)for(int x=0;x<320;x++){int k=3*(2*y*640+2*x);cur.g[y*320+x]=(C[k]+2*C[k+1]+C[k+2])/4;}
 vector<pair<P,int>> scan;
 for(int v=0;v<480;v+=2)for(int u=0;u<640;u+=2){double z=D[v*640+u]*.001;if(z<.22||z>5)continue;
 double x=(u-320.77072)*z/385.37494,y=(v-236.118)*z/385.37494;
 // Convert depth optical to color optical via the recorded rigid transform.
 double X=x+.0150602,Y=y+.00015166,Z=z+.00009919;
 double cx=X+.003491*Y-.002948*Z,cy=Y-.003491*X+.0002264*Z,cz=Z+.002948*X-.0002264*Y;
 int j=lround((609.5073*cx/cz+323.2661)*.5),i=lround((608.9793*cy/cz+252.6817)*.5);
 if(j>=0&&j<320&&i>=0&&i<240){auto &b=cur.z[i*320+j];if(!b||b>z)b=z;}
 if(v%32==8&&u%12==0&&y<.09&&y>-.95)scan.push_back({{z,-x},int(floor((.17-y)/.25))});
 }
 for(int v=8;v<227;v+=14)for(int u=8;u<307;u+=14){int best=100,idx=0;for(int y=v;y<v+9;y+=2)for(int x=u;x<u+9;x+=2){int k=y*320+x;if(!cur.z[k])continue;
 int xx=0,yy=0,xy=0;for(int dy=-2;dy<=2;dy+=2)for(int dx=-2;dx<=2;dx+=2){int j=k+320*dy+dx,a=cur.g[j+1]-cur.g[j-1],b=cur.g[j+320]-cur.g[j-320];xx+=a*a;yy+=b*b;xy+=a*b;}
 int s=(double(xx)*yy-double(xy)*xy)/(xx+yy+1);if(s>best){best=s;idx=k;}}
 if(idx){int x=idx%320,y=idx/320;double z=cur.z[idx];cur.fs.push_back({x,y,{z,-((2*x-323.2661)/609.5073*z-.01506+.002948*z)}});}}
 vector<pair<P,P>> pairs;
 for(auto ft:prev.fs){P pr=rot(ft.p,-da);if(pr.x<.15)continue;int cx=lround(((-pr.y+.01506-.002948*pr.x)/pr.x*609.5073+323.2661)/2),cy=ft.y;
 int best=INT_MAX,bx=0,by=0;for(int y=max(3,cy-7);y<=min(236,cy+7);y++)for(int x=max(3,cx-15);x<=min(316,cx+15);x++){if(!cur.z[320*y+x]||abs(cur.z[320*y+x]-pr.x)>.35)continue;int sad=0;
 for(int dy=-3;dy<=3;dy+=2)for(int dx=-3;dx<=3;dx+=2)sad+=abs(prev.g[(ft.y+dy)*320+ft.x+dx]-cur.g[(y+dy)*320+x+dx]);if(sad<best){best=sad;bx=x;by=y;}}
 if(best<155){double z=cur.z[by*320+bx];pairs.push_back({ft.p,{z,-((2*bx-323.2661)/609.5073*z-.01506+.002948*z)}});}}
 P dp{};vector<P> ds;for(auto [p,q]:pairs)ds.push_back(p-rot(q,da));
 auto median=[](vector<double> a){if(a.empty())return 0.;nth_element(a.begin(),a.begin()+a.size()/2,a.end());return a[a.size()/2];};
 vector<double>xs,ys;for(P d:ds){xs.push_back(d.x);ys.push_back(d.y);}dp={median(xs),median(ys)};
 for(int it=0;it<3;it++){P a{},b{};int m=0;for(auto [p,q]:pairs)if(sq(p-rot(q,da)-dp)<.0016){a=a+p;b=b+q;m++;}if(m<7)break;a=a*(1./m);b=b*(1./m);double dot=0,cross=0;for(auto [p,q]:pairs)if(sq(p-rot(q,da)-dp)<.0016){p=p-a;q=q-b;dot+=p.x*q.x+p.y*q.y;cross+=q.x*p.y-q.y*p.x;}double ang=atan2(cross,dot);if(abs(ang-da)<.025)da+=.4*(ang-da);dp=a-rot(b,da);}
 pose.p=pose.p+rot(dp,pose.a);pose.a+=da;
 Pose prior=pose;
 // Scan-to-map registration, with a motion prior from RGB-D tracking and gyro.
 for(int it=0;it<4&&n;it++){P delta{};double sum=0,cross=0,dot=0;for(auto [p,l]:scan){P r=rot(p,pose.a),w=r+pose.p;int x=floor(w.x/.09),y=floor(w.y/.09);double best=.12*.12;P err;
 for(int j=-1;j<=1;j++)for(int k=-1;k<=1;k++){auto b=cells.find({x+j,y+k,l});if(b==cells.end())continue;auto &h=b->second;P e={h.x/h.n-w.x,h.y/h.n-w.y};if(sq(e)<best){best=sq(e);err=e;}}
 if(best<.0143){double wt=1/(1+best/.0016);delta=delta+err*wt;cross+=wt*(r.x*err.y-r.y*err.x);dot+=wt*sq(r);sum+=wt;}}
 if(sum<12)break;pose.p=pose.p+delta*(.55/sum)+(prior.p-pose.p)*.15;pose.a+=.35*cross/(dot+1)+.2*(prior.a-pose.a);}
 for(auto [p,l]:scan){P w=rot(p,pose.a)+pose.p;auto &h=cells[{floor(w.x/.09),floor(w.y/.09),l}];if(h.n<120){h.x+=w.x;h.y+=w.y;h.n++;}}
 poses<<n<<" "<<pose.p.x<<" "<<pose.p.y<<" "<<pose.a<<" "<<pairs.size()<<"\n";prev=move(cur);
 } }
