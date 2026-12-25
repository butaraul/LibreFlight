// Other aircraft in the sky and on the ground, and what is left after a crash.
#pragma once
struct Pose{std::vector<m4>m,pm;std::vector<simd_float2>uv;};
struct Path{std::vector<d3>p;double ds=0,L=0;
  // closed smooth loop through the given points, kept above the terrain and below a slope limit
  void build(const std::vector<d3>&c,World&w,double clear,double slope){int n=c.size();std::vector<d3>q;for(int i=0;i<n;i++){d3 a=c[(i+n-1)%n],b=c[i],d=c[(i+1)%n],e=c[(i+2)%n];for(int k=0;k<200;k++){double t=k/200.;q.push_back(.5*(2*b+(d-a)*t+(2*a-5*b+4*d-e)*t*t+(3*b-a-3*d+e)*t*t*t));}}
    L=0;for(size_t i=0;i<q.size();i++){d3 d=q[(i+1)%q.size()]-q[i];d.y=0;L+=simd_length(d);}int m=std::max(16,(int)(L/160));ds=L/m;p.clear();double acc=0,next=0;for(size_t i=0;i<q.size()&&(int)p.size()<m;i++){d3 a=q[i],b=q[(i+1)%q.size()],d=b-a;d.y=0;double l=simd_length(d);while(next<=acc+l&&(int)p.size()<m){p.push_back(a+(b-a)*(l>0?(next-acc)/l:0));next+=ds;}acc+=l;}m=p.size();
    std::vector<double>y(m);for(int i=0;i<m;i++){double h=0;for(int j=-3;j<=3;j++)for(int s=-1;s<=1;s++){d3 u=p[(i+j+m)%m];h=std::max(h,(double)w.gl(u.x+s*350,u.z+s*350));}y[i]=clear<0?p[i].y:std::max(p[i].y,h+clear);}
    for(int k=0;k<2;k++){for(int i=0;i<2*m;i++)y[(i+1)%m]=std::max(y[(i+1)%m],y[i%m]-slope*ds);for(int i=2*m;i>0;i--)y[(i-1)%m]=std::max(y[(i-1)%m],y[i%m]-slope*ds);}
    for(int k=0;k<40;k++){auto o=y;for(int i=0;i<m;i++)y[i]=(o[(i+m-1)%m]+2*o[i]+o[(i+1)%m])/4;}for(int i=0;i<m;i++)p[i].y=y[i];}
  d3 at(double s)const{int n=p.size();s=fmod(s,L);if(s<0)s+=L;double u=s/ds;int i=(int)u;double t=u-i;d3 a=p[(i+n-1)%n],b=p[i%n],d=p[(i+1)%n],e=p[(i+2)%n];return((a*(1-t)*(1-t)*(1-t)+b*(3*t*t*t-6*t*t+4)+d*(-3*t*t*t+3*t*t+3*t+1)+e*t*t*t)/6);}};
struct Craft{int type;int path=-1;double s=0,v=0;V3 off;bool parked=false;double yaw=0;V3 pos,vel;Quat q;double fan=0,gear=0,flap=0;float ab=0;double roll=0;std::vector<double>pv;Pose pose;bool posed=false,hit=false;double wheel=0;};
// a piece of the aircraft after it broke up: a box that bounces, slides and burns
struct Chunk{int piece;V3 pos,vel;Quat q;V3 w;V3 c,h;double m;bool rest=false,wet=false,hit1=false,burnt=false;double fire=0,smoke=0,age=0;double drag=.02;
  template<class F>void step(double dt,F ground){age+=dt;if(rest)return;V3 g{0,0,G};double sp=len(vel);V3 a=g+vel*(-drag*sp);vel+=a*dt;pos+=vel*dt;q.integrate(w,dt);w=w*std::exp(-dt*(.15+(wet?1.5:0)));
    double R=len(h);Ground gd=ground(pos.x,pos.y);if(gd.h+pos.z<-R-1)return;double I=m*(h.x*h.x+h.y*h.y+h.z*h.z)/3*1.1;V3 n=gd.n;int hit=0;double deep=0;
    for(int k=0;k<8;k++){V3 b{k&1?h.x:-h.x,k&2?h.y:-h.y,k&4?h.z:-h.z};V3 r=q.rot(b),p=pos+r;double d=(gd.h+pos.z)*-n.z+dot(r,n)*-1;d=-(dot(p-V3{pos.x,pos.y,-gd.h},n));if(d<=0)continue;hit++;deep=std::max(deep,d);V3 wv=q.rot(w),v=vel+cross(wv,r);double vn=dot(v,n);if(vn<0){V3 rn=cross(r,n);double jn=-(1+(vn<-4?.22:0))*vn/(1/m+dot(rn,rn)/I)*.45;V3 vt=v-n*vn;double lt=len(vt);V3 J=n*jn;if(lt>.05){V3 t=vt*(1/lt);V3 rt=cross(r,t);double jt=std::min((gd.hard?.38:.55)*jn,lt/(1/m+dot(rt,rt)/I)*.45);J=J-t*jt;}vel+=J*(1/m);w+=q.inv(cross(r,J))*(1/I);}}
    if(deep>0){pos+=n*(deep*.35);if(gd.water)wet=true;if(wet){vel=vel*std::exp(-dt*2.5);pos.z+=dt*.8;}}double lw=len(w);if(lw>9)w=w*(9/lw);
    if(hit>=2&&len(vel)<.9&&lw<.5){still+=dt;if(still>.5)rest=true;}else still=0;}
  double still=0;};
