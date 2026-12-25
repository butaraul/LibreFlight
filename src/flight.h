// F-16 flight model: 6-DOF rigid body, tabulated aerodynamics, fly-by-wire, engine, landing gear.
// Aero body axes: x forward, y right, z down. Navigation axes: north, east, down (metres). No platform code here.
#pragma once
#include <cmath>
#include <algorithm>
#include <functional>
#include <vector>
#include "aero_tables.h"
#include "planes.h"
namespace fm {
constexpr double PI=3.14159265358979,D2R=PI/180,R2D=180/PI,FT=0.3048,G=9.80665,KT=0.514444,LBF=4.4482216,LB=0.45359237;
struct V3{double x=0,y=0,z=0;V3 operator+(V3 b)const{return{x+b.x,y+b.y,z+b.z};}V3 operator-(V3 b)const{return{x-b.x,y-b.y,z-b.z};}V3 operator*(double s)const{return{x*s,y*s,z*s};}void operator+=(V3 b){x+=b.x;y+=b.y;z+=b.z;}};
inline double dot(V3 a,V3 b){return a.x*b.x+a.y*b.y+a.z*b.z;} inline V3 cross(V3 a,V3 b){return{a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline double len(V3 a){return std::sqrt(dot(a,a));} inline double clamp(double v,double a,double b){return v<a?a:v>b?b:v;} inline double sgn(double v){return v<0?-1:1;}
struct Quat{double w=1,x=0,y=0,z=0;
  V3 rot(V3 v)const{V3 u{x,y,z};V3 t=cross(u,v)*2;return v+t*w+cross(u,t);} V3 inv(V3 v)const{return Quat{w,-x,-y,-z}.rot(v);}
  void integrate(V3 o,double dt){Quat q{w-.5*dt*(x*o.x+y*o.y+z*o.z),x+.5*dt*(w*o.x+y*o.z-z*o.y),y+.5*dt*(w*o.y-x*o.z+z*o.x),z+.5*dt*(w*o.z+x*o.y-y*o.x)};double n=1/std::sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);*this={q.w*n,q.x*n,q.y*n,q.z*n};}
  static Quat euler(double ph,double th,double ps){double a=cos(ph/2),b=sin(ph/2),c=cos(th/2),d=sin(th/2),e=cos(ps/2),f=sin(ps/2);return{a*c*e+b*d*f,b*c*e-a*d*f,a*d*e+b*c*f,a*c*f-b*d*e};}
  double roll()const{return atan2(2*(w*x+y*z),1-2*(x*x+y*y));}double pitch()const{return asin(clamp(2*(w*y-z*x),-1,1));}double yaw()const{return atan2(2*(w*z+x*y),1-2*(y*y+z*z));}};
inline double interp(const double*xs,const double*ys,int n,double x){if(x<=xs[0])return ys[0];for(int i=1;i<n;i++)if(x<xs[i])return ys[i-1]+(ys[i]-ys[i-1])*(x-xs[i-1])/(xs[i]-xs[i-1]);return ys[n-1];}
// ---- tables
inline double ta(const double*r,double al){double s=clamp((al+10)/5,0,11);int k=std::min((int)s,10);double f=s-k;return r[k]+(r[k+1]-r[k])*f;}
template<int N>double tb(const double(&t)[N][12],double s,double al){s=clamp(s,0,N-1);int k=std::min((int)s,N-2);double f=s-k;return ta(t[k],al)*(1-f)+ta(t[k+1],al)*f;}
inline double cx(double al,double el){double s=el/12+2;s=clamp(s,-.2,4.2);int k=(int)clamp(s,0,3);double f=s-k;return ta(T_CX[k],al)*(1-f)+ta(T_CX[k+1],al)*f;}
inline double cm(double al,double el){double s=clamp(el/12+2,-.2,4.2);int k=(int)clamp(s,0,3);double f=s-k;return ta(T_CM[k],al)*(1-f)+ta(T_CM[k+1],al)*f;}
inline double cz(double al,double be,double el){return ta(T_CZ[0],al)*(1-(be*D2R)*(be*D2R))-.19*el/25;}
inline double cl(double al,double be){return tb(T_CL,std::abs(be)/5,al)*sgn(be);} inline double cn(double al,double be){return tb(T_CN,std::abs(be)/5,al)*sgn(be);}
inline double thr(const double(&t)[6][6],double h,double m){h=clamp(h/10000,0,5.0);m=clamp(m*5,0,5);int i=std::min((int)h,4),k=std::min((int)m,4);double a=h-i,b=m-k;return(t[k][i]*(1-a)+t[k][i+1]*a)*(1-b)+(t[k+1][i]*(1-a)+t[k+1][i+1]*a)*b;}
struct Atmos{double rho,a,p,T;}; // SI
inline Atmos atmos(double h){double T,p;if(h<11000){T=288.15-.0065*h;p=101325*pow(T/288.15,5.25588);}else{T=216.65;p=22632.1*exp(-(h-11000)/6341.62);}return{p/(287.053*T),sqrt(1.4*287.053*T),p,T};}

struct Controls{double pitch=0,roll=0,yaw=0,throttle=0,brake=0;bool gearDown=true,speedbrake=false,parking=false;}; // pitch + = pull, roll + = right, yaw + = right
struct Ground{double h=0;V3 n{0,0,-1};bool hard=true,water=false;}; // height (m, up) and unit normal in NED
struct Wheel{V3 p;double k,c,travel,r=.33;double comp=0,rate=0,load=0,spin=0,slip=0;bool on=false;};
struct Aircraft{
  // state
  V3 pos;V3 vel;Quat q;V3 w;                 // NED m, NED m/s, attitude, body rates rad/s
  double power=0,fuel=7000*LB,el=0,ail=0,rud=0,lef=0,flap=0,sb=0,gear=1,nws=0,nzI=0;
  V3 wind,gust; bool crashed=false;const char*crashWhy="";double sinkAtTouch=0;int touches=0;
  // outputs
  double alpha=0,beta=0,mach=0,qbar=0,tas=0,cas=0,nz=1,ny=0,nx=0,thrustN=0,ff=0,agl=0,mass=12000,buffet=0,rpm=0,ab=0,nozzle=1;bool wow=false;
  Wheel wh[3]={{{3.02,0,1.917},1.6e5,1.6e4,.25},{{-.56,-1.22,1.80},4.4e5,4.0e4,.25},{{-.56,1.22,1.80},4.4e5,4.0e4,.25}};
  const Spec*T=&SPECS[0];bool f16=true;double sweep=0;          // aircraft type
  // damage: lift lost on each wing (0..1), landing gear torn off, sliding on the belly, engines out
  double lost[2]={0,0};bool gearOff=false,engineOut=false,water=false;double scrape=0;V3 scrapeAt,crashVel,crashN{0,0,-1};double crashVn=0;bool broke=false;int wingHit=0;
  std::vector<V3> body={{7.6,0,.3},{-5.3,0,.52},{-2.6,-.6,1.2},{-2.6,.6,1.2},{-1.5,-4.9,0},{-1.5,4.9,0},{-4.5,-2.8,.26},{-4.5,2.8,.26},{2,0,.88},{-5.5,0,-3.1}};
  double S=300*FT*FT,B=30*FT,C=11.32*FT,EMPTY=20900*LB; // empty + pilot + 4 missiles
  void setType(int i){T=&SPECS[i];f16=i==0;if(f16)return;const Spec&P=*T;S=P.S;B=P.b;C=P.c;EMPTY=P.empty;fuel=P.fuelMax*.45;double m=EMPTY+fuel,L=P.w0[0]-P.w1[0],fn=-P.w1[0]/L;   // share of the weight on the nose wheel
    double st=P.sit;auto W=[&](int k,const double*w,double sy,double share){wh[k].p={w[0],w[1]*sy,w[2]};wh[k].r=w[3];wh[k].k=m*G*share/st;wh[k].c=.75*std::sqrt(wh[k].k*m*share);wh[k].travel=st*2.6;};W(0,P.w0,1,fn);W(1,P.w1,-1,(1-fn)/2);W(2,P.w1,1,(1-fn)/2);
    double h=P.b/2,n=P.w0[0]+P.len*.14,t=n-P.len,z=P.w1[2];body={{n,0,0},{t,0,-z*.2},{P.w0[0]*.6,0,z*.5},{t*.55,-P.fw*.5,z*.45},{t*.55,P.fw*.5,z*.45},{-P.tip[2],-h,-P.tip[1]},{-P.tip[2],h,-P.tip[1]},{t*.95,0,-z*1.8}};}
  std::function<Ground(double n,double e)> ground=[](double,double){return Ground{};};
  double alt()const{return-pos.z;}
  void reset(V3 p,double hdg,double speed,double pitch=0){pos=p;q=Quat::euler(0,pitch,hdg);vel=q.rot({speed,0,0});w={};el=ail=rud=nws=nzI=0;crashed=false;touches=0;sb=0;lost[0]=lost[1]=0;gearOff=engineOut=water=broke=false;scrape=0;wingHit=0;for(auto&W:wh){W.comp=W.rate=W.load=0;W.on=false;}}
  static double machLift(double m){static const double x[]={0,.6,.85,.95,1.05,1.2,1.6,2.0},y[]={1,1.03,1.12,1.17,1.15,1.03,.84,.70};return interp(x,y,8,m);}
  static double waveDrag(double m){static const double x[]={0,.86,.92,1.0,1.08,1.2,1.6,2.0},y[]={0,0,.005,.020,.0275,.0275,.0245,.0225};return interp(x,y,8,m);}
  double genThrust(double h,double m,double pw)const{double sg=atmos(h).rho/1.225,l,x;const Spec&P=*T;m=std::max(m,0.);
    if(P.fan)l=P.Tmil*pow(sg,.8)*std::max(1-.85*m+.33*m*m,.2);else l=P.Tmil*.95*pow(sg,.78)*(1-.12*m+.12*m*m)*clamp(2.6-m,.2,1);double i=l*.045-.02*P.Tmil*m*sg;x=P.ab?P.Tab*.95*pow(sg,.70)*(1+.31*m*m*clamp((h+2500)/9000,.2,1))*clamp(3.4-m,.2,1):l;
    return pw<50?i+(l-i)*pw*.02:l+(x-l)*(pw-50)*.02;}
  double maxThrust(double h,double m,double pw)const{if(!f16)return genThrust(h,m,pw); // N ; tables are for the F100, scaled to the F110-GE-100
    double hf=h/FT,i=thr(T_IDLE,hf,m),l=thr(T_MIL,hf,m),x=thr(T_MAX,hf,m);if(m>1){double g=.85*clamp((h-500)/9000,.05,1);double r=1+g*(std::min(m,1.75)-1)-1.3*std::max(0.,m-1.75);l*=1+.3*(std::min(m,1.6)-1);x*=r;}
    if(hf>50000){double s=atmos(h).p/atmos(50000*FT).p;i*=s;l*=s;x*=s;}
    return 1.2*LBF*(pw<50?i+(l-i)*pw*.02:l+(x-l)*(pw-50)*.02);}
  void step(const Controls&u,double dt){ if(crashed){vel=vel*std::exp(-3*dt);w=w*std::exp(-4*dt);return;}
    mass=EMPTY+fuel;double slug=mass/14.5939; // inertia tables in slug ft^2
    double ms=.75+.25*mass/(20500*LB);double Ix=9496*ms*1.35581795,Iy=55814*ms*1.35581795,Iz=63100*ms*1.35581795,Ixz=982*1.35581795,Heng=160*1.35581795;(void)slug;const Spec&P=*T;if(!f16){Ix=mass*sqr(P.kx*B);Iy=mass*sqr(P.ky*P.len);Iz=mass*sqr(P.kz*(B+P.len)/2);Ixz=0;Heng=0;}
    V3 air=q.inv(vel-wind-gust);tas=len(air);double Vt=std::max(tas,1.0);Atmos A=atmos(alt());mach=tas/A.a;qbar=.5*A.rho*tas*tas;
    alpha=tas>3?atan2(air.z,air.x):0;beta=tas>3?asin(clamp(air.y/Vt,-1,1)):0;double al=alpha*R2D,be=beta*R2D;
    double qc=A.p*(pow(1+.2*mach*mach,3.5)-1);if(mach>1)qc=A.p*(166.921*pow(mach,7)/pow(7*mach*mach-1,2.5)-1);cas=340.294*sqrt(5*(pow(qc/101325+1,2./7)-1));
    double ph=q.roll(),th=q.pitch(),kias=cas/KT;
    // --- engine
    double tc=u.throttle<=.77?64.94*u.throttle:217.38*u.throttle-117.38;if(!P.ab)tc=50*u.throttle;if(fuel<=0||engineOut)tc=0;
    {double p1,t;auto rt=[](double d){return d<=25?1.:d>=50?.1:1.9-.036*d;};if(tc>=50){if(power>=50){t=5;p1=tc;}else{p1=60;t=rt(p1-power);}}else{if(power>=50){t=5;p1=40;}else{p1=tc;t=rt(p1-power);}}if(P.jetliner)t*=.55;power=clamp(power+t*(p1-power)*dt,0,100);}
    bool run=fuel>0&&!engineOut;thrustN=run?maxThrust(alt(),mach,power):0;ab=P.ab&&run?clamp((power-52)/48,0,1):0;rpm=run?70+30*std::min(power,50.)/50:std::max(rpm-10*dt,15.);nozzle=power>50?.35+.65*ab:.9-.75*clamp(power/45,0,1);
    ff=fuel>0?(std::max(thrustN,0.)/LBF*(ab>0?.74+1.25*ab:P.fan?.36+.22*mach:.74)+(P.fan?P.Tmil/900:950)):0;fuel=std::max(0.,fuel-ff*LB/3600*dt); // lb/h
    // --- slow surfaces
    auto mv=[&](double&v,double t,double r){v+=clamp(t-v,-r*dt,r*dt);};
    mv(gear,u.gearDown?1:0,P.jetliner?1/11.:1/5.);mv(sb,u.speedbrake?1:0,.8);if(f16)mv(flap,(u.gearDown||kias<160)&&kias<370?1:0,.5);else mv(flap,clamp(P.jetliner?(kias<P.vapp*1.13?1.:kias<P.vapp*1.75?(P.vapp*1.75-kias)/(P.vapp*.62):0.)*(onGroundT<=0&&!u.gearDown?.65:1.):(u.gearDown||kias<P.vapp*1.1)&&kias<280?1.:0.,0,1),P.jetliner?.06:.3);bool onG=wow;
    {double m=mach;mv(sweep,P.id[1]=='1'&&P.id[2]=='4'?clamp((m-.42)/.45,0,1):0,.12);}bool lander=P.jetliner&&onG&&touches>0&&u.throttle<.2;if(lander)mv(sb,1,1.2);onGroundT=onG?2:onGroundT-dt;
    mv(lef,onG&&tas<60?-2:clamp(1.38*al+9.05*qbar/A.p*-1+1.45,-2,25),25);
    // --- aerodynamic coefficients at current surfaces
    double kM=machLift(mach);double dG[9]={0,.5,0,f16?0.:-6.,.12,P.jetliner?-.45:-.36,P.jetliner?-20.:-7.,P.jetliner?-.28:-.38,-.03};auto damp=[&](int i){return f16?ta(T_DAMP[i],al):dG[i];};double cq=C*w.y/(2*Vt),b2v=B/(2*Vt);
    double shift=.065*clamp((mach-.9)/.2,0,1)+.03; // aerodynamic centre behind the CG (fraction of chord)
    double ge=1;if(agl<B&&tas>20)ge=1+.07*sqr(1-agl/B);
    double CZb=(cz(al,be,0)*kM-.32*flap*clamp(1-std::max(0.,al-18)/12,0,1))*ge+cq*damp(3),CLift=-CZb;
    double extraD=waveDrag(mach)+.0045+.024*gear+.042*sb+.030*flap,CLA=3.9*kM;
    if(!f16){ // lift curve with a soft stall, parabolic drag, drag rise near Mach 1; the F-14 trades span for speed as the wings sweep
      double CLa=P.CLa*(1-.36*sweep)*kM,K=P.K*(1+1.7*sweep),Mdd=P.Mdd+.08*sweep,lm=P.CLm*(1-.18*sweep)*(1-.12*clamp((mach-.6)/.3,0,1)),dm=P.dCLf*flap,l0=P.CL0+dm+CLa*alpha,hi=lm+dm*.85,lo=-lm*.7;double x=(l0-hi)/.22;double CL=x>-3?hi+.22*(x<0?-std::log1p(std::exp(-std::max(x,-3.))):-std::log1p(std::exp(-x))):l0;CL=std::max(CL,lo);double st=clamp((al-P.aMax-6)/14,0,1)+clamp((-al-P.aMax-2)/14,0,1);CL=CL*(1-st)+.95*sin(2*alpha)*st;CL*=ge*(1-(P.jetliner?.62:.08)*sb*(onG?1:.35))*(1-.5*(lost[0]+lost[1]));
      double CD=P.CD0+K*sqr(CL-P.CL0*.6)*(agl<B?1-.3*(1-clamp(agl/B,0,1)):1)+st*1.3*sqr(sin(alpha))+P.CDw*clamp((mach-Mdd)/(P.jetliner||P.fan?.10:.2),0,1.6)*(P.jetliner||P.fan?1:clamp(1.25-.2*mach,.75,1))+(P.jetliner?.018:.022)*gear+(P.jetliner?.045:.05)*sb+.045*flap*(P.jetliner?1.:.8)+.05*(lost[0]+lost[1])+.6*be*be*D2R*D2R;
      CZb=-CL*cos(alpha)-CD*sin(alpha)+cq*damp(3);extraD=-CL*sin(alpha)+CD*cos(alpha);CLA=CLa;(void)CLift;}
    double CXe=f16?cx(al,el)+cq*damp(0)-extraD*cos(alpha):-extraD;double CZe=f16?CZb-.19*el/25*kM-extraD*sin(alpha):CZb-.10*el/25;(void)CLift;
    double fa=clamp(1.08-.28*std::max(0.,mach-.75),.55,1); // control power falls when supersonic
    double CYs=-.02*be*1.0,CY=CYs+.021*ail/20+.086*rud/30*fa+b2v*(damp(1)*w.z+damp(2)*w.x);
    double cma=P.jetliner?-1.05:-.35-.5*clamp((mach-.9)/.2,0,1),cme=P.jetliner?.95:.62;auto cmT=[&](double e){return f16?cm(al,e):cma*(alpha-.04)-cme*e/25;}; // elevator + = trailing edge down
    double cmBase=f16?cq*damp(6)+CZb*shift-.012*gear:cq*damp(6)-.01*gear-.03*flap;double Cm=cmT(0)+(cmT(el)-cmT(0))*fa+cmBase;
    double wl=(lost[1]-lost[0])*(f16?-CZb:std::abs(CZb))*.21;double Clb=(f16?cl(al,be):-.11*beta)+b2v*(damp(4)*w.z+damp(5)*w.x)+wl,Cnb=(f16?cn(al,be):.13*beta)+b2v*(damp(7)*w.z+damp(8)*w.x)+(lost[1]-lost[0])*-.012;
    double sa=clamp(be/10+3,0,6),lA=tb(T_DLDA,sa,al)*fa,lR=tb(T_DLDR,sa,al)*fa,nA=tb(T_DNDA,sa,al)*fa,nR=tb(T_DNDR,sa,al)*fa;if(!f16){double q=1-.5*(lost[0]+lost[1]);lA=(P.jetliner?-.075:-.05)*fa*q;lR=.008*fa;nA=.002*fa;nR=(P.jetliner?-.075:-.07)*fa;}
    double Cl=Clb+lA*ail/20+lR*rud/30,Cn=Cnb+nA*ail/20+nR*rud/30;
    double QS=qbar*S;V3 Fa{QS*CXe,QS*CY,QS*CZe};
    if(std::abs(al)>45&&tas>3){double k=clamp((std::abs(al)-45)/20,0,1);V3 dr=air*(-1.0/Vt*QS*1.9);Fa=Fa*(1-k)+dr*k;}
    V3 Ma{QS*B*Cl,QS*C*Cm,QS*B*Cn};
    V3 F=Fa+V3{thrustN,0,0},M=Ma;
    V3 gb=q.inv({0,0,G});V3 sf=F*(1/mass);              // specific force without wheels
    double nzAero=-Fa.z/(mass*G);
    // --- fly-by-wire: g / AoA-limited pitch, roll rate, sideslip; solved through the tables
    { double cc=cos(th)*cos(ph),amax=f16?(u.gearDown?20.5:25.0):P.aMax*(u.gearDown&&!P.jetliner?.85:1);
      double nzMax=std::min(P.nzMax,interp((const double[]){0,f16?14.5:amax*.85,amax+.8},(const double[]){P.nzMax+.3,P.nzMax,1.0},3,al)),nzMin=P.nzMin;
      double neutral=clamp(cos(th),-1,1);if(std::abs(ph)>PI/2)neutral=cos(th)*.6;else if(P.jetliner)neutral=cos(th)/std::max(cos(ph),.82); // near-hands-off flight path
      double na=std::max(QS*CLA/(mass*G),f16?2.5:1.2);  // g per radian of AoA
      double av=clamp(na*(amax+3)*D2R,std::min(1.6,P.nzMax),P.nzMax),an=std::max(nzMin,-na*10*D2R);           // stick travel spans the g that is available at this speed
      double sp=clamp(u.pitch,-1,1);double cmd=sp>=0?neutral+sp*(std::max(av,neutral+.3)-neutral):neutral+sp*(neutral-an);cmd=clamp(cmd,nzMin,nzMax);
      double gV=G/std::max(Vt,45.),fly=onG?0:1;
      double ax=sf.x+gb.x,az=sf.z+gb.z;double drift=-(cos(alpha)*az-sin(alpha)*ax)/std::max(Vt,45.); // pitch rate that keeps AoA constant
      double qc=drift+(cmd-nzAero)/na*3.0,qhi=drift+1.5*(amax-al)*D2R,qlo=drift+1.5*(-9-al)*D2R;qc=clamp(qc,qlo,std::max(qhi,qlo));(void)gV;(void)fly;(void)cc;
      if(onG)qc=sp*(P.jetliner?.075:.24)*clamp((kias-(f16?70:P.vr*.55))/(P.vr*.4),0,1);
      double kq=P.jetliner?clamp(1.0+qbar/14000,1.0,2.2):clamp(2.2+qbar/9000,2.2,6.0),mreq=(kq*(qc-w.y)*Iy-(Iz-Ix)*w.z*w.x+Ixz*(w.x*w.x-w.z*w.z)*-1)/std::max(QS*C,1.);
      double e=el;for(int i=0;i<3;i++){double f0=cmT(0)+(cmT(e)-cmT(0))*fa+cmBase,sl=(cmT(e+1)-cmT(e-1))*.5*fa;sl=std::min(sl,-.002);e=clamp(e+(mreq-f0)/sl,-25,25);}
      if(qbar<1500){double k=qbar/1500;e=e*k-(1-k)*sp*20;}
      mv(el,e,P.jetliner?40:60);
      double pmax=P.pMax*(u.gearDown?(P.jetliner?.85:.55):1.)*clamp(qbar/9000,.25,1)*clamp(1.25-al/(amax+3),.25,1)*D2R,pc=clamp(u.roll,-1,1)*pmax,ca=cos(alpha),sn=sin(alpha);
      double bc=-clamp(u.yaw,-1,1)*(u.gearDown?9:6)*D2R*clamp(1.3-al/25,.2,1)*clamp(9000/std::max(qbar,1.),.15,1);
      // roll about the velocity vector
      double ay=sf.y+gb.y,pb=pc*ca,rc=(pb*sn+ay/Vt+1.8*(beta-bc))/std::max(ca,.4);if(onG)rc=0;
      double kp=P.jetliner?1.6:4.5,kr=P.jetliner?1.0:3.0;double Lr=(kp*(pb-w.x)*Ix-Ixz*kr*(rc-w.z)-(Iy-Iz)*w.y*w.z)/std::max(QS*B,1.)-Clb,Nr=(kr*(rc-w.z)*Iz-Ixz*kp*(pb-w.x)-(Ix-Iy)*w.x*w.y)/std::max(QS*B,1.)-Cnb;
      double det=lA*nR-lR*nA;double da,dr;if(std::abs(det)>2e-4){da=(Lr*nR-lR*Nr)/det*20;dr=(lA*Nr-nA*Lr)/det*30;}else{da=Lr/std::min(lA,-.004)*20;dr=0;}
      if(onG){dr=-u.yaw*30;if(kias<60)da=-u.roll*20;}if(wingHit){da=clamp(da,-21.5,21.5);}
      mv(ail,clamp(da,-21.5,21.5),80);mv(rud,clamp(dr,-30,30),120);
      mv(nws,onG?u.yaw*interp((const double[]){0,8,25,45},(const double[]){P.jetliner?60.:32,P.jetliner?30.:24,P.jetliner?5.:7,P.jetliner?1.5:2.5},4,tas):0,60); }
    // --- landing gear
    wow=false;Ground gc=ground(pos.x,pos.y);agl=alt()-gc.h;double minAgl=agl;
    double ms12=mass/12000;scrape=std::max(0.,scrape-dt*6);
    if(agl<60+T->len){
      for(int i=0;i<3;i++){Wheel&W=wh[i];if(gear<.95||gearOff){W.comp=W.load=0;W.on=false;W.spin*=exp(-dt);continue;}
        V3 r=W.p,wp=pos+q.rot(r);Ground g=ground(wp.x,wp.y);double d=(g.h+wp.z)*-g.n.z; // penetration of the unloaded tyre
        if(d<=0){W.comp*=exp(-20*dt);W.on=false;W.load=0;W.spin*=exp(-.3*dt);continue;}
        V3 v=vel+q.rot(cross(w,r));double vn=dot(v,g.n);bool first=!W.on;W.on=true;wow=true;W.rate=-vn;
        if(first&&!onG){touches++;sinkAtTouch=std::max(-vn,0.);if(-vn>T->sink||(!g.hard&&tas>85)||g.water){gearOff=true;crashWhy="Landing gear collapsed";}}
        double fn=W.k*std::min(d,W.travel)+(d>W.travel?W.k*12*(d-W.travel):0)-W.c*vn;fn=clamp(fn,0,1.2e6*ms12);W.comp=std::min(d,W.travel);W.load=fn;
        V3 fwd=q.rot({1,0,0});if(i==0){double a=nws*D2R;fwd=q.rot({cos(a),sin(a),0});}fwd=fwd-g.n*dot(fwd,g.n);fwd=fwd*(1/len(fwd));V3 side=cross(fwd,g.n);
        double vf=dot(v,fwd),vs=dot(v,side);double mu=g.hard?.8:.5,roll=g.hard?.018:.09,br=i?std::max(u.brake,u.parking?1.:0.)*(g.hard?.48:.35):0;
        double fs=-mu*fn*clamp(vs/std::max(.6,.10*std::abs(vf)),-1,1),fl=-(roll+br)*fn*clamp(vf/.4,-1,1);double cap=mu*fn,m2=sqrt(fs*fs+fl*fl);if(m2>cap){fs*=cap/m2;fl*=cap/m2;}
        W.slip=std::abs(vs);double sp=vf/W.r;W.spin+=(sp-W.spin)*std::min(1.,dt*12);
        V3 f=q.inv(g.n*fn+side*fs+fwd*fl);F+=f;V3 rc=r;rc.z-=W.comp;M+=cross(rc,f);}
      // airframe on the ground: a wing tip can snap off, a flat arrival slides, anything harder breaks the aircraft up
      for(auto&b:body){bool tip=std::abs(b.y)>B*.36;if(tip&&lost[b.y>0]>.3)continue;V3 p=pos+q.rot(b);Ground g=ground(p.x,p.y);double d=g.h+p.z;minAgl=std::min(minAgl,-d);if(d>0){V3 v=vel+q.rot(cross(w,b));double vn=-dot(v,g.n),vt=len(v+g.n*vn);
          double vc=-dot(vel,g.n);bool hard=vc>(P.jetliner?7.5:10)||vn>20||(vt>38&&dot(g.n,{0,0,-1})<.93)||(vt>45&&std::abs(ph)>1.1)||(vt>110&&vc>4.5);
          if(tip&&!hard&&(vn>3.5||vt>45)){lost[b.y>0]=.75;wingHit=b.y>0?2:1;crashWhy="Lost a wing";continue;}
          if(hard){breakUp(g.water?"Hit the water":"Hit the ground",v,g.n,vn);water=g.water;}
          if(g.water)water=true;if(vt>12){engineOut=true;if(!gearOff&&gear>.5&&!tip&&b.x<0&&vt>30&&onG==false)gearOff=true;}
          V3 f=g.n*clamp((5e1*d+5*vn)*mass,0,2.5e2*mass);if(vt>.1){double k=(g.water?.9:g.hard?.42:.62)*len(f)/std::max(vt,1.);f+=(v+g.n*vn)*-k;scrape=std::max(scrape,std::min(1.,vt/40));scrapeAt=p;}f=q.inv(f);F+=f;M+=cross(b,f);}}
      if(scrape>0&&!crashed&&len(vel)<2.2&&(gearOff||gear<.5||lost[0]+lost[1]>0)){crashed=true;crashVel=vel;crashWhy=water?"Down in the water":lost[0]+lost[1]>0?"Lost a wing":gearOff&&gear>.5?"Landing gear collapsed":"Belly landing";}
    }
    // --- integrate
    V3 acc=F*(1/mass);nx=acc.x/G;ny=acc.y/G;nz=-acc.z/G;
    double p=w.x,qq=w.y,r=w.z,Gm=Ix*Iz-Ixz*Ixz;double L=M.x+(Iy-Iz)*qq*r+Ixz*p*qq,N=M.z+(Ix-Iy)*p*qq-Ixz*qq*r+Heng*qq*-1;
    V3 wd{(Iz*L+Ixz*N)/Gm,(M.y+(Iz-Ix)*p*r-Ixz*(p*p-r*r)+Heng*r)/Iy,(Ixz*L+Ix*N)/Gm};w+=wd*dt;w.x=clamp(w.x,-7,7);w.y=clamp(w.y,-3,3);w.z=clamp(w.z,-3,3);
    vel+=(q.rot(acc)+V3{0,0,G})*dt;
    if(wow&&(u.parking||u.brake>.6)&&len(vel)<.25&&thrustN<5*mass){vel.x=vel.y=0;w.z=0;}
    pos+=vel*dt;q.integrate(w,dt);
    buffet=clamp((al-14)/10,0,1)*clamp(qbar/6000,0,1)+.5*sb*clamp(qbar/25000,0,1)+.35*clamp(1-std::abs(mach-.97)/.05,0,1);
    if(alt()<gc.h-1.5&&!crashed){breakUp(gc.water?"Hit the water":"Hit the ground",vel,gc.n,-dot(vel,gc.n));water=gc.water;}
  }
  void breakUp(const char*why,V3 v,V3 n,double vn){if(crashed)return;crashed=broke=true;crashWhy=why;crashVel=v;crashN=n;crashVn=vn;}
  static double sqr(double v){return v*v;}double onGroundT=2;
};
// Simple autopilot: holds altitude, heading and optionally speed.
struct Autopilot{bool on=false,athr=false;double alt=0,hdg=0,spd=0,ti=0;
  void engage(const Aircraft&a){on=true;ti=std::min(.5,.2+a.tas/1000);alt=a.alt();hdg=a.q.yaw();spd=a.tas;}
  void apply(const Aircraft&a,Controls&u){if(!on)return;double vs=-a.vel.z,vc=clamp((alt-a.alt())*.18,-.12*a.tas,.12*a.tas);double e=hdg-a.q.yaw();e=atan2(sin(e),cos(e));
    bool jl=a.T->jetliner;double bc=clamp(e*(jl?clamp(a.tas*.0085,.5,2.):1.5),jl?-.45:-.6,jl?.45:.6),ph=a.q.roll();u.roll=clamp((bc-ph)*(jl?3.0:.9)-a.w.x*(jl?4.0:.15),-.5,.5);double need=1/std::max(cos(ph),.5)-cos(a.q.pitch());double gn=clamp(a.T->nzMax-1,1.5,8);u.pitch=clamp(((vc-vs)*(a.T->jetliner?.05:.14)+(a.T->jetliner&&std::abs(ph)<.6?0:need))/gn,-.25,.35);u.yaw=0;
    if(athr){double de=spd-a.tas;ti=clamp(ti+de*.00002,0,.76);u.throttle=clamp(ti+de*.03,0,1);}}};
}
