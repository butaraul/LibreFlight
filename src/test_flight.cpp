#include "flight.h"
#include <cstdio>
#include <thread>
#include <vector>
using namespace fm;static int fails=0;
#define CHECK(c,...) do{bool ok=(c);if(!ok)fails++;printf("%s ",ok?"PASS":"FAIL");printf(__VA_ARGS__);puts("");}while(0)
const double DT=1/240.;
static Aircraft air(double h,double v){Aircraft a;a.reset({0,0,-h},0,v,.04);a.gear=0;a.fuel=3500*LB;a.power=30;return a;}
int main(){
  { // published trim point: 502 ft/s, sea level, alpha 2.115 deg, elevator -0.7588 deg (Stevens & Lewis table 3.6-3, xcg .35)
    double al=.03691*R2D,el=-.7588,q=.5*2.377e-3*502*502,W=20490.;double Z=q*300*cz(al,0,el),M=cm(al,el);
    CHECK(std::abs(-Z/W-cos(.03691))<.02,"table lift equals weight at the published trim: %.3f g",-Z/W);CHECK(std::abs(M)<.0035,"table pitching moment is zero at the published trim: %.4f",M);}
  { Aircraft a=air(3000,230);Controls u;u.gearDown=false;Autopilot ap;ap.engage(a);ap.athr=true;ap.ti=.3;ap.spd=230;double mx=0;for(int i=0;i<90/DT;i++){ap.apply(a,u);a.step(u,DT);if(i>30/DT)mx=std::max(mx,std::abs(a.alt()-3000));}
    CHECK(mx<8,"autopilot holds altitude within %.1f m",mx);CHECK(std::abs(a.tas-230)<4,"autothrottle holds %.1f m/s (230)",a.tas);CHECK(std::abs(a.q.roll())<.01,"wings level %.3f deg",a.q.roll()*R2D);}
  { Aircraft a=air(3000,230);Controls u;u.gearDown=false;u.throttle=.35;for(int i=0;i<20/DT;i++)a.step(u,DT);CHECK(std::abs(a.q.roll()*R2D)<2&&std::abs(a.q.pitch()*R2D)<12,"hands off 20 s stays upright: roll %.2f pitch %.2f",a.q.roll()*R2D,a.q.pitch()*R2D);}
  auto top=[](double h,double v0){Aircraft a=air(h,v0);Controls u;u.gearDown=false;u.throttle=1;Autopilot ap;ap.engage(a);for(int i=0;i<240/DT;i++){a.fuel=2500*LB;ap.apply(a,u);a.step(u,DT);}return a;};
  double m0,m11;std::thread t1([&]{m0=top(150,280).mach;}),t2([&]{m11=top(11000,330).mach;});t1.join();t2.join();
  CHECK(m0>1.08&&m0<1.3,"top speed at sea level Mach %.2f (real: about 1.2)",m0);CHECK(m11>1.6&&m11<2.1,"top speed at 36,000 ft Mach %.2f (real: up to 2.0 clean, less with missiles)",m11);
  { Aircraft a=air(3000,290);Controls u;u.gearDown=false;u.throttle=1;u.roll=1;double pk=0;for(int i=0;i<2.5/DT;i++){a.step(u,DT);pk=std::max(pk,a.w.x*R2D);}CHECK(pk>220&&pk<330,"peak roll rate %.0f deg/s",pk);u.roll=0;for(int i=0;i<1.2/DT;i++)a.step(u,DT);CHECK(std::abs(a.w.x*R2D)<6,"roll stops: %.1f deg/s left",a.w.x*R2D);CHECK(std::abs(a.beta*R2D)<3,"sideslip after roll %.2f deg",a.beta*R2D);}
  { Aircraft a=air(3000,290);Controls u;u.gearDown=false;u.throttle=1;a.q=Quat::euler(80*D2R,.02,0);u.pitch=1;double pk=0,am=0,t9=0;for(int i=0;i<6/DT;i++){a.step(u,DT);pk=std::max(pk,a.nz);am=std::max(am,a.alpha*R2D);if(!t9&&a.nz>8)t9=i*DT;}CHECK(pk>8.2&&pk<9.7,"max g %.2f reached 8 g in %.2f s",pk,t9);CHECK(am<27,"AoA in max turn %.1f",am);}
  { Aircraft a=air(5000,140);Controls u;u.gearDown=false;u.throttle=.2;u.pitch=1;double am=0;for(int i=0;i<9/DT;i++){a.step(u,DT);if(a.tas>60)am=std::max(am,a.alpha*R2D);}CHECK(am>20&&am<28.5,"full back stick at low speed: AoA limiter holds %.1f deg",am);CHECK(!std::isnan(a.pos.x),"finite");
    u.roll=1;double b=0;for(int i=0;i<4/DT;i++){a.step(u,DT);b=std::max(b,std::abs(a.beta*R2D));}CHECK(b<14,"rolling at high AoA: sideslip %.1f deg",b);}
  { Aircraft a;a.reset({0,0,-1.75},0,0);Controls u;u.parking=true;for(int i=0;i<10/DT;i++)a.step(u,DT);CHECK(!a.crashed&&len(a.vel)<.02&&len(a.pos-V3{0,0,a.pos.z})<.3,"parked still: speed %.4f moved %.3f height %.2f pitch %.2f deg comp %.2f %.2f",len(a.vel),hypot(a.pos.x,a.pos.y),a.alt(),a.q.pitch()*R2D,a.wh[0].comp,a.wh[1].comp);
    u.parking=false;u.throttle=1;double lift=0,rv=0;int i=0;for(;i<60/DT;i++){if(a.cas/KT>140)u.pitch=.7;a.step(u,DT);if(!a.wow&&a.agl>3){lift=a.pos.x;rv=a.cas/KT;break;}}CHECK(!a.crashed&&lift>350&&lift<1000&&std::abs(a.pos.y)<5,"takeoff run %.0f m, lift-off %.0f kt, %.1f s, drift %.2f m",lift,rv,i*DT,a.pos.y);
    u.pitch=.05;for(int k=0;k<15/DT;k++){if(k*DT>3)u.gearDown=false;a.step(u,DT);}CHECK(!a.crashed&&a.agl>50,"climbs away: %.0f m",a.agl);}
  { Aircraft a;a.fuel=2000*LB;a.reset({0,0,-60},0,75,.13);a.vel={75,0,3.4};a.power=25;Controls u;u.throttle=.33;double td=0;int i=0;for(;i<80/DT;i++){double tgt=a.agl>9?-3.4:-.7,vs=-a.vel.z;if(!a.touches){u.pitch=clamp((tgt-vs)*.12-a.w.y*.5,-.3,.5);u.throttle=a.agl>8?clamp(.34+(76-a.tas)*.05,.05,.7):0.02;}else{if(!td)td=a.pos.x;u.pitch=.0;u.throttle=0;u.brake=a.wh[0].on?.9:0;u.speedbrake=true;}a.step(u,DT);if(len(a.vel)<1)break;}
    CHECK(!a.crashed&&td>0&&len(a.vel)<1.2,"lands and stops: sink %.2f m/s, roll %.0f m, %.0f s %s",a.sinkAtTouch,a.pos.x-td,i*DT,a.crashWhy);}
  { Aircraft a;a.reset({0,0,-300},0,200,-.6);Controls u;for(int i=0;i<10/DT;i++)a.step(u,DT);CHECK(a.crashed,"diving into the ground is a crash");}
  std::vector<std::thread>th;static char buf[8][4096];static int bad[8];
  for(int k=1;k<NPLANES;k++)th.emplace_back([k]{char*o=buf[k];auto chk=[&](bool ok,const char*f,auto...a){if(!ok)bad[k]++;o+=sprintf(o,"%s %-7s ",ok?"PASS":"FAIL",SPECS[k].name);o+=sprintf(o,f,a...);*o++='\n';*o=0;};const Spec&P=SPECS[k];bool jl=P.jetliner;double cr=jl?230:k==4?140:230;
    auto mk=[&](double h,double v){Aircraft a;a.setType(k);a.reset({0,0,-h},0,v,.04);a.gear=0;a.power=30;return a;};
    { Aircraft a=mk(jl?9000:4000,cr);Controls u;u.gearDown=false;Autopilot ap;ap.engage(a);ap.athr=true;ap.ti=.4;ap.spd=cr;double mx=0,h=a.alt();for(int i=0;i<150/DT;i++){ap.apply(a,u);a.step(u,DT);if(i>90/DT)mx=std::max(mx,std::abs(a.alt()-h));}
      chk(mx<15&&std::abs(a.tas-cr)<8&&!std::isnan(a.pos.x),"cruise: height error %.1f m, speed %.0f (%.0f), aoa %.1f, throttle %.2f",mx,a.tas,cr,a.alpha*R2D,u.throttle);
      ap.hdg=1.2;for(int i=0;i<60/DT;i++){ap.apply(a,u);a.step(u,DT);}chk(std::abs(a.q.yaw()-1.2)<.25&&std::abs(a.alt()-h)<60,"autopilot turn: heading %.0f (69), height error %.0f m",a.q.yaw()*R2D,a.alt()-h);}
    auto top=[&](double h,double v0){Aircraft a=mk(h,v0);Controls u;u.gearDown=false;u.throttle=1;Autopilot ap;ap.engage(a);for(int i=0;i<300/DT;i++){a.fuel=P.fuelMax*.4;ap.apply(a,u);a.step(u,DT);}return a;};
    {Aircraft a=top(200,cr),b=top(11000,jl?240:k==4?150:330);double real0[]={0,1.21,1.18,1.22,.58,.62,.6,.56},real1[]={0,2.3,2.2,2.2,.6,.82,.92,.89};chk((jl?a.mach<.9:std::abs(a.mach-real0[k])<.13),"top speed low: Mach %.2f, %.0f kt",a.mach,a.cas/KT);chk(std::abs(b.mach-real1[k])<(jl?.09:k==4?.12:.4),"top speed at 36,000 ft: Mach %.2f (real about %.2f)",b.mach,real1[k]);}
    { Aircraft a=mk(3000,jl?160:k==4?150:270);Controls u;u.gearDown=false;u.throttle=.8;u.roll=1;double pk=0;for(int i=0;i<2.5/DT;i++){a.step(u,DT);pk=std::max(pk,a.w.x*R2D);}u.roll=0;for(int i=0;i<2.5/DT;i++)a.step(u,DT);chk(pk>P.pMax*.6&&pk<P.pMax*1.2&&std::abs(a.w.x*R2D)<3&&std::abs(a.beta*R2D)<5,"roll rate %.0f deg/s, stops at %.1f, sideslip %.1f",pk,a.w.x*R2D,a.beta*R2D);}
    { Aircraft a=mk(3000,jl?200:k==4?175:300);Controls u;u.gearDown=false;u.throttle=1;a.q=Quat::euler((jl?50:75)*D2R,.02,0);u.pitch=1;double pk=0,am=0;for(int i=0;i<8/DT;i++){a.step(u,DT);pk=std::max(pk,a.nz);am=std::max(am,a.alpha*R2D);}chk(pk>P.nzMax*.8&&pk<P.nzMax*1.12&&am<P.aMax+5,"hardest pull %.1f g, aoa %.1f",pk,am);}
    { Aircraft a=mk(4000,P.vapp*KT*1.15);Controls u;u.throttle=.1;u.pitch=1;double am=0;for(int i=0;i<15/DT;i++){a.step(u,DT);if(a.tas>40)am=std::max(am,a.alpha*R2D);}chk(am>P.aMax*.6&&am<P.aMax+6&&std::abs(a.q.roll())<.5,"full back stick when slow: aoa %.1f",am);}
    { Aircraft a;a.setType(k);a.reset({0,0,-(P.w1[2]+.02)},0,0);Controls u;u.parking=true;for(int i=0;i<12/DT;i++)a.step(u,DT);chk(!a.crashed&&len(a.vel)<.05&&a.wow,"parked: height %.2f pitch %.1f struts %.2f %.2f",a.alt(),a.q.pitch()*R2D,a.wh[0].comp,a.wh[1].comp);
      u.parking=false;u.throttle=1;double lift=0,kv=0;for(int i=0;i<80/DT;i++){if(a.cas/KT>P.vr)u.pitch=jl?.55:.6;if(jl&&a.q.pitch()>.2)u.pitch=0;a.step(u,DT);if(!a.wow&&a.agl>P.w1[2]+3){lift=a.pos.x;kv=a.cas/KT;break;}}chk(!a.crashed&&lift>200&&lift<1950,"takeoff run %.0f m at %.0f kt",lift,kv);
      u.pitch=.1;for(int i=0;i<25/DT;i++){if(i>4/DT)u.gearDown=false;u.pitch=clamp((.17-a.q.pitch())*2,-.3,.4);a.step(u,DT);}chk(!a.crashed&&a.agl>80,"climbs away: %.0f m, %.0f kt",a.agl,a.cas/KT);}
    { Aircraft a;a.setType(k);a.fuel=P.fuelMax*.2;double v=P.vapp*KT;a.reset({0,0,-(100+P.w1[2])},0,v,.08);a.vel={v,0,3.6};a.flap=1;a.power=25;Controls u;double td=0,ti=.45;for(int i=0;i<120/DT;i++){double hw=a.agl-P.w1[2],tgt=hw>(jl?16:9)?-3.6:-.8,vs=-a.vel.z;if(!a.touches){u.pitch=clamp((tgt-vs)*(jl?.22:.12)-a.w.y*(jl?1.5:.5),-.35,.6);ti=clamp(ti+(v-a.tas)*.0002,.0,.8);u.throttle=hw>6?clamp(ti+(v-a.tas)*.05,.03,.75):.02;}else{if(!td)td=a.pos.x;u.pitch=0;u.throttle=0;u.brake=a.wh[0].on?1:0;u.speedbrake=true;}a.step(u,DT);if(len(a.vel)<1)break;}
      chk(!a.crashed&&!a.gearOff&&td>0&&len(a.vel)<1.2,"lands: sink %.1f m/s, stops in %.0f m %s",a.sinkAtTouch,a.pos.x-td,a.crashWhy);}
    { Aircraft a=mk(30,P.vapp*KT*1.05);a.flap=1;Controls u;u.gearDown=false;u.throttle=0;for(int i=0;i<90/DT&&!a.crashed;i++){double h=a.agl-2,vs=-a.vel.z;u.pitch=clamp((clamp(-h*.25,-3,-.6)-vs)*(jl?.09:.12)-a.w.y*(jl?1.5:0),-.35,.6);a.step(u,DT);}chk(a.crashed&&!a.broke&&len(a.vel)<4,"belly landing slides to a stop: %s, %.0f m (%.1f m/s)",a.crashWhy,a.pos.x,a.crashVn);}
    { Aircraft a=mk(500,cr);a.q=Quat::euler(0,-.6,0);a.vel=a.q.rot({cr,0,0});Controls u;u.gearDown=false;u.pitch=-.05;for(int i=0;i<15/DT&&!a.crashed;i++)a.step(u,DT);chk(a.broke,"dive breaks up: %.0f m/s into the ground",a.crashVn);}
  });
  for(auto&t:th)t.join();for(int k=1;k<NPLANES;k++){printf("%s",buf[k]);fails+=bad[k];}
  printf("%d failures\n",fails);return fails;}
