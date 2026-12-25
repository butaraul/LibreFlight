// Every aircraft you can fly: size, weight, thrust, aerodynamics and where things are. SI units, body axes x forward, y right, z down.
#pragma once
namespace fm {
struct Spec{
  const char*id,*name,*full,*line;   // file id, short name, title, one line for the menu
  bool ab,jetliner;                  // has afterburner ; airliner handling
  double S,b,c,empty,fuelMax,Tmil,Tab; bool fan; // wing area, span, mean chord, empty + crew + load (kg), fuel (kg), thrust dry/afterburner (N), high bypass fans
  double nzMax,nzMin,aMax,pMax;      // g limits, angle of attack limit (deg), roll rate (deg/s)
  double CL0,CLa,CLm,dCLf,CD0,K,Mdd,CDw; // lift curve (per rad), max lift, flap lift, drag polar, drag rise Mach, wave drag
  double kx,ky,kz;                   // radii of gyration as a fraction of span, length, mean of both
  double len,fw;                     // length, half width of the fuselage
  double vr,vapp,vmax;               // rotate, approach and maximum speed, knots
  double sink;                       // landing gear breaks above this (m/s)
  double sit;                        // tyre + strut compression when parked (m)
  double w0[4],w1[4];                // nose wheel, right main wheel: x,y,z of the ground contact, radius
  double eye[3];                     // pilot's eye: right, up, aft
  double hud[5];                     // combiner glass: up, aft of the centre, half width, half height, lean ; half width 0 = none
  double noz[3],nozR;int nEng;double noz2[3]; // right nozzle (right, up, aft), radius, number of engines ; second pair
  double tip[3];                     // right wing tip light
  double cam;                        // chase distance
};
static const Spec SPECS[]={
 {"f16","F-16","F-16C","Light, sharp, nine g",true,false, 27.87,9.144,3.45,9480,3175,79000,129000,false, 9,-3,25,300, 0,3.9,1.6,.32,.02,.12,.9,.0275, .2,.2,.2, 15,1.1, 150,140,800, 6.5,.12, {3.02,0,1.917,.23},{-.56,1.22,1.80,.33}, {0,.81,-4.105},{.792,-4.60,.086,.077,.03}, {0,.05,6.4},.45,1,{0,0,0}, {4.95,0,2.3},17},
 {"f15","F-15","F-15C","Big twin, huge thrust",true,false, 56.5,13.05,4.86,13900,6100,130000,208000,false, 9,-3,30,230, .02,3.7,1.65,.38,.0195,.145,.92,.0225, .19,.24,.27, 19.4,1.9, 150,140,800, 6.5,.14, {4.43,0,2.11,.27},{-.85,1.56,2.2,.45}, {0,1.25,-6.15},{1.20,-6.75,.10,.085,.03}, {.78,.05,7.1},.50,2,{0,0,0}, {6.3,.35,1.6},22},
 {"f14","F-14","F-14B","Swing wings, off a carrier",true,false, 52.5,19.54,2.99,20600,7350,143000,240000,false, 7,-2.4,24,170, .05,5.0,1.75,.75,.021,.062,.86,.027, .14,.24,.26, 19.1,2.0, 135,132,777, 8,.14, {5.33,0,2.68,.29},{-1.6,2.47,2.74,.46}, {0,.89,-5.92},{.80,-6.50,.10,.085,.03}, {1.48,-.71,7.7},.52,2,{0,0,0}, {9.5,.25,1.5},24},
 {"mig29","MiG-29","MiG-29","Turns harder than it should",true,false, 38,11.36,3.77,11700,3500,99000,163000,false, 9,-3,28,270, .02,3.9,1.7,.38,.0205,.128,.9,.025, .2,.24,.26, 17.3,1.6, 140,140,790, 6.5,.13, {2.96,0,2.31,.28},{-.73,1.67,2.27,.42}, {0,.90,-4.65},{.88,-5.33,.09,.085,.03}, {.84,-.56,5.75},.48,2,{0,0,0}, {5.7,.0,1.8},20},
 {"a10","A-10","A-10","Slow, straight wings, tough",false,false, 47,17.53,2.73,12600,4990,80600,0,true, 7.3,-3,20,140, .2,5.2,1.9,.5,.033,.060,.62,.08, .16,.23,.26, 16.3,1.2, 125,120,420, 7,.14, {4.82,-.31,1.03,.33},{-.38,2.68,1.74,.5}, {0,.95,-2.85},{.90,-3.45,.10,.085,.03}, {1.35,1.05,4.6},.45,2,{0,0,0}, {8.9,.1,.4},20},
 {"b737","737","Boeing 737-800","Short-haul airliner",false,true, 124.6,35.8,3.96,51500,20800,234000,0,true, 2.5,-1,15,22, .25,5.5,1.55,.95,.0195,.041,.81,.08, .125,.19,.24, 39.5,1.95, 138,140,340, 4.5,.25, {14.75,0,3.34,.36},{-1.04,2.88,3.46,.51}, {-.51,.93,-16.43},{0,0,0,0,0}, {5.19,-1.6,-1.2},.7,2,{0,0,0}, {17.6,.9,4.0},46},
 {"b747","747","Boeing 747-400","Four engines, 270 tonnes",false,true, 525,64.4,8.32,209000,173000,1104000,0,true, 2.5,-1,15,15, .22,5.3,1.5,1.0,.0170,.046,.875,.09, .15,.18,.235, 70.6,3.3, 155,148,365, 4.5,.28, {23.29,0,4.6,.63},{-2.47,3.71,4.24,.62}, {-.55,5.0,-25.35},{0,0,0,0,0}, {11.9,-1.9,-4.5},1.05,4,{20.8,-1.0,3.6}, {31.6,1.6,12},86},
 {"a380","A380","Airbus A380","The biggest one there is",false,true, 845,79.75,12.3,317000,250000,1244000,0,true, 2.5,-1,15,14, .24,5.0,1.5,1.05,.0150,.048,.885,.09, .14,.17,.22, 72.7,3.6, 145,138,340, 4.5,.30, {27.01,0,5.3,.69},{-2.88,4.09,5.64,.69}, {-.54,2.50,-28.93},{0,0,0,0,0}, {14.9,-1.5,-4.4},1.2,4,{25.5,-.5,3.8}, {39.5,2.2,12},100},
};
constexpr int NPLANES=8;
}
