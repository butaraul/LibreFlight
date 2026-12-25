// Structures shared by C++ and Metal (prepended to shaders.metal when the app compiles it).
#pragma once
#ifdef __METAL_VERSION__
#include <metal_stdlib>
using namespace metal;
#else
#include <simd/simd.h>
typedef simd_float4x4 float4x4; typedef simd_float4 float4; typedef unsigned int uint;
#define packed_float2 PF2
#define packed_float3 PF3
#define packed_float4 PF4
struct PF2{float x,y;}; struct PF3{float x,y,z;}; struct PF4{float x,y,z,w;};
#endif
struct Frame{ float4x4 vp,uvp,pvp,ivp; float4 cam,camDelta,camMod,sun,sunCol,view,misc; float4 cloud; float4 cloud2; float4 core; float4 light; float4x4 sm[3]; float4 rwy; float4 rwy2; float4 snow; float4 wind; float4 cube[14]; };
// cam: world xyz (y=altitude) ; camMod: cam mod 4096 ; sun: dir, elevation sine ; sunCol: rgb light at camera, w moon flag ; view: w,h,1/w,1/h (render size)
// misc: time, frame, exposure bias, night 0..1 ; cloud: base, top, coverage, density ; cloud2: cirrus, haze, wind offset x,z ; core: x0,z0,size,- (shadow height map area)
// light: sky multiplier, cockpit light, wetness, - ; rwy: x0,z0,dirx,dirz ; rwy2: length, halfwidth, height,- ; snow: line, band
struct NodeU{ float4 org; float4 uvs; float4 hs; }; // org xyz rel camera, size ; hs: hmin,hscale,skirt,level
struct PartU{ float4x4 m,pm; float4 col; float4 par; float4 tex; }; // par: rough, metal, emissive, kind ; tex: uv offset xy, has texture, interior
struct TreeI{ packed_float3 p; uint d; };
struct Sprite{ packed_float3 p; float size; packed_float4 col; packed_float3 dir; float kind; };
struct UIV{ packed_float3 p; packed_float2 uv; uint col; float mode; };
