// 2D drawing: lines, boxes, CoreText labels, and a stroke font for the HUD and cockpit displays.
#pragma once
#import <CoreText/CoreText.h>
#import <Metal/Metal.h>
#include <vector>
#include <string>
#include <cstdarg>
#include "shared.h"
struct Glyph{float u0,v0,u1,v1,w,h,ox,oy,adv;};
struct Atlas{id<MTLTexture>tex;Glyph g[3][128];float px=56;float asc[3];
  void build(id<MTLDevice>d){const int W=1536;std::vector<uint8_t>b(W*W,0);CGColorSpaceRef cs=CGColorSpaceCreateDeviceGray();CGContextRef c=CGBitmapContextCreate(b.data(),W,W,8,W,cs,kCGImageAlphaNone);CGContextSetGrayFillColor(c,1,1);const CFStringRef f[3]={CFSTR("DINAlternate-Bold"),CFSTR("AvenirNext-Medium"),CFSTR("DINCondensed-Bold")};int x=4,y=4,rh=0;
    for(int k=0;k<3;k++){CTFontRef ft=CTFontCreateWithName(f[k],px,0);asc[k]=CTFontGetCapHeight(ft);for(int ch=32;ch<128;ch++){UniChar u=ch==127?0xB0:ch;CGGlyph gl;CTFontGetGlyphsForCharacters(ft,&u,&gl,1);CGRect r;CGSize a;CTFontGetBoundingRectsForGlyphs(ft,kCTFontOrientationHorizontal,&gl,&r,1);CTFontGetAdvancesForGlyphs(ft,kCTFontOrientationHorizontal,&gl,&a,1);int w=ceil(r.size.width)+6,h=ceil(r.size.height)+6;if(x+w>W-4){x=4;y+=rh+2;rh=0;}rh=std::max(rh,h);CGPoint p={x+3-r.origin.x,W-(y+h-3)-r.origin.y};CTFontDrawGlyphs(ft,&gl,&p,1,c);g[k][ch]={(float)x/W,(float)y/W,(float)(x+w)/W,(float)(y+h)/W,(float)w,(float)h,(float)r.origin.x-3,(float)(r.origin.y+r.size.height+3),(float)a.width};x+=w+2;}CFRelease(ft);x=4;y+=rh+2;rh=0;}
    CGContextRelease(c);CGColorSpaceRelease(cs);MTLTextureDescriptor*t=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatR8Unorm width:W height:W mipmapped:YES];tex=[d newTextureWithDescriptor:t];int w=W;for(NSUInteger l=0;l<5;l++){[tex replaceRegion:MTLRegionMake2D(0,0,w,w) mipmapLevel:l withBytes:b.data() bytesPerRow:w];std::vector<uint8_t>n(w*w/4);for(int j=0;j<w/2;j++)for(int i=0;i<w/2;i++)n[j*w/2+i]=(b[2*j*w+2*i]+b[2*j*w+2*i+1]+b[(2*j+1)*w+2*i]+b[(2*j+1)*w+2*i+1])/4;b.swap(n);w/=2;}}};
inline uint32_t rgba(float r,float g,float b,float a=1){auto q=[](float v){return(uint32_t)(std::min(std::max(v,0.f),1.f)*255+.5f);};return q(r)|q(g)<<8|q(b)<<16|q(a)<<24;}
inline const char*strokes(char c){static const char*D[10]={"100105163645413010","1526 2010 3010","05163645440040"," 05163645443323 334241301001","300602 0242","46060333424130 3010 1001","453616050110304142330","064610","1304051636454433130201103041 4233","0110304145361605041343"};(void)D;switch(c){
  case'0':return"100105163645413010";case'1':return"152620 1030";case'2':return"05163645440040";case'3':return"05163645443323 33424130 301001";case'4':return"30360242";case'5':return"46060333424130 301001";case'6':return"45361605011030414233 3303";case'7':return"064610";case'8':return"130405163645443313020110304142 4233";case'9':return"01103041453616050413 1343";
  case'A':return"00042644 4440 0242";case'B':return"00063645443303 3342413000";case'C':return"4536160501103041";case'D':return"00062644422000";case'E':return"46060040 0333";case'F':return"460600 0333";case'G':return"45361605011030414323";case'H':return"0006 4046 0343";case'I':return"1030 2026 1636";case'J':return"0110304146";case'K':return"0006 460340";case'L':return"060040";case'M':return"0006234640";case'N':return"00064046";case'O':return"100105163645413010";case'P':return"00063645443303";case'Q':return"100105163645413010 2240";case'R':return"00063645443303 2340";case'S':return"453616050413334241301001";case'T':return"0646 2026";case'U':return"060110304146";case'V':return"062046";case'W':return"0610233046";case'X':return"0046 0640";case'Y':return"062346 2320";case'Z':return"06460040";
  case'.':return"2021";case'-':return"0343";case'+':return"0343 2125";case'/':return"0046";case':':return"2122 2425";case'<':return"460340";case'>':return"064300";case'*':return"14361614 1434";case'%':return"0046 0616 3040";case'(':return"36151130";case')':return"16353110";}return"";}
struct Draw{std::vector<UIV>v;Atlas*A=0;uint32_t col=0xffffffff;float lw=1.5;std::function<simd_float3(float,float)>map;
  simd_float3 M(float x,float y){return map?map(x,y):(simd_float3){x,y,0};}
  void vert(float x,float y,float u,float t,float m){auto p=M(x,y);v.push_back({{p.x,p.y,p.z},{u,t},col,m});}
  void quad(const float*p,const float*uv,float m){static const int I[]={0,1,2,0,2,3};for(int i:I)vert(p[i*2],p[i*2+1],uv[i*2],uv[i*2+1],m);}
  float unit=1; // size of one pixel in the current coordinate system
  void line(float x0,float y0,float x1,float y1){float dx=x1-x0,dy=y1-y0,l=sqrtf(dx*dx+dy*dy);if(l<1e-6)return;float hw=(lw*.5f+.75f)*unit;dx*=hw/l;dy*=hw/l;float e=.4f*lw*.5f;x0-=dx*e;y0-=dy*e;x1+=dx*e;y1+=dy*e;float p[]={x0-dy,y0+dx,x1-dy,y1+dx,x1+dy,y1-dx,x0+dy,y0-dx},u[]={-1,0,-1,0,1,0,1,0};quad(p,u,lw*.5f+.75f);}
  void poly(std::initializer_list<float>L,bool close=false){std::vector<float>p(L);for(size_t i=2;i+1<p.size();i+=2)line(p[i-2],p[i-1],p[i],p[i+1]);if(close)line(p[p.size()-2],p[p.size()-1],p[0],p[1]);}
  void circle(float x,float y,float r,int n=28,float a0=0,float a1=6.2831853f){for(int i=0;i<n;i++){float a=a0+(a1-a0)*i/n,b=a0+(a1-a0)*(i+1)/n;line(x+cosf(a)*r,y+sinf(a)*r,x+cosf(b)*r,y+sinf(b)*r);}}
  void rect(float x,float y,float w,float h){float p[]={x,y,x+w,y,x+w,y+h,x,y+h},u[]={0,0,0,0,0,0,0,0};quad(p,u,-2);}
  void grad(float x,float y,float w,float h,uint32_t a,uint32_t b,bool horiz=false){uint32_t c0=a,c1=horiz?b:a,c2=b,c3=horiz?a:b;float px[]={x,x+w,x+w,x},py[]={y,y,y+h,y+h};uint32_t cs[]={c0,c1,c2,c3};static const int I[]={0,1,2,0,2,3};uint32_t k=col;for(int i:I){col=cs[i];vert(px[i],py[i],0,0,-2);}col=k;}
  void tri(float a,float b,float c,float d,float e,float f){vert(a,b,0,0,-2);vert(c,d,0,0,-2);vert(e,f,0,0,-2);}
  void frame(float x,float y,float w,float h){poly({x,y,x+w,y,x+w,y+h,x,y+h},true);}
  float width(const std::string&s,float size,int f=0,float tr=0){float w=0;for(unsigned char c:s)w+=A->g[f][c&127].adv*size/A->px+tr;return w;}
  void text(float x,float y,const std::string&s,float size,int f=0,float al=0,float tr=0){float k=size/A->px;x-=width(s,size,f,tr)*al;for(unsigned char c:s){auto&g=A->g[f][c&127];float X=x+g.ox*k,Y=y-g.oy*k,p[]={X,Y,X+g.w*k,Y,X+g.w*k,Y+g.h*k,X,Y+g.h*k},u[]={g.u0,g.v0,g.u1,g.v0,g.u1,g.v1,g.u0,g.v1};quad(p,u,-1);x+=g.adv*k+tr;}} // y = baseline
  // stroke text; h = cap height (y grows downward unless up=true)
  bool up=false;float swidth(const std::string&s,float h){return s.size()*h*.92f-h*.25f;}
  void stroke(float x,float y,const std::string&s,float h,float al=0){float k=h/6;x-=swidth(s,h)*al;for(char c:s){const char*g=strokes(toupper(c));float px=0,py=0;bool pen=false;while(*g){if(*g==' '){pen=false;g++;continue;}if(!g[1])break;float X=x+(g[0]-'0')*k,Y=y+(g[1]-'0')*k*(up?1:-1);if(pen)line(px,py,X,Y);px=X;py=Y;pen=true;g+=2;}x+=h*.92f;}}
};
inline std::string fmt(const char*f,...){char b[256];va_list a;va_start(a,f);vsnprintf(b,256,f,a);va_end(a);return b;}
