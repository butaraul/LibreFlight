// Packs map tiles into assets/world.pak : quadtree nodes with 257x257 heights (LZFSE) and 4 JPEG quadrants.
#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <CoreGraphics/CoreGraphics.h>
#include <compression.h>
#include <vector>
#include <map>
#include <string>
#include <mutex>
#include <cmath>
using namespace std;
typedef vector<uint8_t> Bytes;
static string RAW="data/raw/";
struct Img{int w=0,h=0;Bytes p;};
static Bytes slurp(const string&p){Bytes b;FILE*f=fopen(p.c_str(),"rb");if(!f)return b;fseek(f,0,SEEK_END);b.resize(ftell(f));rewind(f);fread(b.data(),1,b.size(),f);fclose(f);return b;}
static Img decode(const Bytes&b){Img o;if(b.empty())return o;@autoreleasepool{
  NSData*d=[NSData dataWithBytesNoCopy:(void*)b.data() length:b.size() freeWhenDone:NO];
  CGImageSourceRef s=CGImageSourceCreateWithData((__bridge CFDataRef)d,0);if(!s)return o;CGImageRef im=CGImageSourceCreateImageAtIndex(s,0,0);CFRelease(s);if(!im)return o;
  o.w=CGImageGetWidth(im);o.h=CGImageGetHeight(im);o.p.resize(o.w*o.h*4);
  // draw in the image's own colour space so that terrarium values are not colour-managed
  CGColorSpaceRef cs=CGImageGetColorSpace(im);CGContextRef c=CGBitmapContextCreate(o.p.data(),o.w,o.h,8,o.w*4,cs,kCGImageAlphaNoneSkipLast);
  if(c){CGContextDrawImage(c,CGRectMake(0,0,o.w,o.h),im);CGContextRelease(c);}CGImageRelease(im);}return o;}
static Bytes encode(const Img&i,float q){NSMutableData*d=[NSMutableData data];@autoreleasepool{CGColorSpaceRef cs=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGContextRef c=CGBitmapContextCreate((void*)i.p.data(),i.w,i.h,8,i.w*4,cs,kCGImageAlphaNoneSkipLast);CGImageRef im=CGBitmapContextCreateImage(c);
  CGImageDestinationRef t=CGImageDestinationCreateWithData((__bridge CFMutableDataRef)d,CFSTR("public.jpeg"),1,0);
  CGImageDestinationAddImage(t,im,(__bridge CFDictionaryRef)@{(id)kCGImageDestinationLossyCompressionQuality:@(q)});CGImageDestinationFinalize(t);CFRelease(t);CGImageRelease(im);CGContextRelease(c);CGColorSpaceRelease(cs);}
  return Bytes((uint8_t*)d.bytes,(uint8_t*)d.bytes+d.length);}
struct Dem{vector<float> h;};
static map<array<int,3>,shared_ptr<Dem>> demc;static mutex dm;
static shared_ptr<Dem> dem(int z,int x,int y){array<int,3>k{z,x,y};{lock_guard<mutex>g(dm);auto i=demc.find(k);if(i!=demc.end())return i->second;}
  Img m=decode(slurp(RAW+"dem/"+to_string(z)+"/"+to_string(x)+"_"+to_string(y)+".webp"));shared_ptr<Dem>d;
  if(m.w==512){d=make_shared<Dem>();d->h.resize(512*512);for(int i=0;i<512*512;i++)d->h[i]=m.p[i*4]*256.f+m.p[i*4+1]+m.p[i*4+2]/256.f-32768.f;}
  lock_guard<mutex>g(dm);return demc[k]=d;}
struct Ent{int32_t z,x,y;uint32_t demSize;uint32_t jpg[4];uint64_t off;float hmin,hmax;};
int main(){vector<array<int,3>>N;{FILE*f=fopen("data/nodes.txt","r");int z,x,y;while(fscanf(f,"%d %d %d",&z,&x,&y)==3)N.push_back({z,x,y});fclose(f);}
  auto core=[](int z,int x,int y){int s=z-10;return s>=0&&x>=(531<<s)&&x<(535<<s)&&y>=(361<<s)&&y<(365<<s);};
  // match the outer satellite layer's colour to the aerial photos
  double a[3]={},b[3]={};for(int x=531;x<535;x++)for(int y=361;y<365;y++){Img p=decode(slurp(RAW+"swiss/10/"+to_string(x)+"_"+to_string(y)+".jpg")),q=decode(slurp(RAW+"eox/10/"+to_string(x)+"_"+to_string(y)+".jpg"));
    for(int i=0;i<256*256;i++)for(int c=0;c<3;c++){a[c]+=pow(p.p[i*4+c]/255.,2.2);b[c]+=pow(q.p[i*4+c]/255.,2.2);}}
  float g[3];for(int c=0;c<3;c++){g[c]=pow(a[c]/b[c],1/2.2);printf("gain %d %.3f\n",c,g[c]);}
  size_t n=N.size();vector<Bytes>blob(n);vector<Ent>E(n);__block int miss=0;Ent*EP=E.data();Bytes*BP=blob.data();auto*NP=&N;float g0=g[0],g1=g[1],g2=g[2];
  dispatch_apply(n,DISPATCH_APPLY_AUTO,^(size_t i){@autoreleasepool{float gg[3]={g0,g1,g2};int z=(*NP)[i][0],x=(*NP)[i][1],y=(*NP)[i][2];Ent&e=EP[i];e={z,x,y};Bytes&o=BP[i];
    vector<float>H(257*257);int ox=(x&1)*256,oy=(y&1)*256,tx=x>>1,ty=y>>1;bool bad=false;
    for(int r=0;r<257;r++)for(int c=0;c<257;c++){int px=ox+c,py=oy+r;int ax=tx+(px>>9),ay=ty+(py>>9);auto d=dem(z-1,ax,ay);int qx=px&511,qy=py&511;
      if(!d){d=dem(z-1,tx,ty);qx=min(px,511);qy=min(py,511);if(!d){bad=true;H[r*257+c]=0;continue;}}H[r*257+c]=d->h[qy*512+qx];}
    if(bad)miss++;
    float lo=1e9,hi=-1e9;for(float h:H){lo=min(lo,h);hi=max(hi,h);}hi=max(hi,lo+1);e.hmin=lo;e.hmax=hi;
    vector<uint16_t>Q(257*257);for(int r=0;r<257;r++)for(int c=0;c<257;c++){float h=H[r*257+c];bool w=false;
      if(z>=10){float mn=1e9,mx=-1e9;int R=z>=14?4:z>=12?2:1;for(int j=-R;j<=R;j++)for(int k=-R;k<=R;k++){float v=H[min(256,max(0,r+j))*257+min(256,max(0,c+k))];mn=min(mn,v);mx=max(mx,v);}w=mx-mn<(z>=14?.012f:.03f);}
      Q[r*257+c]=(uint16_t)(lround((h-lo)/(hi-lo)*32767)<<1|w);}
    vector<uint16_t>D(Q);for(int r=0;r<257;r++)for(int c=256;c>0;c--)D[r*257+c]=Q[r*257+c]-Q[r*257+c-1];
    Bytes sp(257*257*2);for(size_t k=0;k<D.size();k++){sp[k]=D[k]&255;sp[k+D.size()]=D[k]>>8;}   // byte planes
    Bytes cz(sp.size()+4096);size_t cs=compression_encode_buffer(cz.data(),cz.size(),sp.data(),sp.size(),0,COMPRESSION_LZFSE);cz.resize(cs);e.demSize=cs;o=cz;
    for(int q=0;q<4;q++){int cx=2*x+(q&1),cy=2*y+(q>>1);bool sw=core(z+1,cx,cy);string p=RAW+(sw?"swiss/":"eox/")+to_string(z+1)+"/"+to_string(cx)+"_"+to_string(cy)+".jpg";Bytes b=slurp(p);
      if(!sw){Img m=decode(b);for(size_t k=0;k<m.p.size();k++)if((k&3)<3)m.p[k]=min(255.f,m.p[k]*gg[k&3]);if(m.w)b=encode(m,.82);}
      if(b.empty()){miss++;printf("no image %s\n",p.c_str());}e.jpg[q]=b.size();o.insert(o.end(),b.begin(),b.end());}
  }});
  FILE*f=fopen("assets/world.pak","wb");uint32_t hd[2]={0x31504B57,(uint32_t)n};fwrite(hd,4,2,f);uint64_t off=8+n*sizeof(Ent);for(size_t i=0;i<n;i++){E[i].off=off;off+=blob[i].size();}
  fwrite(E.data(),sizeof(Ent),n,f);for(auto&b:blob)fwrite(b.data(),1,b.size(),f);fclose(f);printf("nodes %zu missing %d size %.1f MB entry %zu\n",n,miss,off/1e6,sizeof(Ent));}
