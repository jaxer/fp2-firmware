// C674x execute-packet engine. It executes decoded DSP instructions, not
// replacement algorithms. Driven from c674x.py.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {
struct Arg { int32_t kind, r, hi, pre, post, delta, index; uint32_t imm; };
struct Ins { uint32_t pc; int32_t op, pred, invert, unit, protect, nargs; Arg a[5]; };
struct Packet { uint32_t pc, next; uint32_t first, count; };
enum Op {
 NOP, MV, MVK, MVKH, MVD, MVC, ADD, SUB, AND, OR, XOR, ANDN, SHL, SHR, SHRU,
 CMPEQ, CMPLT, CMPGT, CMPLTU, CMPGTU, ADDAW, ADDAH, ADDAD, ADDAB, SUBAW, SUBAH,
 ADDK, B, BNOP, BDEC, CALL, CALLP, ADDKPC, RINT, DINT,
 LDW, LDH, LDHU, LDB, LDBU, LDDW, LDNW, LDNDW, STW, STH, STB, STDW, STNW, STNDW,
 ADDSP, SUBSP, MPYSP, CMPLTSP, CMPEQSP, CMPGTSP, ADDDP, SUBDP, MPYDP,
 CMPLTDP, CMPEQDP, CMPGTDP, MPYSPDP, MPYSP2DP, SPDP, DPSP, ABSSP, ABSDP,
 RCPSP, RSQRSP, RCPDP, RSQRDP, INTSP, INTSPU, INTDP, INTDPU, SPTRUNC, SPINT, DPTRUNC, DPINT,
 MPY32, MPYU, MPYHL, MPYLI, MPY32U, MPYUS, MPYSU, MPY, SMPY32, MPY2IR,
 ROTL, SET, CLR, EXTU, EXT, NORM, LMBD, BITR, DEAL, SHFL, SADD, ABS,
 ADD2, SUB2, SADD2, SSUB2, AVG2, ADDSUB2, ADDSUB, DPACKX2, PACK2, PACKH2, PACKHL2, PACKLH2,
 CMPY, CMPYR, CMPYR1, DOTP2, DMV, ADDU, SUBU, SUBC,
 SPLOOP, SPLOOPD, SPLOOPW, SPMASK, SPKERNEL, UNKNOWN, MPYID, SSUB, SAT, SHR2, MPY32US, BITC4, PACKL4, CMPEQ2, MAX2, MIN2
};
struct Write { int reg; uint32_t value; };
struct Late { int op; Arg x,y,dest; uint32_t lo1,lo2; float sp; uint32_t hi2=0; };
struct Page { std::array<uint8_t,65536> bytes{}; std::array<uint8_t,65536> valid{}; bool all_valid=false; };
struct Expanded { std::vector<std::vector<uint32_t>> steps; };
struct Engine {
 std::array<uint32_t,256> r{};
 std::array<std::unique_ptr<Page>,65536> pages;
 std::vector<Ins> ins; std::vector<Packet> packets;
 std::unordered_map<uint32_t,uint32_t> by_pc;
 std::unordered_map<uint64_t,Expanded> expanded;
 std::unordered_set<uint32_t> traps;
 std::array<std::vector<Write>,64> writes;
 std::array<std::vector<Late>,64> late;
 std::array<uint64_t,64> branch_when{};
 std::array<uint32_t,64> branch_target{};
 uint64_t cycle=0, limit=1000000000, issued=0;
 uint32_t pc=0,end=0;
 bool skip_trap=false;
 std::string error;
 int ilc=64;
 static float fp(uint32_t x) { float f; std::memcpy(&f,&x,4); return f; }
 static uint32_t bits(float x) { uint32_t u; std::memcpy(&u,&x,4); return u; }
 static double dp(uint32_t hi,uint32_t lo) {uint64_t u=(uint64_t(hi)<<32)|lo;double d;std::memcpy(&d,&u,8);return d;}
 static uint64_t dbits(double d) {uint64_t u;std::memcpy(&u,&d,8);return u;}
 static double seed(double d) {return dp(uint32_t((dbits(d)&0xfffff00000000000ULL)>>32),uint32_t(dbits(d)&0xfffff00000000000ULL));}
 bool table_seeds=false;
 double lookup_seed(double v,bool root) {
  if(!table_seeds) return seed(root?1/std::sqrt(v):1/v);
  uint64_t raw=dbits(v)&0xfffff00000000000ULL;
  v=dp(raw>>32,raw);
  double ans=root?1/std::sqrt(v):1/v;
  raw=dbits(ans);
  if(std::isfinite(ans)) raw+=1ULL<<43;
  raw &= 0xfffff00000000000ULL;
  return dp(raw>>32,raw);
 }
 static int64_t s32(uint32_t x) {return int32_t(x);}
 static int32_t sat16(int64_t x) {return int32_t(std::max<int64_t>(-32768,std::min<int64_t>(32767,x)));}
 static int32_t sat32(int64_t x) {return int32_t(std::max<int64_t>(INT32_MIN,std::min<int64_t>(INT32_MAX,x)));}
 static uint32_t pack(int64_t lo,int64_t hi) {return uint16_t(lo)|(uint32_t(uint16_t(hi))<<16);}
 uint64_t val(const Arg &a) const {return a.kind==1?r[a.r]:a.kind==2?(uint64_t(r[a.hi])<<32)|r[a.r]:a.imm;}
 uint32_t v(const Arg &a) const{return uint32_t(val(a));}
 int32_t sv(const Arg &a) const{return int32_t(v(a));}
 double dv(const Arg &a)const{return dp(r[a.hi],r[a.r]);}
 float fv(const Arg&a)const{return fp(v(a));}
 void put(const Arg &a,uint64_t x,int delay=1) {writes[(cycle+delay)&63].push_back({a.r,uint32_t(x)});if(a.kind==2)writes[(cycle+delay)&63].push_back({a.hi,uint32_t(x>>32)});}
 void putreg(int reg,uint32_t x,int delay=1){writes[(cycle+delay)&63].push_back({reg,x});}
 void putdp(const Arg &a,double d,int delay,int high_delay){uint64_t x=dbits(d);putreg(a.r,uint32_t(x),delay);putreg(a.hi,uint32_t(x>>32),delay+high_delay);}
 void branch(uint32_t target,int delay){uint64_t at=cycle+delay;branch_when[at&63]=at+1;branch_target[at&63]=target;}
 void advance() {
  auto &w=writes[cycle&63];for(auto &x:w)r[x.reg]=x.value;w.clear();
  auto &ls=late[cycle&63];
  for(auto &x:ls){
   // MPYDP samples operand two's high word on E2 and operand one's on
   // E3. Compiler-generated twiddle polynomials reuse those registers in
   // between: sampling both on E2 corrupts the initialized table.
   if(x.op==MPYDP){Late second=x;second.op=MPYDP+1000;second.hi2=r[x.y.hi];late[(cycle+1)&63].push_back(second);continue;}
   if(x.op==MPYDP+1000){putdp(x.dest,dp(r[x.x.hi],x.lo1)*dp(x.hi2,x.lo2),7,1);continue;}
   double a=dp(r[x.x.hi],x.lo1),b=dp(r[x.y.hi],x.lo2),d=0;
   if(x.op==MPYSPDP){putdp(x.dest,double(x.sp)*a,5,1);continue;}
   switch(x.op){case ADDDP:d=a+b;break;case SUBDP:d=a-b;break;case MPYDP:d=a*b;break;
    case CMPLTDP:put(x.dest,a<b,1);continue;case CMPEQDP:put(x.dest,a==b,1);continue;case CMPGTDP:put(x.dest,a>b,1);continue;default:throw std::runtime_error("late opcode");}
   putdp(x.dest,d,x.op==MPYDP?8:5,1);
  }
  ls.clear();
 }
 void map_zero(uint32_t addr,size_t size){while(size){size_t off=addr&65535,count=std::min<size_t>(size,65536-off);auto&p=pages[addr>>16];if(!p)p=std::make_unique<Page>();std::memset(p->bytes.data()+off,0,count);std::memset(p->valid.data()+off,1,count);if(count==65536)p->all_valid=true;addr+=uint32_t(count);size-=count;}}
 uint64_t read(uint32_t addr,int size) const {uint64_t x=0;auto&p=pages[addr>>16];if(p&&p->all_valid&&(addr&65535)+size<=65536){std::memcpy(&x,p->bytes.data()+(addr&65535),size);return x;}for(int i=0;i<size;++i){uint32_t a=addr+uint32_t(i);auto&q=pages[a>>16];if(!q||!q->valid[a&65535])throw std::runtime_error("unmapped load at "+hex(addr)+" PC "+hex(pc));x|=uint64_t(q->bytes[a&65535])<<(8*i);}return x;}
 void write(uint32_t addr,int size,uint64_t x){auto&p=pages[addr>>16];if(p&&p->all_valid&&(addr&65535)+size<=65536){std::memcpy(p->bytes.data()+(addr&65535),&x,size);return;}for(int i=0;i<size;++i){uint32_t a=addr+uint32_t(i);auto&q=pages[a>>16];if(!q)q=std::make_unique<Page>();q->bytes[a&65535]=uint8_t(x>>(8*i));q->valid[a&65535]=1;}}
 static std::string hex(uint64_t n){char b[32];std::snprintf(b,sizeof(b),"0x%llx",(unsigned long long)n);return b;}
 void memory(const Ins&i,int&extra){
  bool store=i.op>=STW&&i.op<=STNDW;const Arg&reg=i.a[store?0:1],&m=i.a[store?1:0];
  int size=(i.op==LDDW||i.op==LDNDW||i.op==STDW||i.op==STNDW)?8:(i.op==LDH||i.op==LDHU||i.op==STH)?2:(i.op==LDB||i.op==LDBU||i.op==STB)?1:4;
  int64_t delta=m.index>=0?int64_t(m.hi?1:size)*r[m.index]:m.index==-2?int64_t(size)*int32_t(m.imm):m.index==-3?size:m.delta;
  uint32_t addr=r[m.r];
  if(m.pre){addr+=uint32_t(m.pre>0?delta:-delta);if(std::abs(m.pre)==2)putreg(m.r,addr);}
  if(m.post)putreg(m.r,addr+uint32_t(m.post>0?delta:-delta));
  if(store)write(addr,size,val(reg));else{uint64_t x=read(addr,size);if(i.op==LDB)x=uint32_t(int32_t(int8_t(x)));if(i.op==LDH)x=uint32_t(int32_t(int16_t(x)));put(reg,x,5);if(i.protect)extra=std::max(extra,4);}
 }
 int issue(const std::vector<uint32_t>&indices,uint32_t next){int extra=0;for(uint32_t ii:indices){const Ins&i=ins[ii];++issued;
  if(i.op==BNOP)extra=int(i.a[1].imm);
  if(i.pred>=0&&bool(r[i.pred])==bool(i.invert))continue;
  const Arg&a=i.a[0],&b=i.a[1],&c=i.a[2],&d=i.a[3];uint32_t x=v(a),y=v(b);
  switch(i.op){
   case NOP:extra=std::max(extra,int(a.imm)-1);break;
   case MV:case MVK:case MVC:put(b,val(a));break;
   case MVKH:put(b,(x&0xffff0000)|(v(b)&65535));break;
   case MVD:put(b,val(a),4);break;
   case ADD:put(c,uint64_t(x)+y);break;case SUB:put(c,c.kind==2?uint64_t((int64_t(sv(a))-sv(b))&0xffffffffffLL):uint32_t(x-y));break;
   case AND:put(c,x&y);break;case OR:put(c,x|y);break;case XOR:put(c,x^y);break;case ANDN:put(c,x&~y);break;
   case SHL:put(c,y>=32?0:uint32_t(x<<y));break;case SHR:put(c,y>=32?(sv(a)<0?0xffffffff:0):uint32_t(sv(a)>>y));break;case SHRU:put(c,y>=32?0:x>>y);break;
   case CMPEQ:put(c,x==y);break;case CMPLT:put(c,sv(a)<sv(b));break;case CMPGT:put(c,sv(a)>sv(b));break;case CMPLTU:put(c,x<y);break;case CMPGTU:put(c,x>y);break;
   case ADDAW:put(c,int64_t(sv(a))+4LL*sv(b));break;case ADDAH:put(c,int64_t(sv(a))+2LL*sv(b));break;case ADDAD:put(c,int64_t(sv(a))+8LL*sv(b));break;case ADDAB:put(c,x+y);break;
   case SUBAW:put(c,int64_t(sv(a))-4LL*sv(b));break;case SUBAH:put(c,int64_t(sv(a))-2LL*sv(b));break;
   case ADDK:put(b,v(b)+x);break;
   case B:case CALL:case BNOP:branch(x,6);break;
   case BDEC:if(sv(b)>=0){put(b,y-1);branch(x,6);}break;
   case CALLP:put(b,next);branch(x,6);extra=std::max(extra,5);break;
   case ADDKPC:put(b,x);extra=std::max(extra,int(c.imm));break;
   case DINT:case RINT:break;
   case LDW:case LDH:case LDHU:case LDB:case LDBU:case LDDW:case LDNW:case LDNDW:case STW:case STH:case STB:case STDW:case STNW:case STNDW:memory(i,extra);break;
   case ADDSP:put(c,bits(float(double(fp(x))+fp(y))),4);break;case SUBSP:put(c,bits(float(double(fp(x))-fp(y))),4);break;case MPYSP:put(c,bits(float(double(fp(x))*fp(y))),4);break;
   case CMPLTSP:put(c,fp(x)<fp(y));break;case CMPEQSP:put(c,fp(x)==fp(y));break;case CMPGTSP:put(c,fp(x)>fp(y));break;
   case ADDDP:case SUBDP:case MPYDP:case CMPLTDP:case CMPEQDP:case CMPGTDP:late[(cycle+1)&63].push_back({i.op,a,b,c,r[a.r],r[b.r],0});break;
   case MPYSPDP:late[(cycle+1)&63].push_back({i.op,b,{},c,r[b.r],0,fp(x)});break;
   case MPYSP2DP:putdp(c,double(fp(x))*fp(y),3,1);break;case SPDP:putdp(b,fp(x),1,1);break;case DPSP:put(b,bits(float(dv(a))),4);break;
   case ABSSP:put(b,x&0x7fffffff);break;case ABSDP:put(b,val(a)&0x7fffffffffffffffULL);break;
   case RCPSP:put(b,bits(float(lookup_seed(double(fp(x)),false))));break;
   case RSQRSP:put(b,bits(float(lookup_seed(double(fp(x)),true))));break;
   case RCPDP:putdp(b,lookup_seed(dv(a),false),1,1);break;case RSQRDP:putdp(b,lookup_seed(dv(a),true),1,1);break;
   case INTSP:put(b,bits(float(int32_t(x))),4);break;case INTSPU:put(b,bits(float(x)),4);break;case INTDP:putdp(b,int32_t(x),4,1);break;case INTDPU:putdp(b,x,4,1);break;
   case SPTRUNC:case SPINT:{double f=fp(x);int64_t n=!std::isfinite(f)?(std::signbit(f)?INT32_MIN:INT32_MAX):f>=2147483648.0?INT32_MAX:f<-2147483648.0?INT32_MIN:int64_t(i.op==SPINT?std::nearbyint(f):std::trunc(f));put(b,n,4);break;}
   case DPTRUNC:case DPINT:{double f=dv(a);int64_t n=!std::isfinite(f)?(std::signbit(f)?INT32_MIN:INT32_MAX):f>=2147483648.0?INT32_MAX:f<-2147483648.0?INT32_MIN:int64_t(i.op==DPINT?std::nearbyint(f):std::trunc(f));put(b,n,4);break;}
   case MPY32:put(c,int64_t(sv(a))*sv(b),4);break;case MPY32U:put(c,uint64_t(x)*y,4);break;case MPYU:put(c,uint32_t(uint16_t(x))*uint16_t(y),2);break;
   case MPYHL:put(c,int32_t(int16_t(x>>16))*int16_t(y),2);break;case MPY:put(c,int32_t(int16_t(x))*int16_t(y),2);break;
   case MPYUS:put(c,int64_t(uint16_t(x))*int16_t(y),2);break;case MPYSU:put(c,int64_t(int16_t(x))*uint16_t(y),2);break;case MPYLI:put(c,int64_t(sv(a))*sv(b),4);break;
   case SMPY32:put(c,std::min<int64_t>(INT32_MAX,(int64_t(sv(a))*sv(b))>>31),4);break;
   case MPYID:put(c,int64_t(sv(a))*sv(b),4);break;
   case MPY32US:put(c,int64_t(x)*sv(b),4);break;
   case MPY2IR:{int64_t lo=(int64_t(int16_t(x))*sv(b)+16384)>>15,hi=(int64_t(int16_t(x>>16))*sv(b)+16384)>>15;put(c,(uint64_t(uint32_t(std::min<int64_t>(INT32_MAX,hi)))<<32)|uint32_t(std::min<int64_t>(INT32_MAX,lo)),4);break;}
   case ROTL:{unsigned q=y&31;put(c,q?(x<<q)|(x>>(32-q)):x,2);break;}
   case SET:case CLR:{unsigned lo=y,hi=v(c);uint32_t mask=uint32_t(((uint64_t(1)<<(hi+1))-1)^((uint64_t(1)<<lo)-1));put(d,i.op==SET?x|mask:x&~mask);break;}
   case EXTU:put(d,uint32_t(x<<y)>>v(c));break;case EXT:put(d,int32_t(x<<y)>>v(c));break;
   case NORM:{uint32_t m=sv(a)<0?~x:x;put(b,m?__builtin_clz(m)-1:31);break;}
   case LMBD:{uint32_t m=(x&1)?y:~y;put(c,m?__builtin_clz(m):32);break;}
   case BITR:{uint32_t q=x;q=((q>>1)&0x55555555)|((q&0x55555555)<<1);q=((q>>2)&0x33333333)|((q&0x33333333)<<2);q=((q>>4)&0x0f0f0f0f)|((q&0x0f0f0f0f)<<4);q=((q>>8)&0x00ff00ff)|((q&0x00ff00ff)<<8);put(b,(q>>16)|(q<<16),2);break;}
   case DEAL:{uint32_t lo=0,hi=0;for(int j=0;j<16;++j){lo|=((x>>(2*j))&1)<<j;hi|=((x>>(2*j+1))&1)<<j;}put(b,pack(lo,hi),2);break;}
   case SHFL:{uint32_t z=0;for(int j=0;j<16;++j){z|=((x>>j)&1)<<(2*j);z|=((x>>(j+16))&1)<<(2*j+1);}put(b,z,2);break;}
   case SADD:put(c,sat32(int64_t(sv(a))+sv(b)));break;case ABS:put(b,std::min<int64_t>(INT32_MAX,std::abs(int64_t(sv(a)))));break;
   case SSUB:put(c,sat32(int64_t(sv(a))-sv(b)));break;
   case SAT:{int64_t q=int64_t(val(a)&0xffffffffffULL);if(q&(1LL<<39))q-=1LL<<40;put(b,sat32(q));break;}
   case SHR2:put(c,pack(int16_t(x)>>std::min(y,31u),int16_t(x>>16)>>std::min(y,31u)));break;
   case BITC4:{uint32_t q=0;for(int j=0;j<4;++j)q|=uint32_t(__builtin_popcount((x>>(8*j))&255))<<(8*j);put(b,q);break;}
   case CMPEQ2:put(c,uint32_t(int16_t(x)==int16_t(y))|(uint32_t(int16_t(x>>16)==int16_t(y>>16))<<1));break;
   case MAX2:put(c,pack(std::max(int16_t(x),int16_t(y)),std::max(int16_t(x>>16),int16_t(y>>16))));break;
   case MIN2:put(c,pack(std::min(int16_t(x),int16_t(y)),std::min(int16_t(x>>16),int16_t(y>>16))));break;
   case PACKL4:put(c,(y&255)|((y&0xff0000)>>8)|((x&255)<<16)|((x&0xff0000)<<8));break;
   case ADD2:case SUB2:case SADD2:case SSUB2:case AVG2:{int32_t lo=int16_t(x),hi=int16_t(x>>16),ol=int16_t(y),oh=int16_t(y>>16);int32_t u=lo+(i.op==SUB2||i.op==SSUB2?-ol:ol),v1=hi+(i.op==SUB2||i.op==SSUB2?-oh:oh);if(i.op==SADD2||i.op==SSUB2){u=sat16(u);v1=sat16(v1);}if(i.op==AVG2){u=(u+1)>>1;v1=(v1+1)>>1;}put(c,pack(u,v1),i.op==AVG2?2:1);break;}
   case ADDSUB2:put(c,(uint64_t(pack(int16_t(x)+int16_t(y),int16_t(x>>16)+int16_t(y>>16)))<<32)|pack(int16_t(x)-int16_t(y),int16_t(x>>16)-int16_t(y>>16)));break;
   case ADDSUB:put(c,(uint64_t(uint32_t(x+y))<<32)|uint32_t(x-y));break;
   case DPACKX2:put(c,(uint64_t(pack(int16_t(x>>16),int16_t(y)))<<32)|pack(int16_t(y>>16),int16_t(x)));break;
   case PACK2:put(c,pack(y,x));break;case PACKH2:put(c,pack(y>>16,x>>16));break;case PACKHL2:put(c,pack(y,x>>16));break;case PACKLH2:put(c,pack(y>>16,x));break;
   case CMPY:{int64_t im=int64_t(int16_t(x))*int16_t(y>>16)+int64_t(int16_t(x>>16))*int16_t(y),re=int64_t(int16_t(x>>16))*int16_t(y>>16)-int64_t(int16_t(x))*int16_t(y);put(c,(uint64_t(uint32_t(re))<<32)|uint32_t(std::min<int64_t>(INT32_MAX,im)),4);break;}
   case CMPYR:case CMPYR1:{int64_t im=int64_t(int16_t(x))*int16_t(y>>16)+int64_t(int16_t(x>>16))*int16_t(y),re=int64_t(int16_t(x>>16))*int16_t(y>>16)-int64_t(int16_t(x))*int16_t(y);int shift=i.op==CMPYR?16:15;put(c,pack(sat16((im+(1LL<<(shift-1)))>>shift),sat16((re+(1LL<<(shift-1)))>>shift)),4);break;}
   case DOTP2:put(c,int64_t(int16_t(x))*int16_t(y)+int64_t(int16_t(x>>16))*int16_t(y>>16),4);break;
   case DMV:put(c,(uint64_t(x)<<32)|y);break;
   case ADDU:put(c,uint64_t(x)+y);break;case SUBU:put(c,(uint64_t(x)-y)&0xffffffffffULL);break;
   case SUBC:put(c,x>=y?((x-y)<<1)|1:x<<1);break;
   case SPMASK:case SPKERNEL:break;
   default:throw std::runtime_error("unsupported opcode "+std::to_string(i.op)+" at "+hex(i.pc));
  }
 }return extra;}
 Expanded& pipeline(uint32_t pi,int launches){uint64_t key=(uint64_t(packets[pi].pc)<<32)|uint32_t(launches);auto found=expanded.find(key);if(found!=expanded.end())return found->second;
  if(launches<=0||launches>65536)throw std::runtime_error("invalid SPLOOP launch count "+std::to_string(launches));
  Expanded e;e.steps.resize(1);int offset=0;int interval=ins[packets[pi].first].a[0].imm;
  for(uint32_t k=pi+1;;++k){if(k>=packets.size())throw std::runtime_error("unterminated SPLOOP");auto&p=packets[k];++offset;const Ins&first=ins[p.first];std::unordered_set<int>mask;if(first.op==SPMASK)for(int j=0;j<first.nargs;++j)mask.insert(first.a[j].imm);
   for(uint32_t j=p.first;j<p.first+p.count;++j){const Ins&i=ins[j];if(i.op==SPKERNEL||i.op==SPMASK||i.op==NOP)continue;int n=mask.count(i.unit)?1:launches;int last=offset+(n-1)*interval;if(e.steps.size()<=size_t(last))e.steps.resize(last+1);for(int q=0;q<n;++q)e.steps[offset+q*interval].push_back(j);}
   if(first.op==SPKERNEL){e.steps.resize(e.steps.size()+8);return expanded.emplace(key,std::move(e)).first->second;}
   if(first.op==NOP)offset+=int(first.a[0].imm)-1;
   bool protected_load=false;for(uint32_t j=p.first;j<p.first+p.count;++j)protected_load|=ins[j].op>=LDW&&ins[j].op<=LDNDW&&ins[j].protect;if(protected_load)offset+=4;
  }
 }
 uint32_t pipeline_end(uint32_t pi){for(uint32_t k=pi+1;k<packets.size();++k)if(ins[packets[k].first].op==SPKERNEL)return packets[k].next;throw std::runtime_error("unterminated SPLOOP");}
 void while_pipeline(uint32_t pi){
  struct Body {int offset;uint32_t index;bool once;};
  const Packet&header=packets[pi];const Ins&loop=ins[header.first];int interval=loop.a[0].imm;
  if(interval<=0)throw std::runtime_error("invalid SPLOOPW interval");
  std::vector<uint32_t>parallel;for(uint32_t j=header.first+1;j<header.first+header.count;++j)parallel.push_back(j);issue(parallel,header.next);
  std::vector<Body>body;int offset=0;
  for(uint32_t k=pi+1;;++k){if(k>=packets.size())throw std::runtime_error("unterminated SPLOOPW");auto&p=packets[k];++offset;const Ins&first=ins[p.first];std::unordered_set<int>mask;if(first.op==SPMASK)for(int j=0;j<first.nargs;++j)mask.insert(first.a[j].imm);
   for(uint32_t j=p.first;j<p.first+p.count;++j){const Ins&i=ins[j];if(i.op!=SPKERNEL&&i.op!=SPMASK&&i.op!=NOP)body.push_back({offset,j,mask.count(i.unit)!=0});}
   if(first.op==SPKERNEL)break;
   if(first.op==NOP)offset+=int(first.a[0].imm)-1;
   bool protect=false;for(uint32_t j=p.first;j<p.first+p.count;++j)protect|=ins[j].op>=LDW&&ins[j].op<=LDNDW&&ins[j].protect;if(protect)offset+=4;
  }
  std::vector<std::vector<uint32_t>>staged(1);int last=0,launches=0;bool launch=true;
  auto append=[&](int origin){if(++launches>65536)throw std::runtime_error("SPLOOPW launch limit");for(auto&b:body){if(b.once&&origin!=0)continue;int at=origin+b.offset;if(staged.size()<=size_t(at))staged.resize(at+1);staged[at].push_back(b.index);last=std::max(last,at);}};
  if(loop.pred>=0&&bool(r[loop.pred])==bool(loop.invert))launch=false;
  if(launch)append(0);
  for(int step=1;step<=last+8;++step){++cycle;advance();if(launch&&step%interval==0){if(loop.pred>=0&&bool(r[loop.pred])==bool(loop.invert))launch=false;else append(step);}if(size_t(step)<staged.size())issue(staged[step],0);if(cycle>=limit)throw std::runtime_error("SPLOOPW cycle limit");}
 }
 int execute(){std::vector<uint32_t>indices;indices.reserve(8);try{while(pc&&pc!=end){if(cycle>=limit)throw std::runtime_error("cycle limit at "+hex(pc));advance();if(traps.count(pc)&&!skip_trap)return 1;skip_trap=false;auto it=by_pc.find(pc);if(it==by_pc.end())throw std::runtime_error("unmapped execute packet "+hex(pc));uint32_t pi=it->second;Packet&p=packets[pi];const Ins&first=ins[p.first];
   if(first.op==SPLOOPW){uint32_t after=pipeline_end(pi);while_pipeline(pi);pc=after;continue;}
   if(first.op==SPLOOP||first.op==SPLOOPD){std::vector<uint32_t>parallel;for(uint32_t j=p.first+1;j<p.first+p.count;++j)parallel.push_back(j);issue(parallel,p.next);int launches=int32_t(r[ilc]);for(auto&w:writes[(cycle+1)&63])if(w.reg==ilc)launches=int32_t(w.value);int interval=first.a[0].imm;if(first.op==SPLOOPD)launches+=std::max(1,(4+interval-1)/interval);auto&e=pipeline(pi,launches);uint32_t after=pipeline_end(pi);for(size_t k=1;k<e.steps.size();++k){++cycle;advance();issue(e.steps[k],0);}pc=after;continue;}
   indices.clear();for(uint32_t j=p.first;j<p.first+p.count;++j)indices.push_back(j);int extra=issue(indices,p.next);for(int j=0;j<extra;++j){++cycle;advance();if(branch_when[cycle&63]==cycle+1)throw std::runtime_error("NOP crosses pending branch at "+hex(pc));}++cycle;if(branch_when[cycle&63]==cycle+1){pc=branch_target[cycle&63];branch_when[cycle&63]=0;}else pc=p.next;
  }advance();return 0;}catch(const std::exception&e){error=e.what();return -1;}}
 void begin(uint32_t start,uint32_t finish){for(auto&v:writes)v.clear();for(auto&v:late)v.clear();branch_when.fill(0);cycle=0;issued=0;pc=start;end=finish;skip_trap=false;error.clear();}
};
}
extern "C" {
void replay_table_seeds(void *h,int enabled){static_cast<Engine *>(h)->table_seeds=enabled;}
void* replay_create(const Packet*p,size_t np,const Ins*i,size_t ni,int ilc){try{auto*e=new Engine;e->packets.assign(p,p+np);e->ins.assign(i,i+ni);e->ilc=ilc;for(size_t j=0;j<np;++j)e->by_pc[p[j].pc]=j;return e;}catch(...){return nullptr;}}
void replay_destroy(void*p){delete static_cast<Engine*>(p);}
uint32_t* replay_regs(void*p){return static_cast<Engine*>(p)->r.data();}
void replay_zero(void*p,uint32_t a,size_t n){static_cast<Engine*>(p)->map_zero(a,n);}
int replay_read(void*p,uint32_t a,uint8_t*out,size_t n){auto&e=*static_cast<Engine*>(p);try{for(size_t i=0;i<n;++i)out[i]=e.read(a+uint32_t(i),1);return 0;}catch(const std::exception&x){e.error=x.what();return -1;}}
void replay_write(void*p,uint32_t a,const uint8_t*in,size_t n){auto&e=*static_cast<Engine*>(p);for(size_t i=0;i<n;++i)e.write(a+uint32_t(i),1,in[i]);}
int replay_copy_strided(void*p,uint32_t source,uint32_t dest,size_t bytes,size_t rows,int32_t source_b,int32_t dest_b){auto&e=*static_cast<Engine*>(p);try{for(size_t row=0;row<rows;++row){for(size_t i=0;i<bytes;++i)e.write(dest+uint32_t(i),1,e.read(source+uint32_t(i),1));source+=source_b;dest+=dest_b;}return 0;}catch(const std::exception&x){e.error=x.what();return -1;}}
void replay_begin(void*p,uint32_t a,uint32_t end){static_cast<Engine*>(p)->begin(a,end);}
void replay_limit(void*p,uint64_t n){static_cast<Engine*>(p)->limit=n;}
void replay_traps(void*p,const uint32_t*ts,size_t n){auto&e=*static_cast<Engine*>(p);e.traps.clear();for(size_t i=0;i<n;++i)e.traps.insert(ts[i]);}
int replay_run(void*p){return static_cast<Engine*>(p)->execute();}
void replay_continue(void*p){static_cast<Engine*>(p)->skip_trap=true;}
void replay_resume(void*p,uint32_t pc){auto&e=*static_cast<Engine*>(p);++e.cycle;e.pc=pc;}
uint32_t replay_pc(void*p){return static_cast<Engine*>(p)->pc;}
uint64_t replay_cycles(void*p){return static_cast<Engine*>(p)->cycle;}
uint64_t replay_issued(void*p){return static_cast<Engine*>(p)->issued;}
const char*replay_error(void*p){return static_cast<Engine*>(p)->error.c_str();}
}
