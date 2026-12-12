#[compute]
#version 450
layout(local_size_x=128) in;
layout(set=0,binding=0,std430) buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) buffer Velocity { float vel[]; };
layout(set=0,binding=2,std430) buffer Travel { float travel[]; };
layout(set=0,binding=3,std430) buffer Occupancy { int cell[]; };
layout(set=0,binding=4,std430) buffer Inventory { uint meta[]; };
layout(set=0,binding=5,std430) buffer Previous { int previous[]; };
layout(set=0,binding=6,std430) buffer Materials { uint kind[]; };
// Temperature relative to the material's resting value in sixteenths of
// a degree. The second word stores a water donor for mud, or reaction age.
// Isolated water loops use the two words for drain height and dwell time.
layout(set=0,binding=7,std430) buffer Histories { ivec2 history[]; };
layout(set=0,binding=8,std430) buffer Weather { ivec4 climate[]; }; // reserve, source, capacity, recharge tick
layout(set=0,binding=9,std430) buffer Feedback { int s[]; };
struct Packet { vec4 point_age; vec4 speed_life; };
layout(set=0,binding=10,std430) buffer FirePackets { Packet jets[]; };
layout(set=0,binding=11,std430) buffer Structure { uint support_parent[]; };
// One entry covers 1024 stable particle IDs. Membership is conservative:
// conversions add bits immediately, so duplicate or stale bits only add work.
layout(set=0,binding=12,std430) buffer Pages { uvec2 page[]; }; // kinds/heat, compact support offset
layout(set=0,binding=13,std430) buffer Schedule { uint work[]; }; // count, two reserved words, then page indices
// MOTION is consumed by the next motion pass. Spill and form release also set it.
const uint HOT=1u<<24, NEAR_HEAT=1u<<25, MOTION=1u<<26;
const uint UNLISTED=1u<<23, MATERIAL_MASK=HOT-1u, WATER_PAGE=1u<<31;
layout(push_constant,std430) uniform Params {
    ivec4 dims_phase;
    ivec4 clock_flags; // tick, material pull mask, command flags, capacity
    vec4 focus_radius;
    vec4 wind_force;
    vec4 nozzle_pitch;
    vec4 stream_dt;
    ivec4 weather_grid;
    vec4 pulse_incident;
} pc;
#define GRID_SIZE pc.dims_phase.xyz
#define STORAGE_WRITE
#include "motion_layout.glslinc"
#include "storage_pages.glslinc"
const uint SAND=1u, WATER=2u, STONE=3u, WOOD=4u, ICE=5u, ROCK=8u;
const uint GRASS=11u, ASH=12u, STEAM=13u, LAVA=14u, VINE=15u, MUD=16u, CHAR=17u;
const int BURN=0, JET=1, AIR=2, COLLECT=3, STEAM_COLLECT=4, RECOVER=5, SOAK=6;
const int DRY=7, FREEZE=8, THAW=9, BOIL=10, QUENCH=11, CHARRED=12, ASHED=13;
const int FIELD_MOVES=14, FALLS=15, HUMIDITY=16, CONDENSED_NOW=17, HIT=18, NO_ROOM=19;
const int WIND_MOVES=20, WATER_MOVES=21, VINE_MOVES=22, THERMAL_TICK=23;
const int JET_POS=32, BURN_POS=JET_POS+64*3;
const ivec3 faces[6]=ivec3[6](ivec3(0,1,0),ivec3(1,0,0),ivec3(0,0,1),ivec3(-1,0,0),ivec3(0,0,-1),ivec3(0,-1,0));
float pitch(){return pc.nozzle_pitch.w;}
bool flag(int mask){return (pc.clock_flags.z & mask)!=0;}
bool pulls(uint k){return (uint(pc.clock_flags.y)&(1u<<k))!=0u && (k!=WATER || !flag(8));}
int tick(){return pc.clock_flags.x;}
uint hash32(uint x){x^=x>>16; x*=0x7feb352du; x^=x>>15; x*=0x846ca68bu; return x^(x>>16);}
bool inside(ivec3 p){return all(greaterThanEqual(p,ivec3(0))) && all(lessThan(p,GRID_SIZE));}
int flatten(ivec3 p){return p.x+GRID_SIZE.x*(p.z+GRID_SIZE.z*p.y);}
ivec3 xyz(int i){int row=i/GRID_SIZE.x;return ivec3(i%GRID_SIZE.x,row/GRID_SIZE.z,row%GRID_SIZE.z);}
vec3 centre(ivec3 p){return (vec3(p)+0.5)*pitch();}
int token(ivec3 p){return inside(p)?read_cell(p,flatten(p)):-3;}
uint material(int raw){return raw>0?kind[raw-1]:uint(max(0,-raw));}
uint slot_for(uint k){return k==7u?WOOD:(k==ROCK?STONE:(k==9u?ICE:k));}
bool fuel(uint k){return k==GRASS||k==WOOD||k==CHAR||k==VINE||k==7u;}
bool structural(uint k){return k==WOOD||k==ICE||k==VINE||k==CHAR;}
float base(uint k){return k==LAVA?480.0:(k==STEAM?105.0:(k==ICE?-4.0:20.0));}
float capacity(uint k){return k==WATER?1.9:(k==MUD?1.55:(k==LAVA?1.4:(k==ICE?1.3:1.0)));}
float temperature(int id,uint k){return base(k)+float(history[id].x)/16.;}
void include_bit(int id,uint mask){
    uint tile=uint(id)>>10u;
    if((page[tile].x&mask)!=mask)atomicOr(page[tile].x,mask);
}
uint support_slot(uint id){return page[id>>10u].y+(id&1023u);}
void set_temp(int id,uint k,float t){history[id].x=int(round((clamp(t,-140.,820.)-base(k))*16.));}
void convert(int id,uint from,uint to,float temp){
    atomicAdd(meta[slot_for(from)],0xffffffffu); atomicAdd(meta[slot_for(to)],1u);
    kind[id]=to; history[id].y=0; set_temp(id,to,temp);
    include_bit(id,(1u<<to)|HOT|((to==WATER||to==MUD)?MOTION:0u));
}
int weather_index(ivec3 p){ivec3 d=pc.weather_grid.xyz;return p.x+d.x*(p.z+d.z*p.y);}
int new_id(){
    uint n=atomicAdd(meta[0],0u);
    while(n<uint(pc.clock_flags.w)){
        uint was=atomicCompSwap(meta[0],n,n+1u); if(was==n)return int(n); n=was;
    }
    atomicAdd(s[NO_ROOM],1); return -1;
}
// Claim a real empty cell before consuming moisture or material. A failed
// reservation leaves both the sparse world and the inventories unchanged.
int spawn_at(ivec3 p,uint k,int reuse){
    if(!inside(p)||token(p)!=0)return -1;
    int index=flatten(p), dest=reserve_cell(index);
    if(dest<0 || atomicCompSwap(cell[dest],0,-100)!=0)return -1;
    int id=reuse>=0?reuse:new_id();
    if(id<0){atomicExchange(cell[dest],0);return -1;}
    pos[id]=index;previous[id]=index;kind[id]=k;history[id]=ivec2(0);
    for(int a=0;a<3;a++){vel[motion_index(id,a)]=0.;travel[motion_index(id,a)]=0.;}
    include_bit(id,(1u<<k)|(k==STEAM?HOT:0u));
    atomicAdd(meta[k],1u);atomicExchange(cell[dest],id+1);return id;
}
bool move_empty(int id,ivec3 from,ivec3 to){
    if(!inside(to))return false;
    int index=flatten(to), dst=existing_slot(to,index);
    if(dst==-3 || (dst>=0 && cell[dst]!=0))return false;
    int src=existing_slot(from,pos[id]);
    if(src<0)return false;
    if(dst<0)dst=reserve_cell(index);
    if(dst<0||atomicCompSwap(cell[dst],0,id+1)!=0)return false;
    cell[src]=0;
    pos[id]=index;return true;
}
void put_point(int at,vec3 p){s[at]=floatBitsToInt(p.x);s[at+1]=floatBitsToInt(p.y);s[at+2]=floatBitsToInt(p.z);}
int trace_segment(vec3 from,vec3 to,bool pass_water){
    // Grid traversal in parametric segment coordinates. A thin wall cannot
    // be skipped by a hot packet, including at diagonal and grazing angles.
    vec3 g=from/pitch(), delta=(to-from)/pitch();
    ivec3 p=ivec3(floor(g)),end=ivec3(floor(to/pitch())),dir=ivec3(sign(delta));
    vec3 crossing=vec3(1e30),step_t=vec3(1e30);
    for(int a=0;a<3;a++)if(dir[a]!=0){
        crossing[a]=(float(p[a]+max(dir[a],0))-g[a])/delta[a]; step_t[a]=abs(1./delta[a]);
    }
    ivec3 extent=abs(end-p);int limit=extent.x+extent.y+extent.z+1;
    for(int i=0;i<limit;i++){
        int raw=token(p);
        // The caster's displacement marker occupies the hand and eye cells.
        // Emitted heat travels out of the character, then collides with terrain.
        if(raw!=0 && raw!=-7 && (raw<0||(kind[raw-1]!=STEAM && (!pass_water||kind[raw-1]!=WATER))))return raw;
        if(all(equal(p,end)))break;
        int a=crossing.x<=crossing.y && crossing.x<=crossing.z?0:(crossing.y<=crossing.z?1:2);
        p[a]+=dir[a];crossing[a]+=step_t[a];
    }
    return 0;
}
void weather_source(int id,ivec3 p,uint k){
    if(k==ICE||k==STEAM||k==LAVA)include_bit(id,HOT);
    int value=k==WATER?38:(k==MUD?29:(k==GRASS?15:0));
    if(value!=0 && token(p+faces[0])==0)atomicMax(climate[weather_index(p/pc.weather_grid.w)].y,value);
    if(fuel(k)){
        for(int n=0;n<6;n++)if(material(token(p+faces[n]))==WATER){history[id].y=255<<9;break;}
    }
}
void weather_init(int index){
    ivec3 d=pc.weather_grid.xyz;
    if(index>=d.x*d.y*d.z)return;
    int row=index/d.x;
    ivec3 p=ivec3(index%d.x,row/d.z,row%d.z);
    int moisture=5;
    for(int y=-2;y<=1;y++)for(int z=-2;z<=2;z++)for(int x=-2;x<=2;x++){
        ivec3 off=ivec3(x,y,z),q=p+off;
        if(all(greaterThanEqual(q,ivec3(0)))&&all(lessThan(q,d)))
            moisture=max(moisture,climate[weather_index(q)].y-6*(x*x+y*y+z*z));
    }
    int m=max(1,int(round(float(moisture)*pow(.045/pitch(),3.))));
    climate[index].x=m;climate[index].z=m;atomicAdd(s[AIR],m);
}
void weather_step(int index){
    ivec3 d=pc.weather_grid.xyz;if(index>=d.x*d.y*d.z)return;
    if(climate[index].x<climate[index].z && tick()>=climate[index].w){
        int add=min(climate[index].z-climate[index].x,max(1,int(round(pow(.045/pitch(),3.)))));
        climate[index].x+=add;climate[index].w=tick()+(climate[index].y>0?120:360);
        atomicAdd(s[RECOVER],add);atomicAdd(s[AIR],add);
    }
}
void condense_air(){
    vec3 f=pc.focus_radius.xyz;ivec3 p=ivec3(floor(f/pitch()));
    if(!inside(p))return;
    int own=weather_index(p/pc.weather_grid.w);s[HUMIDITY]=climate[own].x;
    if(!flag(2)||s[CONDENSED_NOW]>0||tick()%12!=0)return;
    int first=token(p);if(first!=0 && material(first)!=WATER && material(first)!=STEAM)return;
    int budget=clamp(int(ceil(pc.wind_force.w*3.)),1,24),placed=0;
    int span=clamp(int(ceil(pc.focus_radius.w/pitch())),1,512);
    for(int i=0;i<128 && placed<budget;i++){
        uint r=hash32(uint(i+tick()*397)),r2=hash32(r);
        ivec3 off=ivec3(int(r&1023u),int((r>>10)&1023u),int(r2&1023u))*2*span/1023-span;
        ivec3 q=i==0?p:p+off;
        if(!inside(q)||distance(centre(q),f)>pc.focus_radius.w||token(q)!=0)continue;
        int source=weather_index(q/pc.weather_grid.w);
        if(climate[source].x<=0 || (first==0 && trace_segment(f,centre(q),true)!=0))continue;
        if(spawn_at(q,WATER,-1)<0)continue;
        climate[source].x--;climate[source].w=tick()+720;
        s[AIR]--;s[COLLECT]++;placed++;
    }
    s[HUMIDITY]=climate[own].x;
}
void advance_jet(int lane){
    if(lane>=64)return;
    Packet packet=jets[lane];
    if(flag(4)&&lane==tick()%64&&dot(pc.stream_dt.xyz,pc.stream_dt.xyz)>.5){
        uint r=hash32(uint(tick()));vec3 jitter=vec3(float(r&255u),float((r>>8)&255u),float((r>>16)&255u))/255.-.5;
        packet.point_age=vec4(pc.nozzle_pitch.xyz,0.);
        packet.speed_life=vec4(normalize(pc.stream_dt.xyz+jitter*min(.3,pc.focus_radius.w*.35))*(6.+pc.wind_force.w*.7),.48);
    }
    if(packet.speed_life.w<=0.)return;
    float dt=pc.stream_dt.w;vec3 from=packet.point_age.xyz;
    packet.speed_life.y+=4.2*dt;packet.point_age.w+=dt;
    vec3 to=from+packet.speed_life.xyz*dt;
    int raw=trace_segment(from,to,false);
    if(raw!=0 || packet.point_age.w>=packet.speed_life.w){
        if(raw>0){atomicAdd(history[raw-1].x,3200);include_bit(raw-1,HOT);atomicAdd(s[HIT],1);}
        packet.speed_life.w=0.;
    }else{
        packet.point_age.xyz=to;
        int out_slot=atomicAdd(s[JET],1);put_point(JET_POS+out_slot*3,to);
    }
    jets[lane]=packet;
}
void pair_heat(int id,ivec3 p,uint k){
    // Disjoint face matching gives each endpoint one writer. Rotating all
    // three axes and both parities transfers heat without in-place cascades.
    int axis=tick()%3,parity=(tick()/3)&1;
    if((p[axis]&1)!=parity || k==6u || k>=18u)return;
    ivec3 q=p;q[axis]++;int raw=token(q);if(raw<=0)return;
    int peer=raw-1;uint other=kind[peer];if(other==6u || other>=18u)return;
    float a=temperature(id,k),b=temperature(peer,other),diff=b-a;
    if(abs(diff)<.15)return;
    bool wet_hot=(k==LAVA && other==WATER)||(k==WATER && other==LAVA);
    float rate=wet_hot?.23:((k==LAVA||other==LAVA) && k!=other?.0026:.065);
    if((fuel(k)&&other==WATER)||(k==WATER&&fuel(other)))rate=.28;
    if(fuel(k)&&fuel(other)){
        if((history[id].y&255)!=0 || (history[peer].y&255)!=0)rate=.16;
        vec3 dir=vec3(q-p);
        float wind=flag(16)?dot(pc.wind_force.xyz,dir)*sign(-diff):0.;
        rate*=clamp(1.+wind*.85,.15,2.);
    }
    float e=diff*rate*min(capacity(k),capacity(other));
    set_temp(id,k,a+e/capacity(k));set_temp(peer,other,b-e/capacity(other));
    include_bit(id,HOT);include_bit(peer,HOT);
}
int liquid_neighbors(ivec3 p){
    int support=0;
    for(int n=0;n<6;n++)if(material(token(p+faces[n]))==WATER)support+=n==0?3:1;
    return support;
}
void density_swap(int id,int phase){
    // Test material before reading positions. The light endpoint also
    // writes the water endpoint's position during commit.
    uint k=kind[id];
    if(k!=ASH && !(k==STEAM && (phase==9 || phase==20)))return;
    int lo=pos[id];if(lo<0)return;
    int hi,raw;
    if(phase==9){
        // Take every eligible vertical face, independent of height parity.
        // Steam and ash have no donor, support or reaction age. Borrow that
        // word until phase 20 so newly arrived water cannot sink twice.
        hi=lo+GRID_SIZE.x*GRID_SIZE.z;
        raw=hi<GRID_SIZE.x*GRID_SIZE.y*GRID_SIZE.z ? read_cell(hi) : 0;
        history[id].y=raw>0 && kind[raw-1]==WATER ? raw : 0;
        return;
    }
    if(phase==20){
        raw=history[id].y;
        if(raw==0)return;
        history[id].y=0;
        hi=lo+GRID_SIZE.x*GRID_SIZE.z;
    }else{
        int axis=phase==18?0:2;
        ivec3 p=xyz(lo),q=p;
        q[axis]+=((p[axis]&1)==(tick()&1)?1:-1);
        // Only a submerged high-pressure face can push a lighter ash grain
        // out of the way. An unpressurised water/ash interface is stable.
        raw=token(q);if(raw<=0 || kind[raw-1]!=WATER)return;
        if(liquid_neighbors(q)<=liquid_neighbors(p) && material(token(q+faces[0]))!=WATER)return;
        hi=flatten(q);
    }
    previous[id]=lo;previous[raw-1]=hi;pos[id]=hi;pos[raw-1]=lo;
    write_cell(lo,raw);write_cell(hi,id+1);
    if(k==ASH)vel[motion_index(id,1)]=max(vel[motion_index(id,1)],.45);
}
// Broad phase only. A hash collision admits extra exact probes. The
// table follows the page list and is stamped immediately before wetting.
uint wet_slot(ivec3 tile) {
    uint key=uint(tile.x+tile.z*97+tile.y*3571);
    uint pages=uint(page.length());
    return 3u+pages+key%min(pages,16384u);
}
bool near_water(ivec3 p) {
    ivec3 tile=p>>5;
    if(work[wet_slot(tile)]==uint(tick()))return true;
    for(int axis=0;axis<3;axis++) {
        int offset=p[axis]&31;
        if(offset==0 || offset==31) {
            ivec3 adjacent=tile;
            adjacent[axis]+=offset==0?-1:1;
            if(work[wet_slot(adjacent)]==uint(tick()))return true;
        }
    }
    return false;
}
void wet_bed(int id,ivec3 p){
    if(pc.dims_phase.w<0 && !near_water(p)){history[id].y=0;return;}
    uint bottom=material(token(p+faces[5]));
    if(bottom!=STONE && bottom!=SAND && bottom!=ROCK && bottom!=MUD && (bottom<18u || bottom>20u)){
        history[id].y=0;return;
    }
    // The support below has already been classified and cannot be water.
    int donor=-1;
    for(int n=0;n<5;n++){
        int raw=token(p+faces[n]);
        if(raw>0 && kind[raw-1]==WATER){donor=raw-1;break;}
    }
    if(donor<0){history[id].y=0;return;}
    history[id].y=min(6,history[id].y+1);if(history[id].y<6)return;
    if(atomicCompSwap(kind[donor],WATER,0u)!=WATER)return;
    write_cell(pos[donor],0);previous[donor]=-1;pos[donor]=-1;
    atomicAdd(meta[WATER],0xffffffffu);
    float t=.5*(temperature(id,SAND)+temperature(donor,WATER));
    for(int a=0;a<3;a++)vel[motion_index(id,a)]=.5*(vel[motion_index(id,a)]+vel[motion_index(donor,a)]);
    convert(id,SAND,MUD,t);history[id].y=donor+1;atomicAdd(s[SOAK],1);
}
void react(int id,ivec3 p,uint k){
    float t=temperature(id,k);
    if(tick()%12==0){
        float rate=k==STEAM?.065:(k==LAVA?.0008:(k==ICE?.018:.033));
        t+=(20.-t)*rate;set_temp(id,k,t);
    }
    if(k==WATER && t<=-2.){convert(id,k,ICE,clamp(t*.45,-26.,-4.));atomicAdd(s[FREEZE],1);return;}
    if(k==WATER && t>=99.){convert(id,k,STEAM,max(104.,t-28.));atomicAdd(s[BOIL],1);return;}
    if(k==ICE && t>=4.){convert(id,k,WATER,t-12.);atomicAdd(s[THAW],1);return;}
    if(k==STEAM && t<=51.){convert(id,k,WATER,t);return;}
    if(k==LAVA && t<=155.){
        bool mineral=false;
        for(int n=0;n<6;n++)if(material(token(p+faces[n]))==STONE){mineral=true;break;}
        convert(id,k,mineral?STONE:ROCK,90.);atomicAdd(s[QUENCH],1);return;
    }
    if(k==MUD && t>=92.){
        int donor=history[id].y-1;
        for(int n=0;n<6;n++){
            if(spawn_at(p+faces[n],STEAM,donor)<0)continue;
            convert(id,k,SAND,45.);atomicAdd(s[DRY],1);break;
        }
        return;
    }
    if(!fuel(k))return;
    int age=history[id].y & 255;
    bool wet=false;
    for(int n=0;n<6;n++)if(material(token(p+faces[n]))==WATER){wet=true;break;}
    float moisture=float((history[id].y>>9)&255)/255.;
    if(wet)moisture=min(1.,moisture+.2);
    float evaporation=min(moisture,.045+.0018*max(t-60.,0.));
    if(t>60.)t-=(k==GRASS||k==VINE?100.:22.)*evaporation;
    moisture-=evaporation;set_temp(id,k,t);
    float ignition=k==WOOD||k==7u?135.:(k==VINE?103.:(k==CHAR?100.:90.));
    if((age>0?t>=72.:t>=ignition) && moisture<=.28 && (!wet||t>=215.)){
        age=max(1,age+int(tick()%12==0));set_temp(id,k,max(450.,t));
        int duration=k==GRASS?6:(k==VINE?10:(k==CHAR?9:21));
        if(age>duration){
            uint out_k=k==WOOD||k==7u?CHAR:ASH;
            convert(id,k,out_k,out_k==CHAR?230.:155.);
            atomicAdd(s[out_k==CHAR?CHARRED:ASHED],1);return;
        }
    }else age=0;
    history[id].y=(history[id].y & 256)|(int(round(moisture*255.))<<9)|age;
}
bool blocks_heat(int raw,int id){
    if(raw==0 || raw==id+1)return false;
    uint k=material(raw);return k!=WATER && k!=STEAM;
}
bool exposed_to_brush(vec3 origin,ivec3 p,int id){
    if(!blocks_heat(trace_segment(origin,centre(p),true),id))return true;
    // A grazing ray aimed at a cell centre can hit the next timber cell in
    // the same exposed face. Test its exposed air-side faces as well. A stone
    // screen still intercepts every path to the material behind it.
    for(int n=0;n<6;n++){
        ivec3 q=p+faces[n];if(!inside(q))continue;
        int raw=token(q);
        if(raw!=0 && material(raw)!=WATER && material(raw)!=STEAM)continue;
        vec3 surface=centre(p)+vec3(faces[n])*pitch()*.501;
        if(trace_segment(origin,surface,true)==0)return true;
    }
    return false;
}
void field_heat(int id,ivec3 p,uint k){
    vec3 point=centre(p),delta=pc.focus_radius.xyz-point;
    float radius=pc.focus_radius.w,d2=dot(delta,delta);
    if(!flag(1) || d2>=radius*radius || k>=18u || k==6u)return;
    float pulse=pc.pulse_incident.x;
    if(pulse!=0.){
        vec3 origin=pc.focus_radius.xyz;
        if(dot(pc.pulse_incident.yzw,pc.pulse_incident.yzw)>.5){
            origin-=pc.pulse_incident.yzw*pitch()*1.05;
            if(!exposed_to_brush(origin,p,id))return;
        }
        float falloff=1.-.5*d2/(radius*radius);
        set_temp(id,k,temperature(id,k)+pulse*falloff/capacity(k));
        include_bit(id,HOT);
    }
    if(flag(2) && k==STEAM && tick()%12==0){
        if(blocks_heat(trace_segment(pc.focus_radius.xyz,point,true),id))return;
        int ordinal=atomicAdd(s[CONDENSED_NOW],1);
        if(ordinal<max(1,int(ceil(pc.wind_force.w*4.)))){
            convert(id,STEAM,WATER,22.);atomicAdd(s[STEAM_COLLECT],1);
        }
    }
}
uint support_root(uint v){
    while(v!=0u){
        uint slot=support_slot(v-1u);
        uint parent=atomicAdd(support_parent[slot],0u);
        if(v==parent)return v;
        // Monotonic path splitting is safe while other lanes merge trees.
        if(parent!=0u)atomicMin(support_parent[slot],atomicAdd(support_parent[support_slot(parent-1u)],0u));
        v=parent;
    }
    return 0u;
}
void join_support(uint a,uint b){
    for(;;){
        a=support_root(a);b=support_root(b);
        if(a==b)return;
        uint hi=max(a,b),lo=min(a,b);
        if(atomicCompSwap(support_parent[support_slot(hi-1u)],hi,lo)==hi)return;
    }
}
void join_neighbors(int id,ivec3 p,uint k){
    // Root zero denotes actual mineral or ground support. This connected-
    // component solve works at arbitrary strand lengths and centimetre pitch.
    // Vines may hang from anchored timber but cannot prop up a timber bridge.
    uint own=uint(id+1);
    for(int n=0;n<6;n++){
        ivec3 q=p+faces[n];if(!inside(q)){if(n==5)join_support(own,0u);continue;}
        int raw=token(q);uint other=material(raw);
        if(other==STONE || (n==5 && (other==MUD||other==SAND||other==ROCK||(other>=18u&&other<=20u)))){
            join_support(own,0u);continue;
        }
        if(raw<=0||!structural(other))continue;
        if(k==VINE && other!=VINE){
            if(support_root(uint(raw))==0u)join_support(own,0u);
        }else if((k==VINE)==(other==VINE) && raw>id+1){
            join_support(own,uint(raw));
        }
    }
}
// The pull mask may select several materials. Count actual displacements,
// including only the affected material in each of the two pull counters.
ivec3 lane_moves=ivec3(0);
shared ivec3 group_moves;
void count_field_moves(ivec3 count){
    atomicAdd(s[FIELD_MOVES],count.x);
    if(flag(16))atomicAdd(s[WIND_MOVES],count.x);
    if(count.y>0)atomicAdd(s[WATER_MOVES],count.y);
    if(count.z>0)atomicAdd(s[VINE_MOVES],count.z);
}
void move_element(int id,ivec3 p,uint k){
    bool held=flag(1);
    vec3 delta=pc.focus_radius.xyz-centre(p);
    float r=pc.focus_radius.w, response=held?max(0.,1.-dot(delta,delta)/(r*r)):0.;
    bool wind=flag(16) && response>0.;
    bool draw=response>0. && pulls(k);
    bool fall=structural(k) && (history[id].y&256)!=0;
    if(k==SAND || (k>=7u&&k<=9u)){
        if(wind)for(int a=0;a<3;a++)vel[motion_index(id,a)]+=pc.wind_force[a]*response*pc.wind_force.w*24.*pc.stream_dt.w;
        return;
    }
    bool mobile=k==WATER||k==STEAM||k==ASH||k==LAVA||k==MUD||k==VINE||fall;
    if(!mobile || (structural(k)&&!fall&&!draw))return;
    vec3 v=vec3(vel[motion_index(id,0)],vel[motion_index(id,1)],vel[motion_index(id,2)]);
    if(k==WATER&&!draw&&!wind && dot(v,v)<.0009)return;
    vec3 d=get_travel(id);float dt=pc.stream_dt.w;
    // Ordinary liquid gravity/drainage is already resolved by the shared
    // water phases. Only a field impulse and its coasting motion are added.
    vec3 a=vec3(0,k==STEAM?4.4:-9.81,0);
    if(k==ASH){
        // Loose ash is entrained by water spilling against the bank. Static
        // pressure on opposite faces cancels. An exposed face can move and
        // carry its existing velocity into the downstream channel.
        for(int n=1;n<=4;n++){
            ivec3 side=p+faces[n];if(material(token(side))!=WATER)continue;
            float head=1.;
            for(int layer=1;layer<=4;layer++){
                if(material(token(side+ivec3(0,layer,0)))!=WATER)break;
                head+=1.;
            }
            a-=vec3(faces[n])*head*18.;a.y+=head*3.5;
        }
    }
    if(draw)a+=delta*(95.*response*pc.wind_force.w)-v*(8.*sqrt(response));
    if(wind)a+=pc.wind_force.xyz*(k==ASH||k==STEAM?115.:48.)*response*pc.wind_force.w;
    v=clamp((v+a*dt)*(k==STEAM?.991:.996),-15.,15.);d+=v*dt;
    int start=pos[id];previous[id]=start;
    for(int it=0;it<8;it++){
        vec3 ab=abs(d);int axis=ab.y>=ab.x&&ab.y>=ab.z?1:(ab.x>=ab.z?0:2);
        if(ab[axis]<pitch())break;
        int sign_d=d[axis]>0.?1:-1;ivec3 dst=p;dst[axis]+=sign_d;
        if(move_empty(id,p,dst)){d[axis]-=sign_d*pitch();p=dst;}
        else{
            // A neighbouring water parcel can still occupy the next cell
            // of an airborne stream during this tick. Lose the attempted
            // step, but keep its momentum with a small viscous loss. Never
            // move through the neighbour or carry velocity into a wall.
            d[axis]=0.;
            int other=pc.dims_phase.w==25 && history[id].x>0 && p.y>=history[id].x ? token(dst) : 0;
            if(other>0 && kind[other-1]==WATER)v[axis]*=.98;
            else v[axis]=0.;
        }
    }
    // Hot fluid spreads only across an obstructed down face and takes an
    // open spillway. This keeps an isolated level basin still.
    if(k==LAVA && tick()%9==0 && token(p+faces[5])!=0){
        int first=int(hash32(uint(id+tick()/9))&3u);
        for(int j=0;j<4;j++){ivec3 dst=p+faces[1+(first+j)%4];
            if(token(dst+faces[5])==0 && move_empty(id,p,dst))break;}
    }
    if(k==ASH && token(p+faces[5])!=0 && v.y<=0.){
        int first=int(hash32(uint(id+tick()))&3u);
        for(int j=0;j<4;j++){
            ivec3 across=p+faces[1+(first+j)%4],lower=across+faces[5];
            if(token(across)==0 && move_empty(id,p,lower)){p=lower;break;}
        }
    }
    if(start!=pos[id]){
        if(draw||wind){
            ivec3 moved=ivec3(1,int(draw && k==WATER),int(draw && k==VINE));
            if(pc.dims_phase.w<0)lane_moves+=moved;
            else count_field_moves(moved);
        }
        else if(fall)atomicAdd(s[FALLS],1);
    }
    // Mud still needs gravity and sand pull after wetting an ordinary bed.
    // Water only coasts while the next integration can change its state.
    if(k==MUD || (k==WATER && dot(v,v)>=.0009))include_bit(id,MOTION);
    for(int a0=0;a0<3;a0++){vel[motion_index(id,a0)]=v[a0];travel[motion_index(id,a0)]=d[a0];}
}
uint phase_mask(int phase){
    uint structures=(1u<<WOOD)|(1u<<ICE)|(1u<<VINE)|(1u<<CHAR);
    uint fuels=(1u<<WOOD)|(1u<<7u)|(1u<<GRASS)|(1u<<VINE)|(1u<<CHAR);
    if(phase==5)return HOT|NEAR_HEAT;
    if(phase==6)return HOT|fuels;
    if(phase==22)return HOT;
    if(phase==7)return 1u<<SAND;
    if(phase==23)return 1u<<WATER;
    if(phase==9)return (1u<<STEAM)|(1u<<ASH);
    if(phase==18||phase==19)return 1u<<ASH;
    if(phase==10){
        uint mobile=MOTION;
        if(flag(32)||pulls(WATER)||flag(16))mobile|=1u<<WATER;
        if(flag(64))mobile|=(1u<<STEAM)|(1u<<ASH)|(1u<<LAVA)|(1u<<MUD)|structures;
        if(flag(16))mobile|=(1u<<SAND)|(1u<<7u)|(1u<<8u)|(1u<<9u);
        return mobile;
    }
    if(phase==13)return fuels;
    if(phase==16)return 1u<<VINE;
    return structures;
}
void run_material(int id,int phase,bool water_only){
    if(uint(id)>=meta[0]||id>=pc.clock_flags.w)return;
    if(phase==9 || phase==20 || phase==18 || phase==19){density_swap(id,phase);return;}
    int index=pos[id];if(index<0)return;
    uint k=water_only?WATER:kind[id];
    // A standalone seed can provide incomplete CPU ranges. Backfill its
    // actual page membership once, before any scheduled material pass.
    // Keep the same fracture aliases as elements.gd and veto pure-page
    // shortcuts when the supplied page description was incomplete.
    if(phase==1 && (page[id>>10].x&(1u<<k))==0u){
        uint mask=(1u<<k)|UNLISTED;
        if(k>=18u && k<=20u)mask|=1u<<SAND;
        if(k>=STONE && k<=ICE)mask|=1u<<(k==STONE?8u:(k==WOOD?7u:9u));
        include_bit(id,mask);
    }
    if(k==0u || k==6u || k>=18u)return;
    ivec3 p=xyz(index);
    if(phase==23){
        if(k==WATER)atomicExchange(work[wet_slot(p>>5)],uint(tick()));
    }
    else if(phase==1)weather_source(id,p,k);
    else if(phase==4)field_heat(id,p,k);
    else if(phase==5)pair_heat(id,p,k);
    else if(phase==6)react(id,p,k);
    else if(phase==7 && k==SAND)wet_bed(id,p);
    else if(phase==10)move_element(id,p,k);
    else if(phase==13 && fuel(k) && (history[id].y&255)!=0){
        int slot=atomicAdd(s[BURN],1);if(slot<128)put_point(BURN_POS+slot*3,centre(p));
    }
    else if(phase==22){
        if(abs(temperature(id,k)-20.)>.03){
            for(int n=0;n<6;n++){int raw=token(p+faces[n]);if(raw>0)include_bit(raw-1,NEAR_HEAT);}
        }
    }
    else if(phase==14 && structural(k))support_parent[support_slot(uint(id))]=uint(id+1);
    else if(phase==15 && structural(k) && k!=VINE)join_neighbors(id,p,k);
    else if(phase==16 && k==VINE)join_neighbors(id,p,k);
    else if(phase==17 && structural(k))history[id].y=(history[id].y&~256)|(support_root(uint(id+1))!=0u?256:0);
}

// A sealed water slab never runs chemistry. Mark its pumping range once
// and count time below the drain in active ticks. Source and drain cannot
// overlap, so each old cell has a single writer. Competing outlets use
// move_empty's atomic claim before releasing the particle's old cell.
void recirculate(int id){
    if(id>=pc.clock_flags.w || pos[id]<0 || kind[id]!=WATER)return;
    if(history[id].x==0)history[id].x=pc.weather_grid.w+1;
    ivec3 p=xyz(pos[id]);
    if(p.y>pc.weather_grid.w){
        if(history[id].y!=0)history[id].y=0;
        return;
    }
    if(history[id].y<pc.clock_flags.z){history[id].y++;return;}
    uint key=hash32(uint(id)^(uint(tick())*0x9e3779b9u));
    ivec3 size=ivec3(pc.nozzle_pitch.xyz);
    int n=int(key%uint(size.x*size.y*size.z));
    ivec3 dest=pc.weather_grid.xyz+ivec3(n%size.x,(n/size.x)%size.y,n/(size.x*size.y));
    if(!move_empty(id,p,dest))return;
    // Both interpolation endpoints are now at the outlet. Keep the
    // stable ID and material and start a fresh flight without old travel.
    previous[id]=pos[id];
    history[id].y=0;
    uint r=hash32(key);
    vec3 noise=vec3(uvec3(r,r>>10u,r>>20u)&1023u)*(2./1023.)-1.;
    vec3 v=pc.focus_radius.xyz+noise*pc.wind_force.xyz;
    for(int a=0;a<3;++a){
        int index=motion_index(id,a);
        vel[index]=v[a];
        travel[index]=0.;
    }
}

void main(){
    int id=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x);
    int phase=pc.dims_phase.w;
    if(phase==25){run_material(pc.clock_flags.y+id,10,true);return;}
    if(phase==26){recirculate(pc.clock_flags.y+id);return;}
    if(phase==40){if(id==0)work[0]=0;return;}
    if(phase>=100){
        if(uint(id)*1024u<meta[0] && (page[id].x&phase_mask(phase-100))!=0u){
            // One invocation owns this page. The dispatch barrier separates
            // consumption from new motion marked during the integration.
            if(phase==110)page[id].x&=~MOTION;
            // Motion consumes the list before any material can change.
            // A pure water page needs no per-ID material loads. A missing
            // donor has a negative position, and any conversion adds its
            // new material to the conservative mask. The upper flag fits
            // because a page spans 1024 IDs.
            uint entry=uint(id);
            if(phase==110 && (page[id].x&MATERIAL_MASK)==(1u<<WATER))entry|=WATER_PAGE;
            uint i=atomicAdd(work[0],1u);work[3+i]=entry;
        }
        return;
    }
    if(phase<0){
        if(gl_WorkGroupID.x>=work[0])return;
        // A persistent compute grid consumes the GPU-built page list. Its
        // producer and consumer use the same COMPUTE_SHADER memory barrier.
        uint local_id=gl_WorkGroupID.y*128u+gl_LocalInvocationIndex;
        for(uint slot=gl_WorkGroupID.x;slot<work[0];slot+=gl_NumWorkGroups.x){
            uint entry=work[3+slot];
            run_material(int((entry&~WATER_PAGE)*1024u+local_id),-phase,(entry&WATER_PAGE)!=0u);
        }
        // All lanes have finished their (possibly empty) list. Merge once
        // per workgroup, keeping the barriers outside divergent motion.
        if(phase==-10 && flag(1)){
            if(gl_LocalInvocationIndex==0u)group_moves=ivec3(0);
            barrier();
            if(lane_moves.x>0)atomicAdd(group_moves.x,lane_moves.x);
            if(lane_moves.y>0)atomicAdd(group_moves.y,lane_moves.y);
            if(lane_moves.z>0)atomicAdd(group_moves.z,lane_moves.z);
            barrier();
            if(gl_LocalInvocationIndex==0u && group_moves.x>0)count_field_moves(group_moves);
        }
        return;
    }
    if(phase==0){if(id==0){s[JET]=0;s[CONDENSED_NOW]=0;s[THERMAL_TICK]=tick();}return;}
    if(phase==2){weather_init(id);return;}
    if(phase==3){advance_jet(id);return;}
    if(phase==8){if(id==0)condense_air();return;}
    if(phase==11){weather_step(id);return;}
    if(phase==12){if(id==0)s[BURN]=0;return;}
    if(phase==24){
        ivec3 lo=ivec3(clamp(floor((pc.focus_radius.xyz-pc.focus_radius.www)/pitch()),vec3(0),vec3(GRID_SIZE)));
        ivec3 hi=ivec3(clamp(floor((pc.focus_radius.xyz+pc.focus_radius.www)/pitch())+1.,vec3(0),vec3(GRID_SIZE)));
        ivec3 span=hi-lo;if(any(lessThanEqual(span,ivec3(0))) || id>=span.x*span.y*span.z)return;
        int row=id/span.x;ivec3 p=lo+ivec3(id%span.x,row/span.z,row%span.z);
        int raw=token(p);if(raw>0)field_heat(raw-1,p,kind[raw-1]);
        return;
    }
    run_material(id,phase,false);
}
