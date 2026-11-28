#[compute]
#version 450
layout(local_size_x=64) in;
layout(set=0,binding=0,std430) buffer Position {int pos[];};
layout(set=0,binding=1,std430) buffer Velocity {uint speed[];};
layout(set=0,binding=2,std430) buffer Remainder {float travel[];};
layout(set=0,binding=3,std430) buffer Occupancy {int cell[];};
layout(set=0,binding=4,std430) buffer Inventory {uint meta[];};
layout(set=0,binding=5,std430) buffer Previous {int previous[];};
layout(set=0,binding=6,std430) buffer Material {uint kind[];};
// Each pressure-formed body retains its constituent IDs until it opens.
// Authored bodies have a contiguous reserved ID range and need no table.
layout(set=0,binding=7,std430) buffer Membership {int member[];};
layout(set=0,binding=8,std430) buffer Feedback {int s[];};
layout(set=0,binding=9,std430) buffer Pressure {int history[];};
layout(push_constant,std430) uniform Parameters {
    ivec4 shape_phase, range, action;
    vec4 units, field, point, direction, target;
} pc;
#define GRID_SIZE pc.shape_phase.xyz
#define STORAGE_WRITE
#include "storage_pages.glslinc"
#include "grain_extent.glslinc"
const int SLOTS=512, STRIDE=644; // root+1, mass, flight, strain, up to 640 stable IDs
int volume(int e){return e*e*e;}
int cell_index(ivec3 p){return p.x+GRID_SIZE.x*(p.z+GRID_SIZE.z*p.y);}
ivec3 xyz(int at){int row=at/GRID_SIZE.x;return ivec3(at%GRID_SIZE.x,row/GRID_SIZE.z,row%GRID_SIZE.z);}
bool inside(ivec3 p){return all(greaterThanEqual(p,ivec3(0)))&&all(lessThan(p,GRID_SIZE));}
ivec3 offset(int i,int e){return ivec3(i%e,i/e/e,i/e%e);}
vec3 center(int id,int e){return (vec3(xyz(pos[id]))+float(e)*.5)*pc.units.x;}
float component(int a){return uintBitsToFloat(atomicAdd(speed[a],0u));}
vec3 velocity(int id){return vec3(component(id*3),component(id*3+1),component(id*3+2));}
void set_speed(int id,vec3 v){for(int a=0;a<3;++a)atomicExchange(speed[3*id+a],floatBitsToUint(v[a]));}
void floor_motion(int id,vec3 impulse){set_speed(id,impulse);for(int a=0;a<3;++a)travel[3*id+a]=0.;}
#define FLOOR_SET_MOTION floor_motion
#include "floor_material.glslinc"
void add_speed(int a,float delta){
    uint old=atomicAdd(speed[a],0u);
    for(;;){uint next=atomicCompSwap(speed[a],old,floatBitsToUint(uintBitsToFloat(old)+delta));if(next==old)return;old=next;}
}
int slot_of(int id){for(int i=0;i<SLOTS;++i)if(member[i*STRIDE]==id+1)return i*STRIDE;return -1;}
int new_slot(){for(int i=0;i<SLOTS;++i)if(member[i*STRIDE]==0)return i*STRIDE;return -1;}
int claim_slot(){for(int i=0;i<SLOTS;++i)if(atomicCompSwap(member[i*STRIDE],0,-1)==0)return i*STRIDE;return -1;}
int mass(int id){int e=grain_extent(kind[id]);return kind[id]>=22u&&kind[id]<=24u ? volume(e)*5/4 : volume(e);}
bool guarded(int slot){return slot>=0 && member[slot]>0;}
int source_id(int root,int slot,int i){return slot<0?root+i:member[slot+4+i];}
bool flying(int id,int slot){return slot>=0?member[slot+2]>0:speed[3*(id+1)]==1u;}
void set_flight(int id,int slot,bool value){if(slot>=0)member[slot+2]=value?1:0;else speed[3*(id+1)]=value?1u:0u;}
void footprint(int at,int e,int token){ivec3 o=xyz(at);for(int i=0;i<volume(e);++i)write_cell(cell_index(o+offset(i,e)),token);}

// Build membership first. A failed compression leaves the previous bodies,
// velocities and all source voxels untouched. The pressure command is serial.
int compress_at(ivec3 o,int e,int slot){
    if(!inside(o)||!inside(o+ivec3(e-1)))return -1;
    int n=volume(e),required=n*5/4,count=0,pores=0;
    vec3 momentum=vec3(0);
    for(int i=0;i<n;++i){
        int at=cell_index(o+offset(i,e)),raw=read_cell(at);
        if(raw==0&&e==2&&++pores<=2)continue;
        if(raw<=0)return -1;
        int id=raw-1;uint k=kind[id];int width=grain_extent(k);
        if(k==1u){member[slot+4+count++]=id;momentum+=velocity(id);continue;}
        if(width<=1||width>e)return -1;
        ivec3 g=xyz(pos[id]);
        if(any(lessThan(g,o))||any(greaterThan(g+ivec3(width),o+ivec3(e))))return -1;
        if(at!=pos[id])continue;
        int old_slot=k>=22u?slot_of(id):-1;
        if(k>=22u&&old_slot<0)return -1;
        if(width==e&&old_slot>=0)return -1;
        int units=old_slot>=0?member[old_slot+1]:volume(width);
        if(count+units>required)return -1;
        for(int j=0;j<units;++j)member[slot+4+count++]=source_id(id,old_slot,j);
        momentum+=velocity(id)*float(units);
    }
    for(int face=0;face<6&&count<required;++face)
    for(int i=0;i<e*e&&count<required;++i){
        int a=face/2;ivec3 p=o;
        p[a]+=(face&1)==0?-1:e;p[(a+1)%3]+=i%e;p[(a+2)%3]+=i/e;
        if(!inside(p))continue;
        int raw=read_cell(cell_index(p));if(raw<=0||kind[raw-1]!=1u)continue;
        member[slot+4+count++]=raw-1;momentum+=velocity(raw-1);
    }
    if(count!=required)return -1;
    for(int i=0;i<n;++i)if(!writable_cell(cell_index(o+offset(i,e))))return -1;
    for(int i=0;i<count;++i){
        int id=member[slot+4+i];uint k=kind[id];
        if(k==0u)continue;
        int width=grain_extent(k);
        if(k>=22u&&k<=24u){int old=slot_of(id);atomicAdd(meta[21],uint(volume(width)-member[old+1]));member[old]=0;}
        footprint(pos[id],width,0);atomicAdd(meta[k],uint(-1));
        kind[id]=0u;pos[id]=-1;previous[id]=-1;
    }
    int root=member[slot+4],at=cell_index(o);uint k=uint(21+findMSB(e));
    member[slot]=root+1;member[slot+1]=count;member[slot+2]=0;member[slot+3]=0;
    pos[root]=at;previous[root]=at;kind[root]=k;
    set_speed(root,momentum/float(count));
    for(int a=0;a<3;++a)travel[3*root+a]=0.;
    footprint(at,e,root+1);atomicAdd(meta[k],1u);atomicAdd(meta[21],uint(count-n));return root;
}
// A compressed volume has extra donors. Reserve a distinct shell cell for
// each before publishing any split. Concurrent splits use CAS at the shell.
bool split(int root,int slot,vec3 push){
    int e=grain_extent(kind[root]),n=volume(e),count=slot>=0?member[slot+1]:n;
    ivec3 o=xyz(pos[root]);int found=n;
    if(e>2){
        int child_slots[8];child_slots[0]=slot;
        if(slot>=0)for(int c=1;c<8;++c){
            child_slots[c]=claim_slot();
            if(child_slots[c]<0){for(int j=1;j<c;++j)member[child_slots[j]]=0;return false;}
        }
        uint original=kind[root],child_kind=original-1u;int half_edge=e/2,units=count/8;
        for(int c=0;c<8;++c){
            int child=source_id(root,slot,c*units);
            if(slot>=0){
                int row=child_slots[c];
                if(c!=0)for(int j=0;j<units;++j)member[row+4+j]=source_id(root,slot,c*units+j);
                member[row+1]=units;member[row+2]=-pc.action.w;member[row+3]=0;member[row]=child+1;
            }else{
                speed[3*(child+1)]=0x80000000u|uint(pc.action.w);
                travel[3*(child+1)+2]=0.;
            }
            int at=cell_index(o+half_edge*offset(c,2));
            pos[child]=at;previous[child]=at;kind[child]=child_kind;
            set_speed(child,push);for(int a=0;a<3;++a)travel[child*3+a]=0.;
            footprint(at,half_edge,child+1);
        }
        atomicAdd(meta[original],uint(-1));atomicAdd(meta[child_kind],8u);atomicAdd(meta[26],1u);
        if(s[160]==root+1){s[160]=0;s[161]=0;s[162]=0;}
        return true;
    }
    for(int face=0;face<6&&found<count;++face)
    for(int i=0;i<e*e&&found<count;++i){
        int a=face/2;ivec3 p=o;
        p[a]+=(face&1)==0?-1:e;p[(a+1)%3]+=i%e;p[(a+2)%3]+=i/e;
        if(!inside(p))continue;
        int at=cell_index(p);if(read_cell(at)!=0)continue;
        int id=source_id(root,slot,found),word=reserve_cell(at);
        if(word>=0&&atomicCompSwap(cell[word],0,id+1)==0){previous[id]=at;++found;}
    }
    if(found<count){for(int i=n;i<found;++i){int id=source_id(root,slot,i);write_cell(previous[id],0);previous[id]=-1;}return false;}
    uint before=kind[root];
    for(int i=0;i<count;++i){
        int id=source_id(root,slot,i),at=i<n?cell_index(o+offset(i,e)):previous[id];
        kind[id]=1u;pos[id]=at;previous[id]=at;set_speed(id,push);
        for(int a=0;a<3;++a)travel[id*3+a]=0.;
        write_cell(at,id+1);
    }
    if(slot>=0)member[slot]=0;
    atomicAdd(meta[before],uint(-1));atomicAdd(meta[1],uint(count));
    atomicAdd(meta[21],uint(n-count));atomicAdd(meta[26],1u);
    if(s[160]==root+1){s[160]=0;s[161]=0;s[162]=0;}
    return true;
}
int nearest_body(vec3 point,float radius){
    ivec3 mid=ivec3(floor(point/pc.units.x));int r=min(32,int(ceil(radius/pc.units.x)));
    for(int shell=0;shell<=r;++shell)
    for(int z=-shell;z<=shell;++z)for(int y=-shell;y<=shell;++y)for(int x=-shell;x<=shell;++x){
        if(max(abs(x),max(abs(y),abs(z)))!=shell)continue;
        ivec3 q=mid+ivec3(x,y,z);if(!inside(q))continue;
        int raw=read_cell(cell_index(q));if(raw>0&&grain_extent(kind[raw-1])>1 && length((vec3(q)+.5)*pc.units.x-point)<=radius+pc.units.x*.8)return raw-1;
    }
    return -1;
}
void report(int id,int slot){
    if(s.length()<169)return;
    int e=grain_extent(kind[id]);
    s[160]=id+1;s[161]=slot>=0?member[slot+1]:volume(e);s[162]=flying(id,slot)?1:0;
    vec3 c=center(id,e),v=velocity(id);for(int a=0;a<3;++a){s[163+a]=floatBitsToInt(c[a]);s[166+a]=floatBitsToInt(v[a]);}
}
void command(){
    int act=pc.action.x,seq=pc.action.y,e=pc.action.z;
    if(seq<=0||meta[30]==uint(seq)||s.length()<169)return;
    int id=-1;
    if(act==2||act==3){
        int saved=s[160]-1;
        if(saved>=0&&grain_extent(kind[saved])>1){
            vec3 low=vec3(xyz(pos[saved]))*pc.units.x,hi=low+float(grain_extent(kind[saved]))*pc.units.x;
            if(distance(pc.point.xyz,clamp(pc.point.xyz,low,hi))<=pc.point.w)id=saved;
        }
    }
    if(act==3&&id<0){
        id=nearest_body(pc.point.xyz,pc.point.w);
        if(id<0||kind[id]<22u)return;
    }
    if(id<0)id=nearest_body(pc.point.xyz,pc.point.w);
    if(act==1){
        int slot=new_slot();
        if(slot<0)return;
        ivec3 at=ivec3(floor(pc.point.xyz/pc.units.x));
        if(id>=0&&e==grain_extent(kind[id]))at=xyz(pos[id]);
        else at=(at/e)*e;
        int packed=-1;
        int reach=clamp(int(ceil(pc.point.w/(pc.units.x*e))),1,12);
        for(int surface=0;surface<2&&packed<0;++surface)
        for(int shell=0;shell<=reach&&packed<0;++shell)
        for(int y=-shell;y<=shell&&packed<0;++y)for(int z=-shell;z<=shell&&packed<0;++z)for(int x=-shell;x<=shell&&packed<0;++x){
            if(max(abs(x),max(abs(y),abs(z)))!=shell)continue;
            ivec3 p=at+ivec3(x,y,z)*e;
            if(length((vec3(p)+.5*e)*pc.units.x-pc.point.xyz)>pc.point.w+pc.units.x*e)continue;
            if(!inside(p)||!inside(p+ivec3(e-1,e,e-1)))continue;
            if(surface==0){
                bool open=true;
                for(int iz=0;iz<e&&open;iz++)for(int ix=0;ix<e&&open;ix++)
                    open=read_cell(cell_index(p+ivec3(ix,e,iz)))==0;
                if(!open)continue;
            }
            packed=compress_at(p,e,slot);
        }
        if(packed>=0){id=packed;report(id,slot);}
        else if(act==1)return;
    }
    if(id<0)return;
    int slot=kind[id]>=22u?slot_of(id):-1;
    if(act==2||act==4){if(!split(id,slot,velocity(id)))return;}
    if(act==3){
        if(length(pc.direction.xyz)<.001)return;
        float base=17.5*sqrt(pc.units.w)/(1.+.065*float(grain_extent(kind[id])-1));
        base/=1.25*sqrt(1.+base*base/(32.4*32.4));
        float kg=float(mass(id))*1600.*pc.units.x*pc.units.x*pc.units.x;
        float v=min(32.4,sqrt(base*base+min(kg,170.)/max(.00001,kg)*529.*clamp(pc.direction.w,0.,1.)));
        vec3 origin=center(id,grain_extent(kind[id])),drift=velocity(id),shot=normalize(pc.direction.xyz);
        vec3 target=pc.target.xyz;bool aimed=pc.target.w>0.;
        if(s.length()>=197 && s[189]==seq){
            aimed=s[190]>0;
            if(aimed)target=intBitsToFloat(ivec3(s[191],s[192],s[193]));
            else{
                vec3 ray=intBitsToFloat(ivec3(s[194],s[195],s[196]));
                if(length(ray)>.001)shot=normalize(ray);
            }
        }
        if(aimed && distance(target,origin)>.05){
            vec3 delta=target-origin;
            float t=length(delta)/v;
            shot=normalize(delta-drift*t+vec3(0.,6.5*t*t,0.));
        }
        set_speed(id,drift+shot*v);
        for(int a=0;a<3;++a)s[171+a]=floatBitsToInt(origin[a]);
        set_flight(id,slot,true);report(id,slot);atomicAdd(meta[27],1u);
    }
    meta[30]=uint(seq);s[16]=seq;s[35]=act;
}
void integrate(int id,int e,int slot){
    previous[id]=pos[id];
    vec3 v=velocity(id),d=pc.field.xyz-center(id,e);
    float h=pc.units.x,dt=pc.units.y,r=pc.units.z;
    float density=float(mass(id))/float(volume(e));
    float decay=exp(-1.10*dt);
    if(slot>=0)member[slot+3]=floatBitsToInt(intBitsToFloat(member[slot+3])*decay);
    else travel[3*(id+1)+2]*=decay;
    vec3 a=vec3(0,-13.,0);
    if(pc.field.w>0.&&dot(d,d)<r*r){
        float response=clamp((1.-dot(d,d)/(r*r))*2.8,0.,1.)*pc.field.w/(density*(1.+.065*float(e-1)));
        a+=94.*response*d-13.*sqrt(response)*v;
    }
    v=clamp(v+a*dt,vec3(-32.4),vec3(32.4));
    set_speed(id,v);
    for(int k=0;k<3;++k)travel[id*3+k]+=v[k]*dt;
}
int face_cell(ivec3 o,int e,int axis,int plane,int i){
    o[axis]+=plane;o[(axis+1)%3]+=i%e;o[(axis+2)%3]+=i/e;
    return cell_index(o);
}
// A player-held cube can push a connected line of loose grains into an
// actual free endpoint. Validate every lane before changing anything. This
// small pass is serial and separated from the ordinary cube dispatch.
void push_bearing_face(int axis){
    int id=s[160]-1;if(id<0||grain_extent(kind[id])<=1 || pc.field.w<=0.)return;
    int e=grain_extent(kind[id]),addr=3*id+axis;
    float h=pc.units.x,d=travel[addr];if(abs(d)<h)return;
    int dir=d>0.?1:-1;
    vec3 delta=pc.field.xyz-center(id,e);
    if(dot(delta,delta)>=pc.units.z*pc.units.z || delta[axis]*dir<=h || component(addr)*dir<=.05)return;
    int run[64],pushed=0,front=dir>0?e:-1,limit=clamp(int(ceil(.45/h)),4,48);
    float momentum=component(addr)*float(mass(id));
    ivec3 o=xyz(pos[id]);int stride=axis==0?1:(axis==1?GRID_SIZE.x*GRID_SIZE.z:GRID_SIZE.x);
    for(int lane=0;lane<e*e;lane++){
        int length=0;
        for(;;){
            int plane=front+dir*length;
            if(o[axis]+plane<0 || o[axis]+plane>=GRID_SIZE[axis])return;
            int at=face_cell(o,e,axis,plane,lane),raw=read_cell(at);
            if(raw==0){if(!writable_cell(at))return;break;}
            if(raw<0||kind[raw-1]!=1u||length>=limit)return;
            momentum+=component(3*(raw-1)+axis);length++;
        }
        run[lane]=length;pushed+=length;
    }
    if(pushed==0)return;
    float common_v=momentum/(float(mass(id))+float(pushed));
    if(common_v*dir<=0.)return;
    for(int lane=0;lane<e*e;lane++){
        for(int j=run[lane]-1;j>=0;j--){
            int at=face_cell(o,e,axis,front+dir*j,lane),target=at+dir*stride;
            int grain=read_cell(at)-1;previous[grain]=at;pos[grain]=target;
            write_cell(target,grain+1);write_cell(at,0);
            atomicExchange(speed[3*grain+axis],floatBitsToUint(common_v));travel[3*grain+axis]=0.;
        }
    }
    atomicExchange(speed[addr],floatBitsToUint(common_v));
}
// Claim the entire leading face before releasing any part of the old cube.
// Water shares the translation of the matching trailing face cell.
bool move_face(int id,int e,int axis,int dir,bool ballistic,out int blocker,out int hit_cell){
    ivec3 o=xyz(pos[id]);int front=dir>0?e:-1,back=dir>0?0:e-1;
    blocker=-3;hit_cell=-1;if(o[axis]+front<0||o[axis]+front>=GRID_SIZE[axis])return false;
    int prior[64],claimed=0;
    for(int i=0;i<e*e;++i){
        int at=face_cell(o,e,axis,front,i),raw=read_cell(at);blocker=raw;hit_cell=at;
        if(raw!=0&&(raw<0||(kind[raw-1]!=2u&&!(ballistic&&kind[raw-1]==1u))))break;
        int word=reserve_cell(at);if(word<0)break;
        int seen=atomicCompSwap(cell[word],raw,id+1);
        if(seen!=raw){blocker=seen;break;}
        prior[claimed++]=raw;
    }
    if(claimed!=e*e){
        for(int i=0;i<claimed;++i)write_cell(face_cell(o,e,axis,front,i),prior[i]);
        return false;
    }
    for(int i=0;i<claimed;++i){
        int dst=face_cell(o,e,axis,back,i),w=prior[i];
        if(w>0){
            previous[w-1]=face_cell(o,e,axis,front,i);pos[w-1]=dst;
            if(kind[w-1]==1u){
                int a=3*id+axis,b=3*(w-1)+axis;
                float delta=(component(a)-component(b))*.16;
                add_speed(b,delta);add_speed(a,-delta/float(mass(id)));
            }
        }
        write_cell(dst,w);
    }
    o[axis]+=dir;pos[id]=cell_index(o);atomicAdd(meta[25],1u);return true;
}
void fracture_wall(ivec3 at,vec3 v){
    int reach=min(24,int(ceil(.20/pc.units.x)));
    for(int y=-reach;y<=reach;++y)for(int z=-reach;z<=reach;++z)for(int x=-reach;x<=reach;++x){
        ivec3 d=ivec3(x,y,z),p=at+d;if(dot(vec3(d),vec3(d))>reach*reach||!inside(p))continue;
        int dest=cell_index(p),raw=read_cell(dest);
        vec3 kick=v*.17+normalize(vec3(d)+vec3(.1,.5,.1))*1.9;
        if(raw==-3&&excavate_floor(dest,kick)){atomicAdd(s[15],1);continue;}
        if(raw<=0)continue;
        int other=raw-1;uint k=kind[other];
        if(k!=3u&&k!=4u&&k!=5u)continue;
        if(atomicCompSwap(kind[other],k,k==3u?8u:(k==4u?7u:9u))!=k)continue;
        set_speed(other,kick);
        atomicAdd(s[15],1);
    }
}
void move_axis(int id,int e,int slot,int axis){
    int address=3*id+axis;float h=pc.units.x;
    for(int i=0;i<32&&abs(travel[address])>=h;++i){
        int dir=travel[address]>0.?1:-1,other=0,hit_cell=-1;
        bool launched=flying(id,slot);
        if(move_face(id,e,axis,dir,launched,other,hit_cell)){travel[address]-=float(dir)*h;continue;}
        float v=component(address);
        vec3 incoming=velocity(id);
        float target=0.,units=float(mass(id)),load=0.;
        if(other>0&&(kind[other-1]==1u||grain_extent(kind[other-1])>1)){
            int b=(other-1)*3+axis;float u=component(b),n=float(mass(other-1));
            if((v-u)*dir>0.){
                target=(units*v+n*u)/(units+n);add_speed(b,target-u);
                load=.06*1600.*h*units*n/(units+n)*(v-u)*(v-u);
            }
            else target=v;
        }else if(other!=0 && v*dir>2.4)load=.02*1600.*h*units*v*v;
        float resistance=float(e*e)*(slot<0?330.:760.);
        if(launched&&other!=0 && v*dir>2.4){
            set_flight(id,slot,false);atomicAdd(s[36],1);
            s[169]=other>0?int(kind[other-1]):-other;s[170]=hit_cell;
        }
        if(load>resistance*.018){
            float strain=load+(slot>=0?intBitsToFloat(member[slot+3]):travel[3*(id+1)+2]);
            if(slot>=0)member[slot+3]=floatBitsToInt(strain);else travel[3*(id+1)+2]=strain;
            if(strain>=resistance){
                if(other>0&&(kind[other-1]==3u||kind[other-1]==4u||kind[other-1]==5u))fracture_wall(xyz(pos[other-1]),incoming);
                if(other==-3&&hit_cell>=0)fracture_wall(xyz(hit_cell),incoming);
                incoming[axis]=target;
                if(split(id,slot,incoming))return;
            }
        }
        if(v*dir>0.)add_speed(address,target-v);
        travel[address]=0.;break;
    }
    if(s.length()>=169&&s[160]==id+1)report(id,slot);
}
void main(){
    int i=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x);
    int phase=pc.shape_phase.w;if(phase==0){if(i==0)command();return;}
    if(phase>=6){if(i==0)push_bearing_face(phase-6);return;}
    if(phase==5){
        if(i!=0)return;
        for(int j=0;j<32;++j)for(int half_id=0;half_id<2;++half_id){
            if(j>=history[half_id])continue;
            int slot=new_slot();if(slot<0)return;
            compress_at(xyz(history[2+j+half_id*32]),2,slot);
        }
        return;
    }
    if(i>=pc.range.z)return;
    int slot=pc.range.w!=0?i*STRIDE:-1,id;
    if(slot>=0){if(!guarded(slot))return;id=member[slot]-1;}
    else id=pc.range.x+i*pc.range.y;
    uint k=kind[id];int e=grain_extent(k);
    if(e==1||(slot<0&&k>=22u))return;
    if(slot>=0 ? member[slot+2]==-pc.action.w : speed[3*(id+1)]==(0x80000000u|uint(pc.action.w)))return;
    if(phase==1)integrate(id,e,slot);else move_axis(id,e,slot,phase-2);
}
