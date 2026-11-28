#[compute]
#version 450
layout(local_size_x=64) in;
layout(set=0,binding=0,std430) buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) buffer Velocities { float velocity[]; };
layout(set=0,binding=2,std430) buffer Travels { float travel[]; };
layout(set=0,binding=3,std430) buffer Occupancy { int cell[]; };
layout(set=0,binding=4,std430) buffer Inventory { uint meta[]; };
layout(set=0,binding=5,std430) buffer Previous { int previous[]; };
layout(set=0,binding=6,std430) buffer Materials { uint kind[]; };
layout(set=0,binding=7,std430) readonly buffer Input { int input_words[]; };
layout(set=0,binding=8,std430) buffer State { int s[]; };
layout(set=0,binding=9,std430) buffer Scratch { int scratch_words[]; };
layout(push_constant,std430) uniform Params { ivec4 size_phase; ivec4 clock_span; vec4 scale_dt; } pc;

#define GRID_SIZE pc.size_phase.xyz
#define STORAGE_WRITE
#include "storage_pages.glslinc"
const int BODY = -7;
const int PACK_LIMIT = 128;
const int ACTOR_ON=1, FEET=2, ACCEPTED=5, GROUND=6, RAY_HIT=7, RAY_POS=8, RAY_KIND=11;
const int DISPLACED=12, WATER_MOVES=13, SWAPS=14, FRACTURES=15, LAST_ACTION=16;
const int PACK_ID=17, PACK_MASS=18, FLYING=19, IMPULSE=20;
const int MAX_OBSTACLE=26, BAD=27, PROPOSAL=28, SUPPORT=31, RAY_NORMAL=32;
const int ACTION_RESULT=35, CONTACTS=36, BLOCKED_LAST=37, SKIP=38;
const int OLD_GROUND=39, COUNTS=40, PACK_POINT=48, REJECT_CELL=51;
float h() { return pc.scale_dt.x; }
ivec3 dims() { return pc.size_phase.xyz; }
int tick() { return pc.clock_span.x; }
bool inside(ivec3 p) {return all(greaterThanEqual(p,ivec3(0))) && all(lessThan(p,dims()));}
int flat_cell(ivec3 p) {return p.x+dims().x*(p.z+dims().z*p.y);}
ivec3 xyz(int i) {int row=i/dims().x;return ivec3(i%dims().x,row/dims().z,row%dims().z);}
vec3 center(int i) {return (vec3(xyz(i))+.5)*h();}
vec3 input_vec(int i) {return intBitsToFloat(ivec3(input_words[i],input_words[i+1],input_words[i+2]));}
vec3 state_vec(int i) {return intBitsToFloat(ivec3(s[i],s[i+1],s[i+2]));}
void store_vec(int i,vec3 value) {ivec3 bits=floatBitsToInt(value);s[i]=bits.x;s[i+1]=bits.y;s[i+2]=bits.z;}
uint material(int raw) {return raw>0?kind[raw-1]:uint(max(-raw,0));}
bool water(int raw) {return raw>0 && kind[raw-1]==2u;}
bool barrier_for_body(int raw) {return raw!=0 && raw!=BODY && !water(raw);}
void set_motion(int id,vec3 v) {for(int a=0;a<3;++a){velocity[3*id+a]=v[a];travel[3*id+a]=0.;}}
void move_id(int id,int to) {
    int origin=pos[id];
    previous[id]=origin;
    pos[id]=to;
    write_cell(to,id+1);
}
bool swap_with_target(int id,int to) {
    if(!writable_cell(to))return false;
    int old=pos[id], other=read_cell(to);
    write_cell(old,other);
    if(other>0) {previous[other-1]=to;pos[other-1]=old;}
    move_id(id,to);
    return true;
}

// Each invocation owns one complete x/z column of the foot cylinder.
bool column(vec3 feet,int index,out ivec3 bottom,out int top) {
    int side=pc.clock_span.z;
    int dx=index%side-side/2, dz=index/side-side/2;
    ivec3 anchor=ivec3(floor(feet/h()));
    bottom=ivec3(anchor.x+dx,int(floor((feet.y+min(.007,h()*.15))/h())),anchor.z+dz);
    top=int(floor((feet.y+1.48-.00001)/h()));
    vec2 low=vec2(bottom.x,bottom.z)*h();
    vec2 nearest=feet.xz-clamp(feet.xz,low,low+vec2(h()));
    return dot(nearest,nearest)<.21*.21;
}
// Evaluate actual sole height instead of the voxel-overlap tolerance used by the cylinder.
bool supported_column(vec3 feet,ivec3 p) {
    float allowance=min(.012,max(.0045,.5*h()));
    int below=int(floor((feet.y+allowance)/h()))-1;
    if(below<0 || below>=dims().y)return false;
    return abs(feet.y-float(below+1)*h())<=allowance &&
        barrier_for_body(read_cell(flat_cell(ivec3(p.x,below,p.z))));
}
void reject_at(int reason,int at) {
    atomicOr(s[BAD],reason);
    if(at>=0)atomicMin(s[REJECT_CELL],at);
}
void begin_body() {
    s[0]=tick();s[ACCEPTED]=0;s[MAX_OBSTACLE]=-1;s[BAD]=0;s[SUPPORT]=0;s[OLD_GROUND]=0;s[REJECT_CELL]=2147483647;s[SKIP]=0;
    if(input_words[0]==0){s[SKIP]=1;return;}
    if(input_words[0]<0)return;
    vec3 goal=input_vec(1);
    if(s[ACTOR_ON]!=0) {
        vec3 old=state_vec(FEET), diff=goal-old;
        // A request cannot tunnel by jumping a wall between validated poses.
        float reach=max(.07,h()*1.25);
        float length_xz=length(diff.xz);
        if(length_xz>reach) diff.xz*=reach/length_xz;
        diff.y=clamp(diff.y,-.11,.11);
        if(s[BLOCKED_LAST]>0 && abs(diff.x)>.0001 && abs(diff.z)>.0001) {
            if((s[BLOCKED_LAST]&1)==1) diff.x=0.; else diff.z=0.;
        }
        goal=old+diff;
        if(distance(goal,old)<.00001) s[SKIP]=2;
    }
    store_vec(PROPOSAL,goal);
}
void survey(int index) {
    if(s[ACTOR_ON]!=0) {
        ivec3 old;int old_high;
        if(column(state_vec(FEET),index,old,old_high) && inside(old) && supported_column(state_vec(FEET),old)) atomicOr(s[OLD_GROUND],1);
    }
    if(s[SKIP]!=0)return;
    ivec3 p;int high;
    if(!column(state_vec(PROPOSAL),index,p,high))return;
    if(!inside(p) || !inside(ivec3(p.x,high,p.z))){reject_at(1,-1);return;}
    for(int y=high;y>=p.y;--y) {
        if(barrier_for_body(read_cell(flat_cell(ivec3(p.x,y,p.z))))){atomicMax(s[MAX_OBSTACLE],y);break;}
    }
}
void choose_height() {
    if(s[SKIP]!=0 || s[BAD]!=0 || s[MAX_OBSTACLE]<0)return;
    vec3 target=state_vec(PROPOSAL), old=state_vec(FEET);
    float surface=float(s[MAX_OBSTACLE]+1)*h();
    bool landing=s[ACTOR_ON]!=0 && target.y<=old.y+.0001 && surface<=old.y+.012;
    bool stepping=s[ACTOR_ON]!=0 && s[OLD_GROUND]!=0 && distance(target.xz,old.xz)>.0001 &&
        surface<=old.y+max(0.,intBitsToFloat(input_words[4]));
    if(landing || stepping) {target.y=surface;store_vec(PROPOSAL,target);}
    else s[BAD]=2;
}
void plan_body(int index) {
    if(s[SKIP]==1)return;
    ivec3 p;int high;
    vec3 feet=state_vec(PROPOSAL);
    if(!column(feet,index,p,high))return;
    if(!inside(p) || !inside(ivec3(p.x,high,p.z))){reject_at(1,-1);return;}
    if(supported_column(feet,p))atomicOr(s[SUPPORT],1);
    if(s[SKIP]==2)return;
    // Mirror each footprint column into a distinct free column outside the body.
    // Each water ID and destination belongs to just one invocation.
    int side=pc.clock_span.z, height=pc.clock_span.w;
    int sign_x=(p.x>=int(floor(feet.x/h())))?1:-1;
    int dest_x=p.x+sign_x*(side/2+1);
    int search_y=p.y, lift_y=high+1;
    for(int y=p.y;y<=high;++y) {
        int src=flat_cell(ivec3(p.x,y,p.z)), raw=read_cell(src);
        if(!writable_cell(src)){reject_at(16,src);return;}
        int slot=2*PACK_LIMIT+index*height+y-p.y;
        scratch_words[slot]=-1;
        if(barrier_for_body(raw)){reject_at(4,src);return;}
        if(!water(raw))continue;
        bool lateral=dest_x>=0 && dest_x<dims().x;
        if(lateral) {
            for(int x=p.x+sign_x;x!=dest_x;x+=sign_x) {
                if(barrier_for_body(read_cell(flat_cell(ivec3(x,y,p.z))))){lateral=false;break;}
            }
        }
        bool found=false;
        if(lateral) {
            search_y=max(search_y,y);
            for(;search_y<dims().y;++search_y) {
                int dst=flat_cell(ivec3(dest_x,search_y,p.z)), other=read_cell(dst);
                if((other==0 || other==BODY) && writable_cell(dst)){scratch_words[slot]=dst;++search_y;found=true;break;}
                if(!water(other))break;
            }
        }
        // A wall, the bank, or an already full side column can prevent sideways
        // outflow. This column has its own independent route to open water/air
        // above the capsule. A solid ceiling closes that route transactionally.
        if(!found) {
            for(;lift_y<dims().y;++lift_y) {
                int dst=flat_cell(ivec3(p.x,lift_y,p.z)), other=read_cell(dst);
                if((other==0 || other==BODY) && writable_cell(dst)){scratch_words[slot]=dst;++lift_y;found=true;break;}
                if(!water(other))break;
            }
        }
        if(!found){reject_at(8,src);return;}
    }
}
void old_body_column(int index) {
    if(s[SKIP]!=0 || s[BAD]!=0 || s[ACTOR_ON]==0)return;
    ivec3 p;int high;
    if(!column(state_vec(FEET),index,p,high))return;
    for(int y=p.y;y<=high;++y){int at=flat_cell(ivec3(p.x,y,p.z));if(read_cell(at)==BODY)write_cell(at,0);}
}
void new_body_column(int index) {
    if(s[SKIP]!=0 || s[BAD]!=0)return;
    ivec3 p;int high;
    if(!column(state_vec(PROPOSAL),index,p,high))return;
    for(int y=p.y;y<=high;++y) {
        int at=flat_cell(ivec3(p.x,y,p.z));
        int dst=scratch_words[2*PACK_LIMIT+index*pc.clock_span.w+y-p.y];
        if(dst>=0) {int id=read_cell(at)-1;move_id(id,dst);set_motion(id,vec3(0));atomicAdd(s[DISPLACED],1);}
        write_cell(at,BODY);
    }
}
void finish_body() {
    if(input_words[0]<0){s[ACTOR_ON]=0;s[GROUND]=0;return;}
    if(s[SKIP]==1)return;
    if(s[BAD]!=0){s[GROUND]=s[OLD_GROUND];s[BLOCKED_LAST]=(s[BLOCKED_LAST]+1)%3;return;}
    if(s[SKIP]==0)store_vec(FEET,state_vec(PROPOSAL));
    s[ACTOR_ON]=1;s[ACCEPTED]=1;s[GROUND]=s[SUPPORT];s[BLOCKED_LAST]=0;
}

void compact(vec3 point,float radius) {
    if(s[PACK_MASS]!=0)return;
    ivec3 mid=ivec3(floor(point/h()));
    int r=min(32,int(ceil(radius/h()))), count=0;
    for(int shell=0;shell<=r && count<PACK_LIMIT;++shell)
    for(int dz=-shell;dz<=shell && count<PACK_LIMIT;++dz)
    for(int dy=-shell;dy<=shell && count<PACK_LIMIT;++dy)
    for(int dx=-shell;dx<=shell && count<PACK_LIMIT;++dx) {
        if(max(abs(dx),max(abs(dy),abs(dz)))!=shell)continue;
        ivec3 p=mid+ivec3(dx,dy,dz);
        if(!inside(p))continue;
        int at=flat_cell(p),raw=read_cell(at);
        if(raw<=0 || kind[raw-1]!=1u || distance(center(at),point)>radius)continue;
        scratch_words[count++]=raw-1;
    }
    if(count<2)return;
    int root=scratch_words[0];
    for(int i=0;i<count;++i) {
        int id=scratch_words[i];kind[id]=6u;
        if(i>0){write_cell(pos[id],0);pos[id]=-1;previous[id]=-1;}
        set_motion(id,vec3(0));
    }
    meta[1]-=uint(count);meta[6]+=uint(count);
    s[PACK_ID]=root+1;s[PACK_MASS]=count;s[FLYING]=0;s[ACTION_RESULT]=1;
}
bool unpack(vec3 impulse) {
    int count=s[PACK_MASS];if(count==0)return false;
    int root=s[PACK_ID]-1,origin=pos[root], found=1;
    ivec3 mid=xyz(origin);scratch_words[PACK_LIMIT]=origin;
    for(int shell=1;shell<=12 && found<count;++shell)
    for(int dz=-shell;dz<=shell && found<count;++dz)
    for(int dy=-shell;dy<=shell && found<count;++dy)
    for(int dx=-shell;dx<=shell && found<count;++dx) {
        if(max(abs(dx),max(abs(dy),abs(dz)))!=shell)continue;
        ivec3 p=mid+ivec3(dx,dy,dz);
        if(inside(p) && read_cell(flat_cell(p))==0 && writable_cell(flat_cell(p)))scratch_words[PACK_LIMIT+found++]=flat_cell(p);
    }
    if(found<count)return false;
    for(int i=0;i<count;++i) {
        int id=scratch_words[i],at=scratch_words[PACK_LIMIT+i];
        vec3 dir=vec3(xyz(at)-mid);
        dir=dot(dir,dir)>0.?normalize(dir):vec3(0,1,0);
        pos[id]=at;previous[id]=at;write_cell(at,id+1);kind[id]=1u;
        set_motion(id,impulse+dir*.65);
    }
    meta[1]+=uint(count);meta[6]-=uint(count);
    s[PACK_ID]=0;s[PACK_MASS]=0;s[FLYING]=0;s[ACTION_RESULT]=2;return true;
}
void fracture(vec3 point,float radius,vec3 push) {
    ivec3 mid=ivec3(floor(point/h()));int r=min(24,int(ceil(radius/h())));
    for(int z=-r;z<=r;++z)for(int y=-r;y<=r;++y)for(int x=-r;x<=r;++x) {
        ivec3 p=mid+ivec3(x,y,z);
        if(!inside(p))continue;
        int at=flat_cell(p),raw=read_cell(at);if(raw<=0)continue;
        int id=raw-1;uint k=kind[id];
        if((k!=3u && k!=4u && k!=5u) || distance(center(at),point)>radius)continue;
        kind[id]=k==4u?7u:(k==3u?8u:9u);
        vec3 offset=center(at)-point;
        vec3 normal=length(offset)>.0001?normalize(offset):vec3(0,1,0);
        set_motion(id,push+normal*2.2+vec3(0,.8,0));s[FRACTURES]++;
    }
}
void action() {
    int seq=input_words[15], act=input_words[14];
    if(seq<=0 || seq==s[LAST_ACTION] || act==0)return;
    s[LAST_ACTION]=seq;s[ACTION_RESULT]=0;
    vec3 point=input_vec(16),dir=input_vec(19);
    float radius=clamp(intBitsToFloat(input_words[22]),h(),.85);
    float power=clamp(intBitsToFloat(input_words[23]),0.,1.);
    if(act==1) compact(point,radius);
    if(act==2) unpack(vec3(0));
    if(act==3 && s[PACK_MASS]==0 && length(dir)>.001) compact(point,radius);
    if(act==3 && s[PACK_MASS]>0 && length(dir)>.001) {
        store_vec(IMPULSE,normalize(dir)*(8.+7.*power));
        int root=s[PACK_ID]-1;set_motion(root,vec3(0));s[FLYING]=1;s[ACTION_RESULT]=3;
    }
    if(act==4){fracture(point,min(radius,.45),length(dir)>.001?normalize(dir)*(1.+power*3.):vec3(0,1,0));s[ACTION_RESULT]=4;}
}
void advance_projectile() {
    if(s[FLYING]==0 || s[PACK_MASS]==0)return;
    int root=s[PACK_ID]-1,start=pos[root];vec3 v=state_vec(IMPULSE);
    v.y-=3.*pc.scale_dt.y;store_vec(IMPULSE,v);
    vec3 offset=vec3(travel[3*root],travel[3*root+1],travel[3*root+2]);
    vec3 step_v=v*pc.scale_dt.y;
    int parts=max(1,int(ceil(length(step_v)/(h()*.4))));
    for(int j=0;j<parts;++j) {
        offset+=step_v/float(parts);
        for(int axis=0;axis<3;++axis) {
            if(abs(offset[axis])<.5*h())continue;
            int direction=offset[axis]>0.?1:-1;
            ivec3 next=xyz(pos[root]);next[axis]+=direction;
            int raw=inside(next)?read_cell(flat_cell(next)):-3;
            uint k=material(raw);
            if(raw<0 || k==3u || k==4u || k==5u || k==6u) {
                s[CONTACTS]++;s[FLYING]=0;
                if(inside(next) && raw>0)fracture(center(flat_cell(next)),.26,normalize(v)*2.4);
                unpack(v*.12);return;
            }
            if(!swap_with_target(root,flat_cell(next))){
                previous[root]=start;
                for(int a=0;a<3;++a)travel[3*root+a]=offset[a];
                return;
            }
            offset[axis]-=float(direction)*h();
        }
    }
    previous[root]=start;
    for(int a=0;a<3;++a)travel[3*root+a]=offset[a];
}
void flow(int id,int phase) {
    if(id>=min(pc.clock_span.y,int(meta[0])))return;
    if(kind[id]!=2u || pos[id]<0)return;
    int at=pos[id];ivec3 p=xyz(at);
    if(phase==8)previous[id]=at;
    if(phase==8 || phase==9) {
        int parity=(phase-8+(tick()&1))&1;
        int dy=(p.y&1)==parity?1:-1;
        ivec3 next=p+ivec3(0,dy,0);if(!inside(next))return;
        int dest=flat_cell(next),raw=read_cell(dest);
        if(dy==-1 && raw==0 && swap_with_target(id,dest))atomicAdd(s[WATER_MOVES],1);
        if(dy==1 && raw>0 && kind[raw-1]==1u && swap_with_target(id,dest))atomicAdd(s[SWAPS],1);
        return;
    }
    if((p.y&1)!=(tick()&1))return;
    int group=(tick()/2)%8, axis=(group&1)==0?0:2;
    int parity=(group>>1)&1, dir=(group&4)==0?1:-1;
    if((p[axis]&1)!=parity)return;
    ivec3 next=p;next[axis]+=dir;if(!inside(next))return;
    int dst=flat_cell(next);if(read_cell(dst)!=0)return;
    ivec3 below=p-ivec3(0,1,0), drop=next-ivec3(0,1,0),above=p+ivec3(0,1,0);
    bool supported=!inside(below) || read_cell(flat_cell(below))!=0;
    bool drain=inside(drop) && read_cell(flat_cell(drop))==0;
    bool head=inside(above) && water(read_cell(flat_cell(above)));
    if(supported && (drain || head) && swap_with_target(id,dst))atomicAdd(s[WATER_MOVES],1);
}
int trace(vec3 o,vec3 d,float extent,bool liquids,out vec3 point,out vec3 normal) {
    point=o;normal=vec3(0);
    if(length(d)<.00001 || extent<=0.)return 0;
    d=normalize(d);
    vec3 safe=vec3(abs(d.x)<1e-8?1e-8:d.x,abs(d.y)<1e-8?1e-8:d.y,abs(d.z)<1e-8?1e-8:d.z);
    vec3 lo=(vec3(0)-o)/safe,hi=(vec3(dims())*h()-o)/safe;
    vec3 near_v=min(lo,hi), far_v=max(lo,hi);
    float start=max(0.,max(near_v.x,max(near_v.y,near_v.z)));
    float end=min(extent,min(far_v.x,min(far_v.y,far_v.z)));
    if(end<start)return 0;
    float time=start+.00001;
    ivec3 p=clamp(ivec3(floor((o+d*time)/h())),ivec3(0),dims()-1),dir=ivec3(sign(d));
    vec3 step_time=vec3(h())/abs(safe);
    vec3 next=(vec3(p)+max(vec3(dir),vec3(0)))*h();
    next=(next-o)/safe;
    for(int a=0;a<3;++a)if(dir[a]==0)next[a]=1e20;
    for(int it=0;it<dims().x+dims().y+dims().z+3 && inside(p) && time<=end;++it) {
        int raw=read_cell(flat_cell(p));
        if(raw!=0 && raw!=BODY && (liquids || !water(raw))) {
            point=o+d*(time+.0001);return int(material(raw));
        }
        int a=next.x<=next.y && next.x<=next.z?0:(next.y<=next.z?1:2);
        time=next[a];next[a]+=step_time[a];p[a]+=dir[a];normal=vec3(0);normal[a]=-float(dir[a]);
    }
    point=o+d*extent;return 0;
}
void raycast() {
    vec3 point,normal;
    int k=0;
    if(input_words[5]!=0) {
        k=trace(input_vec(6),input_vec(9),intBitsToFloat(input_words[12]),input_words[13]==0,point,normal);
        store_vec(RAY_POS,point);store_vec(RAY_NORMAL,normal);
    }
    s[RAY_HIT]=k!=0?1:0;s[RAY_KIND]=k;
    int count=clamp(input_words[24],0,6);
    s[56]=count;
    for(int i=0;i<count;i++) {
        int a=25+i*7;
        k=trace(input_vec(a),input_vec(a+3),intBitsToFloat(input_words[a+6]),false,point,normal);
        s[57+i]=floatBitsToInt(k!=0?distance(point,input_vec(a)):-1.);
    }
}
void main() {
    int id=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x),phase=pc.size_phase.w;
    if(phase>=8 && phase<=10){flow(id+floatBitsToInt(pc.scale_dt.z),phase);return;}
    if(phase==2 || phase==4 || phase==5 || phase==6) {
        if(id>=pc.clock_span.z*pc.clock_span.z)return;
        if(phase==2)survey(id);if(phase==4)plan_body(id);if(phase==5)old_body_column(id);if(phase==6)new_body_column(id);
        return;
    }
    if(id!=0)return;
    if(phase==0)begin_body();if(phase==1)choose_height();if(phase==3)finish_body();
    if(phase==11){action();advance_projectile();}
    if(phase==12){
        raycast();for(int k=0;k<7;++k)s[COUNTS+k]=int(meta[k]);
        s[54]=paged_storage()?cell[7]:0;
        if(s[PACK_MASS]>0)store_vec(PACK_POINT,center(pos[s[PACK_ID]-1]));
    }
}
