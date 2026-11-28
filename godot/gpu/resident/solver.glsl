#[compute]
#version 450

layout(local_size_x=128) in;
layout(set=0,binding=0,std430) buffer Positions { int pos[]; };
layout(set=0,binding=1,std430) buffer Velocity { uint speed_bits[]; };
layout(set=0,binding=2,std430) buffer Travel { float travel[]; };
layout(set=0,binding=3,std430) buffer Occupancy { int cell[]; };
layout(set=0,binding=4,std430) buffer Meta { uint meta[]; };
layout(set=0,binding=5,std430) buffer Previous { int previous[]; };
layout(set=0,binding=6,std430) buffer Materials { uint kind[]; };
layout(set=0,binding=7,std430) buffer SolidGroups { uint solid_groups[]; };
shared uint contains_solid;
layout(push_constant,std430) uniform Params {
    ivec4 shape; // dimensions and phase, zero is integration
    vec4 field;  // local metres, pull enabled
    vec4 units;  // pitch, dt, pull radius, ID capacity
    ivec4 scheduling; // groups in the initial sand prefix, use worklist, workers
} pc;

#define GRID_SIZE pc.shape.xyz
#define STORAGE_WRITE
#include "storage_pages.glslinc"
#include "grain_extent.glslinc"
bool granular(uint k) { return k == 1u || (k >= 7u && k <= 9u); }
float get_speed(int a){return uintBitsToFloat(speed_bits[a]);}
void put_speed(int a,float v){speed_bits[a]=floatBitsToUint(v);}
// Several fine-grain faces can touch one large cube in the same phase.
// CAS exchanges each impulse with its unique incident particle.
float strike_cube(int a,float v,int dir,uint k){
    int e=grain_extent(k);float m=float(e*e*e)*(k>=22u?1.25:1.);
    uint old=atomicAdd(speed_bits[a],0u);
    for(;;){
        float u=uintBitsToFloat(old);if((v-u)*dir<=0.)return v;
        float shared_speed=(m*u+v)/(m+1.);
        uint seen=atomicCompSwap(speed_bits[a],old,floatBitsToUint(shared_speed));
        if(seen==old)return shared_speed;old=seen;
    }
}
ivec3 xyz(int p) {
    int row = p/pc.shape.x;
    return ivec3(p%pc.shape.x,row/pc.shape.z,row%pc.shape.z);
}
int occupant(ivec3 q) {
    if (any(lessThan(q,ivec3(0))) || any(greaterThanEqual(q,pc.shape.xyz))) return -3;
    return read_cell(q.x+pc.shape.x*(q.z+pc.shape.z*q.y));
}
uint hash_cell(uint k) {
    k ^= k>>16; k *= 0x7feb352du; k ^= k>>15; k *= 0x846ca68bu;
    return k^(k>>16);
}
void integrate(int id, int p) {
    float h=pc.units.x, dt=pc.units.y;
    previous[id]=p;
    ivec3 loc=xyz(p);
    vec3 v=vec3(get_speed(3*id),get_speed(3*id+1),get_speed(3*id+2));
    vec3 d=vec3(travel[3*id],travel[3*id+1],travel[3*id+2]);
    vec3 offset=pc.field.xyz-(vec3(loc)+0.5)*h-d;
    float distance2=dot(offset,offset), radius2=pc.units.z*pc.units.z;
    bool pulled=pc.field.w>0.0 && kind[id]==1u && distance2<radius2;
    vec3 a=vec3(0,-13,0);
    if (pulled) {
        float response=clamp((1.0-distance2/radius2)*2.8,0.0,1.0);
        a+=offset*(94.0*response*pc.field.w)-v*(13.0*sqrt(response*pc.field.w));
    }
    if (v.y<=0 && a.y<=0) {
        ivec3 below=loc-ivec3(0,1,0);
        int support=occupant(below);
        bool peer=support>0 && granular(kind[support-1]);
        if (support!=0 && !(pulled && peer)) {
            bool impact=peer && v.y< -0.3;
            d.y=impact ? -h : 0;
            if (!impact) v.y=0;
            a.y=0;
            if (!pulled) {
                const ivec3 dirs[4]=ivec3[4](ivec3(1,0,0),ivec3(0,0,1),ivec3(-1,0,0),ivec3(0,0,-1));
                uint start=hash_cell(uint(p))&3u;
                bool slope=false;
                for (uint i=0u;i<4u;i++) {
                    ivec3 dir=dirs[(start+i)&3u];
                    if (occupant(loc+dir)==0 && occupant(below+dir)==0) {
                        a+=vec3(dir)*(1.55*13.0); slope=true; break;
                    }
                }
                if (!slope) v.xz*=0.432341;
            }
        }
    }
    v=clamp(v+a*dt,-32.4,32.4);
    for (int k=0;k<3;k++) {
        if (a[k]==0.0 && abs(v[k])<0.03) v[k]=0;
        put_speed(3*id+k,v[k]);
        travel[3*id+k]=d[k]+v[k]*dt;
    }
}
void solve_face(int id, int p, int phase) {
    int k=(phase-1)/2, parity=(phase-1)%2;
    int loc=xyz(p)[k], dir=(loc&1)==parity ? 1 : -1;
    int stride=k==0 ? 1 : (k==1 ? pc.shape.x*pc.shape.z : pc.shape.x);
    int q=p+dir*stride;
    int other=(loc+dir<0 || loc+dir>=pc.shape[k]) ? -3 : read_cell(q);
    float h=pc.units.x;
    int a=3*id+k;
    if (other>0 && granular(kind[other-1])) {
        // The lower endpoint is the only writer to either normal velocity.
        if (dir<0) return;
        int b=3*(other-1)+k;
        bool hit_a=travel[a]>=h, hit_b=travel[b]<=-h;
        if (!hit_a && !hit_b) return;
        if (hit_a) travel[a]=0;
        if (hit_b) travel[b]=0;
        if (get_speed(a)>get_speed(b)) {
            float shared_speed=(get_speed(a)+get_speed(b))*0.5;
            put_speed(a,shared_speed); put_speed(b,shared_speed);
        }
    } else if (travel[a]*dir>=h) {
        if (other!=0) {
            travel[a]=0;
            if(other>0 && grain_extent(kind[other-1])>1)
                put_speed(a,strike_cube(3*(other-1)+k,get_speed(a),dir,kind[other-1]));
            else if (get_speed(a)*dir>0) put_speed(a,0.);
        } else {
            if (!writable_cell(q)) return;
            write_cell(p,0); write_cell(q,id+1); pos[id]=q;
            travel[a]-=dir*h;
        }
    }
}
void main() {
    int id=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x);
    uint group=uint(id)/128u;
    if(pc.shape.w==9){
        if(id==0)solid_groups[0]=0u;
        return;
    }
    if(pc.scheduling.y!=0 && group>=uint(pc.scheduling.x)){
        if(pc.shape.w==0){
            // Material conversions and fractures have completed. Every ID
            // outside the fine-sand prefix is examined before the face passes.
            if(gl_LocalInvocationIndex==0u)contains_solid=0u;
            barrier();
            if(id<int(meta[0]) && granular(kind[id]))atomicOr(contains_solid,1u);
            barrier();
            if(gl_LocalInvocationIndex==0u && contains_solid!=0u){
                uint slot=atomicAdd(solid_groups[0],1u);
                solid_groups[slot+1u]=group;
            }
        }else if(pc.shape.w>=1 && pc.shape.w<=6){
            uint worker=group-uint(pc.scheduling.x);
            if(worker>=uint(pc.scheduling.z))return;
            for(uint slot=worker;slot<solid_groups[0];slot+=uint(pc.scheduling.z)){
                int grain=int(solid_groups[slot+1u]*128u+gl_LocalInvocationIndex);
                if(grain>=int(meta[0]) || !granular(kind[grain]))continue;
                int position=pos[grain];
                if(position>=0)solve_face(grain,position,pc.shape.w);
            }
            return;
        }
    }
    if (id>=int(meta[0])) return;
    if (pc.shape.w==8) {
        int p=pos[id];
        uint k=kind[id];
        if (k==0u && p==-1) {previous[id]=-1;return;}
        int e=grain_extent(k);
        bool valid=p>=0 && p<pc.shape.x*pc.shape.y*pc.shape.z && seeded_material(k);
        if (valid) valid=all(lessThanEqual(xyz(p)+ivec3(e),pc.shape.xyz));
        if (valid) {
            for(int y=0;y<e;y++)for(int z=0;z<e;z++)for(int x=0;x<e;x++){
                int slot=reserve_cell(p+x+pc.shape.x*(z+pc.shape.z*y));
                if(slot<0 || atomicCompSwap(cell[slot],0,id+1)!=0) valid=false;
            }
        }
        if (!valid) {
            pos[id]=-1; previous[id]=-1; kind[id]=0u;
            atomicAdd(meta[7],1u);
        } else {
            previous[id]=p;
            atomicAdd(meta[kind[id]],1u);
        }
        return;
    }
    if (!granular(kind[id])) return;
    int p=pos[id];
    if(p<0) return;
    if(pc.shape.w==0) integrate(id,p);
    else solve_face(id,p,pc.shape.w);
}
