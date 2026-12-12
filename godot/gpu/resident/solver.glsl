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
shared uint moving_axes;
layout(push_constant,std430) uniform Params {
    ivec4 shape; // dimensions and phase, zero is integration
    vec4 field;  // local metres, pull enabled
    vec4 units;  // pitch, dt, pull radius, ID capacity
    ivec4 scheduling; // group capacity, use worklist, workers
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
    return read_cell(q,q.x+pc.shape.x*(q.z+pc.shape.z*q.y));
}
uint hash_cell(uint k) {
    k ^= k>>16; k *= 0x7feb352du; k ^= k>>15; k *= 0x846ca68bu;
    return k^(k>>16);
}
uint integrate(int id, int p) {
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
    uint mask=0u;
    for (int k=0;k<3;k++) {
        if (a[k]==0.0 && abs(v[k])<0.03) v[k]=0;
        put_speed(3*id+k,v[k]);
        float remaining=d[k]+v[k]*dt;
        travel[3*id+k]=remaining;
        if(abs(remaining)>=h)mask|=1u<<k;
    }
    return mask;
}
// Header = combined group count and four rounds of three axis counts.
// Masks stay immutable for the duration of each round. Two sets of
// per-axis group lists alternate between readers and writers.
const uint HEADER_WORDS=13u;
uint mask_index(uint group,uint round_index) {
    return HEADER_WORDS+round_index*uint(pc.scheduling.x)+group;
}
uint list_index(uint slot,uint round_index,uint axis) {
    return HEADER_WORDS+(4u+3u*(round_index&1u)+axis)*uint(pc.scheduling.x)+slot;
}
uint count_index(uint round_index,uint axis) {
    return 1u+3u*round_index+axis;
}
void schedule_group(uint group,uint round_index,uint axis) {
    uint slot=atomicAdd(solid_groups[count_index(round_index,axis)],1u);
    solid_groups[list_index(slot,round_index,axis)]=group;
}
bool solve_face(int id, int p, int phase,uint round_index) {
    int k=(phase-1)/2, parity=(phase-1)%2;
    ivec3 loc=xyz(p);
    int dir=(loc[k]&1)==parity ? 1 : -1;
    int stride=k==0 ? 1 : (k==1 ? pc.shape.x*pc.shape.z : pc.shape.x);
    int q=p+dir*stride;
    ivec3 target=loc;
    target[k]+=dir;
    int slot=(target[k]<0 || target[k]>=pc.shape[k]) ? -3 : existing_slot(target,q);
    int other=slot>=0 ? cell[slot] : (slot==-3 ? -3 : 0);
    float h=pc.units.x;
    int a=3*id+k;
    if (other>0 && granular(kind[other-1])) {
        // Positive faces own a pair when both groups participate. If the
        // lower group is dormant, only the incident negative face runs.
        if (dir<0 && (pc.scheduling.y==0 ||
                (solid_groups[mask_index(uint(other-1)/128u,round_index)]&(1u<<k))!=0u)) return false;
        int b=3*(other-1)+k;
        if(dir<0){int swap_index=a;a=b;b=swap_index;}
        bool hit_a=travel[a]>=h, hit_b=travel[b]<=-h;
        if (!hit_a && !hit_b) return false;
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
            if (slot<0) slot=physical_cell(q);
            if (slot<0) {
                // A failed first crossing leaves parity unchanged. Keep the
                // group eligible for a retry even if the second face is idle.
                if(pc.scheduling.y!=0 && parity==0 && round_index<3u)
                    atomicOr(solid_groups[mask_index(uint(id)/128u,round_index+1u)],8u<<k);
                return true;
            }
            cell[existing_slot(loc,p)]=0; cell[slot]=id+1; pos[id]=q;
            travel[a]-=dir*h;
            return abs(travel[a])>=h;
        }
    }
    return false;
}
void main() {
    int id=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x);
    uint group=uint(id)/128u;
    if(pc.shape.w==9){
        if(id<int(HEADER_WORDS))solid_groups[id]=0u;
        return;
    }
    if(pc.scheduling.y!=0 && pc.shape.w!=8){
        uint capacity=uint(pc.scheduling.x);
        if(group>=capacity)return;
        if(pc.shape.w==0){
            // Integration is the only point where a new face can be reached.
            // Contact phases only consume travel, never add to it.
            if(gl_LocalInvocationIndex==0u)moving_axes=0u;
            barrier();
            if(id<int(meta[0]) && granular(kind[id]) && pos[id]>=0){
                uint mask=integrate(id,pos[id]);
                if(mask!=0u)atomicOr(moving_axes,mask);
            }
            barrier();
            if(gl_LocalInvocationIndex==0u){
                solid_groups[mask_index(group,0u)]=moving_axes;
                for(uint round_index=1u;round_index<4u;round_index++)
                    solid_groups[mask_index(group,round_index)]=0u;
                if(moving_axes!=0u)atomicAdd(solid_groups[0],1u);
                for(uint axis=0u;axis<3u;axis++){
                    if((moving_axes&(1u<<axis))==0u)continue;
                    schedule_group(group,0u,axis);
                }
            }
        }else{
            uint axis=uint(pc.shape.w-1)/2u;
            uint round_index=uint(pc.scheduling.w);
            bool collect=(pc.shape.w&1)==0 && round_index<3u;
            uint count=solid_groups[count_index(round_index,axis)];
            for(uint slot=group;slot<count;slot+=uint(pc.scheduling.z)){
                uint batch=solid_groups[list_index(slot,round_index,axis)];
                int grain=int(batch*128u+gl_LocalInvocationIndex);
                if(collect){
                    if(gl_LocalInvocationIndex==0u)moving_axes=0u;
                    barrier();
                }
                bool again=false;
                if(grain<int(meta[0]) && granular(kind[grain]) && pos[grain]>=0)
                    again=solve_face(grain,pos[grain],pc.shape.w,round_index);
                if(collect){
                    // A successful first crossing flips parity. By the second
                    // face any demand in this axis has either been consumed
                    // on contact or attempted a crossing in this invocation.
                    if(again)atomicOr(moving_axes,1u);
                    barrier();
                    uint next_mask=mask_index(batch,round_index+1u);
                    if(gl_LocalInvocationIndex==0u && (moving_axes!=0u || (solid_groups[next_mask]&(8u<<axis))!=0u)){
                        solid_groups[next_mask]|=1u<<axis;
                        schedule_group(batch,round_index+1u,axis);
                    }
                }
            }
        }
        return;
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
    else solve_face(id,p,pc.shape.w,0u);
}
