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
layout(set=0,binding=8,std430) readonly buffer Events { uint events[]; };
layout(set=0,binding=9,std430) readonly buffer Support { uint support_events[]; };
layout(push_constant,std430) uniform Params {
    ivec4 shape; // dimensions and phase, zero is integration
    vec4 field;  // local metres, pull enabled
    vec3 units;  // pitch, dt, pull radius
    uint sand_prefix;
    ivec4 scheduling; // group capacity, use worklist, reserved, round
    uvec4 subset; // optional [begin,end) IDs in an isolated sand bed
} pc;

#define GRID_SIZE pc.shape.xyz
#define STORAGE_WRITE
#define RESIDENT_MOTION
#include "motion_layout.glslinc"
#include "storage_pages.glslinc"
#include "grain_extent.glslinc"
bool granular(uint k) { return k == 1u || (k >= 7u && k <= 9u); }
// Packing and wetting retain the original sand IDs. A full inventory
// therefore proves every ID in a verified prefix is still a fine grain.
// Always consult the current material for debris and mixed layouts.
bool peer_grain(int raw) {
    if(uint(raw)<=pc.sand_prefix && meta[1]==pc.sand_prefix)return true;
    return granular(kind[raw-1]);
}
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
uint hash_cell(uint k) {
    k ^= k>>16; k *= 0x7feb352du; k ^= k>>15; k *= 0x846ca68bu;
    return k^(k>>16);
}
// Bits 0..2 identify axes with a crossing, bits 3..5 its positive directions.
uint integrate(int id, int p, bool fine) {
    float h=pc.units.x, dt=pc.units.y;
    previous[id]=p;
    ivec3 loc=xyz(p);
    vec3 v=vec3(get_speed(motion_index(id,0)),get_speed(motion_index(id,1)),get_speed(motion_index(id,2)));
    vec3 d=get_travel(id);
    vec3 offset=pc.field.xyz-(vec3(loc)+0.5)*h-d;
    float distance2=dot(offset,offset), radius2=pc.units.z*pc.units.z;
    bool pulled=pc.field.w>0.0 && fine && distance2<radius2;
    vec3 a=vec3(0,-13,0);
    if (pulled) {
        float response=clamp((1.0-distance2/radius2)*2.8,0.0,1.0);
        a+=offset*(94.0*response*pc.field.w)-v*(13.0*sqrt(response*pc.field.w));
    }
    if (v.y<=0 && a.y<=0) {
        ivec3 below=loc-ivec3(0,1,0);
        int plane=pc.shape.x*pc.shape.z;
        int support=loc.y>0 ? read_cell(below,p-plane) : -3;
        // Test the incoming state before zeroing the supported Y axis.
        // Keep checking the floor and slope every tick, even at rest.
        bool resting=all(equal(v,vec3(0.))) && d.y==0. && all(lessThan(abs(d.xz),vec2(h)));
        bool peer=(pulled || v.y< -0.3) && support>0 && peer_grain(support);
        if (support!=0 && !(pulled && peer)) {
            bool impact=peer && v.y< -0.3;
            d.y=impact ? -h : 0;
            if (!impact) v.y=0;
            a.y=0;
            if (!pulled) {
                const ivec3 dirs[4]=ivec3[4](ivec3(1,0,0),ivec3(0,0,1),ivec3(-1,0,0),ivec3(0,0,-1));
                // Only gaps open to a lower neighbour can start
                // a slide. Preserve the original hash order for ties.
                uint holes=0u;
                if(loc.x+1<pc.shape.x && read_cell(loc+dirs[0],p+1)==0)holes|=1u;
                if(loc.z+1<pc.shape.z && read_cell(loc+dirs[1],p+pc.shape.x)==0)holes|=2u;
                if(loc.x>0 && read_cell(loc+dirs[2],p-1)==0)holes|=4u;
                if(loc.z>0 && read_cell(loc+dirs[3],p-pc.shape.x)==0)holes|=8u;
                bool slope=false;
                if(holes!=0u && loc.y>0){
                    uint start=hash_cell(uint(p))&3u;
                    uint choices=((holes|(holes<<4u))>>start)&15u;
                    while(choices!=0u){
                        ivec3 dir=dirs[(start+uint(findLSB(choices)))&3u];
                        if (read_cell(below+dir,p-plane+dir.x+pc.shape.x*dir.z)==0) {
                            a+=vec3(dir)*(1.55*13.0); slope=true; break;
                        }
                        choices&=choices-1u;
                    }
                }
                if (!slope) {
                    if(resting)return 0u;
                    v.xz*=0.432341;
                }
            }
        }
    }
    v=clamp(v+a*dt,-32.4,32.4);
    uint mask=0u;
    for (int k=0;k<3;k++) {
        if (a[k]==0.0 && abs(v[k])<0.03) v[k]=0;
        put_speed(motion_index(id,k),v[k]);
        float remaining=d[k]+v[k]*dt;
        travel[motion_index(id,k)]=remaining;
        if(abs(remaining)>=h)mask|=1u<<k;
        if(remaining>=h)mask|=8u<<k;
    }
    return mask;
}
bool partner_moves(uint id,uint axis,uint parity,uint round_index);
void solve_face(int id, int p, int phase,uint round_index) {
    int k=(phase-1)/2, parity=(phase-1)%2;
    int a=motion_index(id,k);
    float h=pc.units.x;
    ivec3 loc=xyz(p);
    int dir=(loc[k]&1)==parity ? 1 : -1;
    int stride=k==0 ? 1 : (k==1 ? pc.shape.x*pc.shape.z : pc.shape.x);
    if(pc.scheduling.y!=0 && travel[a]*dir<h)return;
    int q=p+dir*stride;
    ivec3 target=loc;
    target[k]+=dir;
    int slot=(target[k]<0 || target[k]>=pc.shape[k]) ? -3 : existing_slot(target,q);
    int other=slot>=0 ? cell[slot] : (slot==-3 ? -3 : 0);
    if (other>0 && peer_grain(other)) {
        int b=motion_index(other-1,k);
        if(pc.scheduling.y==0) {
            // In the dense path the lower endpoint handles both grains.
            if(dir<0)return;
            bool hit_a=travel[a]>=h, hit_b=travel[b]<=-h;
            if(!hit_a && !hit_b)return;
            if(hit_a)travel[a]=0;
            if(hit_b)travel[b]=0;
        }else{
            // In the scheduled path each mover consumes its own travel. If
            // both move, the positive mover alone exchanges normal momentum.
            travel[a]=0;
            if(dir<0){
                if(partner_moves(uint(other-1),uint(k),uint(parity),round_index))return;
                int swap_index=a;a=b;b=swap_index;
            }
        }
        if (get_speed(a)>get_speed(b)) {
            float shared_speed=(get_speed(a)+get_speed(b))*0.5;
            put_speed(a,shared_speed); put_speed(b,shared_speed);
        }
    } else if (travel[a]*dir>=h) {
        if (other!=0) {
            travel[a]=0;
            if(other>0 && grain_extent(kind[other-1])>1)
                put_speed(a,strike_cube(motion_index(other-1,k),get_speed(a),dir,kind[other-1]));
            else if (get_speed(a)*dir>0) put_speed(a,0.);
        } else {
            if (slot<0) slot=physical_cell(q);
            if(slot<0)return;
            cell[existing_slot(loc,p)]=0; cell[slot]=id+1; pos[id]=q;
            travel[a]-=dir*h;
        }
    }
}
#include "contact_schedule.glslinc"

void main() {
    int id=int(gl_GlobalInvocationID.x+gl_GlobalInvocationID.y*gl_NumWorkGroups.x*gl_WorkGroupSize.x);
    uint group=uint(id)/128u;
    if(pc.shape.w==11 || pc.shape.w==12){
        // Export uses scheduling.x / .w for the batch size / starting ID.
        if(id<pc.scheduling.x)for(int axis=0;axis<3;axis++){
            int source=motion_index(pc.scheduling.w+id,axis);
            solid_groups[1+id*3+axis]=pc.shape.w==11 ? speed_bits[source] : floatBitsToUint(travel[source]);
        }
        return;
    }
    if(pc.shape.w==10){
        // Each lane converts and clears just its own staging triple.
        if(id<int(meta[0]))for(int axis=0;axis<3;axis++){
            int src=3*id+axis;
            put_speed(motion_index(id,axis),travel[src]);
            travel[src]=0.;
        }
        return;
    }
    if(pc.shape.w==9){
        if(id<int(HEADER_WORDS))solid_groups[id]=0u;
        // Evaluate after all material changes in *each* tick. Impacts,
        // waves, projectiles, held forms and large-grain collisions publish
        // FRACTURES. Initial support loss and excavated floor IDs are also
        // sufficient to abandon the seed bounds permanently.
        if(id==0 && meta.length()>34 && (events[15]!=0u || support_events[2]!=0u || meta[31]!=0u)){
            meta[33]=0u;
            meta[34]=uint(pc.scheduling.x);
        }
        return;
    }
    if(pc.scheduling.y!=0 && pc.shape.w!=8){
        if(group>=uint(pc.scheduling.x))return;
        if(pc.shape.w==0){
            uvec2 span=integration_span();
            uint stride=gl_NumWorkGroups.x*gl_NumWorkGroups.y;
            for(uint g=span.x+group;g<span.y;g+=stride){
                integrate_group(int(g*128u+gl_LocalInvocationIndex),g);
                // No other lane may reset moving_axes until all the
                // direction words for this group have been published.
                if(g+stride<span.y)barrier();
            }
        }else solve_scheduled(group);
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
    if(pc.shape.w==0) integrate(id,p,kind[id]==1u);
    else solve_face(id,p,pc.shape.w,0u);
}
