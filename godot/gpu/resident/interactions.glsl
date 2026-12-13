#[compute]
#version 450
#include "interaction_buffers.glslinc"
#include "motion_layout.glslinc"
#include "storage_pages.glslinc"
#include "interaction_access.glslinc"
#include "floor_material.glslinc"
#include "cell_swap.glslinc"
#include "interaction_columns.glslinc"
#include "head_contact.glslinc"
#include "interaction_body.glslinc"
#include "techniques.glslinc"
#include "free_throw.glslinc"
#include "interaction_rules.glslinc"
#include "water_flow.glslinc"
void flow(int id,int phase){flow_span(id,phase,floatBitsToInt(pc.scale_dt.z),pc.clock_span.y);}

// One word per authored X row at the end of scratch. Rebuild every tick
// from current stable IDs after player displacement and before either sweep.
shared uint changed;
void check_row(int row,int first) {
    int lane=int(gl_LocalInvocationIndex);
    if(lane==0)changed=0u;
    barrier();
    int p=pc.rows.w+dims().x*(row%pc.rows.y+dims().z*(row/pc.rows.y));
    for(int x=lane;x<pc.rows.x;x+=64){
        int id=first+x;
        if(pos[id]!=p+x || previous[id]!=p+x || kind[id]!=2u){
            atomicOr(changed,1u);
            break;
        }
    }
    barrier();
    if(lane==0)scratch_words[scratch_words.length()-pc.rows.z+row]=int(changed);
}
bool blocked_row(int row){
    int depth=pc.rows.y;
    if(row<2*depth || row>=pc.rows.z-2*depth)return false;
    int at=scratch_words.length()-pc.rows.z+row;
    return (scratch_words[at]|scratch_words[at-depth]|scratch_words[at+depth]|
            scratch_words[at-2*depth]|scratch_words[at+2*depth])==0;
}
void flow_row(int phase,int row){
    if(row>=pc.rows.z)return;
    int first=floatBitsToInt(pc.scale_dt.z)+row*pc.rows.x;
    if(phase==7){check_row(row,first);return;}
    // No vertical transfer can reach a row with two complete water layers
    // above and below during two sweeps. A lateral transfer also requires
    // a vacant target, so check the actual edge or the neighbouring row.
    int lane=int(gl_LocalInvocationIndex);
    if(blocked_row(row)){
        if(phase!=10)return;
        int group=(tick()/2)%8,dir=(group&4)==0?1:-1;
        if((group&1)==0){
            if(lane==0)flow(first+(dir>0?pc.rows.x-1:0),phase);
            return;
        }
        int z=row%pc.rows.y+dir;
        if(z>=0 && z<pc.rows.y && blocked_row(row+dir))return;
    }
    for(int x=lane;x<pc.rows.x;x+=64)flow(first+x,phase);
}
void main(){
    int id=invocation(),phase=pc.size_phase.w;
    if(pc.rows.x!=0 && phase>=7 && phase<=10){
        flow_row(phase,int(gl_WorkGroupID.x+gl_WorkGroupID.y*gl_NumWorkGroups.x));
        return;
    }
    if(phase>=8 && phase<=10){flow(id+floatBitsToInt(pc.scale_dt.z),phase);return;}
    if(phase==2 || phase==4 || phase==5 || phase==6){
        if(id>=pc.clock_span.z*pc.clock_span.z)return;
        if(phase==2)survey(id);if(phase==4)plan_body(id);if(phase==5)old_body_column(id);if(phase==6)new_body_column(id);
        return;
    }
    if(phase==12)raycast(id);
    if(id!=0)return;
    if(phase==0)begin_body();if(phase==1)choose_height();if(phase==3)finish_body();if(phase==16)commit_head();
    if(phase==12){
        body_material();for(int k=0;k<7;k++)s[COUNTS+k]=int(meta[k]);
        s[54]=paged_storage()?cell[7]:0;
        if(s[PACK_MASS]>0)store_vec(PACK_POINT,center(pos[s[PACK_ID]-1]));
    }
    if(phase==19){
        vec3 point=vec3(0),normal=vec3(0),dir=input_vec(9);
        s[189]=input_words[15];
        s[190]=input_words[5]!=0?trace(input_vec(6),dir,intBitsToFloat(input_words[12]),input_words[13]==0,true,point,normal):0;
        store_vec(191,point);store_vec(194,dir);
    }
}
