#[compute]
#version 450
#include "interaction_buffers.glslinc"
#include "motion_layout.glslinc"
#include "storage_pages.glslinc"
#include "interaction_access.glslinc"
#include "floor_material.glslinc"
#include "interaction_columns.glslinc"
#include "head_contact.glslinc"
#include "interaction_body.glslinc"
#include "techniques.glslinc"
#include "free_throw.glslinc"
#include "interaction_rules.glslinc"
void main(){
    int id=invocation(),phase=pc.size_phase.w;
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
