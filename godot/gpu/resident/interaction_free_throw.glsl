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
void main(){
    int id=invocation(),phase=pc.size_phase.w;
    if(phase>=20 && phase<28)gather_loose(id,phase-20);
    else if(phase==28)sample_loose(id);
    else if(phase==29){if(id==0)aim_loose();}
    else move_loose(id,phase==30);
}
