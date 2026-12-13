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
#define FORM_MOTION_PAGES
layout(set=0,binding=10,std430) buffer MotionPages { uvec2 motion_page[]; };
#include "techniques.glslinc"
#include "free_throw.glslinc"
#include "interaction_rules.glslinc"
void main(){
    int id=invocation(),phase=pc.size_phase.w;
    if(phase==14)steer_form(id);
    else if(id==0){if(phase==13)plan_form();else finish_form();}
}
