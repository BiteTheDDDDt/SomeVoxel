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
    if(invocation()!=0)return;
    action();advance_projectile();advance_wave();
}
