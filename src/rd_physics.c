#include "rd_physics.h"
#include <ode/ode.h>
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif

#ifdef RD_TRACKING_DIAGNOSTICS
static double length(const double *v);
static int diagnostic_project_reference;
static unsigned int diagnostic_tracking_frequency=1;
static unsigned int diagnostic_root_frequency=1;
static double diagnostic_root_omega_applied;
int rd_physics_diagnostic_root_frequency(unsigned int factor)
{
    if(factor!=1&&factor!=2&&factor!=4)return 0;
    diagnostic_root_frequency=factor;diagnostic_root_omega_applied=0;return 1;
}
double rd_physics_diagnostic_root_omega(void){return diagnostic_root_omega_applied;}
int rd_physics_diagnostic_tracking_frequency(unsigned int factor)
{
    if(factor!=1&&factor!=2&&factor!=4)return 0;
    diagnostic_tracking_frequency=factor;return 1;
}
int rd_physics_diagnostic_project_reference(int enabled)
{
    if(enabled!=0&&enabled!=1)return 0;
    diagnostic_project_reference=enabled;return 1;
}
#endif

typedef struct {dGeomID geom;double bounds[6];unsigned int order;} rd_static_entry;
typedef struct {double bounds[6];unsigned int first,count,left,right;} rd_static_node;
#ifdef dIDESINGLE
typedef struct {dReal *planes,*points;} rd_convex_d;
static const double *rd_dvec3(const dReal *s,double b[3]){b[0]=s[0];b[1]=s[1];b[2]=s[2];return b;}
static const double *rd_dquat(const dReal *s,double b[4]){b[0]=s[0];b[1]=s[1];b[2]=s[2];b[3]=s[3];return b;}
static const dReal *rd_to_dquat(const double s[4],dQuaternion b){b[0]=(dReal)s[0];b[1]=(dReal)s[1];b[2]=(dReal)s[2];b[3]=(dReal)s[3];return b;}
static void rd_copy_dvec3(double d[3],const dReal *s){d[0]=s[0];d[1]=s[1];d[2]=s[2];}
static void rd_copy_dquat(double d[4],const dReal *s){d[0]=s[0];d[1]=s[1];d[2]=s[2];d[3]=s[3];}
static void rd_copy_aabb(double d[6],const dReal s[6]){unsigned int k;for(k=0;k<6;++k)d[k]=s[k];}
static void rd_copy_mass_I(double d[12],const dReal s[12]){unsigned int k;for(k=0;k<12;++k)d[k]=s[k];}
static dGeomID rd_create_convex_d(dSpaceID space,const rd_convex *shape,rd_convex_d *store){
    unsigned int k,np=shape->plane_count*4,nv=shape->point_count*3;
    dReal *pl=(dReal *)malloc(np*sizeof(dReal)),*pt=(dReal *)malloc(nv*sizeof(dReal));
    dGeomID g;
    if(!pl||!pt){free(pl);free(pt);return NULL;}
    for(k=0;k<np;++k)pl[k]=(dReal)shape->planes[k];
    for(k=0;k<nv;++k)pt[k]=(dReal)shape->points[k];
    g=dCreateConvex(space,pl,shape->plane_count,pt,shape->point_count,shape->polygons);
    if(!g){free(pl);free(pt);return NULL;}
    store->planes=pl;store->points=pt;return g;
}
static void rd_free_convex_d(rd_convex_d *store){if(store){free(store->planes);free(store->points);store->planes=store->points=NULL;}}
#else
#define rd_dvec3(s,b) ((void)(b),(s))
#define rd_dquat(s,b) ((void)(b),(s))
#define rd_to_dquat(s,b) ((void)(b),(s))
static void rd_copy_dvec3(double d[3],const dReal *s){memcpy(d,s,3*sizeof(double));}
static void rd_copy_dquat(double d[4],const dReal *s){memcpy(d,s,4*sizeof(double));}
static void rd_copy_aabb(double d[6],const dReal s[6]){memcpy(d,s,6*sizeof(double));}
#define rd_copy_mass_I(d,s) memcpy((d),(s),12*sizeof(double))
#define rd_create_convex_d(space,shape,store) dCreateConvex((space),(shape)->planes,(shape)->plane_count,(shape)->points,(shape)->point_count,(shape)->polygons)
#define rd_free_convex_d(store) ((void)(store))
#endif
#ifdef RD_SPEED_PEAK_PROBE
extern void kp_engine_printf(const char *format,...);

/* Retain the landing window so console I/O starts after sampling ends. */
enum { RD_LANDING_TRACE_ROWS=1800 };
typedef struct {
    double speed_before_solve,spin_before_solve,static_depth;
    double velocity_before[3],static_point[3],static_normal[3];
    unsigned int contacts,static_shape;
} rd_speed_probe_step;
typedef struct {
    double age,before[3],after[3],parent_impulse[3],child_impulse[3];
    double static_depth,mass;
    unsigned int body,contacts,static_shape;
} rd_landing_trace_row;
#endif
struct rd_physics_actor_s {
    rd_physics_world *owner;
    const void *contact_owner;
    rd_physics_rig rig;
    rd_physics_track track;
    double age;
    rd_physics_tuning tuning,gravity;
    double gravity_age,gravity_last;
    double active_until;
    dBodyID bodies[RD_SKIN_MAX_BODIES];
    dGeomID geoms[RD_SKIN_MAX_BODIES];
    rd_convex *torso_shapes[2];
    dJointID joints[RD_SKIN_MAX_BODIES];
    dJointID stops[RD_SKIN_MAX_BODIES];
    dJointFeedback stop_feedback[RD_SKIN_MAX_BODIES];
    rd_physics_body_stats stats[RD_SKIN_MAX_BODIES];
#ifdef RD_SPEED_PEAK_PROBE
    rd_speed_probe_step speed_probe[RD_SKIN_MAX_BODIES];
    dJointFeedback ball_feedback[RD_SKIN_MAX_BODIES];
    rd_landing_trace_row landing_trace[RD_LANDING_TRACE_ROWS];
    unsigned int landing_trace_count;
    int landing_trace_emitted;
#endif
    rd_skin_pose removed_poses[RD_SKIN_MAX_BODIES];
    uint32_t retained;
    double rolling_friction;
    int frozen;
    double expiry_velocity[RD_SKIN_MAX_BODIES][6];
    rd_skin_pose reference[2][RD_SKIN_MAX_BODIES];
    double reference_rotation[RD_SKIN_MAX_BODIES][4];
    uint32_t reference_rotation_valid;
    double reference_angular_delta[RD_SKIN_MAX_BODIES][3];
    uint32_t reference_angular_valid;
    dJointID muscles[RD_SKIN_MAX_BODIES],root_linear;
    dJointFeedback muscle_feedback[RD_SKIN_MAX_BODIES];
    dJointFeedback root_feedback;
    double muscle_cap[RD_SKIN_MAX_BODIES];
#ifdef RD_TRACKING_DIAGNOSTICS
    double muscle_axes[RD_SKIN_MAX_BODIES][3][3];
#endif
    int reference_valid,supported,next_supported,free_vertical,free_horizontal;
    unsigned int support_grace;
    double reference_fraction;
    double root_step_origin[3];
    int carrier_valid,carrier_pure;
    double carrier_velocity[2],carrier_offset[2],carrier_momentum[2],carrier_sub[2],carrier_mass;
    double drive_inertia[RD_SKIN_MAX_BODIES][3];
    double stop_fmax[RD_SKIN_MAX_BODIES];
    double body_contact_n[RD_SKIN_MAX_BODIES][3];
    unsigned int body_contact_count[RD_SKIN_MAX_BODIES];
    double body_first_n[RD_SKIN_MAX_BODIES][3];
    unsigned char body_crushed[RD_SKIN_MAX_BODIES];
    double mover_first_n[3];
    unsigned char mover_seen,actor_crushed;
    unsigned int crush_cooldown;
    double prev_pos[RD_SKIN_MAX_BODIES][3];
    unsigned int flinch_body;
    double flinch_until;
    double root_balance;
    double quiet_time;
#ifdef dIDESINGLE
    rd_convex_d torso_d[2];
#endif
};
struct rd_physics_mover_s {
    struct rd_physics_mover_s *next;
    dBodyID body;
    dGeomID *geoms;
    const rd_convex *shapes;
    unsigned int count;
    rd_skin_pose pose,target,prev_pose,cur_pose;
    double linear[3],angular[3];
#ifdef dIDESINGLE
    rd_convex_d *convex_d;
#endif
};
typedef struct {rd_physics_dormant *owner;unsigned int body;} rd_dormant_geom;
typedef struct rd_rigid_touch_s {
    struct rd_rigid_touch_s *next;dBodyID other;const void *owner;unsigned long seen;int eligible;
} rd_rigid_touch;
struct rd_physics_dormant_s {
    rd_physics_dormant *next;
    dGeomID geoms[RD_SKIN_MAX_BODIES];rd_dormant_geom data[RD_SKIN_MAX_BODIES];
    rd_convex *torso_shapes[2];
    double speed,impulse[3],point[3],weight;
    unsigned int body;int hit,was_contact,contact;
    dBodyID rigid;
    unsigned int count;
    rd_skin_pose relative[RD_SKIN_MAX_BODIES];
    rd_physics_tuning gravity;
    double gravity_age,gravity_last;
    double rolling_friction;
    unsigned long born_step;
    rd_rigid_touch *touches;
    const void *contact_owner;
    double prev_pos[3],first_n[3];
    unsigned char contact_seen,crushed;
    unsigned int crush_cooldown;
#ifdef dIDESINGLE
    rd_convex_d torso_d[2];
#endif
};
typedef struct {dJointFeedback feedback;rd_physics_dormant *owner;double point[3];unsigned int body,side;} rd_wake_feedback;
typedef struct {
    dJointID joint;
    dContactGeom geometry;
    dJointFeedback own_feedback,*feedback;
    rd_physics_actor *actor[2];
    double actual[3],authored[3];
} rd_carrier_contact;
struct rd_physics_world_s {
    rd_physics_config config;
    rd_physics_stats stats;
    dWorldID world;
    dSpaceID space,static_space,moving_space;
    dJointGroupID contacts;
    rd_physics_profile *profile;
    rd_static_entry *static_entries;
    rd_static_node *static_nodes;
    unsigned int static_count,static_node_count;
    unsigned int static_serial;
    const rd_convex **static_shapes;
    size_t static_shape_capacity;
#ifdef dIDESINGLE
    rd_convex_d *static_convex_d;
#endif
    int static_dirty;
    rd_physics_actor *actors[RD_PHYSICS_MAX_ACTORS];
    rd_physics_mover *movers;
    rd_physics_dormant *dormant;
    dSpaceID dormant_space;
    unsigned int rigid_count;
    rd_wake_feedback wake_contacts[4096];unsigned int wake_count;
    rd_carrier_contact *carrier_contacts;
    size_t carrier_contact_count,carrier_contact_capacity;
    int carrier_contact_policy,carrier_contacts_enabled,carrier_contact_failed;
    rd_physics_water_fn water_query;
    void *water_ctx;
    unsigned int last_substeps;
    double base_world_erp,cur_contact_erp;
};
static unsigned int ode_users;
static int finite_value(double x);
static int valid_vector(const double *v);
static int unit(const double *input,double *out);
static void wake_actor(rd_physics_actor *actor)
{
    unsigned int i;if(actor->frozen)return;
    actor->quiet_time=0.0;
    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]&&!dBodyIsEnabled(actor->bodies[i]))dBodyEnable(actor->bodies[i]);
}
static void freeze_actor(rd_physics_actor *actor)
{
    unsigned int i;actor->frozen=1;
    /* Leave the skinning poses intact, but remove this body's solver work and
     * contact wake paths. A frozen cosmetic corpse no longer receives hits. */
    for(i=0;i<actor->rig.body_count;++i){
        if(actor->joints[i])dJointDestroy(actor->joints[i]);
        if(actor->stops[i])dJointDestroy(actor->stops[i]);
        if(actor->muscles[i])dJointDestroy(actor->muscles[i]);
        actor->muscles[i]=NULL;
        actor->joints[i]=actor->stops[i]=NULL;
        if(actor->geoms[i])dGeomDisable(actor->geoms[i]);
        if(actor->bodies[i]){
            rd_copy_dvec3(actor->expiry_velocity[i],dBodyGetLinearVel(actor->bodies[i]));
            rd_copy_dvec3(actor->expiry_velocity[i]+3,dBodyGetAngularVel(actor->bodies[i]));
            dBodySetLinearVel(actor->bodies[i],0,0,0);dBodySetAngularVel(actor->bodies[i],0,0,0);
            dBodySetForce(actor->bodies[i],0,0,0);dBodySetTorque(actor->bodies[i],0,0,0);
            dBodyDisable(actor->bodies[i]);
        }
        actor->stats[i].current_speed=actor->stats[i].current_angular_speed=0;
    }
    if(actor->root_linear)dJointDestroy(actor->root_linear);actor->root_linear=NULL;
}

void rd_physics_tuning_defaults(rd_physics_tuning *t)
{
    unsigned int i;memset(t,0,sizeof *t);
    t->animation=t->animation_time=t->damping=t->effort=t->gravity1=t->gravity2=1;
    t->time1=t->time2=.5;for(i=0;i<7;++i)t->tension[i]=1;
    t->animation_fade=1;
}
int rd_physics_tuning_valid(const rd_physics_tuning *t)
{
    unsigned int i;if(!t)return 0;
    if(!finite_value(t->animation)||t->animation<0||!finite_value(t->animation_time)||t->animation_time<=0||
       !finite_value(t->damping)||t->damping<0||!finite_value(t->effort)||t->effort<0||
       !finite_value(t->gravity1)||!finite_value(t->gravity2)||
       !finite_value(t->time1)||t->time1<0||!finite_value(t->time2)||t->time2<0||
       !finite_value(t->freeze_time)||t->freeze_time<0||
       !finite_value(t->fade_start)||t->fade_start<0||
       !finite_value(t->fade_duration)||t->fade_duration<0)return 0;
    if((t->animation_absolute!=0&&t->animation_absolute!=1)||
       (t->animation_fade!=0&&t->animation_fade!=1)||
       (t->animation_tracking!=0&&t->animation_tracking!=1)||
       (t->animation_window!=0&&t->animation_window!=1))return 0;
    for(i=0;i<7;++i)if(!finite_value(t->tension[i])||t->tension[i]<0)return 0;return 1;
}
static void update_active_until(rd_physics_actor *a)
{
    unsigned int i;
    const rd_physics_tuning *t=&a->tuning;
    a->active_until=0;
    for(i=1;i<a->rig.body_count;++i)if(a->bodies[i]&&
        a->rig.bodies[i].joint.relax_end*t->animation_time>a->active_until)
        a->active_until=a->rig.bodies[i].joint.relax_end*t->animation_time;
    if(!t->animation_fade)a->active_until=a->track.frames*a->track.seconds_per_frame;
    else if(t->animation_window)a->active_until=t->fade_duration>DBL_MAX-t->fade_start?
        DBL_MAX:t->fade_start+t->fade_duration;
}
int rd_physics_actor_tuning(rd_physics_actor *a,const rd_physics_tuning *t)
{
    if(!a||!rd_physics_tuning_valid(t))return 0;
    if(memcmp(&a->tuning,t,sizeof *t)){
        unsigned int i;a->tuning=*t;
        if(!t->animation_tracking){
            for(i=0;i<a->rig.body_count;++i)if(a->muscles[i]){
                dJointDestroy(a->muscles[i]);a->muscles[i]=NULL;
            }
            if(a->root_linear)dJointDestroy(a->root_linear);a->root_linear=NULL;
        }
        update_active_until(a);
        wake_actor(a);
    }return 1;
}
int rd_physics_actor_gravity(rd_physics_actor *a,const rd_physics_tuning *t,double age)
{
    if(!a||!rd_physics_tuning_valid(t)||!finite_value(age)||age<0)return 0;
    a->gravity=*t;a->gravity_age=age;a->gravity_last=1;return 1;
}
int rd_physics_actor_reference(rd_physics_actor *a,const rd_skin_pose *first,const rd_skin_pose *last)
{
    unsigned int i;double q[4];if(!a||!first||!last||a->frozen)return 0;
    for(i=0;i<a->rig.body_count;++i)if(!valid_vector(first[i].position)||!valid_vector(last[i].position)||
        !unit(first[i].rotation,q)||!unit(last[i].rotation,q))return 0;
    memcpy(a->reference[0],first,a->rig.body_count*sizeof *first);
#ifdef RD_TRACKING_DIAGNOSTICS
    for(i=0;i<a->rig.body_count;++i){
        double velocity[3];unsigned int j;
        for(j=0;j<3;++j)velocity[j]=(last[i].position[j]-first[i].position[j])/RD_STEP_SECONDS;
        if(length(velocity)>a->stats[i].peak_reference_speed){
            a->stats[i].peak_reference_speed=length(velocity);
            a->stats[i].peak_reference_age=a->age+RD_STEP_SECONDS;
        }
    }
#endif
    memcpy(a->reference[1],last,a->rig.body_count*sizeof *last);
    a->reference_rotation_valid=0;
    a->reference_angular_valid=0;
    a->reference_valid=1;
    return 1;
}
int rd_physics_actor_horizontal_carrier(rd_physics_actor *a,const double velocity[2])
{
    if(!a||a->frozen||!velocity||!finite_value(velocity[0])||!finite_value(velocity[1]))return 0;
    memcpy(a->carrier_velocity,velocity,sizeof a->carrier_velocity);a->carrier_valid=1;a->carrier_pure=0;
    memset(a->carrier_offset,0,sizeof a->carrier_offset);
    memset(a->carrier_sub,0,sizeof a->carrier_sub);
    if(a->root_linear)dJointSetFeedback(a->root_linear,&a->root_feedback);
    return 1;
}
int rd_physics_actor_horizontal_carrier_pure(rd_physics_actor *a,const double velocity[2])
{
    if(!rd_physics_actor_horizontal_carrier(a,velocity))return 0;
    a->carrier_pure=1;
    return 1;
}
void rd_physics_actor_ages(const rd_physics_actor *a,double *animation_age,double *death_age)
{if(a){if(animation_age)*animation_age=a->age;if(death_age)*death_age=a->gravity_age;}}
void rd_physics_actor_release_vertical(rd_physics_actor *a){if(a)a->free_vertical=1;}
int rd_physics_actor_vertical_free(const rd_physics_actor *a){return a&&a->free_vertical;}
void rd_physics_actor_release_horizontal(rd_physics_actor *a){if(a)a->free_horizontal=1;}
int rd_physics_actor_horizontal_free(const rd_physics_actor *a){return a&&a->free_horizontal;}

/* Humanoid rigs retain pelvis and chest when every extremity is removed.
 * Their X axis is front/back, Y is across the shoulders, and Z is axial.
 * Use a broad front and back with tapered sides so a sideways torso has
 * no wide, flat surface to rest on. Keep the original inertia. */
static int isolated_torso(const rd_physics_rig *rig,uint32_t retained)
{return rig->body_count==15&&retained==3;}

static dGeomID create_torso_geom(dSpaceID space,double radius,double shaft,rd_convex **storage
#ifdef dIDESINGLE
    ,rd_convex_d *dstore
#endif
    )
{
    const double depth=.62*radius,diagonal=.806*radius,end=shaft*.5+radius;
    const double planes[]={1,0,0,depth,-1,0,0,depth,0,0,1,end,0,0,-1,end,
        .65,.62,0,diagonal,.65,-.62,0,diagonal,-.65,.62,0,diagonal,-.65,-.62,0,diagonal};
    rd_convex *shape=(rd_convex *)malloc(sizeof *shape);
    dGeomID geom;
    if(!shape)return NULL;
    if(!rd_brush_convex(planes,8,1e-8,shape)){free(shape);return NULL;}
    geom=rd_create_convex_d(space,shape,dstore);
    if(!geom){free(shape);return NULL;}
    *storage=shape;
    return geom;
}

/* Map and mover convexes also carry data. Tag corpse geometries explicitly
 * before interpreting the data pointer as a dormant owner. */
#define RD_DORMANT_CATEGORY 2ul
static rd_dormant_geom *dormant_geom_data(dGeomID geom)
{
    return dGeomGetCategoryBits(geom)==RD_DORMANT_CATEGORY?(rd_dormant_geom *)dGeomGetData(geom):NULL;
}

rd_physics_dormant *rd_physics_add_dormant(rd_physics_world *w,const rd_physics_rig *rig,
    const rd_skin_pose *poses,uint32_t mask,double speed)
{
    rd_physics_dormant *p;unsigned int i;if(!w||!rig||!poses||!rig->body_count||rig->body_count>RD_SKIN_MAX_BODIES||
        !finite_value(speed)||speed<0)return NULL;
    if(!w->dormant_space)w->dormant_space=dSweepAndPruneSpaceCreate(0,dSAP_AXES_XYZ);
    p=(rd_physics_dormant *)calloc(1,sizeof *p);if(!p)return NULL;p->speed=speed;p->was_contact=1;p->next=w->dormant;w->dormant=p;
    for(i=0;i<rig->body_count;++i)if(mask&(1u<<i)){
        rd_skin_pose shape;double radius,shaft;
        if(!rd_physics_collider_pose(rig->bodies+i,poses+i,&shape,&radius,&shaft)){
            rd_physics_remove_dormant(w,p);return NULL;}
        p->data[i].owner=p;p->data[i].body=i;
        p->geoms[i]=isolated_torso(rig,mask)?create_torso_geom(w->dormant_space,radius,shaft,p->torso_shapes+i
#ifdef dIDESINGLE
            ,p->torso_d+i
#endif
            ):dCreateCapsule(w->dormant_space,radius,shaft);
        if(!p->geoms[i]){rd_physics_remove_dormant(w,p);return NULL;}
        dGeomSetCategoryBits(p->geoms[i],RD_DORMANT_CATEGORY);
        dGeomSetData(p->geoms[i],p->data+i);dGeomSetPosition(p->geoms[i],shape.position[0],shape.position[1],shape.position[2]);
        {dQuaternion dq;dGeomSetQuaternion(p->geoms[i],rd_to_dquat(shape.rotation,dq));}
    }return p;
}
static void rigid_forget_body(rd_physics_world *w,dBodyID body)
{
    rd_physics_dormant *p;for(p=w->dormant;p;p=p->next){rd_rigid_touch **at=&p->touches;
        while(*at){rd_rigid_touch *t=*at;if(t->other==body){
            if(t->owner){t->other=NULL;t->eligible=0;at=&t->next;}
            else{*at=t->next;free(t);}
        }else at=&t->next;}
    }
}
void rd_physics_forget_contact_owner(rd_physics_world *w,const void *owner)
{
    rd_physics_dormant *p;if(!w||!owner)return;
    for(p=w->dormant;p;p=p->next){rd_rigid_touch **at=&p->touches;
        while(*at){rd_rigid_touch *t=*at;if(t->owner==owner){*at=t->next;free(t);}else at=&t->next;}}
}
void rd_physics_actor_contact_owner(rd_physics_actor *a,const void *owner){if(a)a->contact_owner=owner;}
void rd_physics_rigid_contact_owner(rd_physics_dormant *p,const void *owner){if(p)p->contact_owner=owner;}
void rd_physics_remove_dormant(rd_physics_world *w,rd_physics_dormant *p)
{
    rd_physics_dormant **at;unsigned int i;if(!w||!p)return;
    for(at=&w->dormant;*at&&*at!=p;at=&(*at)->next){}if(!*at)return;*at=p->next;
    for(i=0;i<RD_SKIN_MAX_BODIES;++i)if(p->geoms[i])dGeomDestroy(p->geoms[i]);
    for(i=0;i<2;++i){free(p->torso_shapes[i]);
#ifdef dIDESINGLE
        rd_free_convex_d(p->torso_d+i);
#endif
    }
    if(p->rigid){rigid_forget_body(w,p->rigid);dBodyDestroy(p->rigid);--w->rigid_count;}
    while(p->touches){rd_rigid_touch *t=p->touches;p->touches=t->next;free(t);}free(p);
}
int rd_physics_dormant_hit(rd_physics_dormant *p,unsigned int *body,double *point,double *impulse)
{
    if(!p||!p->hit||!body||!point||!impulse)return 0;
    *body=p->body;memcpy(point,p->point,sizeof p->point);memcpy(impulse,p->impulse,sizeof p->impulse);
    p->hit=0;p->weight=0;memset(p->impulse,0,sizeof p->impulse);return 1;
}
/* Keep invalid tuning-derived forces out of the shared ODE solve. */
static int add_gravity_force(rd_physics_world *world,dBodyID body,double multiplier)
{
    dMass mass;
    double force[3];
    unsigned int axis;
    dBodyGetMass(body,&mass);
    for(axis=0;axis<3;++axis)
        force[axis]=mass.mass*world->config.gravity[axis]*(multiplier-1);
    if(!valid_vector(force))return 0;
    dBodyAddForce(body,force[0],force[1],force[2]);
    return 1;
}

static int actor_gravity(rd_physics_world *w,rd_physics_actor *a,double dt)
{
    double age=a->gravity_age+dt*.5;
    double g=age<a->gravity.time1?a->gravity.gravity1:
        age<a->gravity.time1+a->gravity.time2?a->gravity.gravity2:1;
    unsigned int i;if(g!=a->gravity_last){wake_actor(a);a->gravity_last=g;}
    if(g!=1){
        wake_actor(a);
        for(i=0;i<a->rig.body_count;++i)
            if(a->bodies[i]&&!add_gravity_force(w,a->bodies[i],g))return 0;
    }
    a->gravity_age+=dt;
    return 1;
}
static int bounds_overlap(const double *a,const double *b)
{return a[0]<=b[1]&&b[0]<=a[1]&&a[2]<=b[3]&&b[2]<=a[3]&&a[4]<=b[5]&&b[4]<=a[5];}
#ifdef _WIN32
static int __cdecl static_compare(void *context,const void *first,const void *second)
{
    const rd_static_entry *a=(const rd_static_entry *)first,*b=(const rd_static_entry *)second;
    unsigned int axis=*(const unsigned int *)context;
    double x=a->bounds[2*axis]+a->bounds[2*axis+1],y=b->bounds[2*axis]+b->bounds[2*axis+1];
    return x<y?-1:x>y?1:a->order<b->order?-1:a->order>b->order?1:0;
}
#else
static int static_entry_less(const rd_static_entry *a,const rd_static_entry *b,unsigned int axis)
{
    double x=a->bounds[2*axis]+a->bounds[2*axis+1],y=b->bounds[2*axis]+b->bounds[2*axis+1];
    return x<y||(x==y&&a->order<b->order);
}
static void static_sort_entries(rd_static_entry *entries,unsigned int count,unsigned int axis)
{
    unsigned int start,end;
    if(count<2)return;
    start=count/2;
    while(start>0){
        unsigned int root=--start;
        while(2*root+1<count){
            unsigned int child=2*root+1,swap=root;
            if(static_entry_less(entries+swap,entries+child,axis))swap=child;
            if(child+1<count&&static_entry_less(entries+swap,entries+child+1,axis))swap=child+1;
            if(swap==root)break;
            {rd_static_entry tmp=entries[root];entries[root]=entries[swap];entries[swap]=tmp;}
            root=swap;
        }
    }
    end=count-1;
    while(end>0){
        unsigned int root=0;
        {rd_static_entry tmp=entries[end];entries[end]=entries[0];entries[0]=tmp;}
        --end;
        while(2*root+1<=end){
            unsigned int child=2*root+1,swap=root;
            if(static_entry_less(entries+swap,entries+child,axis))swap=child;
            if(child+1<=end&&static_entry_less(entries+swap,entries+child+1,axis))swap=child+1;
            if(swap==root)break;
            {rd_static_entry tmp=entries[root];entries[root]=entries[swap];entries[swap]=tmp;}
            root=swap;
        }
    }
}
#endif
static unsigned int static_build(rd_physics_world *world,unsigned int first,unsigned int count)
{
    unsigned int index=world->static_node_count++,i,j,axis=0;rd_static_node *node=world->static_nodes+index;
    memcpy(node->bounds,world->static_entries[first].bounds,sizeof node->bounds);
    for(i=first+1;i<first+count;++i)for(j=0;j<3;++j){
        const double *b=world->static_entries[i].bounds;
        if(b[2*j]<node->bounds[2*j])node->bounds[2*j]=b[2*j];
        if(b[2*j+1]>node->bounds[2*j+1])node->bounds[2*j+1]=b[2*j+1];
    }
    node->first=first;node->count=count;
    if(count<=4)return index;
    for(j=1;j<3;++j)if(node->bounds[2*j+1]-node->bounds[2*j]>node->bounds[2*axis+1]-node->bounds[2*axis])axis=j;
#ifdef _WIN32
    qsort_s(world->static_entries+first,count,sizeof *world->static_entries,static_compare,&axis);
#else
    static_sort_entries(world->static_entries+first,count,axis);
#endif
    node->count=0;node->left=static_build(world,first,count/2);
    node->right=static_build(world,first+count/2,count-count/2);return index;
}
int rd_physics_prepare(rd_physics_world *world)
{
    unsigned int i,count;
    if(!world)return 0;if(!world->static_dirty)return 1;
    count=(unsigned int)dSpaceGetNumGeoms(world->static_space);
    if(count>SIZE_MAX/(2*sizeof *world->static_nodes)||count>SIZE_MAX/sizeof *world->static_entries)return 0;
    free(world->static_entries);free(world->static_nodes);world->static_entries=NULL;world->static_nodes=NULL;
    world->static_count=world->static_node_count=0;
    if(count){
        world->static_entries=(rd_static_entry *)calloc(count,sizeof *world->static_entries);
        world->static_nodes=(rd_static_node *)calloc(2*(size_t)count,sizeof *world->static_nodes);
        if(!world->static_entries||!world->static_nodes)return 0;
        for(i=0;i<count;++i){
            dReal aabb[6];
            world->static_entries[i].geom=dSpaceGetGeom(world->static_space,(int)i);
            dGeomGetAABB(world->static_entries[i].geom,aabb);
            rd_copy_aabb(world->static_entries[i].bounds,aabb);
            world->static_entries[i].order=i;
        }
        world->static_count=count;static_build(world,0,count);
    }
    world->static_dirty=0;return 1;
}

static int finite_value(double x) { return x==x && x>=-DBL_MAX && x<=DBL_MAX; }
static double dot(const double *a,const double *b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
static double length(const double *v) { return sqrt(dot(v,v)); }
static int valid_vector(const double *v)
{
    return finite_value(v[0]) && finite_value(v[1]) && finite_value(v[2]);
}
static int unit(const double *input,double *out)
{
    double scale=0,n=0;
    int i;
    for(i=0;i<4;++i) { if(!finite_value(input[i])) return 0; if(fabs(input[i])>scale) scale=fabs(input[i]); }
    if(!scale) return 0;
    for(i=0;i<4;++i) { out[i]=input[i]/scale; n+=out[i]*out[i]; }
    n=sqrt(n); for(i=0;i<4;++i) out[i]/=n;
    return 1;
}
static void multiply(const double *a,const double *b,double *out)
{
    out[0]=a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3];
    out[1]=a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2];
    out[2]=a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1];
    out[3]=a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0];
}
static void inverse(const double *q,double *out) { out[0]=q[0]; out[1]=-q[1]; out[2]=-q[2]; out[3]=-q[3]; }
static void rotate(const double *q,const double *v,double *out)
{
    double t[3]={2*(q[2]*v[2]-q[3]*v[1]),2*(q[3]*v[0]-q[1]*v[2]),2*(q[1]*v[1]-q[2]*v[0])};
    out[0]=v[0]+q[0]*t[0]+q[2]*t[2]-q[3]*t[1];
    out[1]=v[1]+q[0]*t[1]+q[3]*t[0]-q[1]*t[2];
    out[2]=v[2]+q[0]*t[2]+q[1]*t[1]-q[2]*t[0];
}

int rd_physics_collider_pose(const rd_physics_body *body,const rd_skin_pose *bone,
    rd_skin_pose *shape,double *radius,double *shaft)
{
    double q[4],local[4],offset[3];unsigned int i;
    if(!body||!bone||!shape||!radius||!shaft||!valid_vector(bone->position)||
       !unit(bone->rotation,q))return 0;
    if(body->collider.radius==0){*shape=*bone;*radius=body->radius;*shaft=body->shaft_length;}
    else{
        if(!valid_vector(body->collider.position)||!unit(body->collider.rotation,local))return 0;
        rotate(q,body->collider.position,offset);multiply(q,local,shape->rotation);
        for(i=0;i<3;++i)shape->position[i]=bone->position[i]+offset[i];
        *radius=body->collider.radius;*shaft=body->collider.shaft_length;
    }
    return valid_vector(shape->position)&&finite_value(*radius)&&*radius>0&&*radius<=10&&
        finite_value(*shaft)&&*shaft>=0&&*shaft<=10;
}
/* Solve the symmetric positive definite authored inertia without a determinant
 * inverse. ODE stores its 3 by 3 tensor in a padded 3 by 4 matrix. */
static int inertia_solve(const double *tensor,const double *moment,double *result)
{
    double lower[3][3]={{0}},y[3];int i,j,k;
    for(i=0;i<3;++i)for(j=0;j<=i;++j){
        double value=tensor[4*i+j];
        for(k=0;k<j;++k)value-=lower[i][k]*lower[j][k];
        if(i==j){if(!finite_value(value)||value<=0)return 0;lower[i][j]=sqrt(value);}
        else lower[i][j]=value/lower[j][j];
    }
    for(i=0;i<3;++i){double value=moment[i];for(j=0;j<i;++j)value-=lower[i][j]*y[j];y[i]=value/lower[i][i];}
    for(i=2;i>=0;--i){double value=y[i];for(j=i+1;j<3;++j)value-=lower[j][i]*result[j];result[i]=value/lower[i][i];}
    return valid_vector(result);
}
static void cross(const double *a,const double *b,double *out)
{out[0]=a[1]*b[2]-a[2]*b[1];out[1]=a[2]*b[0]-a[0]*b[2];out[2]=a[0]*b[1]-a[1]*b[0];}
rd_physics_dormant *rd_physics_add_rigid(rd_physics_world *w,const rd_physics_rig *rig,
    const rd_physics_initial *initial,uint32_t mask,const rd_physics_tuning *gravity,double age,double speed)
{
    rd_skin_pose poses[RD_SKIN_MAX_BODIES];rd_physics_dormant *p;
    double center[3]={0},momentum[3]={0},angular[3]={0},omega[3],velocity[3],mass=0;
    dMass total;unsigned int i,j,k;
    if(!w||!rig||!initial||!rig->body_count||rig->body_count>RD_SKIN_MAX_BODIES||!(mask&1)||
        (rig->body_count<32&&(mask>>rig->body_count))||!rd_physics_tuning_valid(gravity)||
        !finite_value(age)||age<0||!finite_value(speed)||speed<0)return NULL;
    for(i=0;i<rig->body_count;++i){
        const rd_physics_body *b=rig->bodies+i;poses[i]=initial[i].pose;
        if(!valid_vector(poses[i].position)||!unit(initial[i].pose.rotation,poses[i].rotation)||
            !valid_vector(initial[i].linear_velocity)||!valid_vector(initial[i].angular_velocity))return NULL;
        if(!(mask&(1u<<i)))continue;
        if(!finite_value(b->mass)||b->mass<=0||b->mass>1000||!finite_value(b->radius)||b->radius<=0||b->radius>10||
            !finite_value(b->shaft_length)||b->shaft_length<0||b->shaft_length>10)return NULL;
        mass+=b->mass;
        for(j=0;j<3;++j){center[j]+=b->mass*poses[i].position[j];momentum[j]+=b->mass*initial[i].linear_velocity[j];}
    }
    if(!finite_value(mass)||!valid_vector(center)||!valid_vector(momentum))return NULL;
    for(j=0;j<3;++j){center[j]/=mass;velocity[j]=momentum[j]/mass;}
    dMassSetZero(&total);
    for(i=0;i<rig->body_count;++i)if(mask&(1u<<i)){
        const rd_physics_body *b=rig->bodies+i;dMass part;dMatrix3 rotation;
        double r[3],v[3],orbital[3];
        dQuaternion dq;
        dMassSetCapsuleTotal(&part,b->mass,3,b->radius,b->shaft_length);
        dRfromQ(rotation,rd_to_dquat(poses[i].rotation,dq));dMassRotate(&part,rotation);
        for(j=0;j<3;++j){
            r[j]=poses[i].position[j]-center[j];v[j]=b->mass*(initial[i].linear_velocity[j]-velocity[j]);
            for(k=0;k<3;++k)angular[j]+=part.I[4*j+k]*initial[i].angular_velocity[k];
        }
        cross(r,v,orbital);for(j=0;j<3;++j)angular[j]+=orbital[j];
        if(!finite_value(b->mass*dot(r,r)))return NULL;
        dMassTranslate(&part,r[0],r[1],r[2]);dMassAdd(&total,&part);
    }
    /* The weighted center was computed above; remove only roundoff in c. */
    total.c[0]=total.c[1]=total.c[2]=0;
    {double I_dbl[12];rd_copy_mass_I(I_dbl,total.I);if(!inertia_solve(I_dbl,angular,omega))return NULL;}
    p=rd_physics_add_dormant(w,rig,poses,mask,speed);if(!p)return NULL;
    p->rigid=dBodyCreate(w->world);if(!p->rigid){rd_physics_remove_dormant(w,p);return NULL;}
    ++w->rigid_count;p->count=rig->body_count;p->gravity=*gravity;p->gravity_age=age;p->gravity_last=1;p->born_step=w->stats.steps;
    dBodySetMass(p->rigid,&total);dBodySetPosition(p->rigid,center[0],center[1],center[2]);
    dBodySetLinearVel(p->rigid,velocity[0],velocity[1],velocity[2]);dBodySetAngularVel(p->rigid,omega[0],omega[1],omega[2]);
    for(i=0;i<p->count;++i){
        p->relative[i]=poses[i];for(j=0;j<3;++j)p->relative[i].position[j]-=center[j];
        if(p->geoms[i]){
            rd_skin_pose shape;double radius,shaft;
            if(!rd_physics_collider_pose(rig->bodies+i,poses+i,&shape,&radius,&shaft)){
                rd_physics_remove_dormant(w,p);return NULL;}
            dGeomSetBody(p->geoms[i],p->rigid);
            dGeomSetOffsetPosition(p->geoms[i],shape.position[0]-center[0],shape.position[1]-center[1],shape.position[2]-center[2]);
            {dQuaternion dq;dGeomSetOffsetQuaternion(p->geoms[i],rd_to_dquat(shape.rotation,dq));}
        }
    }
    return p;
}
int rd_physics_read_rigid(const rd_physics_dormant *p,rd_physics_initial *out,unsigned int count)
{
    unsigned int i,j;const dReal *center,*q,*v,*omega;
    double qb[4],omb[3];
    if(!p||!p->rigid||!out||count!=p->count)return 0;
    center=dBodyGetPosition(p->rigid);q=dBodyGetQuaternion(p->rigid);
    v=dBodyGetLinearVel(p->rigid);omega=dBodyGetAngularVel(p->rigid);
    rd_dquat(q,qb);rd_dvec3(omega,omb);
    for(i=0;i<count;++i){double r[3],spin[3];rotate(rd_dquat(q,qb),p->relative[i].position,r);cross(rd_dvec3(omega,omb),r,spin);
        multiply(rd_dquat(q,qb),p->relative[i].rotation,out[i].pose.rotation);
        for(j=0;j<3;++j){out[i].pose.position[j]=center[j]+r[j];out[i].linear_velocity[j]=v[j]+spin[j];out[i].angular_velocity[j]=omega[j];}
        if(!valid_vector(out[i].pose.position)||!valid_vector(out[i].linear_velocity)||!valid_vector(out[i].angular_velocity))return 0;
    }return 1;
}
int rd_physics_rigid_impulse(rd_physics_dormant *p,const double *point,const double *impulse,int uniform)
{
    dMass mass;double velocity[3],omega[3];unsigned int j;
    if(!p||!p->rigid||!point||!impulse||!valid_vector(point)||!valid_vector(impulse)||(uniform!=0&&uniform!=1))return 0;
    dBodyGetMass(p->rigid,&mass);
    for(j=0;j<3;++j){velocity[j]=dBodyGetLinearVel(p->rigid)[j]+impulse[j]/mass.mass;omega[j]=dBodyGetAngularVel(p->rigid)[j];}
    if(!uniform){double r[3],torque[3],delta[3],I_dbl[12],loc[3];dVector3 local,world;
        for(j=0;j<3;++j)r[j]=point[j]-dBodyGetPosition(p->rigid)[j];cross(r,impulse,torque);
        dBodyVectorFromWorld(p->rigid,torque[0],torque[1],torque[2],local);
        rd_copy_mass_I(I_dbl,mass.I);
        if(!inertia_solve(I_dbl,rd_dvec3(local,loc),delta))return 0;
        dBodyVectorToWorld(p->rigid,delta[0],delta[1],delta[2],world);for(j=0;j<3;++j)omega[j]+=world[j];
    }
    if(!valid_vector(velocity)||!valid_vector(omega))return 0;
    dBodySetLinearVel(p->rigid,velocity[0],velocity[1],velocity[2]);dBodySetAngularVel(p->rigid,omega[0],omega[1],omega[2]);dBodyEnable(p->rigid);return 1;
}
static int rigid_gravity(rd_physics_world *w,rd_physics_dormant *p,double dt)
{
    double age=p->gravity_age+dt*.5,g=age<p->gravity.time1?p->gravity.gravity1:
        age<p->gravity.time1+p->gravity.time2?p->gravity.gravity2:1;
    if(g!=p->gravity_last){dBodyEnable(p->rigid);p->gravity_last=g;}
    if(g!=1){
        dBodyEnable(p->rigid);
        if(!add_gravity_force(w,p->rigid,g))return 0;
    }
    p->gravity_age+=dt;
    return 1;
}
int rd_physics_rigid_settings(rd_physics_dormant *p,double speed,double rolling)
{
    if(!p||!p->rigid||!finite_value(speed)||speed<0||!finite_value(rolling)||rolling<0||rolling>1)return 0;
    if(p->rolling_friction!=rolling)dBodyEnable(p->rigid);
    p->speed=speed;p->rolling_friction=rolling;return 1;
}
int rd_physics_rigid_sleeping(const rd_physics_dormant *p)
{return p&&p->rigid&&!dBodyIsEnabled(p->rigid);}
double rd_physics_rigid_age(const rd_physics_dormant *p)
{return p&&p->rigid?p->gravity_age:-1;}
/* Pair-specific contact onset. A resting contact with one corpse must not hide
 * a new collision with another. Brief narrowphase gaps retain the old pair;
 * immutable world/movers never request articulated reactivation. The solver
 * already applies these impulses to the rigid body: report a wake, not J again. */
static int rigid_contact(rd_physics_world *w,dGeomID geom,dGeomID other_geom,dBodyID other,const dContactGeom *contact,int side)
{
    rd_dormant_geom *data=dormant_geom_data(geom);rd_physics_dormant *p;rd_rigid_touch *t;double approach=0;dVector3 own,incoming;unsigned int j;
    const void *owner=NULL;
    if(!data||!other)return 1;
    p=data->owner;if(!p||!p->rigid)return 1;
    {rd_physics_actor *actor=(rd_physics_actor *)dBodyGetData(other);
        if(actor)owner=actor->contact_owner;
        else{rd_dormant_geom *g=dormant_geom_data(other_geom);
            if(g)owner=g->owner->contact_owner;}}
    if(owner&&owner==p->contact_owner)return 1;
    for(t=p->touches;t;t=t->next)if(owner?t->owner==owner:(!t->owner&&t->other==other))break;
    if(!t){t=(rd_rigid_touch *)calloc(1,sizeof *t);if(!t)return 0;
        t->owner=owner;t->next=p->touches;p->touches=t;t->eligible=w->stats.steps!=p->born_step;}
    else if(w->stats.steps-t->seen>6*w->config.substeps)t->eligible=1;
    t->other=other;t->seen=w->stats.steps;
    if(!t->eligible)return 1;
    dBodyGetPointVel(p->rigid,contact->pos[0],contact->pos[1],contact->pos[2],own);
    dBodyGetPointVel(other,contact->pos[0],contact->pos[1],contact->pos[2],incoming);
    for(j=0;j<3;++j)approach+=(incoming[j]-own[j])*contact->normal[j]*(side?-1:1);
    if(approach>p->speed){p->hit=1;p->body=data->body;rd_copy_dvec3(p->point,contact->pos);t->eligible=0;}
    return 1;
}
static void target_at(const rd_physics_actor *actor,unsigned int body,double *out)
{
    const rd_physics_track *track=&actor->track;
    double f=actor->age/track->seconds_per_frame,t,first[4],second[4],value=0,n;
    unsigned int index=f>=track->frames-1?track->frames-1:(unsigned int)f,next,i;
    next=index+1<track->frames?index+1:index;
    t=next==index?0:f-index;
    unit(track->rotations+4*(index*track->bodies+body),first);
    unit(track->rotations+4*(next*track->bodies+body),second);
    for(i=0;i<4;++i) value+=first[i]*second[i];
    if(value<0) { value=-value; for(i=0;i<4;++i) second[i]=-second[i]; }
    if(value>0.9995) for(i=0;i<4;++i) out[i]=(1-t)*first[i]+t*second[i];
    else {
        double angle=acos(value>1?1:value),denominator=sin(angle);
        for(i=0;i<4;++i) out[i]=(sin((1-t)*angle)*first[i]+sin(t*angle)*second[i])/denominator;
    }
    n=sqrt(out[0]*out[0]+out[1]*out[1]+out[2]*out[2]+out[3]*out[3]);
    for(i=0;i<4;++i) out[i]/=n;
}

static dBodyID contact_body(dGeomID geom)
{
    dBodyID body=dGeomGetBody(geom);
    /* An idle kinematic body would otherwise keep a contacting island awake.
     * Use an ordinary static contact while its commanded velocity is zero. */
    double b0[3],b1[3];
    if(body&&dBodyIsKinematic(body)&&length(rd_dvec3(dBodyGetLinearVel(body),b0))==0&&length(rd_dvec3(dBodyGetAngularVel(body),b1))==0)return NULL;
    return body;
}
static int carrier_contact_add(rd_physics_world *world,dJointID joint,const dContactGeom *geometry)
{
    rd_carrier_contact *contact;
    if(world->carrier_contact_count==world->carrier_contact_capacity){
        size_t capacity=world->carrier_contact_capacity?world->carrier_contact_capacity*2:64;
        void *memory;
        if(capacity<world->carrier_contact_capacity||capacity>SIZE_MAX/sizeof *contact)return 0;
        memory=realloc(world->carrier_contacts,capacity*sizeof *contact);if(!memory)return 0;
        world->carrier_contacts=(rd_carrier_contact *)memory;world->carrier_contact_capacity=capacity;
    }
    contact=world->carrier_contacts+world->carrier_contact_count++;
    memset(contact,0,sizeof *contact);contact->joint=joint;contact->geometry=*geometry;return 1;
}
/* A capsule can always leave a convex through a supporting plane. If the
 * reported penetration exceeds that separating distance, use the plane's
 * contact instead. Limit this check to deep contacts on static BSP shapes. */
static const rd_physics_mover *find_mover_for_geom(const rd_physics_world *world,dGeomID geom,unsigned int *shape_index)
{
    const rd_physics_mover *m;
    unsigned int j;
    for(m=world->movers;m;m=m->next){
        for(j=0;j<m->count;++j)if(m->geoms[j]==geom){
            if(shape_index)*shape_index=j;
            return m;
        }
    }
    return NULL;
}

static void world_to_brush_local(const rd_convex *shape,const rd_skin_pose *pose,const double world_pt[3],double out[3])
{
    unsigned int i;
    if(!pose){
        for(i=0;i<3;++i)out[i]=world_pt[i]-shape->origin[i];
    }else{
        double diff[3],inv[4],rot[3];
        for(i=0;i<3;++i)diff[i]=world_pt[i]-pose->position[i];
        inverse(pose->rotation,inv);
        rotate(inv,diff,rot);
        for(i=0;i<3;++i)out[i]=rot[i]-shape->origin[i];
    }
}

static void brush_local_to_world(const rd_convex *shape,const rd_skin_pose *pose,const double local_pt[3],double out[3])
{
    unsigned int i;
    if(!pose){
        for(i=0;i<3;++i)out[i]=local_pt[i]+shape->origin[i];
    }else{
        double p[3],rot[3];
        for(i=0;i<3;++i)p[i]=local_pt[i]+shape->origin[i];
        rotate(pose->rotation,p,rot);
        for(i=0;i<3;++i)out[i]=rot[i]+pose->position[i];
    }
}

/* Directional swept contact repair for static BSP brushes, kinematic movers,
 * capsules, and dismembered isolated_torso convex shapes. Prevents far-face
 * normal inversion on thin walls/floors/moving doors by choosing the brush
 * plane from the side the body actually approached from! */
static void repair_convex_contact(const rd_convex *shape,const rd_skin_pose *brush_prev,const rd_skin_pose *brush_cur,
    dGeomID other,const double *other_prev_world,const double *parent_world,double fallback_r,double fallback_shaft,int convex_is_first,dContactGeom *contact)
{
    const dReal *position,*rotation;
    double cur_world[3],prev_world[3],cur_local[3],prev_local[3],axis_world[3],axis_local[3];
    double radius=fallback_r,shaft=fallback_shaft;
    double ode_out_world[3],ode_out_local[3];
    double best_prev_sd=-DBL_MAX,best_prev_sep=0,best_shallow_sep=DBL_MAX;
    const double *best_prev_plane=NULL,*best_shallow_plane=NULL;
    double best_prev_align=0,best_shallow_align=0;
    const double *best_parent_plane=NULL;
    double best_parent_sd=-DBL_MAX,best_parent_sep=0,best_parent_align=0;
    const double *chosen_plane=NULL;
    double chosen_sep=0,chosen_align=0;
    unsigned int i;
    if(dGeomGetClass(other)==dCapsuleClass){
        dReal rr,sr;
        dGeomCapsuleGetParams(other,&rr,&sr);
        radius=(double)rr;shaft=(double)sr;
    }
    if(radius<=0)return;
    position=dGeomGetPosition(other);
    rotation=dGeomGetRotation(other);
    for(i=0;i<3;++i){
        cur_world[i]=(double)position[i];
        prev_world[i]=other_prev_world?other_prev_world[i]:cur_world[i];
        axis_world[i]=(double)rotation[4*i+2];
        /* ODE normal points from geom2 into geom1; outward from convex is -n if convex_is_first else +n */
        ode_out_world[i]=convex_is_first?-(double)contact->normal[i]:(double)contact->normal[i];
    }
    world_to_brush_local(shape,brush_cur,cur_world,cur_local);
    world_to_brush_local(shape,brush_prev,prev_world,prev_local);
    if(brush_cur){
        double inv[4];
        inverse(brush_cur->rotation,inv);
        rotate(inv,axis_world,axis_local);
        rotate(inv,ode_out_world,ode_out_local);
    }else{
        memcpy(axis_local,axis_world,sizeof axis_local);
        memcpy(ode_out_local,ode_out_world,sizeof ode_out_local);
    }
    {
        double parent_local[3]={0,0,0};
        int use_parent=(!brush_cur&&parent_world!=NULL);
        if(use_parent)world_to_brush_local(shape,NULL,parent_world,parent_local);
        for(i=0;i<shape->plane_count;++i){
            const double *face=shape->planes+4*i;
            double proj=dot(face,axis_local);
            double ext=radius+0.5*shaft*fabs(proj);
            double prev_sd=dot(face,prev_local)-face[3];
            double cur_sd=dot(face,cur_local)-face[3];
            double sep=ext-cur_sd;
            if(prev_sd>=-0.005&&sep>0.0){
                if(prev_sd>best_prev_sd){
                    best_prev_sd=prev_sd;
                    best_prev_sep=sep;
                    best_prev_plane=face;
                    best_prev_align=proj;
                }
            }
            if(use_parent&&sep>0.0){
                double par_sd=dot(face,parent_local)-face[3];
                if(par_sd>best_parent_sd){
                    best_parent_sd=par_sd;
                    best_parent_sep=sep;
                    best_parent_plane=face;
                    best_parent_align=proj;
                }
            }
            if(sep>0.0&&sep<best_shallow_sep){
                best_shallow_sep=sep;
                best_shallow_plane=face;
                best_shallow_align=proj;
            }
        }
    }
    /* If a child limb is already inside/past a thin static wall while its parent bone is
     * cleanly outside on the near face, always push the limb back toward the parent's side
     * rather than ejecting it out the far side of the wall! */
    if(best_parent_plane&&best_parent_sd>0.002&&
       (!best_prev_plane||dot(best_prev_plane,best_parent_plane)<-0.5)){
        chosen_plane=best_parent_plane;
        chosen_sep=best_parent_sep;
        chosen_align=best_parent_align;
    }else if(best_prev_plane&&best_prev_sd>=-0.005){
        chosen_plane=best_prev_plane;
        chosen_sep=best_prev_sep;
        chosen_align=best_prev_align;
    }else if(best_shallow_plane&&contact->depth>radius){
        chosen_plane=best_shallow_plane;
        chosen_sep=best_shallow_sep;
        chosen_align=best_shallow_align;
    }
    if(chosen_plane&&chosen_sep>0.0){
        /* Only override ODE when far-face inversion actually occurred (dot < -0.1)
         * or penetration exceeds half radius; preserve legitimate shallow box-edge normals! */
        int wrong_side=(dot(ode_out_local,chosen_plane)<-0.1);
        int deep_fix=(contact->depth>0.65*radius&&chosen_sep<contact->depth-0.001);
        if(wrong_side||deep_fix){
            double n_world[3],end;
            if(brush_cur)rotate(brush_cur->rotation,chosen_plane,n_world);
            else memcpy(n_world,chosen_plane,sizeof n_world);
            end=chosen_align>1e-9?-0.5*shaft:(chosen_align<-1e-9?0.5*shaft:0.0);
            contact->depth=(dReal)chosen_sep;
            for(i=0;i<3;++i){
                contact->normal[i]=(dReal)(convex_is_first?-n_world[i]:n_world[i]);
                contact->pos[i]=(dReal)(cur_world[i]+end*axis_world[i]+(0.5*chosen_sep-radius)*n_world[i]);
            }
        }
    }
}

static void dynamic_geom_prev_info(dGeomID geom,const double **out_prev,int *out_has_parent,double out_parent[3],double *out_r,double *out_shaft)
{
    dBodyID body=dGeomGetBody(geom);
    *out_prev=NULL;*out_r=0.0;*out_shaft=0.0;
    if(out_has_parent)*out_has_parent=0;
    if(!body||dBodyIsKinematic(body))return;
    {
        rd_physics_actor *actor=(rd_physics_actor *)dBodyGetData(body);
        unsigned int idx=(unsigned int)(uintptr_t)dGeomGetData(geom);
        if(actor&&idx&&idx<=actor->rig.body_count){
            const rd_physics_body *b=actor->rig.bodies+(idx-1);
            *out_prev=actor->prev_pos[idx-1];
            *out_r=b->collider.radius?b->collider.radius:b->radius;
            *out_shaft=b->collider.radius?b->collider.shaft_length:b->shaft_length;
            if(out_has_parent&&out_parent&&idx>1u){
                int pi=b->parent;
                if(pi>=0&&actor->geoms[pi]){
                    rd_copy_dvec3(out_parent,dGeomGetPosition(actor->geoms[pi]));
                    *out_has_parent=1;
                }else if(actor->geoms[0]){
                    rd_copy_dvec3(out_parent,dGeomGetPosition(actor->geoms[0]));
                    *out_has_parent=1;
                }
            }
            return;
        }
    }
    {
        rd_dormant_geom *dg=dormant_geom_data(geom);
        if(dg&&dg->owner&&dg->owner->rigid){
            *out_prev=dg->owner->prev_pos;
            if(dGeomGetClass(geom)==dCapsuleClass){
                dReal rr,sr;dGeomCapsuleGetParams(geom,&rr,&sr);
                *out_r=(double)rr;*out_shaft=(double)sr;
            }
        }
    }
}

static void near_callback(void *data,dGeomID first,dGeomID second)
{
    rd_physics_world *world=(rd_physics_world *)data;
    dBodyID a,b;
    dContact contacts[4];
    int count,i;
    if(world->carrier_contact_failed)return;
    if(dGeomIsSpace(first)||dGeomIsSpace(second)){dSpaceCollide2(first,second,data,near_callback);return;}
    a=contact_body(first);b=contact_body(second);
#ifdef RD_DIAG_NO_SELF_CONTACT
    /* Causal native experiment only; never selected by playable builds. */
    if(a&&b&&dBodyGetData(a)&&dBodyGetData(a)==dBodyGetData(b))return;
#endif
    if(a && b && (a==b||dAreConnectedExcluding(a,b,dJointTypeContact))) return;
    if(!a && !b) return;
    if((!a||!dBodyIsEnabled(a))&&(!b||!dBodyIsEnabled(b)))return;
    memset(contacts,0,sizeof contacts);
    count=dCollide(first,second,4,&contacts[0].geom,sizeof contacts[0]);
    /* 2-point capsule manifold pruning: keep the deepest contact and the most
     * spatially separated support contact (100% of collision pairs preserved,
     * ~35-45% fewer redundant QuickStep LCP rows!). */
    if(count>2&&(dGeomGetClass(first)==dCapsuleClass||dGeomGetClass(second)==dCapsuleClass)){
        int best0=0,best1=1,k;
        double max_score=-1.0;
        for(k=1;k<count;++k)if(contacts[k].geom.depth>contacts[best0].geom.depth)best0=k;
        for(k=0;k<count;++k)if(k!=best0){
            double dx=contacts[k].geom.pos[0]-contacts[best0].geom.pos[0];
            double dy=contacts[k].geom.pos[1]-contacts[best0].geom.pos[1];
            double dz=contacts[k].geom.pos[2]-contacts[best0].geom.pos[2];
            double score=(dx*dx+dy*dy+dz*dz)*(0.05+(double)contacts[k].geom.depth);
            if(score>max_score){max_score=score;best1=k;}
        }
        {
            dContact c0=contacts[best0],c1=contacts[best1];
            contacts[0]=c0;contacts[1]=c1;count=2;
        }
    }
    if(count){
        dBodyID gb1=dGeomGetBody(first),gb2=dGeomGetBody(second);
        int cls1=dGeomGetClass(first),cls2=dGeomGetClass(second);
        if(!gb1&&cls1==dConvexClass&&(cls2==dCapsuleClass||cls2==dConvexClass)){
            unsigned int shape=(unsigned int)(uintptr_t)dGeomGetData(first);
            if(shape&&shape<=world->static_serial){
                const double *prev=NULL;double r=0,sh=0,ppos[3]={0,0,0};int has_p=0;
                dynamic_geom_prev_info(second,&prev,&has_p,ppos,&r,&sh);
                for(i=0;i<count;++i)
                    repair_convex_contact(world->static_shapes[shape-1],NULL,NULL,second,prev,has_p?ppos:NULL,r,sh,1,&contacts[i].geom);
            }
        }else if(gb1&&dBodyIsKinematic(gb1)&&cls1==dConvexClass&&(cls2==dCapsuleClass||cls2==dConvexClass)){
            unsigned int si=0;
            const rd_physics_mover *m=find_mover_for_geom(world,first,&si);
            if(m&&m->shapes&&si<m->count){
                const double *prev=NULL;double r=0,sh=0,ppos[3]={0,0,0};int has_p=0;
                dynamic_geom_prev_info(second,&prev,&has_p,ppos,&r,&sh);
                for(i=0;i<count;++i)
                    repair_convex_contact(m->shapes+si,&m->prev_pose,&m->prev_pose,second,prev,NULL,r,sh,1,&contacts[i].geom);
            }
        }else if(gb2&&dBodyIsKinematic(gb2)&&cls2==dConvexClass&&(cls1==dCapsuleClass||cls1==dConvexClass)){
            unsigned int si=0;
            const rd_physics_mover *m=find_mover_for_geom(world,second,&si);
            if(m&&m->shapes&&si<m->count){
                const double *prev=NULL;double r=0,sh=0,ppos[3]={0,0,0};int has_p=0;
                dynamic_geom_prev_info(first,&prev,&has_p,ppos,&r,&sh);
                for(i=0;i<count;++i)
                    repair_convex_contact(m->shapes+si,&m->prev_pose,&m->prev_pose,first,prev,NULL,r,sh,0,&contacts[i].geom);
            }
        }
    }
    /* Wake a struck sleeping body before its static-world query this step.
     * Already enabled bodies retain their normal auto-disable countdown. */
    if(count&&a&&b){
        if(!dBodyIsEnabled(a)){rd_physics_actor *actor=(rd_physics_actor *)dBodyGetData(a);if(actor)wake_actor(actor);else dBodyEnable(a);}
        if(!dBodyIsEnabled(b)){rd_physics_actor *actor=(rd_physics_actor *)dBodyGetData(b);if(actor)wake_actor(actor);else dBodyEnable(b);}
    }
    for(i=0;i<count;++i) {
        dJointID joint;
        rd_dormant_geom *sleeping=NULL;unsigned int dormant_side=0;
        int crushed_contact=0;
        if(!rigid_contact(world,first,second,b,&contacts[i].geom,0)||!rigid_contact(world,second,first,a,&contacts[i].geom,1)){
            world->carrier_contact_failed=1;return;}
        /* Detect opposing environment/mover contacts (crushing door pinch) before creating ODE joint. */
        {
            dGeomID pair[2]={first,second};
            unsigned int side;
            for(side=0;side<2;++side){
                dBodyID body=dGeomGetBody(pair[side]);
                dBodyID other_b=dGeomGetBody(pair[1-side]);
                if(body&&!dBodyIsKinematic(body)&&(!other_b||dBodyIsKinematic(other_b))){
                    double sgn=(side==0?1.0:-1.0);
                    double n_out[3];
                    n_out[0]=sgn*(double)contacts[i].geom.normal[0];
                    n_out[1]=sgn*(double)contacts[i].geom.normal[1];
                    n_out[2]=sgn*(double)contacts[i].geom.normal[2];
                    {
                        rd_physics_actor *actor=(rd_physics_actor *)dBodyGetData(body);
                        unsigned int idx=(unsigned int)(uintptr_t)dGeomGetData(pair[side]);
                        if(actor&&idx&&idx<=actor->rig.body_count){
                            unsigned int bi=idx-1;
                            if(other_b&&dBodyIsKinematic(other_b)){
                                if(!actor->mover_seen){
                                    actor->mover_seen=1;
                                    memcpy(actor->mover_first_n,n_out,sizeof n_out);
                                }else if(dot(actor->mover_first_n,n_out)<-0.5){
                                    actor->actor_crushed=1;
                                    actor->body_crushed[bi]=1;
                                    crushed_contact=1;
                                }
                                if(actor->body_contact_count[bi]>0&&dot(actor->body_first_n[bi],n_out)<-0.65){
                                    actor->actor_crushed=1;
                                    actor->body_crushed[bi]=1;
                                    crushed_contact=1;
                                }
                                if(actor->actor_crushed||actor->crush_cooldown>0u)crushed_contact=1;
                            }else if(actor->body_contact_count[bi]>0&&actor->mover_seen&&
                                     dot(actor->body_first_n[bi],n_out)<-0.65){
                                actor->body_crushed[bi]=1;
                                actor->actor_crushed=1;
                                crushed_contact=1;
                            }else if(actor->crush_cooldown>0u){
                                crushed_contact=1;
                            }
                            if(actor->body_contact_count[bi]==0){
                                memcpy(actor->body_first_n[bi],n_out,sizeof n_out);
                            }
                        }else{
                            rd_dormant_geom *dg=dormant_geom_data(pair[side]);
                            if(dg&&dg->owner&&dg->owner->rigid){
                                if(!dg->owner->contact_seen){
                                    dg->owner->contact_seen=1;
                                    memcpy(dg->owner->first_n,n_out,sizeof n_out);
                                }else if(dot(dg->owner->first_n,n_out)<-0.5){
                                    dg->owner->crushed=1;
                                    crushed_contact=1;
                                }
                                if(dg->owner->crushed||dg->owner->crush_cooldown>0u)crushed_contact=1;
                            }
                        }
                    }
                }
            }
        }
        {
            int is_mover_contact=(dGeomGetBody(first)&&dBodyIsKinematic(dGeomGetBody(first)))||
                (dGeomGetBody(second)&&dBodyIsKinematic(dGeomGetBody(second)));
            double base_cfm=world->config.contact_cfm;
            if(world->last_substeps==1u&&base_cfm<3e-5)base_cfm=3e-5;
            contacts[i].surface.mode=dContactApprox1|dContactSoftCFM|dContactSoftERP;
            contacts[i].surface.mu=world->config.friction;
            /* Opposing-mover pinch: compliant CFM + zero ERP avoids explosive ejection in-place. */
            contacts[i].surface.soft_cfm=crushed_contact?0.025:(is_mover_contact?0.003:base_cfm);
            contacts[i].surface.soft_erp=crushed_contact?0.0:(is_mover_contact?0.12:world->cur_contact_erp);
        }
        {
            dBodyID bodies[2]={dGeomGetBody(first),dGeomGetBody(second)};dGeomID geoms[2]={first,second};unsigned int side;double rolling=0;
            for(side=0;side<2;++side)if(bodies[side]){
                rd_physics_actor *actor=(rd_physics_actor *)dBodyGetData(bodies[side]);
                if(actor&&actor->rolling_friction>rolling)rolling=actor->rolling_friction;
                if(!actor){rd_dormant_geom *g=dormant_geom_data(geoms[side]);
                    if(g&&g->owner->rigid&&g->owner->rolling_friction>rolling)rolling=g->owner->rolling_friction;}
            }
            if(rolling>0){
                contacts[i].surface.mode|=dContactRolling;
                contacts[i].surface.rho=contacts[i].surface.rho2=contacts[i].surface.rhoN=rolling;
            }
        }
        joint=dJointCreateContact(world->world,world->contacts,contacts+i);
        if(!joint){world->carrier_contact_failed=1;return;}
        dJointAttach(joint,a,b); ++world->stats.contacts;
        if(!dGeomGetBody(first))sleeping=dormant_geom_data(first);
        if(!sleeping&&!dGeomGetBody(second)){sleeping=dormant_geom_data(second);dormant_side=1;}
        if(world->carrier_contacts_enabled&&!sleeping&&
           !(a&&b&&!dBodyIsKinematic(a)&&!dBodyIsKinematic(b))&&
           !carrier_contact_add(world,joint,&contacts[i].geom)){
            world->carrier_contact_failed=1;return;
        }
        if(sleeping){
            rd_physics_dormant *p=sleeping->owner;dBodyID other=dormant_side?a:b;dVector3 velocity;
            double approach=0;unsigned int j;p->contact=1;
            dBodyGetPointVel(other,contacts[i].geom.pos[0],contacts[i].geom.pos[1],contacts[i].geom.pos[2],velocity);
            for(j=0;j<3;++j)approach+=velocity[j]*contacts[i].geom.normal[j]*(dormant_side?-1:1);
            if(!p->was_contact&&approach>p->speed&&world->wake_count<4096){
                rd_wake_feedback *f=world->wake_contacts+world->wake_count++;memset(f,0,sizeof *f);
                f->owner=p;f->body=sleeping->body;f->side=dormant_side;rd_copy_dvec3(f->point,contacts[i].geom.pos);
                dJointSetFeedback(joint,&f->feedback);
            }
        }
        if((dGeomGetBody(first)&&dBodyIsKinematic(dGeomGetBody(first)))||
           (dGeomGetBody(second)&&dBodyIsKinematic(dGeomGetBody(second))))++world->stats.moving_contacts;
        if(contacts[i].geom.depth>world->stats.max_contact_depth) world->stats.max_contact_depth=contacts[i].geom.depth;
        {dGeomID pair[2]={first,second};unsigned int side;
         for(side=0;side<2;++side){dBodyID body=dGeomGetBody(pair[side]);
            if(body){rd_physics_actor *actor=(rd_physics_actor *)dBodyGetData(body);
                unsigned int index=(unsigned int)(uintptr_t)dGeomGetData(pair[side]);
                if(actor&&index&&index<=actor->rig.body_count){rd_physics_body_stats *stats=actor->stats+index-1;
                    /* ODE's normal points into geom 1. Only a contact below
                     * this body supplies support; walls do not suspend it. */
                    if((side==0?1:-1)*contacts[i].geom.normal[2]>.45)actor->next_supported=1;
                    if(!dGeomGetBody(pair[1-side])||dBodyIsKinematic(dGeomGetBody(pair[1-side]))){
                        double sgn=(side==0?1.0:-1.0);
                        unsigned int ax;
                        for(ax=0;ax<3;++ax)
                            actor->body_contact_n[index-1][ax]+=sgn*contacts[i].geom.normal[ax];
                        ++actor->body_contact_count[index-1];
                    }
#ifdef RD_SPEED_PEAK_PROBE
                    rd_speed_probe_step *step=actor->speed_probe+index-1;
                    ++step->contacts;
                    if(!dGeomGetBody(pair[1-side])&&dGeomGetClass(pair[1-side])==dConvexClass&&
                       (!step->static_shape||contacts[i].geom.depth>step->static_depth)){
                        step->static_shape=(unsigned int)(uintptr_t)dGeomGetData(pair[1-side]);
                        step->static_depth=contacts[i].geom.depth;
                        for(unsigned int axis=0;axis<3;++axis){
                            step->static_point[axis]=contacts[i].geom.pos[axis];
                            step->static_normal[axis]=(side==0?1:-1)*contacts[i].geom.normal[axis];
                        }
                    }
#endif
                    if(contacts[i].geom.depth>stats->peak_contact_depth){
                        stats->peak_contact_depth=contacts[i].geom.depth;stats->peak_contact_age=actor->age;
                        stats->peak_static_shape=dGeomGetBody(pair[1-side])?0:(unsigned int)(uintptr_t)dGeomGetData(pair[1-side]);
                        memcpy(stats->peak_contact_point,contacts[i].geom.pos,sizeof stats->peak_contact_point);
                    }
                }
            }
         }
        }
    }
}

static void static_collide(rd_physics_world *world,unsigned int index,dGeomID geom,const double *bounds)
{
    const rd_static_node *node=world->static_nodes+index;unsigned int i;
    ++world->stats.static_aabb_tests;
    if(!bounds_overlap(node->bounds,bounds))return;
    if(node->count){
        for(i=node->first;i<node->first+node->count;++i){
            ++world->stats.static_aabb_tests;
            if(bounds_overlap(world->static_entries[i].bounds,bounds))near_callback(world,world->static_entries[i].geom,geom);
        }
    }else{static_collide(world,node->left,geom,bounds);static_collide(world,node->right,geom,bounds);}
}

rd_physics_world *rd_physics_create(const rd_physics_config *config)
{
    rd_physics_world *world;
    if(!config || !valid_vector(config->gravity) || !finite_value(config->friction) ||
       config->friction<0 || config->friction>10 || !finite_value(config->contact_cfm) ||
       config->contact_cfm<0 || config->contact_cfm>0.01 || !finite_value(config->contact_erp) ||
       config->contact_erp<=0 || config->contact_erp>1 || !config->substeps ||
       config->substeps>8 || config->iterations<10 || config->iterations>200) return 0;
    world=(rd_physics_world *)calloc(1,sizeof *world);
    if(!world) return 0;
    if(!ode_users && !dInitODE2(0)) { free(world); return 0; }
    ++ode_users; world->config=*config;world->carrier_contact_policy=1;
    world->world=dWorldCreate();
    /* The pinned hash space misses overlapping pairs across a zero cell
     * boundary (see the independent two-sphere native reproduction). Sweep
     * and prune preserves those contacts without changing narrowphase shapes. */
    world->space=dSweepAndPruneSpaceCreate(0,dSAP_AXES_XYZ);
    world->static_space=dSimpleSpaceCreate(0);world->moving_space=dHashSpaceCreate(0);world->contacts=dJointGroupCreate(0);
    dWorldSetGravity(world->world,config->gravity[0],config->gravity[1],config->gravity[2]);
    dWorldSetQuickStepNumIterations(world->world,(int)config->iterations);
    dWorldSetQuickStepW(world->world,1.2);
    if(config->substeps<6){
        double dt=RD_STEP_SECONDS/(double)config->substeps;
        double erp=0.2+0.1*(dt/0.008);
        double scale=8.0/(double)config->substeps;
        double cfm=1e-7*scale*scale;
        if(erp<0.2)erp=0.2;if(erp>0.35)erp=0.35;
        world->base_world_erp=erp;
        dWorldSetERP(world->world,erp);dWorldSetCFM(world->world,cfm);
    }else{
        world->base_world_erp=0.3;
        dWorldSetERP(world->world,0.3);dWorldSetCFM(world->world,1e-7);
    }
    world->cur_contact_erp=config->contact_erp;
    dWorldSetContactMaxCorrectingVel(world->world,1.0);
    dWorldSetContactSurfaceLayer(world->world,config->substeps==1u?0.002:0.0005);
    dWorldSetAutoDisableFlag(world->world,1); dWorldSetAutoDisableTime(world->world,0.6);
    dWorldSetAutoDisableSteps(world->world,10);
    dWorldSetAutoDisableLinearThreshold(world->world,0.03); dWorldSetAutoDisableAngularThreshold(world->world,0.08);
    /* Average 20 ms of substep velocities before ODE's existing quiet test.
     * Single-sample contact jitter otherwise restarts the 0.6 s countdown on
     * nearly resting limbs. Keep the window in seconds across substep counts. */
    dWorldSetAutoDisableAverageSamplesCount(world->world,(unsigned int)(0.02*config->substeps/RD_STEP_SECONDS+0.5));
    return world;
}

void rd_physics_remove_actor(rd_physics_world *world,rd_physics_actor *actor)
{
    unsigned int i;
    if(!world || !actor) return;
    for(i=0;i<RD_PHYSICS_MAX_ACTORS;++i) if(world->actors[i]==actor) break;
    if(i==RD_PHYSICS_MAX_ACTORS) return;
    world->actors[i]=0;
    for(i=0;i<actor->rig.body_count;++i) {
        if(actor->joints[i]) dJointDestroy(actor->joints[i]);
        if(actor->stops[i]) dJointDestroy(actor->stops[i]);
        if(actor->muscles[i])dJointDestroy(actor->muscles[i]);
    }
    if(actor->root_linear)dJointDestroy(actor->root_linear);
    for(i=0;i<actor->rig.body_count;++i) {
        if(actor->geoms[i]) dGeomDestroy(actor->geoms[i]);
        if(actor->bodies[i]){rigid_forget_body(world,actor->bodies[i]);dBodyDestroy(actor->bodies[i]);}
    }
    for(i=0;i<2;++i){free(actor->torso_shapes[i]);
#ifdef dIDESINGLE
        rd_free_convex_d(actor->torso_d+i);
#endif
    }
    free(actor);
}
void rd_physics_destroy(rd_physics_world *world)
{
    unsigned int i;
    if(!world) return;
    for(i=0;i<RD_PHYSICS_MAX_ACTORS;++i) if(world->actors[i]) rd_physics_remove_actor(world,world->actors[i]);
    while(world->movers)rd_physics_remove_mover(world,world->movers);
    while(world->dormant)rd_physics_remove_dormant(world,world->dormant);
    if(world->dormant_space)dSpaceDestroy(world->dormant_space);
    dJointGroupDestroy(world->contacts); dSpaceDestroy(world->space);
    dSpaceDestroy(world->static_space);dSpaceDestroy(world->moving_space);dWorldDestroy(world->world);
#ifdef dIDESINGLE
    if(world->static_convex_d){for(i=0;i<world->static_serial;++i)rd_free_convex_d(world->static_convex_d+i);free(world->static_convex_d);}
#endif
    free(world->static_entries);free(world->static_nodes);free(world->static_shapes);free(world->carrier_contacts);
    free(world); if(!--ode_users) dCloseODE();
}
void rd_physics_reset_session(rd_physics_world *world,double gravity_z)
{
    unsigned int i;
    if(!world) return;
    for(i=0;i<RD_PHYSICS_MAX_ACTORS;++i) if(world->actors[i]) rd_physics_remove_actor(world,world->actors[i]);
    while(world->movers) rd_physics_remove_mover(world,world->movers);
    while(world->dormant) rd_physics_remove_dormant(world,world->dormant);
    dJointGroupEmpty(world->contacts);
    memset(&world->stats,0,sizeof world->stats);
    world->wake_count=0;
    world->carrier_contact_count=0;
    world->carrier_contact_failed=0;
    world->last_substeps=0;
    world->cur_contact_erp=world->config.contact_erp;
    dWorldSetERP(world->world,world->base_world_erp);
    if(finite_value(gravity_z)){
        world->config.gravity[2]=gravity_z;
        dWorldSetGravity(world->world,world->config.gravity[0],world->config.gravity[1],gravity_z);
    }
}
int rd_physics_add_convex(rd_physics_world *world,const rd_convex *shape)
{
    dGeomID geom;
    if(!world || !shape || shape->plane_count<4 || shape->plane_count>RD_BRUSH_MAX_PLANES ||
       shape->point_count<4 || shape->point_count>RD_BRUSH_MAX_POINTS) return 0;
    if(world->static_serial==world->static_shape_capacity){
        size_t capacity=world->static_shape_capacity?2*world->static_shape_capacity:64;
        const rd_convex **shapes;
#ifdef dIDESINGLE
        rd_convex_d *dshapes;
#endif
        if(capacity<=world->static_shape_capacity||capacity>SIZE_MAX/sizeof *shapes)return 0;
        shapes=realloc(world->static_shapes,capacity*sizeof *shapes);
        if(!shapes)return 0;
        world->static_shapes=shapes;
#ifdef dIDESINGLE
        dshapes=realloc(world->static_convex_d,capacity*sizeof *dshapes);
        if(!dshapes)return 0;
        memset(dshapes+world->static_shape_capacity,0,(capacity-world->static_shape_capacity)*sizeof *dshapes);
        world->static_convex_d=dshapes;
#endif
        world->static_shape_capacity=capacity;
    }
    geom=rd_create_convex_d(world->static_space,shape,
#ifdef dIDESINGLE
        world->static_convex_d+world->static_serial
#else
        NULL
#endif
        );
    if(!geom) return 0;
    world->static_shapes[world->static_serial]=shape;
    dGeomSetData(geom,(void *)(uintptr_t)++world->static_serial);
    dGeomSetPosition(geom,shape->origin[0],shape->origin[1],shape->origin[2]);
    world->static_dirty=1;
    return 1;
}

static int mover_owned(const rd_physics_world *world,const rd_physics_mover *value)
{
    const rd_physics_mover *at;if(!world||!value)return 0;
    for(at=world->movers;at;at=at->next)if(at==value)return 1;return 0;
}
static int mover_pose(const rd_skin_pose *input,rd_skin_pose *out)
{
    if(!input||!valid_vector(input->position)||!unit(input->rotation,out->rotation))return 0;
    memcpy(out->position,input->position,sizeof out->position);return 1;
}
static void mover_place(rd_physics_mover *mover,const rd_skin_pose *pose)
{
    dQuaternion dq;
    dBodySetPosition(mover->body,pose->position[0],pose->position[1],pose->position[2]);
    dBodySetQuaternion(mover->body,rd_to_dquat(pose->rotation,dq));
}
static void mover_wake(rd_physics_world *world,const rd_physics_mover *mover)
{
    unsigned int slot,i,j,axis;
    for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot)if(world->actors[slot]){
        rd_physics_actor *actor=world->actors[slot];int overlap=0;
        for(i=0;i<actor->rig.body_count&&!overlap;++i)for(j=0;j<mover->count&&!overlap;++j){
            if(!actor->geoms[i])continue;
            dReal a[6],b[6];double da[6],db[6];
            dGeomGetAABB(actor->geoms[i],a);dGeomGetAABB(mover->geoms[j],b);
            rd_copy_aabb(da,a);rd_copy_aabb(db,b);
            /* Include resting contacts separated by ODE's surface layer, plus extra
             * headroom above descending elevators so resting corpses wake immediately. */
            for(axis=0;axis<3;++axis){db[2*axis]-=.005;db[2*axis+1]+=.005;}
            if(mover->linear[2]<-1e-4)db[5]+=0.08;
            overlap=bounds_overlap(da,db);
        }
        if(overlap){wake_actor(actor);++world->stats.mover_wakes;}
    }
    {rd_physics_dormant *p;for(p=world->dormant;p;p=p->next)if(p->rigid){
        int overlap=0;for(i=0;i<p->count&&!overlap;++i)if(p->geoms[i])for(j=0;j<mover->count&&!overlap;++j){
            dReal a[6],b[6];double da[6],db[6];
            dGeomGetAABB(p->geoms[i],a);dGeomGetAABB(mover->geoms[j],b);
            rd_copy_aabb(da,a);rd_copy_aabb(db,b);
            for(axis=0;axis<3;++axis){db[2*axis]-=.005;db[2*axis+1]+=.005;}
            if(mover->linear[2]<-1e-4)db[5]+=0.08;
            overlap=bounds_overlap(da,db);
        }
        if(overlap){dBodyEnable(p->rigid);++world->stats.mover_wakes;}
    }}
}
rd_physics_mover *rd_physics_add_mover(rd_physics_world *world,const rd_convex *shapes,unsigned int count,const rd_skin_pose *pose)
{
    rd_physics_mover *mover;rd_skin_pose initial;unsigned int i;
    if(!world||!shapes||!count||count>SIZE_MAX/sizeof(dGeomID)||!mover_pose(pose,&initial))return NULL;
    for(i=0;i<count;++i)if(shapes[i].plane_count<4||shapes[i].plane_count>RD_BRUSH_MAX_PLANES||
        shapes[i].point_count<4||shapes[i].point_count>RD_BRUSH_MAX_POINTS||!valid_vector(shapes[i].origin))return NULL;
    mover=(rd_physics_mover *)calloc(1,sizeof *mover);if(!mover)return NULL;
    mover->geoms=(dGeomID *)calloc(count,sizeof *mover->geoms);
#ifdef dIDESINGLE
    mover->convex_d=(rd_convex_d *)calloc(count,sizeof *mover->convex_d);
    if(!mover->geoms||!mover->convex_d){free(mover->geoms);free(mover->convex_d);free(mover);return NULL;}
#else
    if(!mover->geoms){free(mover);return NULL;}
#endif
    mover->body=dBodyCreate(world->world);mover->shapes=shapes;
    mover->pose=mover->target=mover->prev_pose=mover->cur_pose=initial;
    if(!mover->body){free(mover->geoms);
#ifdef dIDESINGLE
        free(mover->convex_d);
#endif
        free(mover);return NULL;}
    dBodySetKinematic(mover->body);dBodySetAutoDisableFlag(mover->body,0);mover_place(mover,&initial);
    mover->next=world->movers;world->movers=mover;
    for(i=0;i<count;++i){
        dGeomID geom=rd_create_convex_d(world->moving_space,shapes+i,
#ifdef dIDESINGLE
            mover->convex_d+i
#else
            NULL
#endif
            );
        if(!geom){rd_physics_remove_mover(world,mover);return NULL;}
        mover->geoms[mover->count++]=geom;dGeomSetBody(geom,mover->body);
        dGeomSetOffsetPosition(geom,shapes[i].origin[0],shapes[i].origin[1],shapes[i].origin[2]);
    }
    mover_wake(world,mover);return mover;
}
int rd_physics_mover_target(rd_physics_world *world,rd_physics_mover *mover,const rd_skin_pose *pose)
{
    rd_skin_pose target;if(!mover_owned(world,mover)||!mover_pose(pose,&target))return 0;
    mover->target=target;return 1;
}
int rd_physics_mover_snap(rd_physics_world *world,rd_physics_mover *mover,const rd_skin_pose *pose)
{
    rd_skin_pose target;if(!mover_owned(world,mover)||!mover_pose(pose,&target))return 0;
    if(!memcmp(&mover->pose,&target,sizeof target)&&!memcmp(&mover->target,&target,sizeof target))return 1;
    mover_wake(world,mover);mover_place(mover,&target);mover->pose=mover->target=target;
    memset(mover->linear,0,sizeof mover->linear);memset(mover->angular,0,sizeof mover->angular);
    dBodySetLinearVel(mover->body,0,0,0);dBodySetAngularVel(mover->body,0,0,0);
    mover_wake(world,mover);return 1;
}
void rd_physics_remove_mover(rd_physics_world *world,rd_physics_mover *mover)
{
    rd_physics_mover **at;unsigned int i;if(!mover_owned(world,mover))return;
    mover_wake(world,mover);
    for(at=&world->movers;*at!=mover;at=&(*at)->next){}
    *at=mover->next;
    for(i=0;i<mover->count;++i){dGeomDestroy(mover->geoms[i]);
#ifdef dIDESINGLE
        rd_free_convex_d(mover->convex_d+i);
#endif
    }
    dBodyDestroy(mover->body);free(mover->geoms);
#ifdef dIDESINGLE
    free(mover->convex_d);
#endif
    free(mover);
}
int rd_physics_read_mover(const rd_physics_world *world,const rd_physics_mover *mover,
    rd_skin_pose *pose,double *linear,double *angular)
{
    if(!mover_owned(world,mover)||!pose)return 0;*pose=mover->pose;
    if(linear)memcpy(linear,mover->linear,sizeof mover->linear);
    if(angular)memcpy(angular,mover->angular,sizeof mover->angular);return 1;
}
static int movers_begin(rd_physics_world *world)
{
    rd_physics_mover *mover;
    for(mover=world->movers;mover;mover=mover->next){
        double inv[4],delta[4],sine,angle;unsigned int i;int moving=0;
        inverse(mover->pose.rotation,inv);multiply(mover->target.rotation,inv,delta);
        if(delta[0]<0)for(i=0;i<4;++i)delta[i]=-delta[i];
        sine=sqrt(delta[1]*delta[1]+delta[2]*delta[2]+delta[3]*delta[3]);angle=2*atan2(sine,delta[0]);
        for(i=0;i<3;++i){
            mover->linear[i]=(mover->target.position[i]-mover->pose.position[i])/RD_STEP_SECONDS;
            mover->angular[i]=sine>1e-12?delta[i+1]*angle/(sine*RD_STEP_SECONDS):2*delta[i+1]/RD_STEP_SECONDS;
            if(fabs(mover->linear[i])>1e-10||fabs(mover->angular[i])>1e-10)moving=1;
        }
        if(!valid_vector(mover->linear)||!valid_vector(mover->angular))return 0;
        if(moving)mover_wake(world,mover);
        else{memset(mover->linear,0,sizeof mover->linear);memset(mover->angular,0,sizeof mover->angular);}
    }
    return 1;
}
static void mover_interp_pose(const rd_physics_mover *mover,double fraction,rd_skin_pose *pose)
{
    double second[4],value=0;unsigned int i;
    memcpy(second,mover->target.rotation,sizeof second);
    for(i=0;i<4;++i)value+=mover->pose.rotation[i]*second[i];
    if(value<0){value=-value;for(i=0;i<4;++i)second[i]=-second[i];}
    if(value>.9995)for(i=0;i<4;++i)pose->rotation[i]=(1-fraction)*mover->pose.rotation[i]+fraction*second[i];
    else{double angle=acos(value>1?1:value),denominator=sin(angle);
        for(i=0;i<4;++i)pose->rotation[i]=(sin((1-fraction)*angle)*mover->pose.rotation[i]+sin(fraction*angle)*second[i])/denominator;}
    unit(pose->rotation,pose->rotation);
    for(i=0;i<3;++i)pose->position[i]=(1-fraction)*mover->pose.position[i]+fraction*mover->target.position[i];
}
static void movers_substep(rd_physics_world *world,double f0,double f1)
{
    rd_physics_mover *mover;
    for(mover=world->movers;mover;mover=mover->next){
        mover_interp_pose(mover,f0,&mover->prev_pose);
        mover_interp_pose(mover,f1,&mover->cur_pose);
        mover_place(mover,&mover->prev_pose);
        dBodySetLinearVel(mover->body,mover->linear[0],mover->linear[1],mover->linear[2]);
        dBodySetAngularVel(mover->body,mover->angular[0],mover->angular[1],mover->angular[2]);
    }
}

static double projected_inertia(const dMass *mass,const double *frame,const double *anchor,unsigned int axis)
{
    double unit_axis[3]={0,0,0},direction[3],value=0;
    unsigned int i,j;
    unit_axis[axis]=1; rotate(frame,unit_axis,direction);
    for(i=0;i<3;++i) for(j=0;j<3;++j) value+=direction[i]*mass->I[i*4+j]*direction[j];
    value+=mass->mass*(dot(anchor,anchor)-dot(anchor,direction)*dot(anchor,direction));
    return value;
}
static int unstraddle_actor_static_walls(rd_physics_world *world,rd_physics_actor *actor,int is_birth,
    unsigned char has_plane[RD_SKIN_MAX_BODIES],double plane_n[RD_SKIN_MAX_BODIES][3],double plane_d[RD_SKIN_MAX_BODIES]);

rd_physics_actor *rd_physics_add_actor_at_age(rd_physics_world *world,const rd_physics_rig *rig,
    const rd_physics_initial *initial,const rd_physics_track *track,double age)
{
    rd_physics_actor *actor;
    dMass masses[RD_SKIN_MAX_BODIES];
    unsigned int i,j,slot;
    double q[4],identity[4]={1,0,0,0},velocity[3]={0,0,0};
    rd_joint_result control;
    if(!world || !rig || !initial || !track || !finite_value(age)||age<0||age>1e9||!rig->body_count || rig->body_count>RD_SKIN_MAX_BODIES ||
       track->bodies!=rig->body_count || !track->frames || track->frames>256 || !track->rotations ||
       !finite_value(track->seconds_per_frame) || track->seconds_per_frame<=0) return 0;
    for(i=0;i<rig->body_count;++i) {
        const rd_physics_body *b=rig->bodies+i;rd_skin_pose shape;double radius,shaft;
        if((i==0 && b->parent!=-1) || (i>0 && (b->parent<0 || b->parent>=(int)i)) ||
           !finite_value(b->mass) || b->mass<=0 || b->mass>1000 ||
           !finite_value(b->radius) || b->radius<=0 || b->radius>10 ||
           !finite_value(b->shaft_length) || b->shaft_length<0 || b->shaft_length>10 ||
           !valid_vector(initial[i].pose.position) || !unit(initial[i].pose.rotation,q) ||
           !valid_vector(initial[i].linear_velocity) || !valid_vector(initial[i].angular_velocity) ||
           b->motor_inertia>RD_MOTOR_INERTIA_RIGID_SUBTREES || (!i&&b->motor_inertia)||
           !rd_physics_collider_pose(b,&initial[i].pose,&shape,&radius,&shaft)) return 0;
        if(i && (!valid_vector(b->parent_anchor) || !valid_vector(b->child_anchor) ||
                 !unit(b->parent_joint_rotation,q) || !unit(b->child_joint_rotation,q) ||
                 !finite_value(b->limit_damping_ratio) || b->limit_damping_ratio<0 || b->limit_damping_ratio>2 ||
                 !rd_joint_drive(&b->joint,identity,identity,velocity,0,&control))) return 0;
    }
    for(i=0;i<track->frames*track->bodies;++i) if(!unit(track->rotations+i*4,q)) return 0;
    for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot) if(!world->actors[slot]) break;
    if(slot==RD_PHYSICS_MAX_ACTORS) return 0;
    actor=(rd_physics_actor *)calloc(1,sizeof *actor); if(!actor) return 0;
    rd_physics_tuning_defaults(&actor->tuning);rd_physics_tuning_defaults(&actor->gravity);actor->gravity_last=1;
    actor->root_balance=1.0;
    actor->owner=world;actor->rig=*rig; actor->track=*track;actor->age=age;world->actors[slot]=actor;
    /* Guard against older un-regenerated Frosty 9-body rigs with +-145 deg twig arm cones. */
    if(actor->rig.body_count==9&&actor->rig.bodies[3].joint.twist_max>2.4){
        const double d2r=3.14159265358979323846/180.0;
        actor->rig.bodies[0].radius=17.5*0.0254;
        actor->rig.bodies[1].radius=14.5*0.0254;
        actor->rig.bodies[2].radius=13.5*0.0254;
        actor->rig.bodies[5].radius=5.5*0.0254;
        actor->rig.bodies[8].radius=5.5*0.0254;
        for(i=3;i<9;++i){
            rd_joint_config *jc=&actor->rig.bodies[i].joint;
            if(i==3||i==6){
                jc->twist_min=-65*d2r;jc->twist_max=65*d2r;
                jc->swing_y_negative=jc->swing_y_positive=85*d2r;
                jc->swing_z_negative=jc->swing_z_positive=95*d2r;
            }else if(i==4||i==7){
                jc->twist_min=-15*d2r;jc->twist_max=15*d2r;
                jc->swing_y_negative=jc->swing_y_positive=65*d2r;
                jc->swing_z_negative=jc->swing_z_positive=65*d2r;
            }else{
                jc->twist_min=-45*d2r;jc->twist_max=45*d2r;
                jc->swing_y_negative=jc->swing_y_positive=45*d2r;
                jc->swing_z_negative=jc->swing_z_positive=45*d2r;
            }
        }
    }
    for(i=0;i<rig->body_count;++i)for(j=0;j<3;++j){
        unsigned int axis;double radius=0;
        for(axis=0;axis<3;++axis)if(axis!=j){double d=initial[i].pose.position[axis]-initial[0].pose.position[axis];radius+=d*d;}
        actor->drive_inertia[0][j]+=rig->bodies[i].mass*(radius+
            rig->bodies[i].radius*rig->bodies[i].radius*.4+rig->bodies[i].shaft_length*rig->bodies[i].shaft_length/12);
    }
    actor->retained=rig->body_count==32?UINT32_MAX:(1u<<rig->body_count)-1;
    for(i=0;i<rig->body_count;++i){
        const rd_physics_body *b=actor->rig.bodies+i;
        dMassSetCapsuleTotal(masses+i,b->mass,3,b->radius,b->shaft_length);
    }
    if(rig->body_count>=6&&world->config.substeps<6){
        double max_I=0,floor_I;
        for(i=0;i<rig->body_count;++i){
            if((double)masses[i].I[0]>max_I)max_I=(double)masses[i].I[0];
            if((double)masses[i].I[5]>max_I)max_I=(double)masses[i].I[5];
            if((double)masses[i].I[10]>max_I)max_I=(double)masses[i].I[10];
        }
        floor_I=max_I/55.0;
        if(floor_I>0){
            for(i=0;i<rig->body_count;++i){
                if((double)masses[i].I[0]<floor_I)masses[i].I[0]=(dReal)floor_I;
                if((double)masses[i].I[5]<floor_I)masses[i].I[5]=(dReal)floor_I;
                if((double)masses[i].I[10]<floor_I)masses[i].I[10]=(dReal)floor_I;
            }
        }
    }
    for(i=0;i<rig->body_count;++i) {
        rd_physics_body *b=actor->rig.bodies+i;dQuaternion dq;
        if(i&&b->joint.relax_end>actor->active_until)actor->active_until=b->joint.relax_end;
        if(i) {
            unit(b->parent_joint_rotation,q); memcpy(b->parent_joint_rotation,q,sizeof q);
            unit(b->child_joint_rotation,q); memcpy(b->child_joint_rotation,q,sizeof q);
        }
        actor->bodies[i]=dBodyCreate(world->world);
        dBodySetData(actor->bodies[i],actor);
        actor->geoms[i]=dCreateCapsule(world->space,b->collider.radius?b->collider.radius:b->radius,
            b->collider.radius?b->collider.shaft_length:b->shaft_length);
        dGeomSetData(actor->geoms[i],(void *)(uintptr_t)(i+1));
        dBodySetMass(actor->bodies[i],masses+i); dGeomSetBody(actor->geoms[i],actor->bodies[i]);
        if(b->collider.radius){double rotation[4];unit(b->collider.rotation,rotation);
            dGeomSetOffsetPosition(actor->geoms[i],b->collider.position[0],b->collider.position[1],b->collider.position[2]);
            dGeomSetOffsetQuaternion(actor->geoms[i],rd_to_dquat(rotation,dq));}
        unit(initial[i].pose.rotation,q); dBodySetQuaternion(actor->bodies[i],rd_to_dquat(q,dq));
        dBodySetPosition(actor->bodies[i],initial[i].pose.position[0],initial[i].pose.position[1],initial[i].pose.position[2]);
        dBodySetLinearVel(actor->bodies[i],initial[i].linear_velocity[0],initial[i].linear_velocity[1],initial[i].linear_velocity[2]);
        dBodySetAngularVel(actor->bodies[i],initial[i].angular_velocity[0],initial[i].angular_velocity[1],initial[i].angular_velocity[2]);
        if(i) {
            double anchor[3],minimum=DBL_MAX;
            rotate(q,b->child_anchor,anchor);
            for(j=0;j<3;++j) anchor[j]+=initial[i].pose.position[j];
            actor->joints[i]=dJointCreateBall(world->world,0);
            dJointAttach(actor->joints[i],actor->bodies[b->parent],actor->bodies[i]);
            dJointSetBallAnchor(actor->joints[i],anchor[0],anchor[1],anchor[2]);
            if(rig->body_count>=6&&world->config.substeps<6){
                dJointSetBallParam(actor->joints[i],dParamERP,0.35);
                dJointSetBallParam(actor->joints[i],dParamCFM,world->config.substeps==1u?4e-6:1e-6);
            }
#ifdef RD_SPEED_PEAK_PROBE
            dJointSetFeedback(actor->joints[i],actor->ball_feedback+i);
#endif
            actor->stops[i]=dJointCreateAMotor(world->world,0);
            dJointAttach(actor->stops[i],actor->bodies[i],actor->bodies[b->parent]);
            dJointSetAMotorMode(actor->stops[i],dAMotorUser);
            dJointSetAMotorNumAxes(actor->stops[i],1);
            dJointDisable(actor->stops[i]);
#ifdef RD_SPEED_PEAK_PROBE
            dJointSetFeedback(actor->stops[i],actor->stop_feedback+i);
#endif
            for(j=0;j<3;++j) {
                double a=projected_inertia(masses+b->parent,b->parent_joint_rotation,b->parent_anchor,j);
                double c=projected_inertia(masses+i,b->child_joint_rotation,b->child_anchor,j);
                double effective=1/(1/a+1/c);
                if(!finite_value(effective) || effective<=0) { rd_physics_remove_actor(world,actor); return 0; }
                actor->drive_inertia[i][j]=effective;
                if(effective<minimum) minimum=effective;
            }
            if(rig->body_count>=6&&world->config.substeps<6){
                double dt=RD_STEP_SECONDS/(double)world->config.substeps;
                double max_omega=1.4/dt;
                double max_k=minimum*max_omega*max_omega;
                double ratio=b->limit_damping_ratio>1.2?1.2:b->limit_damping_ratio;
                if(b->joint.limit_stiffness>max_k)b->joint.limit_stiffness=max_k;
                b->joint.limit_damping=2*ratio*sqrt(b->joint.limit_stiffness*minimum);
                actor->stop_fmax[i]=0;
            }else{
                b->joint.limit_damping=2*b->limit_damping_ratio*sqrt(b->joint.limit_stiffness*minimum);
                actor->stop_fmax[i]=0;
            }
        }
    }
    if(rig->body_count>=6&&world->static_count){
        if(world->static_dirty||!world->static_nodes)rd_physics_prepare(world);
        unstraddle_actor_static_walls(world,actor,1,NULL,NULL,NULL);
    }
    for(i=0;i<rig->body_count;++i)if(actor->geoms[i])
        rd_copy_dvec3(actor->prev_pos[i],dGeomGetPosition(actor->geoms[i]));
    return actor;
}
uint32_t rd_physics_body_mask(const rd_physics_actor *actor)
{return actor?actor->retained:0;}
int rd_physics_set_rolling_friction(rd_physics_actor *actor,double value)
{
    if(!actor||!finite_value(value)||value<0||value>1)return 0;
    if(actor->rolling_friction!=value){actor->rolling_friction=value;wake_actor(actor);}
    return 1;
}
int rd_physics_keep_bodies(rd_physics_actor *actor,uint32_t retained)
{
    unsigned int i;uint32_t removed;
    if(!actor||!(retained&1u)||(retained&~actor->retained))return 0;
    for(i=1;i<actor->rig.body_count;++i)if((retained&(1u<<i))&&
        !(retained&(1u<<actor->rig.bodies[i].parent)))return 0;
    removed=actor->retained&~retained;if(!removed)return 1;
    if(isolated_torso(&actor->rig,retained)){
        /* Prepare both replacements before dropping the existing shapes. */
        dGeomID replacement[2]={NULL,NULL};rd_convex *shapes[2]={NULL,NULL};
#ifdef dIDESINGLE
        rd_convex_d dstore[2]={{NULL,NULL},{NULL,NULL}};
#endif
        for(i=0;i<2;++i){
            const rd_physics_body *b=actor->rig.bodies+i;
            double radius=b->collider.radius?b->collider.radius:b->radius;
            double shaft=b->collider.radius?b->collider.shaft_length:b->shaft_length;
            replacement[i]=create_torso_geom(actor->owner->space,radius,shaft,shapes+i
#ifdef dIDESINGLE
                ,dstore+i
#endif
                );
        }
        if(!replacement[0]||!replacement[1]){
            for(i=0;i<2;++i){if(replacement[i])dGeomDestroy(replacement[i]);free(shapes[i]);
#ifdef dIDESINGLE
                rd_free_convex_d(dstore+i);
#endif
            }
            return 0;
        }
        for(i=0;i<2;++i){
            const rd_physics_body *b=actor->rig.bodies+i;
            dGeomDestroy(actor->geoms[i]);
            actor->geoms[i]=replacement[i];actor->torso_shapes[i]=shapes[i];
#ifdef dIDESINGLE
            actor->torso_d[i]=dstore[i];
#endif
            dGeomSetData(replacement[i],(void *)(uintptr_t)(i+1));dGeomSetBody(replacement[i],actor->bodies[i]);
            if(b->collider.radius){
                double rotation[4];dQuaternion dq;unit(b->collider.rotation,rotation);
                dGeomSetOffsetPosition(replacement[i],b->collider.position[0],b->collider.position[1],b->collider.position[2]);
                dGeomSetOffsetQuaternion(replacement[i],rd_to_dquat(rotation,dq));
            }
        }
    }
    /* Destroy constraints before either attached body. Contact joints are
     * empty at the documented between-ticks boundary. */
    for(i=1;i<actor->rig.body_count;++i)if(removed&(1u<<i)){
        if(actor->joints[i])dJointDestroy(actor->joints[i]);
        if(actor->stops[i])dJointDestroy(actor->stops[i]);
        if(actor->muscles[i])dJointDestroy(actor->muscles[i]);actor->muscles[i]=NULL;
        actor->joints[i]=actor->stops[i]=NULL;
    }
    for(i=0;i<actor->rig.body_count;++i)if(removed&(1u<<i)){
        rd_copy_dvec3(actor->removed_poses[i].position,dBodyGetPosition(actor->bodies[i]));
        rd_copy_dquat(actor->removed_poses[i].rotation,dBodyGetQuaternion(actor->bodies[i]));
        dGeomDestroy(actor->geoms[i]);actor->geoms[i]=NULL;
        rigid_forget_body(actor->owner,actor->bodies[i]);dBodyDestroy(actor->bodies[i]);actor->bodies[i]=NULL;
        actor->stats[i].current_speed=actor->stats[i].current_angular_speed=actor->stats[i].current_limit_error=0;
    }
    actor->retained=retained;
    update_active_until(actor);
    wake_actor(actor);return 1;
}
rd_physics_actor *rd_physics_add_actor(rd_physics_world *world,const rd_physics_rig *rig,
    const rd_physics_initial *initial,const rd_physics_track *track)
{return rd_physics_add_actor_at_age(world,rig,initial,track,0);}

int rd_physics_trace_bodies(rd_physics_world *world,const double *start,const double *end,rd_physics_ray_hit *out)
{return rd_physics_trace_bodies_filtered(world,start,end,NULL,NULL,out);}
int rd_physics_trace_bodies_filtered(rd_physics_world *world,const double *start,const double *end,
    int (*accept)(const rd_physics_actor *,void *),void *context,rd_physics_ray_hit *out)
{
    dGeomID ray;double direction[3],span,best;unsigned int i,j;int found=0;
    if(out)memset(out,0,sizeof *out);
    if(!world||!out||!start||!end||!valid_vector(start)||!valid_vector(end))return 0;
    for(i=0;i<3;++i)direction[i]=end[i]-start[i];span=length(direction);
    if(!finite_value(span)||span<=1e-9)return 0;
    for(i=0;i<3;++i)direction[i]/=span;
    ray=dCreateRay(0,span);if(!ray)return 0;
    dGeomRaySet(ray,start[0],start[1],start[2],direction[0],direction[1],direction[2]);
    dGeomRaySetClosestHit(ray,1);best=span;
    for(i=0;i<RD_PHYSICS_MAX_ACTORS;++i)if(world->actors[i]){
        rd_physics_actor *actor=world->actors[i];
        if(actor->frozen)continue;
        if(accept&&!accept(actor,context))continue;
        for(j=0;j<actor->rig.body_count;++j){
            dContactGeom contact;
            if(!actor->geoms[j])continue;
            if(dCollide(ray,actor->geoms[j],1,&contact,sizeof contact)&&contact.depth<=best&&contact.depth>=0){
                out->actor=actor;out->body=j;best=out->distance=contact.depth;
                rd_copy_dvec3(out->point,contact.pos);found=1;
            }
        }
    }
    dGeomDestroy(ray);return found;
}
int rd_physics_nearest_body(const rd_physics_actor *actor,const double *point,unsigned int *body,double *clamped)
{
    unsigned int i,j;double best=DBL_MAX;
    if(!actor||!point||!body||!clamped||!valid_vector(point))return 0;
    for(i=0;i<actor->rig.body_count;++i){
        double axis[3],z=0,base[3],delta[3],distance;const double local_axis[3]={0,0,1};
        const dReal *origin;double half=actor->rig.bodies[i].shaft_length*.5;
        if(!actor->bodies[i])continue;
        if(actor->rig.bodies[i].collider.radius){dQuaternion rotation;double qb[4];
            origin=dGeomGetPosition(actor->geoms[i]);dGeomGetQuaternion(actor->geoms[i],rotation);rotate(rd_dquat(rotation,qb),local_axis,axis);
            half=actor->rig.bodies[i].collider.shaft_length*.5;
        }else{double qb[4];origin=dBodyGetPosition(actor->bodies[i]);rotate(rd_dquat(dBodyGetQuaternion(actor->bodies[i]),qb),local_axis,axis);}
        for(j=0;j<3;++j)z+=(point[j]-origin[j])*axis[j];
        if(z>half)z=half;else if(z<-half)z=-half;
        for(j=0;j<3;++j){base[j]=origin[j]+z*axis[j];delta[j]=point[j]-base[j];}
        distance=length(delta);if(!finite_value(distance))return 0;
        {double radius=actor->rig.bodies[i].collider.radius?actor->rig.bodies[i].collider.radius:actor->rig.bodies[i].radius;
        if(distance-radius<best){
            double f=distance>radius?radius/distance:1;
            best=distance-radius;*body=i;
            for(j=0;j<3;++j)clamped[j]=base[j]+f*delta[j];
        }}
    }
    return best<DBL_MAX;
}
int rd_physics_add_velocity(rd_physics_actor *actor,const double *delta)
{
    unsigned int i,j;double values[RD_SKIN_MAX_BODIES][3];
    if(!actor||actor->frozen||!delta||!valid_vector(delta))return 0;
    if(actor->carrier_valid)for(j=0;j<2;++j)
        if(!finite_value(actor->carrier_velocity[j]+delta[j]))return 0;
    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]){
        for(j=0;j<3;++j)values[i][j]=dBodyGetLinearVel(actor->bodies[i])[j]+delta[j];
        if(!valid_vector(values[i]))return 0;
    }
    if(length(delta)==0)return 1;
    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i])
        dBodySetLinearVel(actor->bodies[i],values[i][0],values[i][1],values[i][2]);
    if(actor->carrier_valid)for(j=0;j<2;++j)actor->carrier_velocity[j]+=delta[j];
    wake_actor(actor);return 1;
}
int rd_physics_uniform_impulse(rd_physics_actor *actor,const double *impulse)
{
    double total=0,delta[3];unsigned int i;
    if(!actor||actor->frozen||!impulse||!valid_vector(impulse))return 0;
    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i])total+=actor->rig.bodies[i].mass;
    if(!finite_value(total)||total<=0)return 0;
    for(i=0;i<3;++i)delta[i]=impulse[i]/total;
    return rd_physics_add_velocity(actor,delta);
}
int rd_physics_impulse(rd_physics_actor *actor,unsigned int body,const double *point,const double *impulse,int preserve_linear)
{
    dMass mass;dVector3 local_moment,delta_angular;double lever[3],moment[3],angular[3],linear[RD_SKIN_MAX_BODIES][3],total=0;
    unsigned int i,j;dBodyID target;
    if(!actor||actor->frozen||body>=actor->rig.body_count||!actor->bodies[body]||!point||!impulse||!valid_vector(point)||!valid_vector(impulse)||
       !finite_value(length(impulse))||(preserve_linear!=0&&preserve_linear!=1))return 0;
    if(length(impulse)==0)return 1;
    target=actor->bodies[body];dBodyGetMass(target,&mass);
    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i])total+=actor->rig.bodies[i].mass;
    if(actor->carrier_valid&&!preserve_linear)for(j=0;j<2;++j)
        if(!finite_value(actor->carrier_velocity[j]+impulse[j]/total))return 0;
    for(i=0;i<3;++i)lever[i]=point[i]-dBodyGetPosition(target)[i];
    moment[0]=lever[1]*impulse[2]-lever[2]*impulse[1];
    moment[1]=lever[2]*impulse[0]-lever[0]*impulse[2];
    moment[2]=lever[0]*impulse[1]-lever[1]*impulse[0];
    /* For localized momentum-preserving limb strikes, include the instantaneous
     * hinge-reaction whip torque about the parent ball joint pivot so center-of-limb
     * headshots/legshots snap anatomically (head backward, shin forward) at t=0. */
    if(preserve_linear&&body>0){
        const rd_physics_body *b=actor->rig.bodies+body;
        double qb[4],child_off[3],r_piv[3],piv_m[3];
        rotate(rd_dquat(dBodyGetQuaternion(target),qb),b->child_anchor,child_off);
        for(i=0;i<3;++i)r_piv[i]=lever[i]-child_off[i];
        if(length(r_piv)<0.02)for(i=0;i<3;++i)r_piv[i]=-child_off[i];
        piv_m[0]=r_piv[1]*impulse[2]-r_piv[2]*impulse[1];
        piv_m[1]=r_piv[2]*impulse[0]-r_piv[0]*impulse[2];
        piv_m[2]=r_piv[0]*impulse[1]-r_piv[1]*impulse[0];
        for(i=0;i<3;++i)moment[i]+=0.55*piv_m[i];
    }
    dBodyVectorFromWorld(target,moment[0],moment[1],moment[2],local_moment);
    /* Bodies use the centered capsule mass tensor from dMassSetCapsuleTotal. */
    for(i=0;i<3;++i){if(!(mass.I[5*i]>0))return 0;local_moment[i]/=mass.I[5*i];}
    dBodyVectorToWorld(target,local_moment[0],local_moment[1],local_moment[2],delta_angular);
    if(preserve_linear&&body>0){
        double dw_mag=length(delta_angular);
        int major_limb=(body==1u||body==2u||
            (actor->rig.body_count>=12u&&(body==9u||body==10u||body==12u||body==13u)));
        if(dw_mag>8.5){
            double s=8.5/dw_mag;
            for(i=0;i<3;++i)delta_angular[i]*=s;
            dw_mag=8.5;
        }
        if(major_limb&&dw_mag>1.0){
            actor->flinch_body=body;
            actor->flinch_until=actor->age+0.10;
        }
    }
    for(i=0;i<3;++i)angular[i]=dBodyGetAngularVel(target)[i]+delta_angular[i];
    if(!valid_vector(angular))return 0;
    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]){
        for(j=0;j<3;++j)linear[i][j]=dBodyGetLinearVel(actor->bodies[i])[j]-(preserve_linear?impulse[j]/total:0)+
            (i==body?impulse[j]/mass.mass:0);
        if(!valid_vector(linear[i]))return 0;
    }
    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i])dBodySetLinearVel(actor->bodies[i],linear[i][0],linear[i][1],linear[i][2]);
    if(actor->carrier_valid&&!preserve_linear)for(j=0;j<2;++j)actor->carrier_velocity[j]+=impulse[j]/total;
    dBodySetAngularVel(target,angular[0],angular[1],angular[2]);wake_actor(actor);dBodyEnable(target);return 1;
}
int rd_physics_body_motion(const rd_physics_actor *actor,unsigned int body,double *linear,double *angular)
{
    if(!actor||body>=actor->rig.body_count||!actor->bodies[body]||!linear||!angular)return 0;
    rd_copy_dvec3(linear,dBodyGetLinearVel(actor->bodies[body]));
    rd_copy_dvec3(angular,dBodyGetAngularVel(actor->bodies[body]));return 1;
}

static void rotation_error(const double *from,const double *to,double *out);

/* Phase 3 A/B 1 Candidate 1-A:
 * 1. Exact angular-momentum-conserving implicit pair joint damping (0 LCP rows,
 *    100% scale-invariant, zero air free-fall gravity distortion).
 * 2. Velocity-capped unilateral hard-stop AMotor with 1-substep speculative
 *    pre-stop and scale-invariant CFM; disabled (0 LCP rows) inside legal cone. */
static int apply_control(rd_physics_actor *actor,unsigned int index,const double *frame,
    const double *relative,const double *rel_vel,const rd_joint_result *control,double dt)
{
    const rd_joint_config *c=&actor->rig.bodies[index].joint;
    dBodyID child=actor->bodies[index],parent=actor->bodies[actor->rig.bodies[index].parent];
    dJointID stop=actor->stops[index];
    double err_axis[3]={1,0,0},world_axis[3],torque[3];
    double n=control->limit_error_radians;
    int active_mode=0; /* 0=deadzone, 1=violated, 2=speculative pre-stop */
    unsigned int j;
#ifdef RD_SPEED_PEAK_PROBE
    memset(actor->stop_feedback+index,0,sizeof(dJointFeedback));
#endif
    if(n>1e-4){
        for(j=0;j<3;++j)err_axis[j]=control->limit_error[j]/n;
        active_mode=1;
    }else if(relative&&rel_vel){
        double w_mag=length(rel_vel);
        double theta=w_mag*dt;
        if(theta>0.012){
            double dq[4],q_pred[4],pred_err[3],n_pred=0.0;
            double half=0.5*theta,sh=sin(half)/w_mag;
            dq[0]=cos(half);
            for(j=0;j<3;++j)dq[j+1]=rel_vel[j]*sh;
            multiply(dq,relative,q_pred);
            if(rd_joint_limit_error_fast(c,q_pred,pred_err,&n_pred)&&n_pred>0.012){
                for(j=0;j<3;++j)err_axis[j]=pred_err[j]/n_pred;
                active_mode=2;
            }
        }
    }
    if(active_mode==0){
        if(dJointIsEnabled(stop))dJointDisable(stop);
    }else{
        double min_I=actor->drive_inertia[index][0],stop_cfm;
        if(actor->drive_inertia[index][1]<min_I)min_I=actor->drive_inertia[index][1];
        if(actor->drive_inertia[index][2]<min_I)min_I=actor->drive_inertia[index][2];
        if(min_I<1e-6)min_I=1e-6;
        /* Dimensionless compliance alpha=0.006 scaled by dt/I_eff -> crisp stops, scale-invariant across +-0.5! */
        stop_cfm=0.006*dt/min_I;
        rotate(frame,err_axis,world_axis);
        if(!finite_value(stop_cfm)||!valid_vector(world_axis))return 0;
        dJointEnable(stop);
        dJointSetAMotorNumAxes(stop,1);
        dJointSetAMotorAxis(stop,0,0,world_axis[0],world_axis[1],world_axis[2]);
        dJointSetAMotorParam(stop,dParamFMax,0.0);
        dJointSetAMotorParam(stop,dParamLoStop,0.0);
        dJointSetAMotorParam(stop,dParamHiStop,dInfinity);
        dJointSetAMotorParam(stop,dParamBounce,0.0);
        dJointSetAMotorParam(stop,dParamStopCFM,stop_cfm);
        if(active_mode==1){
            /* Cap ERP recovery speed to <=8 rad/s so large initial/impact breaches
             * never fire elastic ricochet cannons, and apply a tiny 0.29-deg (0.005 rad)
             * angular surface layer to ERP while keeping the unilateral LoStop=0 block
             * active from 0.005 deg -> crisp limits with zero resting chatter. */
            double stop_erp=0.28;
            double erp_n=n>0.005?(n-0.005):0.0;
            double max_n=(8.0*dt)/stop_erp;
            double eff_n=erp_n>max_n?max_n:erp_n;
            dJointSetAMotorParam(stop,dParamStopERP,stop_erp);
            dJointSetAMotorAngle(stop,0,-eff_n);
        }else{
            dJointSetAMotorParam(stop,dParamStopERP,0.0);
            dJointSetAMotorAngle(stop,0,0.0);
        }
    }
    /* Disabled islands are still configured for contact wake-up, but must not
     * accumulate external torques on steps where ODE does not integrate them. */
    if(!dBodyIsEnabled(child) && !dBodyIsEnabled(parent)) return 1;
    /* Light implicit pair joint viscosity (0 LCP rows, conserves pair angular momentum):
     * loose natural swing inside the legal cone for free ragdolls, crisp stop damping at
     * the boundary without dragging active death-animation muscles. */
    if(actor->rig.body_count>=6&&(active_mode==1||!actor->muscles[index])){
        double c_joint=(active_mode==1)?10.0:2.5;
        double decay=1.0-exp(-c_joint*dt);
        dMass mc,mp;
        double ic,ip,wc_r,wp_r,wc[3],wp[3],dw[3];
        dBodyGetMass(child,&mc);dBodyGetMass(parent,&mp);
        ic=((double)mc.I[0]+(double)mc.I[5]+(double)mc.I[10])/3.0;
        ip=((double)mp.I[0]+(double)mp.I[5]+(double)mp.I[10])/3.0;
        if(ic>0&&ip>0){
            wc_r=ip/(ic+ip);wp_r=ic/(ic+ip);
            rd_copy_dvec3(wc,dBodyGetAngularVel(child));
            rd_copy_dvec3(wp,dBodyGetAngularVel(parent));
            for(j=0;j<3;++j)dw[j]=wc[j]-wp[j];
            for(j=0;j<3;++j){
                wc[j]-=decay*wc_r*dw[j];
                wp[j]+=decay*wp_r*dw[j];
            }
            if(valid_vector(wc)&&valid_vector(wp)){
                dBodySetAngularVel(child,wc[0],wc[1],wc[2]);
                dBodySetAngularVel(parent,wp[0],wp[1],wp[2]);
            }
        }
    }
    rotate(frame,control->motor_torque,torque);
    if(!valid_vector(torque))return 0;
    dBodyAddTorque(child,torque[0],torque[1],torque[2]);
    dBodyAddTorque(parent,-torque[0],-torque[1],-torque[2]);
    return 1;
}

/* Quaternion logarithm in the frame shared by the two inputs. */
static void rotation_error(const double *from,const double *to,double *out)
{
    double inv[4],q[4],n,scale;unsigned int i;inverse(from,inv);multiply(to,inv,q);unit(q,q);
    if(q[0]<0)for(i=0;i<4;++i)q[i]=-q[i];n=length(q+1);
    scale=n>1e-12?2*atan2(n,q[0])/n:2;for(i=0;i<3;++i)out[i]=q[i+1]*scale;
}
/* Several joints can use the same parent's authored rotation in a substep. */
static const double *reference_rotation(rd_physics_actor *a,unsigned int i)
{
    const uint32_t bit=UINT32_C(1)<<i;
    double *q=a->reference_rotation[i];
    if(!(a->reference_rotation_valid&bit)){
        const double *first=a->reference[0][i].rotation,*last=a->reference[1][i].rotation;
        double sign=0;unsigned int j;
        for(j=0;j<4;++j)sign+=first[j]*last[j];
        for(j=0;j<4;++j)q[j]=(1-a->reference_fraction)*first[j]+a->reference_fraction*(sign<0?-last[j]:last[j]);
        unit(q,q);
        a->reference_rotation_valid|=bit;
    }
    return q;
}
static void reference_joint(rd_physics_actor *a,unsigned int i,unsigned int endpoint,double *q)
{
    const rd_physics_body *b=a->rig.bodies+i;
    const double *parent,*child;
    double p[4],c[4],inv[4];
    if(endpoint<2){
        parent=a->reference[endpoint][b->parent].rotation;
        child=a->reference[endpoint][i].rotation;
    }else{
        parent=reference_rotation(a,(unsigned int)b->parent);
        child=reference_rotation(a,i);
    }
    multiply(parent,b->parent_joint_rotation,p);multiply(child,b->child_joint_rotation,c);
    inverse(p,inv);multiply(inv,c,q);
}
/* The target pose changes at each substep. Its endpoint angular delta is
 * shared by all substeps until the next authored reference is published. */
static const double *reference_angular_delta(rd_physics_actor *a,unsigned int i)
{
    const uint32_t bit=UINT32_C(1)<<i;
    double *delta=a->reference_angular_delta[i];
    if(!(a->reference_angular_valid&bit)){
        if(i){
            double first[4],last[4];
            reference_joint(a,i,0,first);
            reference_joint(a,i,1,last);
            rotation_error(first,last,delta);
        }else{
            rotation_error(a->reference[0][0].rotation,a->reference[1][0].rotation,delta);
        }
        a->reference_angular_valid|=bit;
    }
    return delta;
}
static double animation_envelope(const rd_physics_actor *a,double age)
{
    const rd_physics_tuning *t=&a->tuning;double u;
    if(!t->animation_fade)return age<a->track.frames*a->track.seconds_per_frame?1:0;
    if(!t->animation_window)return 1;
    if(age<t->fade_start)return 1;
    if(!t->fade_duration)return 0;
    u=(age-t->fade_start)/t->fade_duration;if(u>1)u=1;
    return 1-u*u*(3-2*u);
}
static double tracking_strength(const rd_physics_actor *a)
{
    double strength=a->tuning.animation;
    if(!a->tuning.animation_absolute)strength*=a->rig.bodies[1].joint.animation_influence;
    if(!a->tuning.animation_fade||a->tuning.animation_window){
        strength*=animation_envelope(a,a->age);
    }else{
        const rd_joint_config *c=&a->rig.bodies[1].joint;
        double u=(a->age-c->relax_start*a->tuning.animation_time)/
            ((c->relax_end-c->relax_start)*a->tuning.animation_time);
        if(u<0)u=0;if(u>1)u=1;strength*=1-u*u*(3-2*u);
    }return strength;
}
static int tracking_motor(rd_physics_world *w,rd_physics_actor *a,unsigned int i,
    const double *frame,const double *relative,double dt)
{
    double omega=50.26548245743669; /* 8 Hz, implicitly solved. */
    double target[4],error[3],axis[3],total=0,strength=tracking_strength(a);
    const double *velocity;
#if defined(RD_TRACKING_DIAGNOSTICS) || defined(RD_PUNK_DEATH4_PROJECTED_DRIVE)
    double projected_delta[3];
#endif
    unsigned int j,region=i==0||i==1?1:i==2?2:i<=5?3:i<=8?4:i<=11?5:6;
    const rd_physics_body *b=a->rig.bodies+i;double cap,eff_bal=1.0;
#ifdef KP_RAGDOLL_MOTION_CANDIDATE
    /* Candidate profile: the measured 32-Hz angular controller. Root linear
     * tracking is unchanged. Diagnostic selectors cannot override this path. */
    omega*=4;
#elif defined(RD_TRACKING_DIAGNOSTICS)
    if(i)omega*=diagnostic_tracking_frequency;
    else omega*=diagnostic_root_frequency;
#endif
#ifdef RD_PUNK_DEATH4_PROJECTED_DRIVE
    if(a->tuning.punk_death4_drive)omega*=4;
#endif
#ifdef RD_TRACKING_DIAGNOSTICS
    if(!i)diagnostic_root_omega_applied=omega;
#endif
    if(!a->muscles[i]){
        a->muscles[i]=dJointCreateAMotor(w->world,0);
        if(!a->muscles[i])return -1;
        dJointAttach(a->muscles[i],a->bodies[i],i?a->bodies[b->parent]:NULL);
        dJointSetAMotorMode(a->muscles[i],dAMotorUser);dJointSetAMotorNumAxes(a->muscles[i],3);
        dJointSetFeedback(a->muscles[i],a->muscle_feedback+i);
    }
    if(i){
        reference_joint(a,i,2,target);
#if defined(RD_TRACKING_DIAGNOSTICS) || defined(RD_PUNK_DEATH4_PROJECTED_DRIVE)
#ifdef RD_PUNK_DEATH4_PROJECTED_DRIVE
        if(a->tuning.punk_death4_drive){
#else
        if(diagnostic_project_reference){
#endif
            double first[4],last[4];
            reference_joint(a,i,0,first);
            reference_joint(a,i,1,last);
            if(!rd_joint_project_target(&b->joint,target,target)||
               !rd_joint_project_target(&b->joint,first,first)||
               !rd_joint_project_target(&b->joint,last,last))return 0;
            rotation_error(first,last,projected_delta);
            velocity=projected_delta;
        }else
#endif
            velocity=reference_angular_delta(a,i);
        rotation_error(relative,target,error);
        cap=b->joint.total_effort*a->tuning.effort*strength;
        if(a->flinch_body==i&&a->age<a->flinch_until){
            double rem=a->flinch_until-a->age;
            double flinch_scale=rem>0.05?0.35:0.35+0.65*(1.0-rem/0.05);
            cap*=flinch_scale;
        }
    }else{
        double qb[4],tilt_err,launch_scale=1.0;
        const double *qref=reference_rotation(a,0);
        double up_l[3]={0.0,0.0,1.0},ub[3],uref[3],udot;
        rd_copy_dquat(qb,dBodyGetQuaternion(a->bodies[0]));
        rotation_error(qb,qref,error);
        velocity=reference_angular_delta(a,0);
        for(j=0;j<a->rig.body_count;++j)if(a->bodies[j])total+=a->rig.bodies[j].mass;
        cap=total*length(w->config.gravity)*.5*a->tuning.effort*strength;
        /* Monotonic up-vector root-balance collapse: measure the worst vertical tilt
         * of both pelvis (body 0) and chest (body 1) relative to the authored pose
         * (ignoring pure yaw spin from shoulder hits!) and yield world-space righting
         * permanently once knocked down past 46..74 deg so fallen corpses never flip
         * back upright while staggering/recoiling deaths stay strong and crisp. */
        rotate(qb,up_l,ub);
        rotate(qref,up_l,uref);
        udot=dot(ub,uref);
        if(udot>1.0)udot=1.0;
        if(udot<-1.0)udot=-1.0;
        tilt_err=acos(udot);
        if(a->rig.body_count>=2u&&a->bodies[1]){
            double qc[4],uc[3],ucref[3],cdot,ctilt;
            const double *qcref=reference_rotation(a,1);
            rd_copy_dquat(qc,dBodyGetQuaternion(a->bodies[1]));
            rotate(qc,up_l,uc);
            rotate(qcref,up_l,ucref);
            cdot=dot(uc,ucref);
            if(cdot>1.0)cdot=1.0;
            if(cdot<-1.0)cdot=-1.0;
            ctilt=acos(cdot);
            if(ctilt>tilt_err)tilt_err=ctilt;
        }
        if(tilt_err>0.8028514559173915){
            double u=(tilt_err-0.8028514559173915)/(1.2915436464758039-0.8028514559173915);
            double target_bal;
            if(u>1.0)u=1.0;
            target_bal=1.0-u*u*(3.0-2.0*u);
            if(target_bal<1e-4)target_bal=0.0;
            if(target_bal<a->root_balance)a->root_balance=target_bal;
        }
        /* High-speed free-horizontal blasts (> 433 u/s = 11.0 m/s) soften world-space
         * upright stiffness so point-blank shotgun/rocket blasts pitch and tumble naturally,
         * while pistol, Tommygun, and HMG kills (200..400 u/s) keep full animation weight. */
        if(a->free_horizontal){
            double v0[3],vh;
            rd_copy_dvec3(v0,dBodyGetLinearVel(a->bodies[0]));
            vh=hypot(v0[0],v0[1]);
            if(vh>11.0){
                double lu=(vh-11.0)/(17.5-11.0);
                if(lu>1.0)lu=1.0;
                launch_scale=1.0-0.70*lu;
            }
        }
        eff_bal=a->root_balance*launch_scale;
        if(eff_bal<1e-4)eff_bal=0.0;
        cap*=eff_bal;
    }
    if(!finite_value(cap))return 0;
    a->muscle_cap[i]=cap;memset(a->muscle_feedback+i,0,sizeof(dJointFeedback));
    for(j=0;j<3;++j){
        double inertia=a->drive_inertia[i][j];
        double k=inertia*omega*omega*a->tuning.tension[0]*a->tuning.tension[region];
        double d=2*inertia*omega*a->tuning.damping,denominator;
        double maximum=1,limit=cap/sqrt(3.0);
        int group=(int)j*dParamGroup;double local_axis[3]={0,0,0};local_axis[j]=1;
        if(!i){k*=eff_bal;d*=eff_bal;}
        denominator=d+dt*k;
        if(i){unsigned int axis_index;maximum=0;
            for(axis_index=0;axis_index<3;++axis_index)if(b->joint.motor_effort[axis_index]>maximum)maximum=b->joint.motor_effort[axis_index];
            limit*=maximum>0?b->joint.motor_effort[j]/maximum:0;}
        if(i)rotate(frame,local_axis,axis);else memcpy(axis,local_axis,sizeof axis);
        if(!finite_value(denominator)||!finite_value(limit)||!valid_vector(axis))return 0;
        dJointSetAMotorAxis(a->muscles[i],(int)j,0,axis[0],axis[1],axis[2]);
        dJointSetAMotorParam(a->muscles[i],group+dParamFMax,denominator>0?limit:0);
        if(denominator>0&&strength>0){
            double speed=velocity[j]/RD_STEP_SECONDS;
            double target_speed=speed+(k*error[j]+(i?b->joint.limit_damping*speed:0))/denominator;
            double cfm=1/(strength*denominator);
            if(!finite_value(target_speed)||!finite_value(cfm))return 0;
            dJointSetAMotorParam(a->muscles[i],group+dParamVel,target_speed);
            dJointSetAMotorParam(a->muscles[i],group+dParamCFM,cfm);
        }
#ifdef RD_TRACKING_DIAGNOSTICS
        memcpy(a->muscle_axes[i][j],axis,sizeof axis);
        a->stats[i].tracking_speed[j]=dJointGetAMotorParam(a->muscles[i],group+dParamVel);
        a->stats[i].tracking_limit[j]=dJointGetAMotorParam(a->muscles[i],group+dParamFMax);
#endif
    }
    if(!i){
        double linear_cap=total*length(w->config.gravity)*.5*a->tuning.effort*strength;
        dMass mass;dBodyGetMass(a->bodies[0],&mass);
        if(!a->root_linear){a->root_linear=dJointCreateLMotor(w->world,0);
            if(!a->root_linear)return -1;
            dJointAttach(a->root_linear,a->bodies[0],NULL);dJointSetLMotorNumAxes(a->root_linear,3);
#ifdef RD_TRACKING_DIAGNOSTICS
            dJointSetFeedback(a->root_linear,&a->root_feedback);
#endif
        }
        if(a->carrier_valid)dJointSetFeedback(a->root_linear,&a->root_feedback);
#ifdef RD_TRACKING_DIAGNOSTICS
        if(a->supported)++a->stats[0].root_supported_substeps;
#endif
        for(j=0;j<3;++j){
            double k=mass.mass*1600*a->tuning.tension[0]*a->tuning.tension[1];
            double d=mass.mass*80*a->tuning.damping,denominator=d+dt*k;
            /* Follow this tick's authored displacement from the body's
             * physical position. An impact/contact can displace the corpse
             * from the old SDK box; that world offset must not become a
             * spring pulling the whole corpse back during the final frames. */
            double ref_delta=(a->carrier_valid&&a->carrier_pure&&j<2)?0.0:
                (a->reference[1][0].position[j]-a->reference[0][0].position[j]);
            double p=a->root_step_origin[j]+a->reference_fraction*ref_delta;
            double speed=ref_delta/RD_STEP_SECONDS;
            double basis[3]={0,0,0};int group=(int)j*dParamGroup;
            int axis_free;
            double g_eff=a->gravity_last>0.0?a->gravity_last:0.0;
            double limit,ff_scale=1.0;
            basis[j]=1;
            if(a->carrier_valid&&j<2){p+=a->carrier_offset[j];speed+=a->carrier_velocity[j];}
            dJointSetLMotorAxis(a->root_linear,(int)j,0,basis[0],basis[1],basis[2]);
            /* For free-horizontal (MP/combat) deaths, vertical posture support is
             * strictly ground-aware and weight-capped: zero hover in mid-air (rooftops/ledges),
             * zero interference with upward death hops, and any normal force relieved by
             * the vertical posture motor is restored as pure dissipative Coulomb floor
             * braking across the rig so sliding stops honestly with zero air-hockey glide. */
            if(j==2&&a->free_horizontal){
                int ground_supported=(a->supported||a->support_grace>0u)?1:0;
                double v0[3],raw_limit=linear_cap*8/sqrt(3.0);
                double z_cap=0.62*total*fabs(w->config.gravity[2])*g_eff*eff_bal;
                rd_copy_dvec3(v0,dBodyGetLinearVel(a->bodies[0]));
                if(z_cap>raw_limit)z_cap=raw_limit;
                axis_free=(a->free_vertical||!ground_supported||eff_bal<0.05||g_eff<=0.0||v0[2]>speed+0.15)?1:0;
                limit=denominator>0&&!axis_free?z_cap:0;
                ff_scale=0.56*g_eff;
                if(!axis_free&&limit>0.0&&w->config.friction>0.0&&total>0.0){
                    double vh=hypot(v0[0],v0[1]);
                    if(vh>1e-3){
                        double a_fric=w->config.friction*(0.52*fabs(w->config.gravity[2])*g_eff*eff_bal);
                        double max_a=vh/dt;
                        double ux=v0[0]/vh,uy=v0[1]/vh;
                        unsigned int bi;
                        if(a_fric>max_a)a_fric=max_a;
                        for(bi=0;bi<a->rig.body_count;++bi)if(a->bodies[bi]&&dBodyIsEnabled(a->bodies[bi])){
                            double bm=a->rig.bodies[bi].mass;
                            dBodyAddForce(a->bodies[bi],-bm*a_fric*ux,-bm*a_fric*uy,0.0);
                        }
                    }
                }
            }else{
                axis_free=(j==2)?a->free_vertical:a->free_horizontal;
                limit=denominator>0&&!axis_free?linear_cap*8/sqrt(3.0):0;
                ff_scale=g_eff;
            }
            if(!finite_value(denominator)||!finite_value(limit))return 0;
            dJointSetLMotorParam(a->root_linear,group+dParamFMax,limit);
            if(denominator>0&&strength>0){
                double cfm=1/(strength*denominator);
                if(j==2&&!axis_free)speed-=ff_scale*total*w->config.gravity[j]/(strength*denominator);
                speed+=k*(p-dBodyGetPosition(a->bodies[0])[j])/denominator;
                if(!finite_value(speed)||!finite_value(cfm))return 0;
                dJointSetLMotorParam(a->root_linear,group+dParamVel,speed);
                dJointSetLMotorParam(a->root_linear,group+dParamCFM,cfm);
            }
#ifdef RD_TRACKING_DIAGNOSTICS
            if(j==2){
                a->stats[0].root_vertical_speed=dJointGetLMotorParam(a->root_linear,group+dParamVel);
                a->stats[0].root_vertical_force_limit=dJointGetLMotorParam(a->root_linear,group+dParamFMax);
                if(a->stats[0].root_vertical_force_limit>0)++a->stats[0].root_vertical_drive_substeps;
            }
#endif
        }
    }
    return 1;
}
/* Negative results denote shared ODE allocation failures. */
static int drive_actor(rd_physics_world *world,rd_physics_actor *actor,double dt)
{
    unsigned int i,j;
    const int tracking_cfg=actor->tuning.animation_tracking&&actor->reference_valid;
    const double tracking_s=tracking_cfg?tracking_strength(actor):0;
    const int tracking=tracking_cfg&&(!finite_value(tracking_s)||tracking_s>0);
    const int passive_only=!tracking&&(actor->age>=actor->active_until||actor->tuning.animation==0.0||actor->tuning.effort==0.0);
    if(!tracking){
        for(i=0;i<actor->rig.body_count;++i)if(actor->muscles[i]){
            dJointDestroy(actor->muscles[i]);actor->muscles[i]=NULL;actor->muscle_cap[i]=0;
        }
        if(actor->root_linear){dJointDestroy(actor->root_linear);actor->root_linear=NULL;}
    }
    if(passive_only||actor->age>=actor->active_until){
        for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]&&dBodyIsEnabled(actor->bodies[i]))break;
        if(i==actor->rig.body_count)return 1;
    }
    for(i=1;i<actor->rig.body_count;++i) {
        const rd_physics_body *b=actor->rig.bodies+i;
        dBodyID parent=actor->bodies[b->parent],child=actor->bodies[i];
        double parent_frame[4],child_frame[4],parent_inverse[4],relative[4],target[4];
        double difference[3],velocity[3];
        rd_joint_result result={0};
        int stop_status=-1;
        if(!child)continue;
        if(passive_only&&!dBodyIsEnabled(child)&&!dBodyIsEnabled(parent))continue;
        {
            double qp[4],qc[4];
            multiply(rd_dquat(dBodyGetQuaternion(parent),qp),b->parent_joint_rotation,parent_frame);
            multiply(rd_dquat(dBodyGetQuaternion(child),qc),b->child_joint_rotation,child_frame);
        }
        inverse(parent_frame,parent_inverse); multiply(parent_inverse,child_frame,relative);
        for(j=0;j<3;++j) difference[j]=dBodyGetAngularVel(child)[j]-dBodyGetAngularVel(parent)[j];
        rotate(parent_inverse,difference,velocity);
        if(passive_only){
            /* Free ragdoll fast path: skip target_at SLERP and PD motor setup completely,
             * early-out inside legal cone, and keep drive_strength=0 so sleeping islands stay asleep! */
            for(j=0;j<3;++j)if(!finite_value(velocity[j])||fabs(velocity[j])>1e4)return 0;
            if(!rd_joint_limit_error_fast(&b->joint,relative,result.limit_error,&result.limit_error_radians))return 0;
            result.drive_strength=0.0;
        }else{
            rd_joint_config effective=b->joint;
            unsigned int region=i==1?1:i==2?2:i<=5?3:i<=8?4:i<=11?5:6;
            effective.animation_influence=actor->tuning.animation_absolute?actor->tuning.animation:
                effective.animation_influence*actor->tuning.animation;
            effective.relax_start*=actor->tuning.animation_time;effective.relax_end*=actor->tuning.animation_time;
            if(!actor->tuning.animation_fade||actor->tuning.animation_window){
                effective.animation_influence*=animation_envelope(actor,actor->age+(actor->tuning.animation_window?0:dt*.5));
                effective.relaxed_tension=1;
            }
            effective.total_effort*=actor->tuning.effort;
            for(j=0;j<3;++j){
                effective.stiffness[j]*=actor->tuning.tension[0]*actor->tuning.tension[region];
                effective.damping[j]*=actor->tuning.damping;effective.motor_effort[j]*=actor->tuning.effort;
            }
            if(tracking)stop_status=rd_joint_tracked_stop(&effective,relative,velocity,actor->age,&result);
            if(!stop_status)return 0;
            if(stop_status<0){
                double ratio;
                target_at(actor,i,target);
                if(!rd_joint_drive(&effective,relative,target,velocity,actor->age,&result))return 0;
                ratio=length(result.motor_torque);
                if(effective.total_effort==0 && ratio!=0) return 0;
                if(effective.total_effort>0) ratio/=effective.total_effort;
                if(!tracking&&ratio>world->stats.max_motor_effort_ratio)world->stats.max_motor_effort_ratio=ratio;
                for(j=0;j<3;++j) {
                    double cap=effective.motor_effort[j]*result.drive_strength;
                    if(cap==0 && result.motor_torque[j]!=0) return 0;
                    ratio=fabs(result.motor_torque[j]); if(cap>0) ratio/=cap;
                    if(!tracking&&ratio>world->stats.max_motor_effort_ratio)world->stats.max_motor_effort_ratio=ratio;
                }
            }
        }
        if(result.limit_error_radians>world->stats.max_limit_error) world->stats.max_limit_error=result.limit_error_radians;
        actor->stats[i].current_limit_error=result.limit_error_radians;
        if(result.limit_error_radians>actor->stats[i].peak_limit_error) {
            actor->stats[i].peak_limit_error=result.limit_error_radians;
            actor->stats[i].peak_limit_age=actor->age;
        }
        if(!passive_only&&result.drive_strength>0.001) { dBodyEnable(child); dBodyEnable(parent); }
        if(tracking){
            memset(result.motor_torque,0,sizeof result.motor_torque);
            int tracked=tracking_motor(world,actor,i,parent_frame,relative,dt);
            if(tracked<=0)return tracked;
        }
        if(!apply_control(actor,i,parent_frame,relative,velocity,&result,dt))return 0;
    }
    if(tracking)
        return tracking_motor(world,actor,0,NULL,NULL,dt);
    return 1;
}
static double horizontal_momentum(const rd_physics_actor *a,double momentum[2])
{
    unsigned int i,j;double mass=0;momentum[0]=momentum[1]=0;
    for(i=0;i<a->rig.body_count;++i)if(a->bodies[i]){
        double m=a->rig.bodies[i].mass;const dReal *v=dBodyGetLinearVel(a->bodies[i]);
        mass+=m;for(j=0;j<2;++j)momentum[j]+=m*v[j];
    }
    return mass;
}
static rd_physics_actor *carrier_contact_actor(rd_physics_world *world,dBodyID body)
{
    unsigned int slot;
    if(body)for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot){rd_physics_actor *a=world->actors[slot];
        if(a&&dBodyGetData(body)==a)return a;
    }
    return NULL;
}
static void carrier_authored_velocity(rd_physics_actor *a,dBodyID body,const double point[3],double velocity[3])
{
    unsigned int i,j;memset(velocity,0,3*sizeof *velocity);
    if(!a||!a->carrier_valid||a->frozen||!a->reference_valid||
       !a->tuning.animation_tracking||tracking_strength(a)<=0)return;
    for(i=0;i<a->rig.body_count;++i)if(a->bodies[i]==body){
        double omega[3],lever[3];const dReal *center=dBodyGetPosition(body);
        rotation_error(a->reference[0][i].rotation,a->reference[1][i].rotation,omega);
        for(j=0;j<3;++j){omega[j]/=RD_STEP_SECONDS;lever[j]=point[j]-center[j];}
        for(j=0;j<3;++j){unsigned int x=(j+1)%3,y=(j+2)%3;
            double root_delta=(a->carrier_pure&&j<2)?
                (a->reference[1][0].position[j]-a->reference[0][0].position[j]):0.0;
            velocity[j]=((a->reference[1][i].position[j]-a->reference[0][i].position[j])-root_delta)/RD_STEP_SECONDS+
                omega[x]*lever[y]-omega[y]*lever[x];}
        return;
    }
}
static void carrier_contacts_prepare(rd_physics_world *world)
{
    size_t i;unsigned int side,j;
    /* Contact discovery may realloc. Install observers only after all pairs
     * exist, and retain any observer already installed for a dormant wake. */
    for(i=0;i<world->carrier_contact_count;++i){rd_carrier_contact *r=world->carrier_contacts+i;
        for(side=0;side<2;++side){dBodyID body=dJointGetBody(r->joint,(int)side);
            double authored[3],sign=side?-1:1;dVector3 actual={0,0,0,0};
            r->actor[side]=carrier_contact_actor(world,body);
            if(body)dBodyGetPointVel(body,r->geometry.pos[0],r->geometry.pos[1],r->geometry.pos[2],actual);
            carrier_authored_velocity(r->actor[side],body,r->geometry.pos,authored);
            for(j=0;j<3;++j){r->actual[j]+=sign*actual[j];r->authored[j]+=sign*authored[j];}
        }
        r->feedback=dJointGetFeedback(r->joint);
        if(!r->feedback){r->feedback=&r->own_feedback;dJointSetFeedback(r->joint,r->feedback);}
    }
}
static int carrier_contacts_apply(rd_physics_world *world,double dt)
{
    size_t i;unsigned int side,j;
    for(i=0;i<world->carrier_contact_count;++i){rd_carrier_contact *r=world->carrier_contacts+i;
        double normal=0,tangent[3],work=0,authored_work=0,keep=1;
        dBodyID first=dJointGetBody(r->joint,0),second=dJointGetBody(r->joint,1);
        const dReal *force=r->feedback->f1;
        if(r->actor[0]&&r->actor[0]==r->actor[1])continue;
        if(first&&second&&!dBodyIsKinematic(first)&&!dBodyIsKinematic(second))continue;
        /* Pinned ODE reports a lone second body's force in f1. Express the
         * impulse on the original first side, then allocate symmetrically. */
        for(j=0;j<3;++j)normal+=(first?1:-1)*force[j]*dt*r->geometry.normal[j];
        for(j=0;j<3;++j){
            tangent[j]=(first?1:-1)*force[j]*dt-normal*r->geometry.normal[j];
            work+=tangent[j]*r->actual[j];authored_work+=tangent[j]*r->authored[j];
        }
        /* Attribute only the authored share of resisting tangent work. This
         * heuristic changes the free-motion bookkeeping, never ODE forces. */
        if(authored_work<-1e-12){keep=work<-1e-12?(work-authored_work)/work:0;
            if(keep<0)keep=0;if(keep>1)keep=1;}
        for(side=0;side<2;++side){rd_physics_actor *a=r->actor[side];
            if(a&&a->carrier_valid&&!a->frozen){
                if(!(a->carrier_mass>0))return 0;
                for(j=0;j<2;++j)a->carrier_sub[j]+=(side?-1:1)*(1-keep)*tangent[j];
            }
        }
    }
    return 1;
}
static int update_motor_inertia(rd_physics_actor *a)
{
    unsigned int joint,i,j;
    if(!a->tuning.animation_tracking||!a->reference_valid||tracking_strength(a)<=0||rd_physics_actor_sleeping(a))return 1;
    for(joint=1;joint<a->rig.body_count;++joint){
        const rd_physics_body *b=a->rig.bodies+joint;double anchor[3],frame[4],qp[4];dBodyID parent;
        if(b->motor_inertia!=RD_MOTOR_INERTIA_RIGID_SUBTREES||!a->bodies[joint])continue;
        parent=a->bodies[b->parent];if(!parent)continue;
        rd_copy_dquat(qp,dBodyGetQuaternion(parent));
        multiply(qp,b->parent_joint_rotation,frame);
        rotate(qp,b->parent_anchor,anchor);
        for(j=0;j<3;++j)anchor[j]+=dBodyGetPosition(parent)[j];
        for(j=0;j<3;++j){double basis_axis[3]={0,0,0},direction[3],parts[2]={0,0},value;
            basis_axis[j]=1;rotate(frame,basis_axis,direction);
            for(i=0;i<a->rig.body_count;++i)if(a->bodies[i]){
                dMass mass;double inv[4],local[3],lever[3],moment=0,qi[4];unsigned int axis,row,side=0;int ancestor=(int)i;
                while(ancestor>=0){if(ancestor==(int)joint){side=1;break;}ancestor=a->rig.bodies[ancestor].parent;}
                dBodyGetMass(a->bodies[i],&mass);inverse(rd_dquat(dBodyGetQuaternion(a->bodies[i]),qi),inv);rotate(inv,direction,local);
                for(axis=0;axis<3;++axis){lever[axis]=dBodyGetPosition(a->bodies[i])[axis]-anchor[axis];
                    for(row=0;row<3;++row)moment+=local[axis]*mass.I[axis*4+row]*local[row];}
                moment+=mass.mass*(dot(lever,lever)-dot(lever,direction)*dot(lever,direction));parts[side]+=moment;
            }
            value=parts[0]*parts[1]/(parts[0]+parts[1]);
            if(!finite_value(value)||!(value>0))return 0;
            a->drive_inertia[joint][j]=value;
        }
    }
    return 1;
}

static int finish_rigid_substep(rd_physics_world *world,rd_physics_dormant *p)
{
    unsigned int i;double pb[3],vb[3],wb[3];
    double speed=length(rd_dvec3(dBodyGetLinearVel(p->rigid),vb)),angular=length(rd_dvec3(dBodyGetAngularVel(p->rigid),wb));
    if(!valid_vector(rd_dvec3(dBodyGetPosition(p->rigid),pb))||!finite_value(speed)||!finite_value(angular))return 0;
    for(i=0;i<p->count;++i)if(p->geoms[i]){dVector3 velocity;double vel_d[3];const double *r=p->relative[i].position;double limb_speed;
        dBodyGetRelPointVel(p->rigid,r[0],r[1],r[2],velocity);limb_speed=length(rd_dvec3(velocity,vel_d));
        if(!finite_value(limb_speed))return 0;if(limb_speed>speed)speed=limb_speed;
    }
    if(speed>world->stats.max_speed)world->stats.max_speed=speed;
    if(angular>world->stats.max_angular_speed)world->stats.max_angular_speed=angular;
    return 1;
}

#if defined(RD_SPEED_PEAK_PROBE) && !defined(RD_SPEED_PEAK_ONLY)
static void trace_landing(rd_physics_actor *actor,double dt)
{
    unsigned int i,j;
    if(actor->landing_trace_emitted||actor->age<.4||actor->rig.body_count!=15)return;
    if(actor->age>.65||actor->landing_trace_count>RD_LANDING_TRACE_ROWS-7){
        for(i=0;i<actor->landing_trace_count;++i){
            const rd_landing_trace_row *r=actor->landing_trace+i;
            kp_engine_printf("RD_LANDING {\"age\":%.9g,\"body\":%u,\"mass\":%.9g,\"before\":[%.9g,%.9g,%.9g],"
                "\"after\":[%.9g,%.9g,%.9g],\"parent\":[%.9g,%.9g,%.9g],\"children\":[%.9g,%.9g,%.9g],"
                "\"contacts\":%u,\"shape\":%u,\"depth\":%.9g}\n",r->age,r->body,r->mass,
                r->before[0],r->before[1],r->before[2],r->after[0],r->after[1],r->after[2],
                r->parent_impulse[0],r->parent_impulse[1],r->parent_impulse[2],
                r->child_impulse[0],r->child_impulse[1],r->child_impulse[2],r->contacts,r->static_shape,r->static_depth);
        }
        actor->landing_trace_emitted=1;return;
    }
    /* Pelvis and both leg chains in the stock humanoid rig. */
    for(i=0;i<15;i=i?i+1:9)if(actor->bodies[i]){
        const rd_speed_probe_step *step=actor->speed_probe+i;
        rd_landing_trace_row *r=actor->landing_trace+actor->landing_trace_count++;
        const dReal *velocity=dBodyGetLinearVel(actor->bodies[i]);
        r->age=actor->age;r->body=i;r->mass=actor->rig.bodies[i].mass;
        r->contacts=step->contacts;r->static_shape=step->static_shape;r->static_depth=step->static_depth;
        for(j=0;j<3;++j){
            unsigned int child;
            r->before[j]=step->velocity_before[j];r->after[j]=velocity[j];
            r->parent_impulse[j]=i&&actor->joints[i]?actor->ball_feedback[i].f2[j]*dt:0;
            r->child_impulse[j]=0;
            for(child=i+1;child<15;++child)
                if(actor->joints[child]&&actor->rig.bodies[child].parent==(int)i)
                    r->child_impulse[j]+=actor->ball_feedback[child].f1[j]*dt;
        }
    }
}
#endif

static double static_bvh_max_depth(const rd_physics_world *world,unsigned int node_idx,
    dGeomID geom,const double bounds[6],double out_n[3])
{
    const rd_static_node *node=world->static_nodes+node_idx;
    double best=0.0;
    if(!bounds_overlap(node->bounds,bounds))return 0.0;
    if(node->count){
        unsigned int i;
        for(i=node->first;i<node->first+node->count;++i){
            dContactGeom cg;
            if(!bounds_overlap(world->static_entries[i].bounds,bounds))continue;
            if(dCollide(world->static_entries[i].geom,geom,1,&cg,sizeof cg)>0){
                if((double)cg.depth>best){
                    best=(double)cg.depth;
                    if(out_n){out_n[0]=-cg.normal[0];out_n[1]=-cg.normal[1];out_n[2]=-cg.normal[2];}
                }
            }
        }
        return best;
    }
    {
        double nl[3]={0,0,0},nr[3]={0,0,0};
        double dl=static_bvh_max_depth(world,node->left,geom,bounds,nl);
        double dr=static_bvh_max_depth(world,node->right,geom,bounds,nr);
        if(dr>dl){
            if(out_n&&dr>0.0)memcpy(out_n,nr,3*sizeof(double));
            return dr;
        }
        if(out_n&&dl>0.0)memcpy(out_n,nl,3*sizeof(double));
        return dl;
    }
}

static double geom_max_env_depth(const rd_physics_world *world,dGeomID geom,double out_n[3])
{
    double best=0.0;
    dReal aabb[6];double bounds[6];
    const rd_physics_mover *m;
    if(out_n){out_n[0]=out_n[1]=out_n[2]=0.0;}
    if(!world||!geom)return 0.0;
    dGeomGetAABB(geom,aabb);rd_copy_aabb(bounds,aabb);
    if(world->static_count&&world->static_nodes)
        best=static_bvh_max_depth(world,0,geom,bounds,out_n);
    for(m=world->movers;m;m=m->next){
        unsigned int j;
        for(j=0;j<m->count;++j){
            dReal ma[6];double mb[6];dContactGeom cg;
            dGeomGetAABB(m->geoms[j],ma);rd_copy_aabb(mb,ma);
            if(!bounds_overlap(mb,bounds))continue;
            if(dCollide(m->geoms[j],geom,1,&cg,sizeof cg)>0){
                if((double)cg.depth>best){
                    best=(double)cg.depth;
                    if(out_n){out_n[0]=-cg.normal[0];out_n[1]=-cg.normal[1];out_n[2]=-cg.normal[2];}
                }
            }
        }
    }
    return best;
}

/* Carbon #10 Safeguard #2: Exact narrowphase-verified, anchor-preserving top-down
 * emergency rotational limit projection. Runs strictly parent->child after
 * QuickStep, always preserving ball-joint anchor closure while lifting any
 * projected limb cleanly out of static/mover contacts along exact -cg.normal! */
static void enforce_joint_limits_post_step(rd_physics_world *world,rd_physics_actor *actor)
{
    unsigned char shifted[RD_SKIN_MAX_BODIES];
    unsigned int i,j;
    const double d2r=3.14159265358979323846/180.0;
    double track_s=0.0;
    if(!world||!actor||actor->frozen||actor->rig.body_count<6)return;
    if(actor->tuning.animation_tracking&&actor->reference_valid){
        track_s=tracking_strength(actor);
        if(!finite_value(track_s)||track_s<0.0)track_s=0.0;
        if(track_s>1.0)track_s=1.0;
    }
    memset(shifted,0,sizeof shifted);
    for(i=1;i<actor->rig.body_count;++i){
        const rd_physics_body *b=actor->rig.bodies+i;
        dBodyID child=actor->bodies[i],parent;
        double qp[4],qc[4],pf[4],cf[4],pfinv[4],rel[4],err[3],n;
        double max_over;
        if(!child||b->parent<0)continue;
        parent=actor->bodies[b->parent];
        if(!parent)continue;
        if(!dBodyIsEnabled(child)&&!dBodyIsEnabled(parent))continue;
        rd_copy_dquat(qp,dBodyGetQuaternion(parent));
        rd_copy_dquat(qc,dBodyGetQuaternion(child));
        multiply(qp,b->parent_joint_rotation,pf);
        multiply(qc,b->child_joint_rotation,cf);
        inverse(pf,pfinv);
        multiply(pfinv,cf,rel);
        if(!rd_joint_limit_error_fast(&b->joint,rel,err,&n))continue;
        max_over=(1.5+1.0*track_s)*d2r;
        if(n>max_over){
            double corr=n-max_over;
            double ax_local[3],ax_world[3];
            double pp[3],pc_old[3],pa[3],ca[3],pc_new[3];
            double depth_before,depth_after,out_n[3];
            double half,sh,dq[4],q_rel_new[4],cf_new[4],cinv[4],qc_new[4];
            dQuaternion dqn;
            for(j=0;j<3;++j)ax_local[j]=err[j]/n;
            rd_copy_dvec3(pp,dBodyGetPosition(parent));
            rd_copy_dvec3(pc_old,dBodyGetPosition(child));
            rotate(qp,b->parent_anchor,pa);
            depth_before=actor->geoms[i]?geom_max_env_depth(world,actor->geoms[i],NULL):0.0;
            half=0.5*corr;sh=sin(half);
            dq[0]=cos(half);
            for(j=0;j<3;++j)dq[j+1]=ax_local[j]*sh;
            multiply(dq,rel,q_rel_new);
            multiply(pf,q_rel_new,cf_new);
            inverse(b->child_joint_rotation,cinv);
            multiply(cf_new,cinv,qc_new);
            if(!unit(qc_new,qc_new))continue;
            rotate(qc_new,b->child_anchor,ca);
            for(j=0;j<3;++j)pc_new[j]=pp[j]+pa[j]-ca[j];
            if(!valid_vector(pc_new))continue;
            dBodySetQuaternion(child,rd_to_dquat(qc_new,dqn));
            dBodySetPosition(child,pc_new[0],pc_new[1],pc_new[2]);
            /* If rotating child pushed it deeper into solid geometry, lift cleanly
             * along exact separating normal (bounded <=16mm = 0.63u; leaves 2.5mm hysteresis
             * below the 0.73u anchor-closure trigger so resting corpses never chatter). */
            if(actor->geoms[i]){
                depth_after=geom_max_env_depth(world,actor->geoms[i],out_n);
                if(depth_after>depth_before+0.002&&length(out_n)>0.5){
                    double lift=depth_after-depth_before;
                    if(lift>0.016)lift=0.016;
                    for(j=0;j<3;++j)pc_new[j]+=lift*out_n[j];
                    dBodySetPosition(child,pc_new[0],pc_new[1],pc_new[2]);
                }
            }
            shifted[i]=1;
            /* Cancel ONLY outward relative angular velocity (conserving pair angular momentum). */
            rotate(pf,ax_local,ax_world);
            {
                double wc[3],wp[3],w_along;
                rd_copy_dvec3(wc,dBodyGetAngularVel(child));
                rd_copy_dvec3(wp,dBodyGetAngularVel(parent));
                w_along=(wc[0]-wp[0])*ax_world[0]+(wc[1]-wp[1])*ax_world[1]+(wc[2]-wp[2])*ax_world[2];
                if(w_along<0.0){
                    dMass mc,mp;double ic,ip,wc_r,wp_r;
                    dBodyGetMass(child,&mc);dBodyGetMass(parent,&mp);
                    ic=((double)mc.I[0]+(double)mc.I[5]+(double)mc.I[10])/3.0;
                    ip=((double)mp.I[0]+(double)mp.I[5]+(double)mp.I[10])/3.0;
                    if(ic>0&&ip>0){
                        wc_r=ip/(ic+ip);wp_r=ic/(ic+ip);
                        for(j=0;j<3;++j){
                            wc[j]-=wc_r*w_along*ax_world[j];
                            wp[j]+=wp_r*w_along*ax_world[j];
                        }
                        if(valid_vector(wc)&&valid_vector(wp)){
                            dBodySetAngularVel(child,wc[0],wc[1],wc[2]);
                            dBodySetAngularVel(parent,wp[0],wp[1],wp[2]);
                        }
                    }
                }
            }
        }else if(shifted[b->parent]){
            /* Parent shifted: ALWAYS re-close child ball anchor top-down, lifting out of any env hit. */
            double pp[3],pa[3],ca[3],pc_new[3],depth_before,depth_after,out_n[3];
            rd_copy_dvec3(pp,dBodyGetPosition(parent));
            rotate(qp,b->parent_anchor,pa);
            rotate(qc,b->child_anchor,ca);
            for(j=0;j<3;++j)pc_new[j]=pp[j]+pa[j]-ca[j];
            if(valid_vector(pc_new)){
                depth_before=actor->geoms[i]?geom_max_env_depth(world,actor->geoms[i],NULL):0.0;
                dBodySetPosition(child,pc_new[0],pc_new[1],pc_new[2]);
                if(actor->geoms[i]){
                    depth_after=geom_max_env_depth(world,actor->geoms[i],out_n);
                    if(depth_after>depth_before+0.002&&length(out_n)>0.5){
                        double lift=depth_after-depth_before;
                        if(lift>0.012)lift=0.012;
                        for(j=0;j<3;++j)pc_new[j]+=lift*out_n[j];
                        dBodySetPosition(child,pc_new[0],pc_new[1],pc_new[2]);
                    }
                }
                shifted[i]=1;
            }
        }
    }
}

static int finish_actor_substep(rd_physics_world *world,rd_physics_actor *actor,double dt)
{
    unsigned int i;
    if(actor->carrier_valid){
        double momentum[2],ext[2],sub[2],s_len;unsigned int j;
        horizontal_momentum(actor,momentum);
        if(!(actor->carrier_mass>0))return 0;
        /* Internal joints conserve total linear momentum. Remove only
         * the world animation motor's impulse and clamp any authored
         * ground-friction subtraction to the net external horizontal
         * impulse so multi-contact normal/friction pairs cannot cancel
         * one side and fabricate free carrier velocity. */
        for(j=0;j<2;++j){
            double motor=actor->root_linear?actor->root_feedback.f1[j]*dt:0;
            ext[j]=momentum[j]-actor->carrier_momentum[j]-motor;
            sub[j]=actor->carrier_sub[j];
        }
        s_len=sqrt(sub[0]*sub[0]+sub[1]*sub[1]);
        if(s_len>1e-12){
            double sx=sub[0]/s_len,sy=sub[1]/s_len;
            double es=ext[0]*sx+ext[1]*sy;
            double cap=es>0?es:0;
            if(s_len>cap){sub[0]=cap*sx;sub[1]=cap*sy;}
        }else sub[0]=sub[1]=0;
        for(j=0;j<2;++j){
            actor->carrier_velocity[j]+=(ext[j]-sub[j])/actor->carrier_mass;
            actor->carrier_offset[j]+=actor->carrier_velocity[j]*dt;
            if(!finite_value(actor->carrier_velocity[j])||!finite_value(actor->carrier_offset[j]))return 0;
        }
    }
#ifdef RD_TRACKING_DIAGNOSTICS
    if(actor->root_linear)actor->stats[0].root_vertical_impulse_ns+=actor->root_feedback.f1[2]*dt;
#endif
    actor->age+=dt;
    actor->supported=actor->next_supported;
    if(actor->next_supported)actor->support_grace=2u;
    else if(actor->support_grace>0u)--actor->support_grace;
#if defined(RD_SPEED_PEAK_PROBE) && !defined(RD_SPEED_PEAK_ONLY)
    trace_landing(actor,dt);
#endif
    {
        const int free_phase=(!actor->tuning.animation_tracking||!actor->reference_valid||tracking_strength(actor)<=0.0)&&
            (actor->age>=actor->active_until||actor->tuning.animation==0.0);
        double max_pre_v=0.0,max_pre_w=0.0,max_actor_v=0.0,max_actor_w=0.0,settle_s=0.0;
        double core_post_v=0.0,core_post_w=0.0;
        double sum_m=0.0,sum_mv2=0.0,sum_mw2=0.0;
        int any_enabled=0;
        if(free_phase&&actor->supported&&!actor->actor_crushed&&actor->age>0.75){
            double core_v=0.0,core_w=0.0;
            for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]&&dBodyIsEnabled(actor->bodies[i])){
                double vb[3],wb[3],sp,aw;
                sp=length(rd_dvec3(dBodyGetLinearVel(actor->bodies[i]),vb));
                aw=length(rd_dvec3(dBodyGetAngularVel(actor->bodies[i]),wb));
                if(sp>max_pre_v)max_pre_v=sp;
                if(aw>max_pre_w)max_pre_w=aw;
                if(i<=1u){
                    if(sp>core_v)core_v=sp;
                    if(aw>core_w)core_w=aw;
                }
            }
            if(core_v<0.16&&core_w<0.85&&max_pre_v<0.32){
                double sv=1.0-core_v/0.16;
                double sw=1.0-core_w/0.85;
                double sm=1.0-max_pre_v/0.32;
                double s=sv<sw?sv:sw;
                if(sm<s)s=sm;
                if(s>0.0)settle_s=s;
            }
        }
        for(i=0;i<actor->rig.body_count;++i) {
            double vb[3],wb[3],pb[3],speed,angular;
            if(!actor->bodies[i])continue;
            if(dBodyIsEnabled(actor->bodies[i]))any_enabled=1;
            rd_copy_dvec3(vb,dBodyGetLinearVel(actor->bodies[i]));
            rd_copy_dvec3(wb,dBodyGetAngularVel(actor->bodies[i]));
            speed=length(vb);
            angular=length(wb);
            if(!valid_vector(rd_dvec3(dBodyGetPosition(actor->bodies[i]),pb)) || !finite_value(speed) || !finite_value(angular)) return 0;
            /* Contact-gated & core-stabilized resting micro-settle damping (ZERO air or
             * free-hanging pendulum damping; smoothly drains light-limb contact chatter!). */
            if(free_phase&&!actor->actor_crushed&&dBodyIsEnabled(actor->bodies[i])&&
               ((actor->body_contact_count[i]>0&&speed<0.40&&angular<2.0)||settle_s>0.0)){
                double lin_rate=0.0,ang_rate=0.0,ld,ad;
                unsigned int ax;
                if(actor->body_contact_count[i]>0&&speed<0.40&&angular<2.0){
                    double wt=1.0-(speed/0.40);
                    lin_rate=8.0*wt;
                    ang_rate=16.0*wt;
                }
                if(settle_s>0.0){
                    double sl=45.0*settle_s,sa=95.0*settle_s;
                    if(sl>lin_rate)lin_rate=sl;
                    if(sa>ang_rate)ang_rate=sa;
                }
                if(lin_rate>0.0||ang_rate>0.0){
                    ld=1.0/(1.0+lin_rate*dt);
                    ad=1.0/(1.0+ang_rate*dt);
                    for(ax=0;ax<3;++ax){vb[ax]*=ld;wb[ax]*=ad;}
                    if(valid_vector(vb)&&valid_vector(wb)){
                        dBodySetLinearVel(actor->bodies[i],vb[0],vb[1],vb[2]);
                        dBodySetAngularVel(actor->bodies[i],wb[0],wb[1],wb[2]);
                        speed*=ld;angular*=ad;
                    }
                }
            }
            if(speed>max_actor_v)max_actor_v=speed;
            if(angular>max_actor_w)max_actor_w=angular;
            if(i<=1u){
                if(speed>core_post_v)core_post_v=speed;
                if(angular>core_post_w)core_post_w=angular;
            }
            {
                double bm=actor->rig.bodies[i].mass;
                sum_m+=bm;sum_mv2+=bm*speed*speed;sum_mw2+=bm*angular*angular;
            }
            if(speed>world->stats.max_speed) world->stats.max_speed=speed;
            if(angular>world->stats.max_angular_speed) world->stats.max_angular_speed=angular;
            actor->stats[i].current_speed=speed; actor->stats[i].current_angular_speed=angular;
#ifdef RD_SPEED_PEAK_PROBE
            {
                rd_physics_body_stats *stats=actor->stats+i;
                if(angular>stats->spin_peak){
                    const rd_speed_probe_step *step=actor->speed_probe+i;
                    unsigned int axis,child;
                    stats->spin_peak=angular;stats->spin_peak_age=actor->age;
                    stats->spin_peak_before_solve=step->spin_before_solve;
                    stats->spin_peak_contacts=step->contacts;
                    stats->spin_peak_static_shape=step->static_shape;
                    stats->spin_peak_static_depth=step->static_depth;
                    stats->spin_peak_has_reference=actor->reference_valid;
                    memcpy(stats->spin_peak_contact_point,step->static_point,sizeof step->static_point);
                    memcpy(stats->spin_peak_contact_normal,step->static_normal,sizeof step->static_normal);
                    stats->spin_peak_motor_cap=actor->muscle_cap[i];
                    for(axis=0;axis<3;++axis){
                        double anchor=i&&actor->joints[i]?actor->ball_feedback[i].t2[axis]:0;
                        double stop=i&&actor->stops[i]?actor->stop_feedback[i].t1[axis]:0;
                        double motor=actor->muscles[i]?actor->muscle_feedback[i].t1[axis]:0;
                        for(child=i+1;child<actor->rig.body_count;++child)
                            if(actor->rig.bodies[child].parent==(int)i){
                                if(actor->joints[child])anchor+=actor->ball_feedback[child].t1[axis];
                                if(actor->stops[child])stop+=actor->stop_feedback[child].t2[axis];
                                if(actor->muscles[child])motor+=actor->muscle_feedback[child].t2[axis];
                            }
                        stats->spin_peak_anchor_torque[axis]=anchor;
                        stats->spin_peak_stop_torque[axis]=stop;
                        stats->spin_peak_motor_torque[axis]=motor;
                    }
                }
                if(speed>stats->speed_peak){
                    const rd_speed_probe_step *step=actor->speed_probe+i;
                    const dReal *velocity=dBodyGetLinearVel(actor->bodies[i]);
                    double target[3]={0,0,0},delta[3],ball_delta[3],residual[3];
                    unsigned int axis,child;
                    for(axis=0;axis<3;++axis){
                        double force=i&&actor->joints[i]?actor->ball_feedback[i].f2[axis]:0;
                        for(child=i+1;child<actor->rig.body_count;++child)
                            if(actor->joints[child]&&actor->rig.bodies[child].parent==(int)i)
                                force+=actor->ball_feedback[child].f1[axis];
                        ball_delta[axis]=force*dt/actor->rig.bodies[i].mass;
                        delta[axis]=velocity[axis]-step->velocity_before[axis];
                        residual[axis]=delta[axis]-ball_delta[axis];
                    }
                    stats->speed_peak_delta=length(delta);
                    stats->speed_peak_ball_projection=stats->speed_peak_delta>0?
                        dot(ball_delta,delta)/stats->speed_peak_delta:0;
                    stats->speed_peak_residual=length(residual);
                    if(actor->reference_valid)for(axis=0;axis<3;++axis)
                        target[axis]=(actor->reference[1][i].position[axis]-actor->reference[0][i].position[axis])/RD_STEP_SECONDS;
                    stats->speed_peak=speed;
                    stats->speed_peak_age=actor->age;
                    stats->speed_peak_before_solve=step->speed_before_solve;
                    stats->speed_peak_has_reference=actor->reference_valid;
                    stats->speed_peak_reference=length(target);
                    stats->speed_peak_contacts=step->contacts;
                    stats->speed_peak_static_shape=step->static_shape;
                    stats->speed_peak_static_depth=step->static_depth;
                }
            }
#endif
#ifdef RD_TRACKING_DIAGNOSTICS
            if(speed>actor->stats[i].peak_linear_speed){
                double target[3]={0,0,0},error[3];unsigned int axis;
                if(actor->reference_valid)for(axis=0;axis<3;++axis)
                    target[axis]=(actor->reference[1][i].position[axis]-actor->reference[0][i].position[axis])/RD_STEP_SECONDS;
                for(axis=0;axis<3;++axis)error[axis]=dBodyGetLinearVel(actor->bodies[i])[axis]-target[axis];
                actor->stats[i].peak_linear_speed=speed;actor->stats[i].peak_linear_age=actor->age;
                actor->stats[i].reference_speed_at_linear_peak=length(target);
                actor->stats[i].linear_reference_error_at_peak=length(error);
            }
            if(actor->muscles[i]){
                unsigned int axis,component;int driven=0;
                for(axis=0;axis<3;++axis){double torque=0,cap=actor->stats[i].tracking_limit[axis];
                    for(component=0;component<3;++component)
                        torque+=actor->muscle_axes[i][axis][component]*actor->muscle_feedback[i].t1[component];
                    actor->stats[i].tracking_torque[axis]=torque;
                    if(cap>0){double ratio=fabs(torque)/cap;driven=1;
                        if(ratio>actor->stats[i].peak_tracking_ratio)actor->stats[i].peak_tracking_ratio=ratio;
                        if(ratio>=.99)++actor->stats[i].tracking_saturated_substeps[axis];
                    }
                }
                if(driven)++actor->stats[i].tracking_driven_substeps;
            }
#endif
            if(angular>actor->stats[i].peak_angular_speed) {
                actor->stats[i].peak_angular_speed=angular; actor->stats[i].peak_angular_age=actor->age;
            }
            if(actor->muscles[i]&&actor->muscle_cap[i]>0){
                double mb[3],ratio=length(rd_dvec3(actor->muscle_feedback[i].t1,mb))/actor->muscle_cap[i];
                if(!finite_value(ratio))return 0;
                if(ratio>world->stats.max_motor_effort_ratio)world->stats.max_motor_effort_ratio=ratio;
            }
            if(i) {
                dVector3 a,b; double delta[3]; unsigned int axis;
#ifdef RD_SPEED_PEAK_PROBE
                double sb[3],reaction=length(rd_dvec3(actor->stop_feedback[i].t1,sb));
                if(!finite_value(reaction)) return 0;
                if(reaction>world->stats.max_passive_torque) world->stats.max_passive_torque=reaction;
#endif
                dJointGetBallAnchor(actor->joints[i],a); dJointGetBallAnchor2(actor->joints[i],b);
                for(axis=0;axis<3;++axis) delta[axis]=a[axis]-b[axis];
                speed=length(delta); if(speed>world->stats.max_anchor_gap) world->stats.max_anchor_gap=speed;
            }
        }
        /* True island-wide quiet sleep once grounded, past active animation & gravity ramp.
         * Uses mass-weighted RMS energy PLUS strict per-limb bounds so a single light 0.6kg
         * hand capsule rocking 0.02u/frame against a ball-joint ERP never holds a dead-still
         * 75kg corpse awake for 6 seconds, while any moving/swinging limb stays awake. */
        if(any_enabled&&free_phase&&actor->supported&&!actor->actor_crushed&&actor->gravity_last==1.0&&
           ((actor->gravity.gravity1==1.0&&actor->gravity.gravity2==1.0)||
            actor->gravity_age>=actor->gravity.time1+actor->gravity.time2)){
            double rms_v=sum_m>0.0?sqrt(sum_mv2/sum_m):max_actor_v;
            double rms_w=sum_m>0.0?sqrt(sum_mw2/sum_m):max_actor_w;
            int quiet_strict=(rms_v<0.04&&rms_w<0.20&&max_actor_v<0.14&&max_actor_w<1.6);
            int quiet_wedged=(!quiet_strict&&!actor->mover_seen&&actor->age>2.6&&core_post_v<0.04&&core_post_w<0.20&&
                rms_v<0.045&&rms_w<0.25&&max_actor_v<0.22&&max_actor_w<2.8);
            if(quiet_strict||quiet_wedged){
                double need_t=quiet_strict?0.25:0.35;
                actor->quiet_time+=dt;
                if(actor->quiet_time>=need_t){
                    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]){
                        dBodySetLinearVel(actor->bodies[i],0,0,0);
                        dBodySetAngularVel(actor->bodies[i],0,0,0);
                        dBodyDisable(actor->bodies[i]);
                        actor->stats[i].current_speed=0;
                        actor->stats[i].current_angular_speed=0;
                    }
                }
            }else if(max_actor_v<0.20&&max_actor_w<2.0){
                actor->quiet_time-=2.0*dt;
                if(actor->quiet_time<0.0)actor->quiet_time=0.0;
            }else{
                actor->quiet_time=0.0;
            }
        }else if(any_enabled){
            actor->quiet_time=0.0;
        }
    }
    return 1;
}

void rd_physics_set_profile(rd_physics_world *world,rd_physics_profile *profile)
{
    world->profile=profile;
}

void rd_physics_set_water_query(rd_physics_world *world,rd_physics_water_fn fn,void *context)
{
    if(!world)return;
    world->water_query=fn;
    world->water_ctx=context;
}

static void apply_water_buoyancy_and_drag(const rd_physics_world *w,dBodyID body,double dt)
{
    double pos[3],v[3],om[3],vmag,wmag,lin_decay,ang_decay;
    dMass mass;
    unsigned int ax;
    if(!w||!w->water_query||!body||!dBodyIsEnabled(body))return;
    rd_copy_dvec3(pos,dBodyGetPosition(body));
    if(!w->water_query(w->water_ctx,pos))return;
    dBodyGetMass(body,&mass);
    /* Archimedes buoyancy (~88% neutral) + unconditionally stable implicit quadratic fluid drag. */
    dBodyAddForce(body,
        -0.88*mass.mass*w->config.gravity[0],
        -0.88*mass.mass*w->config.gravity[1],
        -0.88*mass.mass*w->config.gravity[2]);
    rd_copy_dvec3(v,dBodyGetLinearVel(body));
    rd_copy_dvec3(om,dBodyGetAngularVel(body));
    vmag=length(v);wmag=length(om);
    lin_decay=1.0/(1.0+(3.5+1.8*vmag)*dt);
    ang_decay=1.0/(1.0+(4.0+1.2*wmag)*dt);
    for(ax=0;ax<3;++ax){v[ax]*=lin_decay;om[ax]*=ang_decay;}
    if(valid_vector(v))dBodySetLinearVel(body,v[0],v[1],v[2]);
    if(valid_vector(om))dBodySetAngularVel(body,om[0],om[1],om[2]);
}

/* Exact Cyrus-Beck swept convex CCD test against a single static or moving brush.
 * Returns 1 if a positional push occurred (writing the outward world normal to out_n). */
static int swept_ccd_against_brush(const rd_convex *shape,const rd_skin_pose *brush_prev,const rd_skin_pose *brush_cur,
    const double *mover_lin,const double *mover_ang,dBodyID body,dGeomID geom,const double prev_geom_w[3],
    double radius,double shaft,int is_crushed,const double *prior_mover_n,double out_n[3])
{
    const dReal *gpos,*grot;
    double cur_geom_w[3],q0[3],q1[3],axis_w[3],axis_l[3];
    double t_enter=0.0,t_exit=1.0,max_prev_raw=-DBL_MAX;
    int enter_k=-1,best_prev_k=-1,hit_k=-1;
    unsigned int k,ax;
    if(!shape||!body||!geom||radius<=0)return 0;
    gpos=dGeomGetPosition(geom);
    grot=dGeomGetRotation(geom);
    for(ax=0;ax<3;++ax){
        cur_geom_w[ax]=(double)gpos[ax];
        axis_w[ax]=(double)grot[4*ax+2];
    }
    world_to_brush_local(shape,brush_prev,prev_geom_w,q0);
    world_to_brush_local(shape,brush_cur,cur_geom_w,q1);
    if(brush_cur){
        double inv[4];
        inverse(brush_cur->rotation,inv);
        rotate(inv,axis_w,axis_l);
    }else{
        memcpy(axis_l,axis_w,sizeof axis_l);
    }
    for(k=0;k<shape->plane_count;++k){
        const double *face=shape->planes+4*k;
        double ext=radius+0.5*shaft*fabs(dot(face,axis_l));
        double raw0=dot(face,q0)-face[3];
        double sd0=raw0-ext;
        double sd1=(dot(face,q1)-face[3])-ext;
        if(raw0>max_prev_raw){max_prev_raw=raw0;best_prev_k=(int)k;}
        if(sd0>0.0&&sd1>0.0)return 0;
        if(sd0>0.0&&sd1<=0.0){
            double t=sd0/(sd0-sd1);
            if(t>t_enter){t_enter=t;enter_k=(int)k;}
        }else if(sd0<=0.0&&sd1>0.0){
            double t=sd0/(sd0-sd1);
            if(t<t_exit)t_exit=t;
        }
    }
    if(t_enter>t_exit)return 0;
    if(!brush_cur){
        if(max_prev_raw<-0.06)return 0;
        hit_k=(enter_k>=0&&(dot(shape->planes+4*enter_k,q0)-shape->planes[4*enter_k+3])>=-0.005)?enter_k:best_prev_k;
    }else if(max_prev_raw>=-0.005){
        hit_k=(enter_k>=0&&(dot(shape->planes+4*enter_k,q0)-shape->planes[4*enter_k+3])>=-0.005)?enter_k:best_prev_k;
    }else{
        /* Already inside a moving brush (e.g. closing doors): find shallowest exit plane. */
        double best_pen=DBL_MAX;
        for(k=0;k<shape->plane_count;++k){
            const double *face=shape->planes+4*k;
            double ext=radius+0.5*shaft*fabs(dot(face,axis_l));
            double pen=(face[3]+ext)-dot(face,q1);
            if(pen>0.0&&pen<best_pen){best_pen=pen;hit_k=(int)k;}
        }
    }
    if(hit_k<0)return 0;
    {
        const double *face=shape->planes+4*hit_k;
        double ext=radius+0.5*shaft*fabs(dot(face,axis_l));
        double cur_sd=dot(face,q1)-face[3];
        double pen=ext-cur_sd;
        double n_world[3];
        /* Intervene ONLY on genuine center-crossing (cur_sd < 0) or deep penetration
         * (> 0.55*radius static / 0.45*radius mover), letting QuickStep solve shallow
         * impacts smoothly with coupled ball-joint constraints. */
        if(!brush_cur&&cur_sd>=0.0&&pen<=0.55*radius)return 0;
        if(brush_cur&&cur_sd>=0.0&&pen<=0.45*radius)return 0;
        if(brush_cur)rotate(brush_cur->rotation,face,n_world);
        else memcpy(n_world,face,sizeof n_world);
        if(!brush_cur&&cur_sd>=0.0){
            double vb_chk[3],v_into;
            rd_copy_dvec3(vb_chk,dBodyGetLinearVel(body));
            v_into=-(vb_chk[0]*n_world[0]+vb_chk[1]*n_world[1]+vb_chk[2]*n_world[2]);
            if(v_into<3.5&&pen<0.75*radius)return 0;
        }
        /* Detect geometric pinch between opposing moving brushes: return pinch signal + outward normal! */
        if(brush_cur&&(is_crushed||(prior_mover_n&&dot(n_world,prior_mover_n)<-0.5))){
            if(out_n)memcpy(out_n,n_world,3*sizeof(double));
            return 2;
        }
        {
            double q1_new[3],new_geom_w[3],delta[3],bp[3],v[3],v_brush[3]={0,0,0},vrel_n;
            for(ax=0;ax<3;++ax)q1_new[ax]=q1[ax]+pen*face[ax];
            brush_local_to_world(shape,brush_cur,q1_new,new_geom_w);
            for(ax=0;ax<3;++ax)delta[ax]=new_geom_w[ax]-cur_geom_w[ax];
            rd_copy_dvec3(bp,dBodyGetPosition(body));
            for(ax=0;ax<3;++ax)bp[ax]+=delta[ax];
            if(!valid_vector(bp))return 0;
            dBodySetPosition(body,bp[0],bp[1],bp[2]);
            if(mover_lin){
                double rel[3],rotv[3];
                for(ax=0;ax<3;++ax)rel[ax]=new_geom_w[ax]-brush_cur->position[ax];
                cross(mover_ang,rel,rotv);
                for(ax=0;ax<3;++ax)v_brush[ax]=mover_lin[ax]+rotv[ax];
            }
            rd_copy_dvec3(v,dBodyGetLinearVel(body));
            vrel_n=(v[0]-v_brush[0])*n_world[0]+(v[1]-v_brush[1])*n_world[1]+(v[2]-v_brush[2])*n_world[2];
            if(vrel_n<0.0){
                for(ax=0;ax<3;++ax)v[ax]-=vrel_n*n_world[ax];
                if(valid_vector(v))dBodySetLinearVel(body,v[0],v[1],v[2]);
            }
            if(out_n)memcpy(out_n,n_world,3*sizeof(double));
            return 1;
        }
    }
}

static int swept_ccd_static_bvh(const rd_physics_world *world,unsigned int node_idx,const double swept_bounds[6],
    dBodyID body,dGeomID geom,const double prev_geom_w[3],double radius,double shaft,int is_crushed,
    double out_n[3])
{
    const rd_static_node *node=world->static_nodes+node_idx;
    unsigned int i;
    int hit=0;
    if(!bounds_overlap(node->bounds,swept_bounds))return 0;
    if(node->count){
        for(i=node->first;i<node->first+node->count;++i){
            unsigned int shape_id;
            double pn[3];
            if(!bounds_overlap(world->static_entries[i].bounds,swept_bounds))continue;
            shape_id=(unsigned int)(uintptr_t)dGeomGetData(world->static_entries[i].geom);
            if(shape_id&&shape_id<=world->static_serial){
                if(swept_ccd_against_brush(world->static_shapes[shape_id-1],NULL,NULL,NULL,NULL,
                    body,geom,prev_geom_w,radius,shaft,is_crushed,NULL,pn)==1){
                    if(out_n&&!hit)memcpy(out_n,pn,3*sizeof(double));
                    hit=1;
                }
            }
        }
    }else{
        if(swept_ccd_static_bvh(world,node->left,swept_bounds,body,geom,prev_geom_w,radius,shaft,is_crushed,hit?NULL:out_n))
            hit=1;
        if(swept_ccd_static_bvh(world,node->right,swept_bounds,body,geom,prev_geom_w,radius,shaft,is_crushed,hit?NULL:out_n))
            hit=1;
    }
    return hit;
}

static int swept_ccd_body(const rd_physics_world *world,dBodyID body,dGeomID geom,
    const double prev_geom_w[3],double radius,double shaft,int is_crushed,
    int *actor_has_mover_n,double actor_mover_n[3],
    int *out_shifted,double out_plane_n[3],double *out_plane_d)
{
    const dReal *gpos;
    double cur_geom_w[3],disp[3],v[3],swept[6],pad;
    double ccd_n[3]={0,0,0};
    int pinched=0,shifted=0;
    unsigned int ax;
    const rd_physics_mover *m;
    if(out_shifted)*out_shifted=0;
    if(!world||!body||!geom||!dBodyIsEnabled(body)||radius<=0)return 0;
    gpos=dGeomGetPosition(geom);
    rd_copy_dvec3(v,dBodyGetLinearVel(body));
    for(ax=0;ax<3;++ax){cur_geom_w[ax]=(double)gpos[ax];disp[ax]=cur_geom_w[ax]-prev_geom_w[ax];}
    if(!world->movers&&length(disp)<0.025&&length(v)<14.0)return 0;
    pad=radius+0.5*shaft+0.02;
    for(ax=0;ax<3;++ax){
        double lo=prev_geom_w[ax]<cur_geom_w[ax]?prev_geom_w[ax]:cur_geom_w[ax];
        double hi=prev_geom_w[ax]>cur_geom_w[ax]?prev_geom_w[ax]:cur_geom_w[ax];
        swept[2*ax]=lo-pad;swept[2*ax+1]=hi+pad;
    }
    if(world->static_count&&world->static_nodes&&(length(disp)>=0.025||length(v)>=14.0)){
        if(swept_ccd_static_bvh(world,0,swept,body,geom,prev_geom_w,radius,shaft,is_crushed,ccd_n))
            shifted=1;
    }
    for(m=world->movers;m;m=m->next){
        unsigned int j;
        if(!m->shapes)continue;
        for(j=0;j<m->count;++j){
            dReal ma[6];double mb[6],push_n[3]={0,0,0};
            int res;
            if(!m->geoms[j])continue;
            dGeomGetAABB(m->geoms[j],ma);rd_copy_aabb(mb,ma);
            for(ax=0;ax<3;++ax){
                double mv=fabs(m->cur_pose.position[ax]-m->prev_pose.position[ax])+0.05;
                mb[2*ax]-=mv;mb[2*ax+1]+=mv;
            }
            if(!bounds_overlap(mb,swept))continue;
            res=swept_ccd_against_brush(m->shapes+j,&m->prev_pose,&m->cur_pose,m->linear,m->angular,
                body,geom,prev_geom_w,radius,shaft,is_crushed,
                (actor_has_mover_n&&*actor_has_mover_n)?actor_mover_n:NULL,push_n);
            if(res==1){
                if(!shifted)memcpy(ccd_n,push_n,3*sizeof(double));
                shifted=1;
                if(actor_has_mover_n){
                    if(!*actor_has_mover_n){
                        memcpy(actor_mover_n,push_n,3*sizeof(double));
                        *actor_has_mover_n=1;
                    }else if(dot(actor_mover_n,push_n)<-0.5){
                        pinched=1;
                    }
                }
            }else if(res==2){
                if(actor_has_mover_n)*actor_has_mover_n=1;
                pinched=1;
            }
        }
    }
    if(shifted&&out_shifted){
        double bp[3];
        rd_copy_dvec3(bp,dBodyGetPosition(body));
        *out_shifted=1;
        if(out_plane_n)memcpy(out_plane_n,ccd_n,3*sizeof(double));
        if(out_plane_d)*out_plane_d=dot(ccd_n,bp);
    }
    return pinched;
}

static int point_inside_static_bvh(const rd_physics_world *world,unsigned int node_idx,
    const double pt[3],double pad)
{
    const rd_static_node *node=world->static_nodes+node_idx;
    double b[6];
    unsigned int ax,i,k;
    for(ax=0u;ax<3u;++ax){b[2u*ax]=pt[ax]-pad;b[2u*ax+1u]=pt[ax]+pad;}
    if(!bounds_overlap(node->bounds,b))return 0;
    if(node->count){
        for(i=node->first;i<node->first+node->count;++i){
            unsigned int sid;
            const rd_convex *shape;
            double loc[3];
            int inside=1;
            if(!bounds_overlap(world->static_entries[i].bounds,b))continue;
            sid=(unsigned int)(uintptr_t)dGeomGetData(world->static_entries[i].geom);
            if(!sid||sid>world->static_serial)continue;
            shape=world->static_shapes[sid-1u];
            world_to_brush_local(shape,NULL,pt,loc);
            for(k=0u;k<shape->plane_count;++k){
                const double *face=shape->planes+4u*k;
                if(dot(face,loc)-face[3]>pad){inside=0;break;}
            }
            if(inside)return 1;
        }
        return 0;
    }
    return point_inside_static_bvh(world,node->left,pt,pad)||
        point_inside_static_bvh(world,node->right,pt,pad);
}

static int static_bvh_find_straddle(const rd_physics_world *world,unsigned int node_idx,
    const double seg_bounds[6],const double p_world[3],const double c_world[3],
    double c_radius,double c_shaft,const double c_axis_w[3],
    double out_n[3],double *io_best_need)
{
    const rd_static_node *node=world->static_nodes+node_idx;
    int hit=0;
    if(!bounds_overlap(node->bounds,seg_bounds))return 0;
    if(node->count){
        unsigned int i,k;
        for(i=node->first;i<node->first+node->count;++i){
            unsigned int sid;
            const rd_convex *shape;
            double pl[3],cl[3],max_p=-DBL_MAX,t_enter=0.0,t_exit=1.0;
            int enter_k=-1,miss=0;
            if(!bounds_overlap(world->static_entries[i].bounds,seg_bounds))continue;
            sid=(unsigned int)(uintptr_t)dGeomGetData(world->static_entries[i].geom);
            if(!sid||sid>world->static_serial)continue;
            shape=world->static_shapes[sid-1u];
            world_to_brush_local(shape,NULL,p_world,pl);
            world_to_brush_local(shape,NULL,c_world,cl);
            for(k=0u;k<shape->plane_count;++k){
                const double *face=shape->planes+4u*k;
                double sdp=dot(face,pl)-face[3];
                double sdc=dot(face,cl)-face[3];
                if(sdp>max_p)max_p=sdp;
                if(sdp>0.0&&sdc>0.0){miss=1;break;}
                if(sdp>0.0&&sdc<=0.0){
                    double t=sdp/(sdp-sdc);
                    if(t>t_enter){t_enter=t;enter_k=(int)k;}
                }else if(sdp<=0.0&&sdc>0.0){
                    double t=sdp/(sdp-sdc);
                    if(t<t_exit)t_exit=t;
                }
            }
            if(miss||max_p<=0.002||enter_k<0||t_enter>t_exit)continue;
            {
                const double *face=shape->planes+4u*(unsigned int)enter_k;
                double ext=c_radius+0.5*c_shaft*fabs(dot(face,c_axis_w));
                double sdc_e=dot(face,cl)-face[3];
                double need=(ext+0.002)-sdc_e;
                if(need>0.004&&need<=0.65&&need>*io_best_need){
                    *io_best_need=need;
                    memcpy(out_n,face,3*sizeof(double));
                    hit=1;
                }
            }
        }
        return hit;
    }
    if(static_bvh_find_straddle(world,node->left,seg_bounds,p_world,c_world,c_radius,c_shaft,c_axis_w,out_n,io_best_need))
        hit=1;
    if(static_bvh_find_straddle(world,node->right,seg_bounds,p_world,c_world,c_radius,c_shaft,c_axis_w,out_n,io_best_need))
        hit=1;
    return hit;
}

/* Prevent limbs from spawning or staying pinned across thin static walls/railings (8-16u).
 * Tests adjacent parent->child bone segments so legitimate ledge draping is unaffected. */
static int unstraddle_actor_static_walls(rd_physics_world *world,rd_physics_actor *actor,int is_birth,
    unsigned char has_plane[RD_SKIN_MAX_BODIES],double plane_n[RD_SKIN_MAX_BODIES][3],double plane_d[RD_SKIN_MAX_BODIES])
{
    unsigned int pass,max_passes=is_birth?3u:2u,i,ax,n;
    int any_shifted=0;
    if(!world||!actor||actor->frozen||actor->rig.body_count<6u||!world->static_count||!world->static_nodes)
        return 0;
    n=actor->rig.body_count;
    for(pass=0u;pass<max_passes;++pass){
        int pass_shifted=0;
        for(i=1u;i<n;++i){
            const rd_physics_body *b=actor->rig.bodies+i;
            int pi=b->parent;
            double pw[3],cw[3],axis_w[3],seg_b[6],out_n[3]={0,0,0},need=0.0,rad,sh;
            const dReal *grot;
            if(pi<0||!actor->bodies[i]||!actor->geoms[i]||!actor->bodies[pi]||!actor->geoms[pi])continue;
            if(!is_birth&&!dBodyIsEnabled(actor->bodies[i])&&!dBodyIsEnabled(actor->bodies[pi]))continue;
            rad=b->collider.radius?b->collider.radius:b->radius;
            sh=b->collider.radius?b->collider.shaft_length:b->shaft_length;
            rd_copy_dvec3(pw,dGeomGetPosition(actor->geoms[pi]));
            rd_copy_dvec3(cw,dGeomGetPosition(actor->geoms[i]));
            grot=dGeomGetRotation(actor->geoms[i]);
            for(ax=0u;ax<3u;++ax){
                double lo=pw[ax]<cw[ax]?pw[ax]:cw[ax];
                double hi=pw[ax]>cw[ax]?pw[ax]:cw[ax];
                axis_w[ax]=(double)grot[4u*ax+2u];
                seg_b[2u*ax]=lo-0.01;
                seg_b[2u*ax+1u]=hi+0.01;
            }
            if(!static_bvh_find_straddle(world,0u,seg_b,pw,cw,rad,sh,axis_w,out_n,&need))continue;
            if(is_birth&&actor->bodies[0]){
                double shift=need>0.35?0.35:need;
                double p0[3],p0_try[3];
                rd_copy_dvec3(p0,dBodyGetPosition(actor->bodies[0]));
                for(ax=0u;ax<3u;++ax)p0_try[ax]=p0[ax]+shift*out_n[ax];
                if(valid_vector(p0_try)&&!point_inside_static_bvh(world,0u,p0_try,0.06)){
                    unsigned int bi;
                    for(bi=0u;bi<n;++bi)if(actor->bodies[bi]){
                        double bp[3];
                        rd_copy_dvec3(bp,dBodyGetPosition(actor->bodies[bi]));
                        for(ax=0u;ax<3u;++ax)bp[ax]+=shift*out_n[ax];
                        if(valid_vector(bp))dBodySetPosition(actor->bodies[bi],bp[0],bp[1],bp[2]);
                    }
                    any_shifted=1;pass_shifted=1;
                    continue;
                }
            }
            {
                double bp[3],v[3],vn;
                rd_copy_dvec3(bp,dBodyGetPosition(actor->bodies[i]));
                for(ax=0u;ax<3u;++ax)bp[ax]+=need*out_n[ax];
                if(!valid_vector(bp))continue;
                dBodySetPosition(actor->bodies[i],bp[0],bp[1],bp[2]);
                if(!is_birth){
                    rd_copy_dvec3(v,dBodyGetLinearVel(actor->bodies[i]));
                    vn=dot(v,out_n);
                    if(vn<0.0){
                        for(ax=0u;ax<3u;++ax)v[ax]-=vn*out_n[ax];
                        if(valid_vector(v))dBodySetLinearVel(actor->bodies[i],v[0],v[1],v[2]);
                    }
                    if(has_plane&&plane_n&&plane_d){
                        has_plane[i]=1;
                        memcpy(plane_n[i],out_n,3*sizeof(double));
                        plane_d[i]=dot(out_n,bp);
                    }
                }
                any_shifted=1;pass_shifted=1;
            }
        }
        if(!pass_shifted)break;
    }
    return any_shifted;
}

/* Exact O(N) top-down tree anchor re-closure with uniform barrier-plane clearance.
 * Because the articulated ragdoll is a strict tree rooted at body 0 (pelvis), a single
 * top-down FK pass closes all 14 ball-joint anchors to 0.000u regardless of 40:1 mass
 * ratios; then uniformly translating the tree out of any violated non-opposing CCD
 * barrier plane keeps every limb outside 8u/16u walls/floors with zero anchor stretch! */
static void close_actor_anchors_after_ccd(const rd_physics_world *world,rd_physics_actor *actor,
    const unsigned char has_plane[RD_SKIN_MAX_BODIES],
    const double plane_n[RD_SKIN_MAX_BODIES][3],
    const double plane_d[RD_SKIN_MAX_BODIES])
{
    double pos[RD_SKIN_MAX_BODIES][3],q[RD_SKIN_MAX_BODIES][4],inv_m[RD_SKIN_MAX_BODIES];
    unsigned int i,j,pass,ax,n;
    int opposing=0;
    if(!world||!actor||actor->rig.body_count<2u)return;
    n=actor->rig.body_count;
    for(i=0u;i<n;++i){
        if(!actor->bodies[i]){inv_m[i]=0.0;continue;}
        rd_copy_dvec3(pos[i],dBodyGetPosition(actor->bodies[i]));
        rd_copy_dquat(q[i],dBodyGetQuaternion(actor->bodies[i]));
        inv_m[i]=(actor->rig.bodies[i].mass>1e-6)?(1.0/actor->rig.bodies[i].mass):0.0;
    }
    /* Detect true inward opposing pinch (closing doors or narrow corridor walls facing
     * inward toward each other), WITHOUT falsely treating outward-facing opposite sides
     * of a single thin static wall as a pinch! */
    for(i=0u;i<n&&!opposing;++i){
        if(!has_plane[i])continue;
        for(j=i+1u;j<n;++j){
            if(has_plane[j]&&dot(plane_n[i],plane_n[j])<-0.5){
                double sep[3];
                for(ax=0u;ax<3u;++ax)sep[ax]=pos[i][ax]-pos[j][ax];
                if(actor->mover_seen||dot(sep,plane_n[i])<=0.0){opposing=1;break;}
            }
        }
    }
    /* Step 1: Exact top-down FK anchor closure (root = body 0). Every anchor gap -> 0.000u. */
    for(i=1u;i<n;++i){
        const rd_physics_body *b=actor->rig.bodies+i;
        int pi=b->parent;
        double pa[3],ca[3];
        if(pi<0||!actor->bodies[i]||!actor->bodies[pi])continue;
        rotate(q[pi],b->parent_anchor,pa);
        rotate(q[i],b->child_anchor,ca);
        for(ax=0u;ax<3u;++ax)pos[i][ax]=pos[pi][ax]+pa[ax]-ca[ax];
    }
    /* Step 2: Uniformly translate the closed tree out of any violated barrier plane
     * (preserves 0.000u anchor closure across all 14 joints AND keeps every body outside
     * the barrier without pulling any limb across a thin 8u wall/floor). */
    if(!opposing){
        for(pass=0u;pass<3u;++pass){
            double best_def=0.0;
            int best_i=-1;
            for(i=0u;i<n;++i){
                double def;
                if(!has_plane[i]||!actor->bodies[i])continue;
                def=plane_d[i]-dot(plane_n[i],pos[i]);
                if(def>best_def){best_def=def;best_i=(int)i;}
            }
            if(best_i<0||best_def<=1e-6)break;
            for(i=0u;i<n;++i)if(actor->bodies[i]){
                for(ax=0u;ax<3u;++ax)pos[i][ax]+=best_def*plane_n[best_i][ax];
            }
        }
    }
    for(i=0u;i<n;++i){
        if(!actor->bodies[i]||!valid_vector(pos[i]))continue;
        dBodySetPosition(actor->bodies[i],pos[i][0],pos[i][1],pos[i][2]);
        if(has_plane[i]){
            double v[3],vn;
            rd_copy_dvec3(v,dBodyGetLinearVel(actor->bodies[i]));
            vn=dot(v,plane_n[i]);
            if(vn<0.0){
                for(ax=0u;ax<3u;++ax)v[ax]-=vn*plane_n[i][ax];
                if(valid_vector(v))dBodySetLinearVel(actor->bodies[i],v[0],v[1],v[2]);
            }
        }
    }
    /* Step 3: Remove residual separating anchor velocity so next substep does not re-stretch. */
    for(i=1u;i<n;++i){
        const rd_physics_body *b=actor->rig.bodies+i;
        int pi=b->parent;
        double vp[3],vi[3],pa[3],ca[3],wp_v[3],wi_v[3],rp[3],ri[3],dv[3],dir[3],dlen,vsep,wp,wi,wsum;
        if(pi<0||!actor->bodies[i]||!actor->bodies[pi])continue;
        rotate(q[pi],b->parent_anchor,pa);
        rotate(q[i],b->child_anchor,ca);
        for(ax=0u;ax<3u;++ax)dir[ax]=pos[i][ax]-pos[pi][ax];
        dlen=length(dir);
        if(dlen<1e-6)continue;
        for(ax=0u;ax<3u;++ax)dir[ax]/=dlen;
        rd_copy_dvec3(vp,dBodyGetLinearVel(actor->bodies[pi]));
        rd_copy_dvec3(vi,dBodyGetLinearVel(actor->bodies[i]));
        rd_copy_dvec3(wp_v,dBodyGetAngularVel(actor->bodies[pi]));
        rd_copy_dvec3(wi_v,dBodyGetAngularVel(actor->bodies[i]));
        cross(wp_v,pa,rp);
        cross(wi_v,ca,ri);
        for(ax=0u;ax<3u;++ax)dv[ax]=(vi[ax]+ri[ax])-(vp[ax]+rp[ax]);
        vsep=dot(dv,dir);
        if(vsep<=0.0)continue;
        wp=inv_m[pi];wi=inv_m[i];wsum=wp+wi;
        if(wsum<=0.0)continue;
        for(ax=0u;ax<3u;++ax){
            vp[ax]+=vsep*(wp/wsum)*dir[ax];
            vi[ax]-=vsep*(wi/wsum)*dir[ax];
        }
        if(has_plane[pi]){
            double vn=dot(vp,plane_n[pi]);
            if(vn<0.0)for(ax=0u;ax<3u;++ax)vp[ax]-=vn*plane_n[pi][ax];
        }
        if(has_plane[i]){
            double vn=dot(vi,plane_n[i]);
            if(vn<0.0)for(ax=0u;ax<3u;++ax)vi[ax]-=vn*plane_n[i][ax];
        }
        if(valid_vector(vp))dBodySetLinearVel(actor->bodies[pi],vp[0],vp[1],vp[2]);
        if(valid_vector(vi))dBodySetLinearVel(actor->bodies[i],vi[0],vi[1],vi[2]);
    }
}

static unsigned int compute_adaptive_substeps(const rd_physics_world *world)
{
    double max_dyn=0.0,max_core=0.0,max_mov=0.0,closing;
    unsigned int slot,i,eff,active_actors=0u;
    int any_tracking=0;
    const rd_physics_mover *m;
    const rd_physics_dormant *p;
    for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot){
        const rd_physics_actor *a=world->actors[slot];
        int any_en=0;
        if(!a||a->frozen)continue;
        if(a->tuning.animation_tracking&&a->reference_valid&&tracking_strength(a)>0.0)any_tracking=1;
        for(i=0;i<a->rig.body_count;++i)if(a->bodies[i]&&dBodyIsEnabled(a->bodies[i])){
            double vb[3],spd;
            any_en=1;
            spd=length(rd_dvec3(dBodyGetLinearVel(a->bodies[i]),vb));
            if(spd>max_dyn)max_dyn=spd;
            if(i<=1u&&spd>max_core)max_core=spd;
        }
        if(any_en)++active_actors;
    }
    for(p=world->dormant;p;p=p->next)if(p->rigid&&dBodyIsEnabled(p->rigid)){
        double vb[3],spd=length(rd_dvec3(dBodyGetLinearVel(p->rigid),vb));
        if(spd>max_dyn)max_dyn=spd;
    }
    for(m=world->movers;m;m=m->next){
        double spd=length(m->linear)+length(m->angular)*0.5;
        if(spd>max_mov)max_mov=spd;
    }
    closing=max_dyn+max_mov;
    /* Candidate 4-B: calm free ragdolls run at 1 substep (120Hz, dt=8.33ms);
     * active PD tracking runs >=2 substeps; high-speed blasts (>570 u/s) and
     * fast movers (>118 u/s) smoothly up-step 2..12 with ERP invariance.
     * In large (>8 actor) static pileups whose cores are calm, ignore brief
     * single-extremity pinch spikes >2 substeps to bound worst-case p99 CPU. */
    if(world->config.substeps==1u){
        if(!any_tracking&&closing<=14.5&&max_mov<=3.0)return 1u;
        eff=(closing<=16.5&&max_mov<=4.0)?2u:(unsigned int)ceil(closing/6.35);
        if(eff<2u)eff=2u;
        if(active_actors>8u&&max_mov<=3.0&&max_core<=14.5&&eff>2u)eff=2u;
        if(closing>50.0){if(eff>12u)eff=12u;}
        else{if(eff>8u)eff=8u;}
        return eff;
    }
    if(closing<=16.5&&max_mov<=4.0)return world->config.substeps;
    eff=(unsigned int)ceil(closing/6.35);
    if(eff<world->config.substeps)eff=world->config.substeps;
    if(active_actors>8u&&max_mov<=3.0&&max_core<=14.5&&eff>world->config.substeps)eff=world->config.substeps;
    if(closing>50.0){if(eff>12u)eff=12u;}
    else{if(eff>8u)eff=8u;}
    return eff;
}

static uint64_t profile_ticks(void)
{
#ifdef _WIN32
    LARGE_INTEGER now;
    return QueryPerformanceCounter(&now)?(uint64_t)now.QuadPart:0;
#else
    struct timespec ts;
    return clock_gettime(CLOCK_MONOTONIC,&ts)==0?
        (uint64_t)ts.tv_sec*UINT64_C(1000000000)+(uint64_t)ts.tv_nsec:0;
#endif
}

int rd_physics_tick_owned(rd_physics_world *world,rd_physics_retire_fn retire,void *context)
{
    unsigned int step,slot,i,eff_substeps;
    double dt;
    rd_physics_profile *profile=world?world->profile:NULL;
    uint64_t tick_start=profile?profile_ticks():0;
    uint64_t section=0;
    if(!world||!rd_physics_prepare(world)||!movers_begin(world))return 0;
    if(profile)section=profile_ticks();
    for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot){
        rd_physics_actor *actor=world->actors[slot];
        if(actor&&!actor->frozen&&!update_motor_inertia(actor)&&
            (!retire||!retire(context,actor,NULL)))return 0;
    }
    if(profile)profile->drive+=profile_ticks()-section;
    {rd_physics_dormant *p;for(p=world->dormant;p;p=p->next)p->contact=0;}
    eff_substeps=compute_adaptive_substeps(world);
    world->last_substeps=eff_substeps;
    dt=RD_STEP_SECONDS/(double)eff_substeps;
    {
        if(world->config.substeps==1u&&eff_substeps>=2u){
            double erp_scale=2.0/(double)eff_substeps;
            dWorldSetERP(world->world,0.252*erp_scale);
            world->cur_contact_erp=world->config.contact_erp*erp_scale;
        }else{
            double erp_scale=(double)world->config.substeps/(double)eff_substeps;
            dWorldSetERP(world->world,world->base_world_erp*erp_scale);
            world->cur_contact_erp=world->config.contact_erp*erp_scale;
        }
    }
    for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot)if(world->actors[slot]){
        rd_physics_actor *actor=world->actors[slot];
        rd_copy_dvec3(actor->root_step_origin,dBodyGetPosition(actor->bodies[0]));
        if(actor->carrier_valid)memset(actor->carrier_offset,0,sizeof actor->carrier_offset);
    }
    for(step=0;step<eff_substeps;++step) {
        world->wake_count=0;
        world->carrier_contact_count=0;world->carrier_contact_failed=0;world->carrier_contacts_enabled=0;
        if(world->carrier_contact_policy)for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot){
            rd_physics_actor *a=world->actors[slot];
            if(a&&a->carrier_valid&&!a->frozen){world->carrier_contacts_enabled=1;break;}
        }
        movers_substep(world,(double)step/(double)eff_substeps,(double)(step+1)/(double)eff_substeps);
        {
            rd_physics_dormant *body=world->dormant;
            while(body){
                rd_physics_dormant *next=body->next;
                body->contact_seen=0;body->crushed=0;
                if(body->rigid){
                    rd_copy_dvec3(body->prev_pos,dBodyGetPosition(body->rigid));
                    apply_water_buoyancy_and_drag(world,body->rigid,dt);
                }
                if(body->rigid&&!rigid_gravity(world,body,dt)&&
                    (!retire||!retire(context,NULL,body)))return 0;
                body=next;
            }
        }
        if(profile)section=profile_ticks();
        for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot)
            if(world->actors[slot]){
                rd_physics_actor *actor=world->actors[slot];
#ifdef RD_TRACKING_DIAGNOSTICS
                memset(&actor->root_feedback,0,sizeof actor->root_feedback);
#endif
                if(actor->carrier_valid)memset(&actor->root_feedback,0,sizeof actor->root_feedback);
                actor->reference_fraction=(double)step/(double)eff_substeps;actor->next_supported=0;
                actor->reference_rotation_valid=0;
                memset(actor->body_contact_n,0,sizeof actor->body_contact_n);
                memset(actor->body_contact_count,0,sizeof actor->body_contact_count);
                memset(actor->body_first_n,0,sizeof actor->body_first_n);
                memset(actor->body_crushed,0,sizeof actor->body_crushed);
                actor->mover_seen=0;actor->actor_crushed=0;
                if(!actor->frozen){
                    int driven=0;
                    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]&&actor->geoms[i]){
                        rd_copy_dvec3(actor->prev_pos[i],dGeomGetPosition(actor->geoms[i]));
                        apply_water_buoyancy_and_drag(world,actor->bodies[i],dt);
                    }
                    if(actor->carrier_valid){
                        actor->carrier_mass=horizontal_momentum(actor,actor->carrier_momentum);
                        actor->carrier_sub[0]=actor->carrier_sub[1]=0;
                    }
                    if((!actor->carrier_valid||(actor->carrier_mass>0&&finite_value(actor->carrier_mass)))&&
                        actor_gravity(world,actor,dt))driven=drive_actor(world,actor,dt);
                    if(driven<0||(!driven&&(!retire||!retire(context,actor,NULL))))return 0;
                }
#ifdef RD_SPEED_PEAK_PROBE
                if(world->actors[slot]==actor){
                    memset(actor->speed_probe,0,sizeof actor->speed_probe);
                    memset(actor->ball_feedback,0,sizeof actor->ball_feedback);
                    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]){
                        rd_speed_probe_step *sample=actor->speed_probe+i;
                        memcpy(sample->velocity_before,dBodyGetLinearVel(actor->bodies[i]),sizeof sample->velocity_before);
                        sample->speed_before_solve=length(sample->velocity_before);
                        sample->spin_before_solve=length(dBodyGetAngularVel(actor->bodies[i]));
                    }
                }
#endif
            }
        if(profile){uint64_t now=profile_ticks();profile->drive+=now-section;section=now;}
        dSpaceCollide(world->space,world,near_callback);
        if(world->movers)dSpaceCollide2((dGeomID)world->space,(dGeomID)world->moving_space,world,near_callback);
        /* Cache active actor & geom AABBs once per substep for BOTH exact aggregate-AABB
         * active-vs-dormant broadphase AND static BVH queries (zero duplicate dGeomGetAABB!). */
        {
            double act_agg[RD_PHYSICS_MAX_ACTORS][6];
            double act_gaabb[RD_PHYSICS_MAX_ACTORS][RD_SKIN_MAX_BODIES][6];
            unsigned char act_has[RD_PHYSICS_MAX_ACTORS],act_en[RD_PHYSICS_MAX_ACTORS];
            unsigned int gi,gj,ax;
            if(world->dormant||world->static_count){
                for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot){
                    rd_physics_actor *actor=world->actors[slot];
                    act_has[slot]=0;act_en[slot]=0;
                    if(!actor||actor->frozen)continue;
                    for(gi=0;gi<actor->rig.body_count;++gi)if(actor->bodies[gi]&&actor->geoms[gi]){
                        dReal rb[6];double db[6];
                        int en=dBodyIsEnabled(actor->bodies[gi])?1:0;
                        if(!en&&!world->dormant)continue;
                        dGeomGetAABB(actor->geoms[gi],rb);rd_copy_aabb(db,rb);
                        memcpy(act_gaabb[slot][gi],db,sizeof db);
                        if(en)act_en[slot]=1;
                        if(!act_has[slot]){memcpy(act_agg[slot],db,sizeof db);act_has[slot]=1;}
                        else{
                            for(ax=0;ax<3;++ax){
                                if(db[2*ax]<act_agg[slot][2*ax])act_agg[slot][2*ax]=db[2*ax];
                                if(db[2*ax+1]>act_agg[slot][2*ax+1])act_agg[slot][2*ax+1]=db[2*ax+1];
                            }
                        }
                    }
                }
            }
            if(world->dormant){
                rd_physics_dormant *dlist[64];
                double dorm_agg[64][6];
                double dorm_gaabb[64][RD_SKIN_MAX_BODIES][6];
                unsigned char dorm_has[64],dorm_en[64];
                unsigned int dcount=0,di,dj;
                rd_physics_dormant *p;
                for(p=world->dormant;p&&dcount<64;++dcount,p=p->next){
                    dlist[dcount]=p;dorm_has[dcount]=0;
                    dorm_en[dcount]=(p->rigid&&dBodyIsEnabled(p->rigid))?1:0;
                    for(gi=0;gi<RD_SKIN_MAX_BODIES;++gi)if(p->geoms[gi]){
                        dReal rb[6];double db[6];
                        dGeomGetAABB(p->geoms[gi],rb);rd_copy_aabb(db,rb);
                        memcpy(dorm_gaabb[dcount][gi],db,sizeof db);
                        if(!dorm_has[dcount]){memcpy(dorm_agg[dcount],db,sizeof db);dorm_has[dcount]=1;}
                        else{
                            for(ax=0;ax<3;++ax){
                                if(db[2*ax]<dorm_agg[dcount][2*ax])dorm_agg[dcount][2*ax]=db[2*ax];
                                if(db[2*ax+1]>dorm_agg[dcount][2*ax+1])dorm_agg[dcount][2*ax+1]=db[2*ax+1];
                            }
                        }
                    }
                }
                if(p){
                    dSpaceCollide2((dGeomID)world->space,(dGeomID)world->dormant_space,world,near_callback);
                    if(world->rigid_count)dSpaceCollide(world->dormant_space,world,near_callback);
                }else{
                    for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot)if(act_has[slot]){
                        rd_physics_actor *actor=world->actors[slot];
                        for(di=0;di<dcount;++di)if(dorm_has[di]&&(act_en[slot]||dorm_en[di])&&bounds_overlap(act_agg[slot],dorm_agg[di])){
                            rd_physics_dormant *dp=dlist[di];
                            for(gi=0;gi<actor->rig.body_count;++gi)if(actor->bodies[gi]&&actor->geoms[gi]&&
                                bounds_overlap(act_gaabb[slot][gi],dorm_agg[di])){
                                int ge=dBodyIsEnabled(actor->bodies[gi]);
                                if(!ge&&!dorm_en[di])continue;
                                for(gj=0;gj<RD_SKIN_MAX_BODIES;++gj)if(dp->geoms[gj]&&
                                    bounds_overlap(act_gaabb[slot][gi],dorm_gaabb[di][gj])){
                                    near_callback(world,actor->geoms[gi],dp->geoms[gj]);
                                }
                            }
                        }
                    }
                    if(world->rigid_count){
                        for(di=0;di<dcount;++di)if(dorm_has[di]){
                            rd_physics_dormant *dp1=dlist[di];
                            for(dj=di+1;dj<dcount;++dj)if(dorm_has[dj]&&(dorm_en[di]||dorm_en[dj])&&
                                bounds_overlap(dorm_agg[di],dorm_agg[dj])){
                                rd_physics_dormant *dp2=dlist[dj];
                                for(gi=0;gi<RD_SKIN_MAX_BODIES;++gi)if(dp1->geoms[gi]&&
                                    bounds_overlap(dorm_gaabb[di][gi],dorm_agg[dj])){
                                    for(gj=0;gj<RD_SKIN_MAX_BODIES;++gj)if(dp2->geoms[gj]&&
                                        bounds_overlap(dorm_gaabb[di][gi],dorm_gaabb[dj][gj])){
                                        near_callback(world,dp1->geoms[gi],dp2->geoms[gj]);
                                    }
                                }
                            }
                        }
                    }
                }
                if(world->rigid_count&&world->movers)
                    dSpaceCollide2((dGeomID)world->dormant_space,(dGeomID)world->moving_space,world,near_callback);
                if(profile){uint64_t now=profile_ticks();profile->dynamic_contacts+=now-section;section=now;}
                if(world->rigid_count&&world->static_count){
                    if(!p){
                        for(di=0;di<dcount;++di)if(dorm_en[di]&&dorm_has[di]&&
                            bounds_overlap(world->static_nodes[0].bounds,dorm_agg[di])){
                            rd_physics_dormant *dp=dlist[di];
                            for(gi=0;gi<dp->count;++gi)if(dp->geoms[gi])
                                static_collide(world,0,dp->geoms[gi],dorm_gaabb[di][gi]);
                        }
                    }else{
                        for(p=world->dormant;p;p=p->next)if(p->rigid&&dBodyIsEnabled(p->rigid))
                            for(i=0;i<p->count;++i)if(p->geoms[i]){dReal bounds[6];double dbounds[6];dGeomGetAABB(p->geoms[i],bounds);rd_copy_aabb(dbounds,bounds);static_collide(world,0,p->geoms[i],dbounds);}
                    }
                }
            }else{
                if(profile){uint64_t now=profile_ticks();profile->dynamic_contacts+=now-section;section=now;}
            }
            if(world->static_count)for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot)if(act_en[slot]&&act_has[slot]&&
                bounds_overlap(world->static_nodes[0].bounds,act_agg[slot])){
                rd_physics_actor *actor=world->actors[slot];
                for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]&&dBodyIsEnabled(actor->bodies[i])){
                    static_collide(world,0,actor->geoms[i],act_gaabb[slot][i]);
                }
            }
        }
        if(profile){uint64_t now=profile_ticks();profile->static_contacts+=now-section;section=now;}
        if(world->carrier_contact_failed){dJointGroupEmpty(world->contacts);return 0;}
        carrier_contacts_prepare(world);
        if(profile){uint64_t now=profile_ticks();profile->carrier+=now-section;section=now;}
        if(!dWorldQuickStep(world->world,dt)){
            dJointGroupEmpty(world->contacts);
            return 0;
        }
        if(profile){uint64_t now=profile_ticks();profile->quick_step+=now-section;section=now;}
        if(!carrier_contacts_apply(world,dt)){
            dJointGroupEmpty(world->contacts);
            return 0;
        }
        if(profile){profile->carrier+=profile_ticks()-section;++profile->substeps;}
        for(i=0;i<world->wake_count;++i){
            rd_wake_feedback *f=world->wake_contacts+i;rd_physics_dormant *p=f->owner;
            const dReal *force=f->side?f->feedback.f1:f->feedback.f2;double weight=0;unsigned int j;
            for(j=0;j<3;++j){double impulse=-force[j]*dt;p->impulse[j]+=impulse;weight+=impulse*impulse;}
            if(weight>p->weight){p->weight=weight;p->body=f->body;memcpy(p->point,f->point,sizeof p->point);}p->hit=1;
        }
        dJointGroupEmpty(world->contacts);
        {
            rd_physics_dormant *body=world->dormant;
            while(body){
                rd_physics_dormant *next=body->next;
                if(body->rigid&&dBodyIsEnabled(body->rigid)){
                    int pinched=body->crushed;
                    int has_mn=body->contact_seen;
                    double mn[3];
                    if(has_mn)memcpy(mn,body->first_n,sizeof mn);
                    if(world->movers){
                        unsigned int gi;
                        for(gi=0;gi<body->count;++gi)if(body->geoms[gi]&&dGeomGetClass(body->geoms[gi])==dCapsuleClass){
                            dReal rr,sr;
                            double gprev[3];
                            dGeomCapsuleGetParams(body->geoms[gi],&rr,&sr);
                            rd_copy_dvec3(gprev,dGeomGetPosition(body->geoms[gi]));
                            {
                                unsigned int ax;
                                double cur_c[3];
                                rd_copy_dvec3(cur_c,dBodyGetPosition(body->rigid));
                                for(ax=0;ax<3;++ax)gprev[ax]+=body->prev_pos[ax]-cur_c[ax];
                            }
                            if(swept_ccd_body(world,body->rigid,body->geoms[gi],gprev,(double)rr,(double)sr,
                                (pinched||body->crush_cooldown>0u),&has_mn,mn,NULL,NULL,NULL))
                                pinched=1;
                        }
                    }
                    if(pinched)body->crush_cooldown=4u;
                    else if(body->crush_cooldown>0u)--body->crush_cooldown;
                    /* Handle opposing-mover pinch in-place (zero vertical roof teleportation!):
                     * compliant soft_cfm / zero soft_erp + gentle velocity cap prevents launch. */
                    if(pinched||body->crush_cooldown>0u){
                        double v[3],w[3],spd,wspd;
                        rd_copy_dvec3(v,dBodyGetLinearVel(body->rigid));
                        rd_copy_dvec3(w,dBodyGetAngularVel(body->rigid));
                        if(pinched){
                            v[0]*=0.5;v[1]*=0.5;v[2]*=0.5;
                            w[0]*=0.5;w[1]*=0.5;w[2]*=0.5;
                        }
                        spd=length(v);
                        if(spd>7.5){double s=7.5/spd;v[0]*=s;v[1]*=s;v[2]*=s;}
                        wspd=length(w);
                        if(wspd>12.0){double s=12.0/wspd;w[0]*=s;w[1]*=s;w[2]*=s;}
                        if(valid_vector(v))dBodySetLinearVel(body->rigid,v[0],v[1],v[2]);
                        if(valid_vector(w))dBodySetAngularVel(body->rigid,w[0],w[1],w[2]);
                    }
                }
                if(body->rigid&&!finish_rigid_substep(world,body)&&
                    (!retire||!retire(context,NULL,body)))return 0;
                body=next;
            }
        }
        for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot){
            rd_physics_actor *actor=world->actors[slot];
            if(actor&&!actor->frozen){
                int any_crushed=actor->actor_crushed;
                int has_mn=actor->mover_seen;
                int any_ccd_shifted=0;
                int mover_crush=0;
                double mn[3];
                unsigned char has_plane[RD_SKIN_MAX_BODIES];
                double plane_n[RD_SKIN_MAX_BODIES][3];
                double plane_d[RD_SKIN_MAX_BODIES];
                if(has_mn)memcpy(mn,actor->mover_first_n,sizeof mn);
                memset(has_plane,0,sizeof has_plane);
                /* 1. Enforce joint limit cones first. */
                enforce_joint_limits_post_step(world,actor);
                /* 2. Run swept CCD against static BVH and movers. */
                {
                    int any_static_contact=0;
                    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]&&actor->geoms[i]){
                        const rd_physics_body *b=actor->rig.bodies+i;
                        double rad=b->collider.radius?b->collider.radius:b->radius;
                        double sh=b->collider.radius?b->collider.shaft_length:b->shaft_length;
                        int shifted_i=0;
                        double pn_i[3]={0,0,0},pd_i=0.0;
                        if(actor->body_contact_count[i]>0u)any_static_contact=1;
                        if(actor->body_crushed[i])any_crushed=1;
                        if(swept_ccd_body(world,actor->bodies[i],actor->geoms[i],actor->prev_pos[i],rad,sh,
                            (any_crushed||actor->crush_cooldown>0u),&has_mn,mn,&shifted_i,pn_i,&pd_i))
                            any_crushed=1;
                        if(shifted_i){
                            any_ccd_shifted=1;
                            has_plane[i]=1;
                            memcpy(plane_n[i],pn_i,sizeof pn_i);
                            plane_d[i]=pd_i;
                        }
                    }
                    /* 2b. Rescue any limb that crossed through a thin static wall/railing. */
                    if(!any_crushed&&(any_ccd_shifted||any_static_contact)&&
                       unstraddle_actor_static_walls(world,actor,0,has_plane,plane_n,plane_d))
                        any_ccd_shifted=1;
                }
                /* 3. If swept CCD shifted any body OR an impact stretched any ball joint past
                 * 0.728u (0.87u during active PD tracking), close connected anchors top-down
                 * against barrier planes and re-verify no limb was pulled into a brush! */
                {
                    int need_anchor_close=any_ccd_shifted;
                    if(!need_anchor_close&&actor->rig.body_count>=2u&&actor->bodies[0]&&dBodyIsEnabled(actor->bodies[0])){
                        int is_tracking=(actor->tuning.animation_tracking&&actor->reference_valid&&tracking_strength(actor)>0.0);
                        double gap_thresh=is_tracking?0.022:0.0185;
                        double gap_thresh2=gap_thresh*gap_thresh;
                        for(i=1u;i<actor->rig.body_count;++i)if(actor->joints[i]){
                            dVector3 a,b_anc;double dx,dy,dz;
                            dJointGetBallAnchor(actor->joints[i],a);
                            dJointGetBallAnchor2(actor->joints[i],b_anc);
                            dx=(double)a[0]-(double)b_anc[0];
                            dy=(double)a[1]-(double)b_anc[1];
                            dz=(double)a[2]-(double)b_anc[2];
                            if(dx*dx+dy*dy+dz*dz>gap_thresh2){need_anchor_close=1;break;}
                        }
                    }
                    if(need_anchor_close){
                        int secondary_shift=0;
                        for(i=0u;i<actor->rig.body_count;++i)if(!has_plane[i]&&actor->bodies[i]&&actor->body_contact_count[i]>0u){
                            double cnlen=length(actor->body_contact_n[i]);
                            if(cnlen>0.5){
                                double bp[3];
                                unsigned int ax;
                                rd_copy_dvec3(bp,dBodyGetPosition(actor->bodies[i]));
                                for(ax=0u;ax<3u;++ax)plane_n[i][ax]=actor->body_contact_n[i][ax]/cnlen;
                                plane_d[i]=dot(plane_n[i],bp);
                                has_plane[i]=1;
                            }
                        }
                        close_actor_anchors_after_ccd(world,actor,has_plane,plane_n,plane_d);
                        /* Re-check swept CCD on bodies that moved during closure so closure can
                         * never pull a thin limb across an 8u wall/floor; if any clamped, re-close! */
                        for(i=0u;i<actor->rig.body_count;++i)if(actor->bodies[i]&&actor->geoms[i]){
                            const rd_physics_body *b=actor->rig.bodies+i;
                            double rad=b->collider.radius?b->collider.radius:b->radius;
                            double sh=b->collider.radius?b->collider.shaft_length:b->shaft_length;
                            int shifted_i=0;
                            double pn_i[3]={0,0,0},pd_i=0.0;
                            if(swept_ccd_body(world,actor->bodies[i],actor->geoms[i],actor->prev_pos[i],rad,sh,
                                (any_crushed||actor->crush_cooldown>0u),&has_mn,mn,&shifted_i,pn_i,&pd_i))
                                any_crushed=1;
                            if(shifted_i){
                                secondary_shift=1;
                                has_plane[i]=1;
                                memcpy(plane_n[i],pn_i,sizeof pn_i);
                                plane_d[i]=pd_i;
                            }
                        }
                        if(secondary_shift)
                            close_actor_anchors_after_ccd(world,actor,has_plane,plane_n,plane_d);
                    }
                }
                /* Handle opposing-mover pinch honestly in-place (zero vertical roof teleport!). */
                mover_crush=(any_crushed&&has_mn)?1:0;
                if(mover_crush)actor->crush_cooldown=4u;
                else if(actor->crush_cooldown>0u)--actor->crush_cooldown;
                if(mover_crush||actor->crush_cooldown>0u){
                    for(i=0;i<actor->rig.body_count;++i)if(actor->bodies[i]){
                        double v[3],w[3],spd,wspd;
                        rd_copy_dvec3(v,dBodyGetLinearVel(actor->bodies[i]));
                        rd_copy_dvec3(w,dBodyGetAngularVel(actor->bodies[i]));
                        if(mover_crush){
                            v[0]*=0.35;v[1]*=0.35;v[2]*=0.35;
                            w[0]*=0.35;w[1]*=0.35;w[2]*=0.35;
                        }
                        spd=length(v);
                        if(spd>6.4){double s=6.4/spd;v[0]*=s;v[1]*=s;v[2]*=s;}
                        wspd=length(w);
                        if(wspd>12.0){double s=12.0/wspd;w[0]*=s;w[1]*=s;w[2]*=s;}
                        if(valid_vector(v))dBodySetLinearVel(actor->bodies[i],v[0],v[1],v[2]);
                        if(valid_vector(w))dBodySetAngularVel(actor->bodies[i],w[0],w[1],w[2]);
                    }
                }
                if(!finish_actor_substep(world,actor,dt)&&
                    (!retire||!retire(context,actor,NULL)))return 0;
            }
        }
        /* Runtime handover occurs between fixed ticks. Preserve all substep
         * motion and gravity age through that boundary, rather than disabling
         * limbs mid-tick and losing the remaining trajectory before transfer. */
        if(step+1==eff_substeps)for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot){
            rd_physics_actor *actor=world->actors[slot];
            if(actor&&!actor->frozen&&actor->tuning.freeze_time>0&&
                actor->gravity_age+RD_STEP_SECONDS*1e-8>=actor->tuning.freeze_time)freeze_actor(actor);
        }
        ++world->stats.steps;
    }
    {rd_physics_dormant *p;for(p=world->dormant;p;p=p->next){rd_rigid_touch **at=&p->touches;p->was_contact=p->contact;
        while(*at){rd_rigid_touch *t=*at;t->eligible=0;
            if(p->rigid&&t->other&&!dBodyIsEnabled(p->rigid)&&!dBodyIsEnabled(t->other))t->seen=world->stats.steps;
            if(world->stats.steps-t->seen>6*world->config.substeps){*at=t->next;free(t);}else at=&t->next;}
    }}
    {rd_physics_mover *mover;for(mover=world->movers;mover;mover=mover->next){
        mover_place(mover,&mover->target);mover->pose=mover->target;
        dBodySetLinearVel(mover->body,0,0,0);dBodySetAngularVel(mover->body,0,0,0);
    }}
    if(profile)profile->physics+=profile_ticks()-tick_start;
    return 1;
}
int rd_physics_tick(rd_physics_world *world)
{
    return rd_physics_tick_owned(world,NULL,NULL);
}

int rd_physics_read_actor(const rd_physics_actor *actor,rd_skin_pose *poses,unsigned int count)
{
    unsigned int i;
    if(!actor || !poses || count!=actor->rig.body_count) return 0;
    for(i=0;i<count;++i) {
        if(!actor->bodies[i]){poses[i]=actor->removed_poses[i];continue;}
        rd_copy_dvec3(poses[i].position,dBodyGetPosition(actor->bodies[i]));
        rd_copy_dquat(poses[i].rotation,dBodyGetQuaternion(actor->bodies[i]));
    }
    return 1;
}
int rd_physics_read_initial(const rd_physics_actor *actor,rd_physics_initial *out,unsigned int count)
{
    rd_skin_pose poses[RD_SKIN_MAX_BODIES];unsigned int i;
    if(!actor||!out||!rd_physics_read_actor(actor,poses,count))return 0;
    for(i=0;i<count;++i){out[i].pose=poses[i];memset(out[i].linear_velocity,0,sizeof out[i].linear_velocity);
        memset(out[i].angular_velocity,0,sizeof out[i].angular_velocity);
        if(actor->bodies[i]){
            if(actor->frozen){
                memcpy(out[i].linear_velocity,actor->expiry_velocity[i],3*sizeof(double));
                memcpy(out[i].angular_velocity,actor->expiry_velocity[i]+3,3*sizeof(double));
            }else{
                rd_copy_dvec3(out[i].linear_velocity,dBodyGetLinearVel(actor->bodies[i]));
                rd_copy_dvec3(out[i].angular_velocity,dBodyGetAngularVel(actor->bodies[i]));
            }
        }
    }return 1;
}
int rd_physics_actor_frozen(const rd_physics_actor *actor)
{return actor&&actor->frozen;}
int rd_physics_actor_supported(const rd_physics_actor *actor)
{return actor&&!actor->frozen&&actor->supported;}
void rd_physics_freeze_actor_now(rd_physics_actor *actor)
{if(actor&&!actor->frozen)freeze_actor(actor);}
int rd_physics_actor_sleeping(const rd_physics_actor *actor)
{
    unsigned int i;
    if(!actor) return 0;
    for(i=0;i<actor->rig.body_count;++i) if(actor->bodies[i]&&dBodyIsEnabled(actor->bodies[i])) return 0;
    return 1;
}
int rd_physics_read_body_stats(const rd_physics_actor *actor,unsigned int body,rd_physics_body_stats *stats)
{
    if(!actor || !stats || body>=actor->rig.body_count || !actor->bodies[body]) return 0;
    *stats=actor->stats[body];
    return 1;
}
void rd_physics_read_stats(const rd_physics_world *world,rd_physics_stats *stats)
{
    if(world && stats) *stats=world->stats;
}
int rd_physics_world_sleeping(const rd_physics_world *world)
{
    unsigned int slot,k;const rd_physics_dormant *p;const rd_physics_mover *m;
    if(!world)return 1;
    for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot){
        const rd_physics_actor *a=world->actors[slot];
        if(a&&!a->frozen&&!rd_physics_actor_sleeping(a))return 0;
    }
    for(p=world->dormant;p;p=p->next)if(p->rigid&&dBodyIsEnabled(p->rigid))return 0;
    for(m=world->movers;m;m=m->next){
        double qdot=0.0;
        for(k=0;k<3;++k)if(fabs(m->pose.position[k]-m->target.position[k])>1e-9)return 0;
        for(k=0;k<4;++k)qdot+=m->pose.rotation[k]*m->target.rotation[k];
        if(fabs(qdot)<1.0-1e-9)return 0;
    }
    return 1;
}
void rd_physics_advance_sleeping_ages(rd_physics_world *world,double dt)
{
    unsigned int slot;rd_physics_dormant *p;
    if(!world||!finite_value(dt)||dt<=0.0)return;
    for(slot=0;slot<RD_PHYSICS_MAX_ACTORS;++slot){
        rd_physics_actor *a=world->actors[slot];
        if(a&&!a->frozen){a->age+=dt;a->gravity_age+=dt;}
    }
    for(p=world->dormant;p;p=p->next)if(p->rigid)p->gravity_age+=dt;
}
unsigned int rd_physics_last_substeps(const rd_physics_world *world)
{
    return world?world->last_substeps:0u;
}
