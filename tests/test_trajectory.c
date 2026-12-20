#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "trajectory_limiter.h"

static void same_motion(const TrajectoryLimiter *a, const TrajectoryLimiter *b)
{
    assert(a->max_vel==b->max_vel && a->max_accel==b->max_accel);
    assert(a->current_pos==b->current_pos && a->target_pos==b->target_pos && a->current_vel==b->current_vel);
}

/* Check physical inequalities independently of the planner's phase formulas. */
static void step(TrajectoryLimiter *t, float dt)
{
    const double x=t->current_pos, v=t->current_vel;
    const double a=t->max_accel, vmax=fmax(fabs(v),t->max_vel);
    const double tolerance=2e-10*(1+fabs(x)+fabs(t->target_pos)+fabs(v));
    float result=trajectory_limiter_update(t,dt);
    assert(isfinite(result) && t->status==TRAJECTORY_LIMITER_OK);
    assert(result==(float)t->current_pos);
    assert(fabs(t->current_vel-v)<=a*dt+tolerance);
    assert(fabs(t->current_vel)<=vmax+tolerance);
    assert(fabs(t->current_pos-x)<=vmax*dt+tolerance);
    assert(fabs(t->current_pos-x-v*dt)<=0.5*a*dt*dt+tolerance);
}

static void finish(TrajectoryLimiter *t)
{
    for(unsigned i=0;i<100000 && !trajectory_limiter_is_at_target(t,1e-6f);i++) step(t,0.001f);
    assert(trajectory_limiter_is_at_target(t,1e-6f));
    assert(t->current_pos==t->target_pos && t->current_vel==0);
}

/* Closed-form rest-to-rest oracle: one complete profile, not per-step replanning. */
static void expected_rest(double distance, double vmax, double a, double time, double *x, double *v)
{
    double sign=distance<0?-1:1, length=fabs(distance);
    double ta=fmin(vmax/a,sqrt(length/a));
    double peak=a*ta;
    double coast=fmax(0.0,length/peak-ta);
    double end=2*ta+coast;
    if(time<ta) {*x=sign*0.5*a*time*time;*v=sign*a*time;}
    else if(time<ta+coast) {*x=sign*(0.5*a*ta*ta+peak*(time-ta));*v=sign*peak;}
    else if(time<end) {*x=distance-sign*0.5*a*(end-time)*(end-time);*v=sign*a*(end-time);}
    else {*x=distance;*v=0;}
}

static void test_known_profiles(void)
{
    TrajectoryLimiter t;
    assert(trajectory_limiter_init(&t,2,4));
    assert(trajectory_limiter_set_target(&t,10));
    step(&t,0.25f);assert(fabs(t.current_pos-0.125)<1e-12 && t.current_vel==1);
    step(&t,0.25f);assert(t.current_pos==0.5 && t.current_vel==2);
    step(&t,4.5f);assert(t.current_pos==9.5 && t.current_vel==2);
    step(&t,0.25f);assert(t.current_pos==9.875 && t.current_vel==1);
    step(&t,0.25f);assert(t.current_pos==10 && t.current_vel==0);
    assert(trajectory_limiter_is_at_target(&t,1e-6f));
    assert(trajectory_limiter_reset_at(&t,0));
    assert(trajectory_limiter_set_target(&t,0.25f)); /* triangle, peak=1 */
    step(&t,0.25f);assert(t.current_pos==0.125 && t.current_vel==1);
    step(&t,0.25f);assert(t.current_pos==0.25 && t.current_vel==0);
    assert(trajectory_limiter_reset_at(&t,0));
    assert(trajectory_limiter_set_target(&t,1));
    step(&t,0.001f);
    assert(fabs(t.current_pos-0.5*4*0.001f*0.001f)<1e-14);
    step(&t,10);assert(t.current_pos==1 && t.current_vel==0);
    assert(trajectory_limiter_reset_at(&t,3));
    step(&t,0.01f);assert(t.current_pos==3 && t.current_vel==0);
}

static void test_oracle_and_jitter(void)
{
    const float distances[]={0.00001f,0.01f,1,5,100,-0.01f,-1,-100};
    const float speeds[]={0.2f,2,10};
    const float accelerations[]={0.1f,4,50};
    const float intervals[]={0.001f,0.003f,0.0002f,0.02f,0.007f,0.05f};
    unsigned profiles=0;
    for(unsigned d=0;d<8;d++) for(unsigned s=0;s<3;s++) for(unsigned a=0;a<3;a++) {
        TrajectoryLimiter t;
        assert(trajectory_limiter_init(&t,speeds[s],accelerations[a]));
        assert(trajectory_limiter_set_target(&t,distances[d]));
        double time=0;
        unsigned i=0;
        do {
            float dt=intervals[i%6];
            step(&t,dt);time+=dt;i++;
            double x,v;
            expected_rest(distances[d],speeds[s],accelerations[a],time,&x,&v);
            assert(fabs(t.current_pos-x)<1e-8*(1+fabs(distances[d])));
            assert(fabs(t.current_vel-v)<1e-8*(1+speeds[s]));
            assert(i<100000);
        } while(!trajectory_limiter_is_at_target(&t,1e-6f));
        profiles++;
    }
    assert(profiles==72);
}

static void accelerate(TrajectoryLimiter *t)
{
    assert(trajectory_limiter_init(t,2,4));
    assert(trajectory_limiter_set_target(t,100));
    for(unsigned i=0;i<1000;i++) step(t,0.001f);
    assert(fabs(t->current_vel-2)<1e-12);
}

static void test_retargeting_and_constraints(void)
{
    TrajectoryLimiter t;
    accelerate(&t);
    const double start=t.current_pos;
    assert(trajectory_limiter_set_target(&t,(float)start));
    assert(!trajectory_limiter_is_at_target(&t,0.001f)); /* Position alone is not settled. */
    step(&t,0.001f);
    assert(t.current_pos>start && fabs(t.current_vel-1.996)<1e-8);
    double maximum=t.current_pos;
    for(unsigned i=0;i<1000;i++) {step(&t,0.001f);maximum=fmax(maximum,t.current_pos);}
    assert(fabs(maximum-(start+0.5))<1e-5); /* Physical stopping distance. */
    finish(&t);
    accelerate(&t);
    assert(trajectory_limiter_set_target(&t,(float)t.current_pos-0.01f));
    step(&t,0.001f);assert(t.current_vel>0);finish(&t);
    accelerate(&t);
    assert(trajectory_limiter_set_target(&t,-5)); /* Initially moving away. */
    step(&t,0.1f);assert(t.current_vel>0);finish(&t);
    accelerate(&t);
    assert(trajectory_limiter_set_max_vel(&t,0.25f));
    step(&t,0.001f);assert(t.current_vel>0.25 && t.current_vel<2);
    for(unsigned i=0;i<500;i++) step(&t,0.001f);
    assert(t.current_vel<=0.25);
    assert(trajectory_limiter_set_target(&t,2));finish(&t);
    accelerate(&t);
    assert(trajectory_limiter_set_target(&t,(float)t.current_pos+0.1f));
    assert(trajectory_limiter_set_max_accel(&t,0.5f));
    step(&t,0.001f);assert(t.current_vel>1.99);finish(&t);
}

static void test_precision_and_isolation(void)
{
    TrajectoryLimiter a,b;
    assert(trajectory_limiter_init(&a,2,4) && trajectory_limiter_init(&b,1,1));
    assert(trajectory_limiter_reset_at(&a,1000000));
    assert(trajectory_limiter_set_target(&a,1000001));
    for(unsigned i=0;i<2000;i++) step(&a,0.001f);
    assert(a.current_pos==1000001 && a.current_vel==0);
    assert(b.current_pos==0 && b.current_vel==0 && b.target_pos==0);
    assert(trajectory_limiter_current_position(&a)==1000001);
    assert(trajectory_limiter_current_velocity(&a)==0);
    assert(trajectory_limiter_target_position(&a)==1000001);
    assert(trajectory_limiter_max_vel(&a)==2 && trajectory_limiter_max_accel(&a)==4);
    assert(trajectory_limiter_set_target(&b,1));
    step(&b,1e-7f);assert(b.current_pos>0 && b.current_vel>0); /* No arbitrary dt floor. */
}

static void test_invalid_inputs(void)
{
    const float bad[]={0,-1,NAN,INFINITY,-INFINITY};
    TrajectoryLimiter t;
    for(unsigned i=0;i<5;i++) {
        assert(!trajectory_limiter_init(&t,bad[i],4));
        assert(t.max_vel==0 && t.max_accel==0 && t.status==TRAJECTORY_LIMITER_INVALID_ARGUMENT);
        assert(isnan(trajectory_limiter_update(&t,0.001f)));
        assert(!trajectory_limiter_set_max_vel(&t,2));
        assert(!trajectory_limiter_init(&t,2,bad[i]));
    }
    assert(trajectory_limiter_init(&t,2,4));
    assert(trajectory_limiter_reset_at(&t,3));
    assert(trajectory_limiter_set_target(&t,4));
    const TrajectoryLimiter original=t;
    for(unsigned i=0;i<5;i++) {
        assert(!trajectory_limiter_set_max_vel(&t,bad[i]));same_motion(&t,&original);
        assert(!trajectory_limiter_set_max_accel(&t,bad[i]));same_motion(&t,&original);
        assert(isnan(trajectory_limiter_update(&t,bad[i])));same_motion(&t,&original);
        assert(t.status==TRAJECTORY_LIMITER_INVALID_ARGUMENT);
        assert(!trajectory_limiter_is_at_target(&t,bad[i]));
    }
    assert(!trajectory_limiter_set_target(&t,NAN));same_motion(&t,&original);
    assert(!trajectory_limiter_reset_at(&t,INFINITY));same_motion(&t,&original);
    step(&t,0.001f); /* Valid retry clears the last-operation error. */
    t.current_vel=NAN;
    double old_x=t.current_pos;
    assert(isnan(trajectory_limiter_update(&t,0.001f)));
    assert(t.status==TRAJECTORY_LIMITER_INVALID_STATE && t.current_pos==old_x && isnan(t.current_vel));
    assert(trajectory_limiter_reset_at(&t,0));
    assert(t.current_vel==0 && t.status==TRAJECTORY_LIMITER_OK);
    assert(!trajectory_limiter_init(NULL,1,1));
    assert(!trajectory_limiter_set_target(NULL,1));
    assert(!trajectory_limiter_reset_at(NULL,1));
    assert(!trajectory_limiter_set_max_vel(NULL,1));
    assert(!trajectory_limiter_set_max_accel(NULL,1));
    assert(isnan(trajectory_limiter_update(NULL,0.001f)));
    assert(!trajectory_limiter_is_at_target(NULL,0.01f));
    /* A finite but unrepresentable overshoot must report failure, not teleport to the goal. */
    assert(trajectory_limiter_init(&t,1e30f,1e30f));
    assert(trajectory_limiter_set_target(&t,1e30f));
    step(&t,0.5f);
    assert(trajectory_limiter_set_max_accel(&t,1e-30f));
    assert(trajectory_limiter_set_target(&t,(float)t.current_pos));
    const TrajectoryLimiter before=t;
    assert(isnan(trajectory_limiter_update(&t,1e30f)));
    assert(t.status==TRAJECTORY_LIMITER_NUMERIC_ERROR);same_motion(&t,&before);
}

static uint32_t random_state=0xCA610200U;
static float random_unit(void)
{
    random_state=1664525U*random_state+1013904223U;
    return (random_state>>8)*(1.0f/16777216.0f);
}

static void test_online_changes(void)
{
    TrajectoryLimiter t;
    assert(trajectory_limiter_init(&t,2,4));
    for(unsigned i=0;i<20000;i++) {
        if(i%53==0) assert(trajectory_limiter_set_target(&t,(random_unit()-0.5f)*10));
        if(i%137==0) assert(trajectory_limiter_set_max_vel(&t,0.2f+random_unit()*4));
        if(i%191==0) assert(trajectory_limiter_set_max_accel(&t,0.3f+random_unit()*8));
        step(&t,0.0001f+random_unit()*0.04f);
    }
    assert(trajectory_limiter_set_target(&t,1));finish(&t);
}

int main(void)
{
    test_known_profiles();
    test_oracle_and_jitter();
    test_retargeting_and_constraints();
    test_precision_and_isolation();
    test_invalid_inputs();
    test_online_changes();
    puts("trajectory: 72 analytic profiles, physical bounds, replanning, limit changes, precision and errors passed");
    return 0;
}
