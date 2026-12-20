/* Included by apollo.c so the native library and every cFS app use one model.
 * SI units, planar central gravity, synthetic controls and exponential atmosphere.
 * None of these control laws are AS-512, Luminary, Artemis or FP8 code. */
static const double demo_dry[3]={131000,36000,13000};
static const double demo_fuel[3]={2146000,443000,107000};
static const double demo_thrust[3]={34000000,5000000,1000000};
static const double demo_isp[3]={263,421,421};
static void demo_metrics(MissionDemo *d) {
    double r=hypot(d->r[0],d->r[1]),h=d->r[0]*d->v[1]-d->r[1]*d->v[0],e;
    d->speed=hypot(d->v[0],d->v[1]);d->range=r;
    d->radial_speed=(d->r[0]*d->v[0]+d->r[1]*d->v[1])/fmax(r,.001);
    d->closing=-d->radial_speed;d->altitude=r-d->radius;
    if(d->scenario==4){d->altitude=0;d->energy=0;d->pericenter=d->apocenter=0;return;}
    d->energy=.5*d->speed*d->speed-d->mu/r;
    e=sqrt(fmax(0,1+2*d->energy*h*h/(d->mu*d->mu)));
    d->pericenter=h*h/(d->mu*(1+e))-d->radius;
    d->apocenter=d->energy<0 ? -d->mu/(2*d->energy)*(1+e)-d->radius : -1;
}
static void demo_stage_config(MissionDemo *d) {
    int i;d->dry=45000;
    for(i=d->stage;i<3;i++)d->dry+=demo_dry[i]+(i>d->stage?demo_fuel[i]:0);
    d->fuel=demo_fuel[d->stage];d->thrust=demo_thrust[d->stage];d->isp=demo_isp[d->stage];
}
static void demo_sync(ApolloState *s) {
    MissionDemo *d=&s->demo;
    s->t=d->elapsed;s->mass=d->dry+d->fuel;s->fuel=d->fuel;
    s->pos[0]=d->r[1];s->pos[1]=0;s->pos[2]=d->altitude;
    s->vel[0]=d->v[1];s->vel[1]=0;s->vel[2]=d->radial_speed;
    s->throttle=d->thrust>0?100*d->thrust_now/d->thrust:0;
    s->engine=d->thrust_now>0;s->contact=d->done;s->crashed=d->failed;
    memcpy(s->nav_pos,s->pos,sizeof(s->pos));memcpy(s->nav_vel,s->vel,sizeof(s->vel));
}
static void demo_init(ApolloState *s,int id) {
    MissionDemo *d=&s->demo;apollo_init(s);d->scenario=id;d->autopilot=1;d->thrust_scale=1;
    d->radius=id==3||id==5?1737400:6371000;d->mu=id==3||id==5?4.9048695e12:3.986004418e14;
    d->r[0]=d->radius+1;d->isp=311;d->dry=2400;d->fuel=2300;d->thrust=15500;
    if(id<=2){demo_stage_config(d);if(id==2){d->r[0]+=55000;d->v[0]=800;d->v[1]=1500;d->fuel=6000;}}
    if(id==3)d->dry+=4900; /* Attached inert descent stage until the first step. */
    if(id==4){d->r[0]=100;d->r[1]=5;d->v[0]=-.1;d->dry=2400;d->fuel=100;d->thrust=440;d->isp=280;}
    if(id==5){d->r[0]+=100000;d->v[1]=sqrt(d->mu/d->r[0]);d->dry=12000;d->fuel=6000;d->thrust=91000;d->isp=314;}
    if(id>=6){d->dry=5500;d->fuel=0;d->thrust=0;d->r[0]=d->radius+(id==6?120000:3000);d->v[0]=id==6?-1200:-100;d->v[1]=id==6?10300:0;}
    s->authority=id<=2?0:1;demo_metrics(d);demo_sync(s);
    event(s,"Mission demonstration loaded and paused. Modern guidance; synthetic initial conditions.");
}
static void demo_end(ApolloState *s,int failed,const char *text) {
    s->demo.done=1;s->demo.failed=failed;s->demo.thrust_now=0;s->demo.events++;event(s,text);
}
static void demo_derivative(const MissionDemo *d,const double r[2],const double v[2],const double f[2],double mass,double a[2],double *q,double *load) {
    double rad=hypot(r[0],r[1]),speed=hypot(v[0],v[1]),rho=0,drag=0,lift=0;
    int i;
    if(d->scenario==4){double n=sqrt(4.9048695e12/pow(1837400,3));a[0]=3*n*n*r[0]+2*n*v[1]+f[0]/mass;a[1]=-2*n*v[0]+f[1]/mass;*q=0;*load=hypot(f[0],f[1])/mass/9.80665;return;}
    if(d->radius>6e6)rho=1.225*exp(-fmax(0,rad-d->radius)/7200);
    *q=.5*rho*speed*speed;
    drag=*q*(d->scenario<=2?50:7+d->chute_area);
    if(d->scenario==6 && !d->chute)lift=.20*drag;
    for(i=0;i<2;i++)a[i]=-d->mu*r[i]/(rad*rad*rad)+f[i]/mass-drag*v[i]/fmax(speed,1)/mass;
    /* Positive lift rotates the velocity toward the local radial direction. */
    a[0]+=lift*v[1]/fmax(speed,1)/mass;a[1]-=lift*v[0]/fmax(speed,1)/mass;
    *load=hypot(f[0]-drag*v[0]/fmax(speed,1)+lift*v[1]/fmax(speed,1),f[1]-drag*v[1]/fmax(speed,1)-lift*v[0]/fmax(speed,1))/mass/9.80665;
}
static void demo_tick(ApolloState *s) {
    MissionDemo *d=&s->demo;double dt=APOLLO_DT,rad,ur[2],ut[2],vr,vt,ar,at,norm;
    double force[2]={0,0},a0[2],am[2],rm[2],vm[2],used=0,mass,q,load;int i;
    if(d->done)return;
    if(d->scenario==3 && d->stage==0){d->dry-=4900;d->jettisoned+=4900;d->stage=1;d->events++;event(s,"Descent stage released. Ascent-stage ignition.");}
    demo_metrics(d);rad=hypot(d->r[0],d->r[1]);
    for(i=0;i<2;i++)ur[i]=d->r[i]/fmax(rad,.001);
    ut[0]=-ur[1];ut[1]=ur[0];vr=d->radial_speed;vt=d->v[0]*ut[0]+d->v[1]*ut[1];
    if(d->scenario<=2 && d->fuel<=1e-8 && d->stage<2){
        d->stage_wait+=dt;d->thrust_now=0;
        if(d->stage_wait>=2){d->jettisoned+=demo_dry[d->stage];d->stage++;demo_stage_config(d);d->stage_wait=0;d->events++;event(s,d->stage==1?"S-IC released. S-II ignition.":"S-II released. S-IVB ignition.");}
    }
    d->thrust_now=0;
    if(!d->cutoff && d->fuel>0 && d->thrust_scale>0){
        if(d->scenario==4){
            double n=sqrt(4.9048695e12/pow(1837400,3));
            double desired=-fmin(.5,.06*fmax(0,d->r[0]));
            if(d->autopilot){force[0]=(-.2*(d->v[0]-desired)-3*n*n*d->r[0]-2*n*d->v[1])*(d->dry+d->fuel);force[1]=(-.02*d->r[1]-.3*d->v[1]+2*n*d->v[0])*(d->dry+d->fuel);}
        } else if(d->scenario<=3){
            double target=d->scenario==3?25000:185000;
            double desired=clamp((target-d->altitude)/(d->scenario==3?100:100),-80,d->scenario==3?120:600);
            ar=(desired-vr)/20;at=clamp((sqrt(d->mu/(d->radius+target))-vt)/40,0,d->scenario==3?5:18);
            ar+=d->mu/(rad*rad)-vt*vt/rad;at+=vr*vt/rad;
            if(!d->autopilot || d->elapsed<(d->scenario==3?6:12)){ar=1;at=0;}
            norm=hypot(ar,at);for(i=0;i<2;i++)force[i]=d->thrust*(ur[i]*ar+ut[i]*at)/fmax(norm,.001);
        } else if(d->scenario==5){for(i=0;i<2;i++)force[i]=d->thrust*ut[i];}
        norm=hypot(force[0],force[1]);
        if(norm>d->thrust){for(i=0;i<2;i++)force[i]*=d->thrust/norm;}
        for(i=0;i<2;i++)force[i]*=d->thrust_scale;
        d->thrust_now=hypot(force[0],force[1]);used=fmin(d->fuel,d->thrust_now/(d->isp*9.80665)*dt);
        if(d->thrust_now>0){double scale=used*d->isp*9.80665/(dt*d->thrust_now);for(i=0;i<2;i++)force[i]*=scale;d->thrust_now*=scale;}
    }
    if(d->scenario>=6 && !d->chute_failed){
        if(!d->chute && d->altitude<7500 && d->speed<300){d->chute=1;d->events++;event(s,"Drogue deployed from measured altitude and speed.");}
        if(d->chute==1 && d->altitude<3000 && d->speed<150){d->chute=2;d->events++;event(s,"Main parachutes deployed. Inflation in progress.");}
        {double target=d->chute==2?1800:d->chute==1?80:0;
         if(target>d->chute_area)d->chute_area+=fmin(target-d->chute_area,dt*(d->chute==2?360:40));}
    }
    mass=d->dry+d->fuel-.5*used;
    demo_derivative(d,d->r,d->v,force,mass,a0,&q,&load);
    for(i=0;i<2;i++){rm[i]=d->r[i]+.5*dt*d->v[i];vm[i]=d->v[i]+.5*dt*a0[i];}
    demo_derivative(d,rm,vm,force,mass,am,&q,&load);
    for(i=0;i<2;i++){d->r[i]+=dt*vm[i];d->v[i]+=dt*am[i];}
    d->fuel-=used;d->burned+=used;d->elapsed+=dt;d->q=q;d->load=load;d->peak_q=fmax(d->peak_q,q);d->peak_load=fmax(d->peak_load,load);
    s->ticks++;s->gnc_ticks++;s->imu_ticks++;demo_metrics(d);
    if(d->scenario==4){
        if(d->range<=.5){d->contact_speed=d->speed;demo_end(s,d->speed>.15,"Docking contact. Capture requires speed at most 0.15 m/s.");}
        else if(d->r[0]<0 || d->range>1000)demo_end(s,1,"Docking corridor missed. Reset or inspect recorded approach.");
    } else if(d->altitude<=0){
        d->contact_speed=d->speed;demo_end(s,d->scenario<6 || d->speed>12,d->scenario>=6?"Ocean contact. Inspect contact speed for landing outcome.":"Surface impact. Guidance demonstration failed.");
    } else if(d->scenario<=3 && d->pericenter>(d->scenario==3?10000:140000) && d->apocenter>0 && d->apocenter<(d->scenario==3?120000:300000))demo_end(s,0,"Insertion target reached. Engine cutoff; calculated orbit bounds satisfied.");
    else if(d->scenario==5 && d->energy>=200000)demo_end(s,0,"Lunar escape-energy target reached. Departure burn cutoff.");
    else if(d->fuel<=1e-8 && ((d->scenario<=2 && d->stage==2)||d->scenario==3||d->scenario==5))demo_end(s,1,"Propellant exhausted before target. No successful insertion claimed.");
    if(d->elapsed>=2400)demo_end(s,1,"Demonstration time limit reached before completion.");
    demo_sync(s);
}
