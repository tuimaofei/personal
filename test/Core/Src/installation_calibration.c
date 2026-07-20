#include "installation_calibration.h"
#include <math.h>
#include <string.h>

#define CAL_DURATION_US 2000000U
#define CAL_GYRO_MAX_DPS 2.0f
#define CAL_ICM42688_GYRO_MAX_DPS 6.0f
#define CAL_ACC_MIN 7.8f
#define CAL_ACC_MAX 11.8f
#define RAD2DEG 57.2957795131f

static float dot3(const float a[3],const float b[3])
{ return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
static float norm3(const float v[3]) { return sqrtf(dot3(v,v)); }
static void identity(float r[3][3])
{ memset(r,0,9U*sizeof(float));r[0][0]=r[1][1]=r[2][2]=1.0f; }
static float clamp1(float x){if(x>1.0f)return 1.0f;if(x< -1.0f)return -1.0f;return x;}

static uint8_t static_sample(uint8_t source,const float a[3],const float g[3])
{ float an=norm3(a),gn=norm3(g);float limit=(source==INSTALL_CAL_ICM42688)?CAL_ICM42688_GYRO_MAX_DPS:CAL_GYRO_MAX_DPS;return (an>=CAL_ACC_MIN&&an<=CAL_ACC_MAX&&gn<limit)?1U:0U; }

static void rotation_between(const float from[3],const float to[3],float r[3][3],float *angle)
{
    float a[3],b[3],v[3],k[3],c,s,t,n;
    unsigned i,j;
    n=norm3(from); for(i=0;i<3;i++)a[i]=from[i]/n;
    n=norm3(to); for(i=0;i<3;i++)b[i]=to[i]/n;
    c=clamp1(dot3(a,b)); *angle=acosf(c)*RAD2DEG;
    v[0]=a[1]*b[2]-a[2]*b[1];v[1]=a[2]*b[0]-a[0]*b[2];v[2]=a[0]*b[1]-a[1]*b[0];s=norm3(v);
    if(s<1e-6f){
        if(c>0.0f){identity(r);return;}
        if(fabsf(a[0])<fabsf(a[1])){k[0]=0;k[1]=-a[2];k[2]=a[1];}
        else{k[0]=-a[2];k[1]=0;k[2]=a[0];}
        n=norm3(k);for(i=0;i<3;i++)k[i]/=n;t=2.0f;
    }else{for(i=0;i<3;i++)k[i]=v[i]/s;t=1.0f-c;}
    for(i=0;i<3;i++)for(j=0;j<3;j++)r[i][j]=t*k[i]*k[j];
    r[0][0]+=c;r[1][1]+=c;r[2][2]+=c;
    r[0][1]-=s*k[2];r[0][2]+=s*k[1];r[1][0]+=s*k[2];r[1][2]-=s*k[0];r[2][0]-=s*k[1];r[2][1]+=s*k[0];
}

static void try_finish(InstallationCalibration_t *c)
{
    float avg[3][3],mapped[3],d;unsigned s,i;
    if(c->ready)return;
    for(s=0;s<3;s++)if(!c->timing[s]||c->sample_count[s]==0U)return;
    for(s=0;s<3;s++)for(i=0;i<3;i++)avg[s][i]=c->acc_sum[s][i]/(float)c->sample_count[s];
    for(s=0;s<2;s++){
        rotation_between(avg[s],avg[2],c->rotation[s],&c->tilt_angle_deg[s]);
        for(i=0;i<3;i++)mapped[i]=c->rotation[s][i][0]*avg[s][0]+c->rotation[s][i][1]*avg[s][1]+c->rotation[s][i][2]*avg[s][2];
        d=clamp1(dot3(mapped,avg[2])/(norm3(mapped)*norm3(avg[2])));
        c->residual_gravity_deg[s]=acosf(d)*RAD2DEG;
    }
    c->ready=1U;
}

void InstallationCalibration_Init(InstallationCalibration_t *c)
{ unsigned s;if(!c)return;memset(c,0,sizeof(*c));for(s=0;s<2;s++)identity(c->rotation[s]); }

void InstallationCalibration_AddSample(InstallationCalibration_t *c,uint8_t s,const float a[3],const float g[3],uint32_t t)
{
    unsigned i;if(!c||c->ready||s>=3||!a||!g)return;
    if(!static_sample(s,a,g)){memset(c->acc_sum[s],0,sizeof(c->acc_sum[s]));c->sample_count[s]=0;c->timing[s]=0;return;}
    if(!c->timing[s]){c->timing[s]=1;c->start_us[s]=t;}
    for(i=0;i<3;i++) c->acc_sum[s][i]+=a[i];
    c->sample_count[s]++;
    if((uint32_t)(t-c->start_us[s])>=CAL_DURATION_US)try_finish(c);
}

uint8_t InstallationCalibration_IsReady(const InstallationCalibration_t *c){return c?c->ready:0U;}
void InstallationCalibration_Apply(const InstallationCalibration_t *c,uint8_t s,const float in[3],float out[3])
{
    unsigned i;if(!in||!out)return;if(!c||!c->ready||s>=2){memcpy(out,in,3U*sizeof(float));return;}
    for(i=0;i<3;i++)out[i]=c->rotation[s][i][0]*in[0]+c->rotation[s][i][1]*in[1]+c->rotation[s][i][2]*in[2];
}
