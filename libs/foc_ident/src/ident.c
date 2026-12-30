#include "foc/ident.h"
#include <math.h>
#include <string.h>
void foc_ident_reset(foc_ident_rl *r){memset(r,0,sizeof *r);}
bool foc_ident_add(foc_ident_rl *r,double current,double slope,double voltage){
    if(!r||!isfinite(current)||!isfinite(slope)||!isfinite(voltage)||fabs(current)>1e5||fabs(slope)>1e9||fabs(voltage)>1e5||r->count>=10000000u)return false;
    double x[3]={current,slope,1};
    for(size_t j=0;j<3;j++){
        r->rhs[j]+=x[j]*voltage;
        for(size_t k=0;k<3;k++)r->gram[j][k]+=x[j]*x[k];
    }
    r->vv+=voltage*voltage;r->count++;return true;
}
bool foc_ident_solve(const foc_ident_rl *r,foc_ident_result *out){
    if(!r||!out||r->count<8)return false;
    double a[3][4],scale[3],min_pivot=1;
    for(size_t i=0;i<3;i++){
        scale[i]=sqrt(r->gram[i][i]);if(!isfinite(scale[i])||scale[i]<1e-12)return false;
    }
    for(size_t i=0;i<3;i++){
        for(size_t j=0;j<3;j++)a[i][j]=r->gram[i][j]/(scale[i]*scale[j]);
        a[i][3]=r->rhs[i]/scale[i];
    }
    for(size_t j=0;j<3;j++){
        size_t p=j;for(size_t k=j+1;k<3;k++)if(fabs(a[k][j])>fabs(a[p][j]))p=k;
        double v=fabs(a[p][j]);if(!isfinite(v)||v<1e-5)return false;
        min_pivot=fmin(min_pivot,v);
        if(p!=j)for(size_t k=j;k<4;k++){double t=a[j][k];a[j][k]=a[p][k];a[p][k]=t;}
        double divisor=a[j][j];for(size_t k=j;k<4;k++)a[j][k]/=divisor;
        for(size_t i=0;i<3;i++)if(i!=j){double m=a[i][j];for(size_t k=j;k<4;k++)a[i][k]-=m*a[j][k];}
    }
    double x[3];for(size_t i=0;i<3;i++)x[i]=a[i][3]/scale[i];
    if(!isfinite(x[0])||!isfinite(x[1])||!isfinite(x[2])||x[0]<=0||x[1]<=0)return false;
    double residual=r->vv;
    for(size_t j=0;j<3;j++){residual-=2*x[j]*r->rhs[j];for(size_t k=0;k<3;k++)residual+=x[j]*r->gram[j][k]*x[k];}
    if(!isfinite(residual)||residual < -1e-8*fmax(1,r->vv))return false;
    *out=(foc_ident_result){x[0],x[1],x[2],sqrt(fmax(0,residual)/(double)r->count),min_pivot,r->count};
    return true;
}
