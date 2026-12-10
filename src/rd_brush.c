#include "rd_brush.h"
#include <float.h>
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include "rd_brush_exact.h"
#include "rd_numeric.h"

static int finite_value(double x) { return x==x && x>=-DBL_MAX && x<=DBL_MAX; }
static double dot(const double *a,const double *b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
static void cross(const double *a,const double *b,double *c)
{
    c[0]=a[1]*b[2]-a[2]*b[1]; c[1]=a[2]*b[0]-a[0]*b[2]; c[2]=a[0]*b[1]-a[1]*b[0];
}

static int adjacent(const uint64_t *a,const uint64_t *b,const uint64_t *common,unsigned int stride)
{
    unsigned int i;
    for(i=0;i<stride;++i)if(a[i]&b[i]&~common[i])return 1;
    return 0;
}

static int brush_convex(const double *input,unsigned int count,double epsilon,rd_convex *out)
{
    const double (*planes)[4]=(const double (*)[4])input;
    unsigned int n=count,i,j,k,v,f,words=0,stride;
    uint64_t stack_incidence[(RD_BRUSH_MAX_POINTS+2)*2];
    uint64_t *incidence=NULL,*active,*common,face_bits[RD_BRUSH_MAX_PLANES][2];
    unsigned int triples[RD_BRUSH_MAX_POINTS][3];
    unsigned short edges[RD_BRUSH_MAX_POINTS][RD_BRUSH_MAX_POINTS];
    unsigned short directed[RD_BRUSH_MAX_POINTS][RD_BRUSH_MAX_POINTS];
    double volume=0;
    if(!out) return 0;
    memset(out,0,sizeof *out);
    if(!input || count<4 || count>SIZE_MAX/(4*sizeof(double)) || !finite_value(epsilon) || epsilon<=0 || epsilon>0.1)
        return 0;
    stride=(count-1)/64+1;
    if(stride>SIZE_MAX/((RD_BRUSH_MAX_POINTS+2)*sizeof *incidence))return 0;
    if(stride<=2){memset(stack_incidence,0,(RD_BRUSH_MAX_POINTS+2)*stride*sizeof *incidence);incidence=stack_incidence;}
    else{incidence=(uint64_t *)calloc((RD_BRUSH_MAX_POINTS+2)*stride,sizeof *incidence);if(!incidence)return 0;}
    active=incidence+RD_BRUSH_MAX_POINTS*stride;common=active+stride;
    for(i=0;i<count;++i) {
        const double *p=input+4*i;
        double length;
        /* Products of up to four inputs, including their low mantissa bits,
         * stay strictly inside binary64's normal/subnormal exponent range. */
        for(j=0;j<4;++j) if(!finite_value(p[j]) ||
            (p[j]!=0 && (fabs(p[j])<ldexp(1.0,-200)||fabs(p[j])>ldexp(1.0,200)))) goto invalid;
        length=sqrt(dot(p,p));
        if(!finite_value(length) || length<1e-12) goto invalid;
    }
    if(n==6){
        unsigned int mask=0;double lo[3]={0,0,0},hi[3]={0,0,0};
        for(i=0;i<6;++i){
            const double *p=planes[i];int ax=-1,nz=0;
            for(j=0;j<3;++j)if(p[j]!=0.0){ax=(int)j;++nz;}
            if(nz!=1)break;
            {
                unsigned int bit=(unsigned int)ax*2u+(p[ax]<0?1u:0u);
                double bound=p[3]/p[ax];
                if((mask&(1u<<bit))||!finite_value(bound))break;
                mask|=1u<<bit;
                if(p[ax]>0)hi[ax]=bound;else lo[ax]=bound;
            }
        }
        if(mask==0x3fu){
            double c[3],h[3];int ok=1;
            for(i=0;i<3;++i){
                c[i]=0.5*(lo[i]+hi[i]);h[i]=0.5*(hi[i]-lo[i]);
                if(!finite_value(c[i])||(c[i]!=0&&(fabs(c[i])<ldexp(1.0,-200)||fabs(c[i])>ldexp(1.0,200)))||
                   !finite_value(h[i])||h[i]<=epsilon)ok=0;
            }
            if(ok&&8.0*h[0]*h[1]*h[2]>epsilon*epsilon*epsilon){
                static const unsigned int quad[6][4]={
                    {1,3,7,5},{0,4,6,2},{2,6,7,3},{0,1,5,4},{4,5,7,6},{0,2,3,1}
                };
                out->point_count=8;out->plane_count=6;out->polygon_words=30;
                memcpy(out->origin,c,sizeof c);
                for(v=0;v<8;++v)for(i=0;i<3;++i)out->points[v*3+i]=(v&(1u<<i))?h[i]:-h[i];
                for(v=0;v<8&&ok;++v)for(f=0;f<6;++f){
                    double res=dot(planes[f],out->points+3*v)+dot(planes[f],out->origin)-planes[f][3];
                    double lim=epsilon*sqrt(dot(planes[f],planes[f]));
                    if(!finite_value(res)||res>lim)ok=0;
                }
                if(ok){
                    for(f=0;f<6;++f){
                        unsigned int ax=f/2u;
                        out->planes[f*4+ax]=(f&1u)?-1.0:1.0;
                        out->planes[f*4+3]=h[ax];
                        out->polygons[f*5]=4;
                        for(j=0;j<4;++j)out->polygons[f*5+1+j]=quad[f][j];
                    }
                    return 1;
                }
                memset(out,0,sizeof *out);
            }
        }
    }
    if(n<4) goto invalid;
    for(i=0;i<n;++i) for(j=i+1;j<n;++j) for(k=j+1;k<n;++k) {
        double matrix[4][4]={{0}},point[3],det;
        {
            double a00=planes[i][0],a01=planes[i][1],a02=planes[i][2],b0=planes[i][3];
            double a10=planes[j][0],a11=planes[j][1],a12=planes[j][2],b1=planes[j][3];
            double a20=planes[k][0],a21=planes[k][1],a22=planes[k][2],b2=planes[k][3];
            double c00=a11*a22-a12*a21,c01=a12*a20-a10*a22,c02=a10*a21-a11*a20;
            double det_fp=a00*c00+a01*c01+a02*c02;
            if(fabs(det_fp)>1e-9){
                double inv=1.0/det_fp;
                double px=(b0*c00+b1*(a21*a02-a22*a01)+b2*(a01*a12-a02*a11))*inv;
                double py=(b0*c01+b1*(a22*a00-a20*a02)+b2*(a02*a10-a00*a12))*inv;
                double pz=(b0*c02+b1*(a20*a01-a21*a00)+b2*(a00*a11-a01*a10))*inv;
                if(finite_value(px)&&finite_value(py)&&finite_value(pz)){
                    double scale=1e-5*(1.0+fabs(px)+fabs(py)+fabs(pz));
                    for(f=0;f<n;++f){
                        if(f==i||f==j||f==k)continue;
                        if(planes[f][0]*px+planes[f][1]*py+planes[f][2]*pz-planes[f][3]>
                           scale*(fabs(planes[f][0])+fabs(planes[f][1])+fabs(planes[f][2])+1.0))break;
                    }
                    if(f<n)continue;
                }
            }
        }
        memcpy(matrix[0],planes[i],sizeof planes[i]);memcpy(matrix[1],planes[j],sizeof planes[j]);
        memcpy(matrix[2],planes[k],sizeof planes[k]);det=rd_determinant(matrix,3,1);
        if(det==0)continue;
        memset(active,0,stride*sizeof *active);
        for(f=0;f<n;++f){
            double side;
            if(f==i||f==j||f==k){active[f/64]|=UINT64_C(1)<<(f%64);continue;}
            memcpy(matrix[3],planes[f],sizeof planes[f]);side=rd_determinant(matrix,4,0);
            if(side!=0 && (side>0)!=(det>0))break;
            if(side==0)active[f/64]|=UINT64_C(1)<<(f%64);
        }
        if(f<n) continue;
        for(v=0;v<out->point_count;++v)if(!memcmp(incidence+v*stride,active,stride*sizeof *active))break;
        if(v==out->point_count) {
            unsigned int axis,row;
            if(v>=RD_BRUSH_MAX_POINTS) goto invalid;
            for(axis=0;axis<3;++axis){
                double numerator[4][4];memcpy(numerator,matrix,sizeof numerator);
                for(row=0;row<3;++row)numerator[row][axis]=matrix[row][3];
                point[axis]=rd_determinant(numerator,3,1)/det;
                if(!finite_value(point[axis]))goto invalid;
            }
            memcpy(incidence+v*stride,active,stride*sizeof *active);
            triples[v][0]=i;triples[v][1]=j;triples[v][2]=k;
            memcpy(out->points+v*3,point,sizeof point); ++out->point_count;
        }
    }
    if(out->point_count<4) goto invalid;
    for(v=0;v<out->point_count;++v) for(i=0;i<3;++i) out->origin[i]+=out->points[v*3+i]/out->point_count;
    for(i=0;i<3;++i)if(!finite_value(out->origin[i])||(out->origin[i]!=0&&
        (fabs(out->origin[i])<ldexp(1.0,-200)||fabs(out->origin[i])>ldexp(1.0,200))))goto invalid;
    /* Evaluate local coordinates directly. Subtracting two rounded world
     * coordinates can erase real bevel vertices separated by less than a
     * world-coordinate ULP. The fourth row computes det*(origin-axis-point). */
    for(v=0;v<out->point_count;++v){
        double matrix[4][4]={{0}},det;
        for(i=0;i<3;++i)memcpy(matrix[i],planes[triples[v][i]],sizeof matrix[i]);
        det=rd_determinant(matrix,3,1);
        for(i=0;i<3;++i){
            memset(matrix[3],0,sizeof matrix[3]);matrix[3][i]=1;matrix[3][3]=out->origin[i];
            out->points[v*3+i]=-rd_determinant(matrix,4,1)/det;
            if(!finite_value(out->points[v*3+i]))goto invalid;
        }
    }
    /* Numeric export error is checked separately from exact topology. No
     * outside vertex or extra incident plane is admitted by this tolerance. */
    for(v=0;v<out->point_count;++v)for(f=0;f<n;++f){
        double residual=dot(planes[f],out->points+3*v)+dot(planes[f],out->origin)-planes[f][3];
        double limit=epsilon*sqrt(dot(planes[f],planes[f]));
        if(!finite_value(residual)||residual>limit||
            ((incidence[v*stride+f/64]&(UINT64_C(1)<<(f%64)))&&fabs(residual)>limit))goto invalid;
    }
    memset(edges,0,sizeof edges); memset(directed,0,sizeof directed);
    for(f=0;f<n;++f) {
        unsigned int indices[RD_BRUSH_MAX_POINTS],size=0,a,b;
        double length,orientation=0;
        double unit[4],distance;uint64_t bits[2]={0,0};
        memset(common,255,stride*sizeof *common);
        length=sqrt(dot(planes[f],planes[f]));
        for(i=0;i<4;++i)unit[i]=planes[f][i]/length;
        distance=unit[3]-dot(unit,out->origin);
        for(v=0;v<out->point_count;++v)
            if(incidence[v*stride+f/64]&(UINT64_C(1)<<(f%64))) {
                indices[size++]=v;bits[v/64]|=UINT64_C(1)<<(v%64);
                for(i=0;i<stride;++i)common[i]&=incidence[v*stride+i];
            }
        if(size<3) continue; /* Redundant bevel/touching planes do not bound a face. */
        /* Exactly coincident input planes share the same facet, even if their
         * coefficients differ by a scale. Keep one without merging near planes. */
        for(i=0;i<out->plane_count;++i)if(face_bits[i][0]==bits[0]&&face_bits[i][1]==bits[1])break;
        if(i<out->plane_count)continue;
        if(out->plane_count>=RD_BRUSH_MAX_PLANES)goto invalid;
        face_bits[out->plane_count][0]=bits[0];face_bits[out->plane_count][1]=bits[1];
        if(distance<=epsilon || words+size+1>RD_BRUSH_POLYGON_WORDS) goto invalid;
        /* Two vertices are adjacent on this facet iff they share another
         * supporting plane. Coincident facet planes are in common and do not
         * count. Walk this exact edge cycle instead of sorting rounded angles. */
        for(v=0;v<size;++v){
            unsigned int neighbors=0;
            for(i=0;i<size;++i)if(i!=v&&adjacent(incidence+indices[v]*stride,incidence+indices[i]*stride,common,stride))++neighbors;
            if(neighbors!=2)goto invalid;
        }
        for(v=1;v<size;++v){
            for(i=v;i<size;++i)if(adjacent(incidence+indices[v-1]*stride,incidence+indices[i]*stride,common,stride))break;
            if(i==size)goto invalid;
            a=indices[v];indices[v]=indices[i];indices[i]=a;
        }
        if(!adjacent(incidence+indices[size-1]*stride,incidence+indices[0]*stride,common,stride))goto invalid;
        for(v=1;v+1<size;++v){
            double first[3],second[3],normal[3],area;
            for(i=0;i<3;++i){first[i]=out->points[indices[v]*3+i]-out->points[indices[0]*3+i];
                second[i]=out->points[indices[v+1]*3+i]-out->points[indices[0]*3+i];}
            cross(first,second,normal);area=dot(normal,unit);
            if(fabs(area)>fabs(orientation))orientation=area;
        }
        if(orientation==0)goto invalid;
        if(orientation<0)for(v=0;v<size/2;++v){a=indices[v];indices[v]=indices[size-1-v];indices[size-1-v]=a;}
        out->polygons[words++]=size;
        for(v=0;v<size;++v) {
            a=indices[v]; b=indices[(v+1)%size];
            out->polygons[words++]=a; ++edges[a<b?a:b][a<b?b:a]; ++directed[a][b];
        }
        for(v=1;v+1<size;++v) {
            double c[3];
            cross(out->points+indices[v]*3,out->points+indices[v+1]*3,c);
            volume+=dot(out->points+indices[0]*3,c)/6;
        }
        memcpy(out->planes+out->plane_count*4,unit,3*sizeof(double));
        out->planes[out->plane_count*4+3]=distance; ++out->plane_count;
    }
    if(out->plane_count<4 || !finite_value(volume) || volume<=epsilon*epsilon*epsilon) goto invalid;
    for(i=0;i<out->point_count;++i) for(j=i+1;j<out->point_count;++j)
        if(edges[i][j] && (edges[i][j]!=2 || directed[i][j]!=1 || directed[j][i]!=1)) goto invalid;
    out->polygon_words=words;
    if(incidence!=stack_incidence)free(incidence);
    return 1;
invalid:
    if(incidence!=stack_incidence)free(incidence);
    memset(out,0,sizeof *out);
    return 0;
}

int rd_brush_convex(const double *input,unsigned int count,double epsilon,rd_convex *out)
{
    unsigned int saved=rd_numeric_begin();
    int result=brush_convex(input,count,epsilon,out);
    rd_numeric_end(saved);return result;
}

static int selected_plane(const unsigned int *selected,unsigned int size,unsigned int plane)
{
    unsigned int i;
    for(i=0;i<size;++i)if(selected[i]==plane)return 1;
    return 0;
}

/* A nontrivial recession cone in three dimensions has a ray at the intersection
 * of two independent selected planes. Find a full-input constraint blocking
 * such a ray. This also supports bounded brushes without axial bevel planes. */
static int blocking_plane(const double (*p)[4],unsigned int count,const unsigned int *selected,
    unsigned int size,unsigned int *next)
{
    unsigned int i,j,k,sign;double matrix[4][4]={{0}};
    for(i=0;i<size;++i)for(j=i+1;j<size;++j){
        double ray[3];cross(p[selected[i]],p[selected[j]],ray);
        if(dot(ray,ray)==0)continue;
        memcpy(matrix[0],p[selected[i]],sizeof matrix[0]);memcpy(matrix[1],p[selected[j]],sizeof matrix[1]);
        for(sign=0;sign<2;++sign){
            double direction=sign?-1.0:1.0,best=0;
            for(k=0;k<size;++k){
                memcpy(matrix[2],p[selected[k]],sizeof matrix[2]);
                if(direction*rd_determinant(matrix,3,0)>0)break;
            }
            if(k<size)continue;
            *next=count;
            for(k=0;k<count;++k){
                double value;memcpy(matrix[2],p[k],sizeof matrix[2]);
                value=direction*rd_determinant(matrix,3,0)/sqrt(dot(p[k],p[k]));
                if(value>best){best=value;*next=k;}
            }
            return *next<count?1:-1;
        }
    }
    return 0;
}

static int brush_proxy(const double *input,unsigned int count,double epsilon,
    const rd_brush_proxy_options *options,rd_convex *out,rd_brush_proxy_stats *stats)
{
    const double (*planes)[4]=(const double (*)[4])input;
    unsigned int selected[RD_BRUSH_MAX_PLANES],size=0,i,j,axis,side,next=0;
    double subset[RD_BRUSH_MAX_PLANES][4];
    if(out)memset(out,0,sizeof *out);
    if(stats)memset(stats,0,sizeof *stats);
    if(!out||!stats||!input||!options||count<4||count>SIZE_MAX/(4*sizeof(double))||
       options->max_planes<6||options->max_planes>RD_BRUSH_MAX_PLANES||
       !finite_value(options->max_error)||options->max_error<0||
       !finite_value(epsilon)||epsilon<=0||epsilon>.1)return 0;
    stats->input_planes=count;
    if(count<=options->max_planes){
        if(!brush_convex(input,count,epsilon,out))return 0;
        stats->selected_planes=count;return 1;
    }
    for(i=0;i<count;++i){
        for(j=0;j<4;++j)if(!finite_value(planes[i][j])||(planes[i][j]!=0&&
            (fabs(planes[i][j])<ldexp(1.0,-200)||fabs(planes[i][j])>ldexp(1.0,200))))return 0;
        if(sqrt(dot(planes[i],planes[i]))<1e-12)return 0;
    }
    /* Prefer the compiler's tight axial bounds. Otherwise seed with extreme
     * normal directions and complete a bounded subset using recession rays. */
    for(axis=0;axis<3;++axis)for(side=0;side<2;++side){
        double direction=side?-1.0:1.0,best=-DBL_MAX,distance=DBL_MAX;
        unsigned int pick=count,axial=count;
        for(i=0;i<count;++i){
            double length=sqrt(dot(planes[i],planes[i]));double value=direction*planes[i][axis]/length;
            if(value>best){best=value;pick=i;}
            if(value>0&&planes[i][(axis+1)%3]==0&&planes[i][(axis+2)%3]==0&&planes[i][3]/length<distance){
                distance=planes[i][3]/length;axial=i;
            }
        }
        if(axial<count)pick=axial;
        if(pick<count&&!selected_plane(selected,size,pick))selected[size++]=pick;
    }
    for(;;){
        int blocked=blocking_plane(planes,count,selected,size,&next);
        if(blocked<0)return 0;
        if(!blocked)break;
        if(size==options->max_planes)return 0;
        selected[size++]=next;
    }
    for(;;){
        double fractions[RD_BRUSH_MAX_POINTS],worst=0;int interior=1;
        for(i=0;i<size;++i)memcpy(subset[i],planes[selected[i]],sizeof subset[i]);
        if(!brush_convex(&subset[0][0],size,epsilon,out))return 0;
        for(i=0;i<out->point_count;++i)fractions[i]=1;
        stats->selected_planes=size;stats->plane_error=0;stats->error_bound=0;next=count;
        for(i=0;i<count;++i){
            double length=sqrt(dot(planes[i],planes[i])),distance=planes[i][3]-dot(planes[i],out->origin);
            double violation=0;
            if(distance<0)interior=0;
            for(j=0;j<out->point_count;++j){
                double value=dot(planes[i],out->points+3*j);
                double error=(value-distance)/length;
                if(error>violation)violation=error;
                if(value>distance&&value>0){double fraction=distance/value;
                    if(fraction<fractions[j])fractions[j]=fraction;
                }
            }
            if(violation>stats->plane_error)stats->plane_error=violation;
            if(!selected_plane(selected,size,i)&&violation>worst){worst=violation;next=i;}
        }
        if(interior){
            for(i=0;i<out->point_count;++i){
                double error=sqrt(dot(out->points+3*i,out->points+3*i))*(1-fractions[i]);
                if(error>stats->error_bound)stats->error_bound=error;
            }
            if(stats->error_bound<=options->max_error||stats->plane_error<=epsilon)return 1;
            if(size==options->max_planes){stats->budget_limited=1;return 1;}
        }
        if(size==options->max_planes||next==count)break;
        selected[size++]=next;
    }
    memset(out,0,sizeof *out);return 0;
}

int rd_brush_proxy(const double *input,unsigned int count,double epsilon,
    const rd_brush_proxy_options *options,rd_convex *out,rd_brush_proxy_stats *stats)
{
    unsigned int saved=rd_numeric_begin();int result=brush_proxy(input,count,epsilon,options,out,stats);
    rd_numeric_end(saved);return result;
}
