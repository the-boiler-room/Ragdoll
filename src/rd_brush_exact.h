/* Small determinant predicates for brush halfspaces. Authored expansion
 * arithmetic: an expansion is an exact sum of nonoverlapping doubles.
 * Volatile stores enforce binary64 rounding on the supported x86/x87 build.
 * No tolerance participates in the sign or the plane-incidence decision.
 * See docs/ragdoll/ASTRA_WORLD.md for the arithmetic bounds and oracle. */
#ifndef KP_RD_BRUSH_EXACT_H
#define KP_RD_BRUSH_EXACT_H

typedef struct { double x[192]; unsigned int n; } rd_expansion;

static void rd_two_sum(double a,double b,double *sum,double *error)
{
    volatile double s=a+b,bv=s-a,av=s-bv,br=b-bv,ar=a-av,e=ar+br;
    *sum=s;*error=e;
}

static void rd_two_product(double a,double b,double *product,double *error)
{
    volatile double ca=134217729.0*a,cb=134217729.0*b;
    volatile double at=ca-a,bt=cb-b,ah=ca-at,bh=cb-bt,al=a-ah,bl=b-bh;
    volatile double p=a*b,h=ah*bh,e1=p-h,m1=al*bh,e2=e1-m1,m2=ah*bl,e3=e2-m2,l=al*bl,e=l-e3;
    *product=p;*error=e;
}

static void rd_expansion_add(rd_expansion *e,double value)
{
    unsigned int i,n=0;double error;
    for(i=0;i<e->n;++i){
        rd_two_sum(value,e->x[i],&value,&error);
        if(error!=0)e->x[n++]=error;
    }
    if(value!=0||!n)e->x[n++]=value;
    e->n=n;
}

static void rd_expansion_scale(rd_expansion *e,double value)
{
    rd_expansion result;unsigned int i;double product,error;
    result.n=0;
    for(i=0;i<e->n;++i){
        rd_two_product(e->x[i],value,&product,&error);
        rd_expansion_add(&result,error);rd_expansion_add(&result,product);
    }
    e->n=result.n;
    for(i=0;i<result.n;++i)e->x[i]=result.x[i];
}

/* Matrix rows have stride four. Only 3x3 and 4x4 are used. At most 24
 * products of four doubles contribute 24*8 expansion components. */
static double rd_determinant(const double matrix[4][4],unsigned int size,int exact)
{
    unsigned int a,b,c,d;rd_expansion sum;double estimate=0,permanent=0;
    sum.n=0;
    for(a=0;a<size;++a)for(b=0;b<size;++b)if(b!=a)
    for(c=0;c<size;++c)if(c!=a&&c!=b)
    for(d=0;d<(size==4?4u:1u);++d)if(size==3||(d!=a&&d!=b&&d!=c)){
        unsigned int i;int parity=(a>b)+(a>c)+(b>c);
        double sign,value;rd_expansion term;
        if(matrix[0][a]==0||matrix[1][b]==0||matrix[2][c]==0||(size==4&&matrix[3][d]==0))continue;
        if(size==4)parity+=(a>d)+(b>d)+(c>d);
        sign=(parity&1)?-1.0:1.0;
        value=sign*matrix[0][a]*matrix[1][b]*matrix[2][c];
        if(size==4)value*=matrix[3][d];
        estimate+=value;permanent+=fabs(value);
        if(exact){
            term.n=1;term.x[0]=sign*matrix[0][a];
            rd_expansion_scale(&term,matrix[1][b]);rd_expansion_scale(&term,matrix[2][c]);
            if(size==4)rd_expansion_scale(&term,matrix[3][d]);
            for(i=0;i<term.n;++i)rd_expansion_add(&sum,term.x[i]);
        }
    }
    if(!exact){
        /* Conservative roundoff bound: each term uses <=4 operations and
         * <=24 terms are summed. The input exponent guard prevents underflow. */
        if(fabs(estimate)>64*DBL_EPSILON*permanent)return estimate;
        return rd_determinant(matrix,size,1);
    }
    estimate=0;
    for(a=0;a<sum.n;++a){volatile double rounded=estimate+sum.x[a];estimate=rounded;}
    return estimate;
}

#endif
