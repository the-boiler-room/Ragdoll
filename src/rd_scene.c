#include "rd_scene.h"
#include <string.h>

int rd_scene_sort(void *entities,size_t count,size_t stride,rd_scene_binding *bindings,
    int (*compare)(const void *,const void *))
{
    union { double align; unsigned char bytes[RD_LEGACY_ENTITY_BYTES]; } saved;
    unsigned char *base=(unsigned char *)entities;
    size_t i,j;
    if(count>65536u || stride<192u || stride>512u || !compare ||
       (count && (!entities || !bindings))) return 0;
    for(i=1;i<count;++i) {
        rd_scene_binding binding=bindings[i];
        memcpy(saved.bytes,base+i*stride,stride);
        for(j=i;j && compare(base+(j-1)*stride,saved.bytes)>0;--j) {
            memcpy(base+j*stride,base+(j-1)*stride,stride);
            bindings[j]=bindings[j-1];
        }
        memcpy(base+j*stride,saved.bytes,stride); bindings[j]=binding;
    }
    return 1;
}
