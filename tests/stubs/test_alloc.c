/* 只替换测试目标中固件初始化的 malloc；每个缓冲区两端放哨兵检查越界。 */
#ifdef malloc
#undef malloc
#endif
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include "test_alloc.h"

static struct { unsigned char *data; size_t size; } blocks[32];
static unsigned count;
static const uint64_t guard=UINT64_C(0xb4d17c39a6825ef0);

void *imu_test_malloc(size_t size)
{
    const size_t align=_Alignof(max_align_t);
    assert(align>=sizeof(guard) && count<32);
    unsigned char *base=malloc(size+align+sizeof(guard));
    assert(base!=NULL);
    unsigned char *data=base+align;
    memcpy(data-sizeof(guard),&guard,sizeof(guard));
    memcpy(data+size,&guard,sizeof(guard));
    memset(data,0xcd,size);
    blocks[count].data=data; blocks[count].size=size; count++;
    return data;
}

void imu_test_check_allocations(void)
{
    for(unsigned i=0;i<count;i++) {
        assert(!memcmp(blocks[i].data-sizeof(guard),&guard,sizeof(guard)));
        assert(!memcmp(blocks[i].data+blocks[i].size,&guard,sizeof(guard)));
    }
}
