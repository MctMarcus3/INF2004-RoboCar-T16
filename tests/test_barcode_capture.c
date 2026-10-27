#include "barcode.h"
#include <assert.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
static uint32_t stamp, count;
static atomic_bool done;
static void edge(unsigned width, bool black)
{
    count += width;
    stamp += width * 700U + 1000U; /* varying timing, stable spatial bar widths */
    barcode_capture_edge(stamp, black, count, count);
}
static void symbol(unsigned pattern)
{
    edge(1, true);
    for (unsigned i = 0; i < 9; ++i)
    {
        edge((pattern & (1U << (8U - i))) ? 3U : 1U, (i & 1U) != 0);
    }
}
static void marker(unsigned pattern)
{
    symbol(0x094);
    symbol(pattern);
    symbol(0x094);
}
static void *producer(void *unused)
{
    (void)unused;
    for (unsigned i = 0; i < 10000; ++i)
    {
        marker(i & 1U ? 0x109U : 0x019U);
    }
    atomic_store(&done, true);
    return NULL;
}
int main(void)
{
    barcode_init();
    marker(0x109);
    char code;
    assert(barcode_poll(&code) && code == 'A');
    assert(!barcode_poll(&code));
    barcode_init();
    for (unsigned i = 0; i < 100; ++i)
    {
        edge(1, (i & 1U) != 0);
    }
    assert(barcode_dropped_edges() > 0 && !barcode_poll(&code));
    marker(0x019);
    assert(barcode_poll(&code) && code == 'D');
    barcode_init();
    pthread_t worker;
    assert(!pthread_create(&worker, NULL, producer, NULL));
    unsigned decoded = 0;
    while (!atomic_load(&done))
    {
        if (barcode_poll(&code))
        {
            assert(code == 'A' || code == 'D');
            ++decoded;
        }
    }
    assert(!pthread_join(worker, NULL));
    for (unsigned i = 0; i < 32; ++i)
    {
        if (barcode_poll(&code))
        {
            assert(code == 'A' || code == 'D');
            ++decoded;
        }
    }
    printf("Barcode IRQ/task ring: spatially normalised framed markers, overflow/recovery and "
           "concurrent producer/consumer passed (%u decoded, %lu dropped edges).\n",
           decoded, (unsigned long)barcode_dropped_edges());
}
