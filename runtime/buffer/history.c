#include "kairtos/runtime.h"

int kr_push(kr_history *h, const kr_sample *sample)
{
    if (!h || !sample)
        return -1;
    const size_t last = (h->next + KR_HISTORY_SIZE - 1) % KR_HISTORY_SIZE;
    if (h->count && sample->sampled_ms <= h->slots[last].sampled_ms)
        return -1;
    h->slots[h->next] = *sample;
    h->next = (h->next + 1) % KR_HISTORY_SIZE;
    if (h->count < KR_HISTORY_SIZE)
        ++h->count;
    return 0;
}

int kr_at(const kr_history *h, uint64_t target_ms, kr_sample *out)
{
    if (!h || !out)
        return -1;
    /* 从最新的槽位往回找。复制整帧，调用者不会拿到即将被覆盖的地址。 */
    for (size_t offset = 1; offset <= h->count; ++offset) {
        size_t pos = (h->next + KR_HISTORY_SIZE - offset) % KR_HISTORY_SIZE;
        if (h->slots[pos].sampled_ms <= target_ms) {
            *out = h->slots[pos];
            return 0;
        }
    }
    return -1;
}
