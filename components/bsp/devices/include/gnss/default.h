#pragma once


#include <stdint.h>


#ifdef __cplusplus
extern "C" {
#endif  /* __cplusplus */

int gnss_default_init(void);
void gnss_default_deinit(void);
int gnss_default_read_unblock(char *data, uint32_t data_len);

#ifdef __cplusplus
}
#endif  /* __cplusplus */