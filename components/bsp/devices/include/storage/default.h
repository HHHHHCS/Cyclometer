#pragma once

#include "storage.h"

#ifdef __cplusplus
extern "C" {
#endif

int storage_default_init(void);
void storage_default_deinit(void);
int storage_default_get_base_path(const char **base_path);
int storage_default_get_volume_info(StorageVolumeInfo *info);
int storage_default_nvs_get_u64(const char *namespace_name,
                                const char *key,
                                uint64_t *value);
int storage_default_nvs_set_u64(const char *namespace_name,
                                const char *key,
                                uint64_t value);
int storage_default_nvs_erase_key(const char *namespace_name,
                                  const char *key);

#ifdef __cplusplus
}
#endif
