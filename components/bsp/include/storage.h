#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum StorageDevID
{
    STORAGE_DEV_0 = 0,
    STORAGE_DEV_ID_MAX,
};

typedef struct StorageVolumeInfo
{
    uint64_t total_bytes;
    uint64_t free_bytes;
} StorageVolumeInfo;

int storage_dev_init(enum StorageDevID dev_id);
void storage_dev_deinit(enum StorageDevID dev_id);
int storage_dev_get_base_path(enum StorageDevID dev_id,
                              const char **base_path);
int storage_dev_get_volume_info(enum StorageDevID dev_id,
                                StorageVolumeInfo *info);
int storage_dev_nvs_get_u64(enum StorageDevID dev_id,
                            const char *namespace_name,
                            const char *key,
                            uint64_t *value);
int storage_dev_nvs_set_u64(enum StorageDevID dev_id,
                            const char *namespace_name,
                            const char *key,
                            uint64_t value);
int storage_dev_nvs_erase_key(enum StorageDevID dev_id,
                              const char *namespace_name,
                              const char *key);

#ifdef __cplusplus
}
#endif
