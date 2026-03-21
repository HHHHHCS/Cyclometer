#include <stddef.h>

#include "storage/default.h"

int storage_dev_init(const enum StorageDevID dev_id)
{
    switch (dev_id)
    {
        case STORAGE_DEV_0:
        {
            return storage_default_init();
        }
        default:
        {
            return 1;
        }
    }
}

void storage_dev_deinit(const enum StorageDevID dev_id)
{
    switch (dev_id)
    {
        case STORAGE_DEV_0:
        {
            storage_default_deinit();
            return;
        }
        default:
        {
            return;
        }
    }
}

int storage_dev_get_base_path(const enum StorageDevID dev_id,
                              const char **base_path)
{
    if (base_path == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case STORAGE_DEV_0:
        {
            return storage_default_get_base_path(base_path);
        }
        default:
        {
            return 2;
        }
    }
}

int storage_dev_get_volume_info(const enum StorageDevID dev_id,
                                StorageVolumeInfo *info)
{
    if (info == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case STORAGE_DEV_0:
        {
            return storage_default_get_volume_info(info);
        }
        default:
        {
            return 2;
        }
    }
}

int storage_dev_nvs_get_u64(const enum StorageDevID dev_id,
                            const char *namespace_name,
                            const char *key,
                            uint64_t *value)
{
    if (namespace_name == NULL || key == NULL || value == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case STORAGE_DEV_0:
        {
            return storage_default_nvs_get_u64(namespace_name, key, value);
        }
        default:
        {
            return 2;
        }
    }
}

int storage_dev_nvs_set_u64(const enum StorageDevID dev_id,
                            const char *namespace_name,
                            const char *key,
                            const uint64_t value)
{
    if (namespace_name == NULL || key == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case STORAGE_DEV_0:
        {
            return storage_default_nvs_set_u64(namespace_name, key, value);
        }
        default:
        {
            return 2;
        }
    }
}

int storage_dev_nvs_erase_key(const enum StorageDevID dev_id,
                              const char *namespace_name,
                              const char *key)
{
    if (namespace_name == NULL || key == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case STORAGE_DEV_0:
        {
            return storage_default_nvs_erase_key(namespace_name, key);
        }
        default:
        {
            return 2;
        }
    }
}
