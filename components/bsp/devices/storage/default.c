#include <stddef.h>
#include <string.h>
#include <sys/statvfs.h>

#include "esp_err.h"
#include "esp_vfs_fat.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "wear_levelling.h"

#include "storage/default.h"

#include "platform_abstraction/platform_log.h"

#ifndef LOG_TAG
#define LOG_TAG ("storage")
#endif

enum
{
    STORAGE_MAX_FILES = 8,
    STORAGE_ALLOC_UNIT = 4096,
};

static const char *g_storage_base_path = "/data";
static const char *g_storage_partition_label = "vfs";

struct StorageState
{
    uint8_t initialized;
    wl_handle_t wl_handle;
};

static struct StorageState g_storage_state = {
    .initialized = 0,
    .wl_handle = WL_INVALID_HANDLE,
};

static int storageOpenNamespace(const char *namespace_name,
                                const nvs_open_mode_t open_mode,
                                nvs_handle_t *handle)
{
    esp_err_t err;

    if (namespace_name == NULL || handle == NULL)
    {
        return 1;
    }

    err = nvs_open(namespace_name, open_mode, handle);
    if (err != ESP_OK)
    {
        if (!(open_mode == NVS_READONLY && err == ESP_ERR_NVS_NOT_FOUND))
        {
            PLATFORM_LOGW(LOG_TAG,
                          "Failed to open NVS namespace '%s', err=0x%x.",
                          namespace_name,
                          (unsigned int)err);
        }
        return 2;
    }

    return 0;
}

int storage_default_init(void)
{
    esp_err_t err;
    const esp_vfs_fat_mount_config_t mount_cfg = {
        .format_if_mount_failed = true,
        .max_files = STORAGE_MAX_FILES,
        .allocation_unit_size = STORAGE_ALLOC_UNIT,
        .disk_status_check_enable = false,
        .use_one_fat = false,
    };

    if (g_storage_state.initialized)
    {
        return 0;
    }

    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        if (nvs_flash_erase() != ESP_OK)
        {
            PLATFORM_LOGE(LOG_TAG, "Failed to erase NVS flash.");
            return 1;
        }

        err = nvs_flash_init();
    }

    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG, "Failed to init NVS, err=0x%x.", (unsigned int)err);
        return 2;
    }

    err = esp_vfs_fat_spiflash_mount_rw_wl(g_storage_base_path,
                                           g_storage_partition_label,
                                           &mount_cfg,
                                           &g_storage_state.wl_handle);
    if (err != ESP_OK)
    {
        PLATFORM_LOGE(LOG_TAG,
                      "Failed to mount FAT partition '%s', err=0x%x.",
                      g_storage_partition_label,
                      (unsigned int)err);
        return 3;
    }

    g_storage_state.initialized = 1;
    PLATFORM_LOGI(LOG_TAG,
                  "Storage ready base=%s partition=%s.",
                  g_storage_base_path,
                  g_storage_partition_label);
    return 0;
}

void storage_default_deinit(void)
{
    if (!g_storage_state.initialized)
    {
        return;
    }

    if (g_storage_state.wl_handle != WL_INVALID_HANDLE)
    {
        (void)esp_vfs_fat_spiflash_unmount_rw_wl(g_storage_base_path,
                                                 g_storage_state.wl_handle);
        g_storage_state.wl_handle = WL_INVALID_HANDLE;
    }

    g_storage_state.initialized = 0;
}

int storage_default_get_base_path(const char **base_path)
{
    if (base_path == NULL)
    {
        return 1;
    }

    if (!g_storage_state.initialized)
    {
        return 2;
    }

    *base_path = g_storage_base_path;
    return 0;
}

int storage_default_get_volume_info(StorageVolumeInfo *info)
{
    struct statvfs fs_stat = {0};

    if (info == NULL)
    {
        return 1;
    }

    if (!g_storage_state.initialized)
    {
        return 2;
    }

    if (statvfs(g_storage_base_path, &fs_stat) != 0)
    {
        return 3;
    }

    info->total_bytes = (uint64_t)fs_stat.f_blocks * (uint64_t)fs_stat.f_frsize;
    info->free_bytes = (uint64_t)fs_stat.f_bavail * (uint64_t)fs_stat.f_frsize;
    return 0;
}

int storage_default_nvs_get_u64(const char *namespace_name,
                                const char *key,
                                uint64_t *value)
{
    nvs_handle_t handle;
    esp_err_t err;
    int open_ret;

    if (!g_storage_state.initialized)
    {
        return 1;
    }

    open_ret = storageOpenNamespace(namespace_name, NVS_READONLY, &handle);
    if (open_ret != 0)
    {
        return 2;
    }

    err = nvs_get_u64(handle, key, value);
    nvs_close(handle);

    if (err != ESP_OK)
    {
        return err == ESP_ERR_NVS_NOT_FOUND ? 3 : 4;
    }

    return 0;
}

int storage_default_nvs_set_u64(const char *namespace_name,
                                const char *key,
                                const uint64_t value)
{
    nvs_handle_t handle;
    int open_ret;

    if (!g_storage_state.initialized)
    {
        return 1;
    }

    open_ret = storageOpenNamespace(namespace_name, NVS_READWRITE, &handle);
    if (open_ret != 0)
    {
        return 2;
    }

    if (nvs_set_u64(handle, key, value) != ESP_OK || nvs_commit(handle) != ESP_OK)
    {
        nvs_close(handle);
        return 3;
    }

    nvs_close(handle);
    return 0;
}

int storage_default_nvs_erase_key(const char *namespace_name,
                                  const char *key)
{
    nvs_handle_t handle;
    int open_ret;
    esp_err_t err;

    if (!g_storage_state.initialized)
    {
        return 1;
    }

    open_ret = storageOpenNamespace(namespace_name, NVS_READWRITE, &handle);
    if (open_ret != 0)
    {
        return 2;
    }

    err = nvs_erase_key(handle, key);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
    {
        nvs_close(handle);
        return 3;
    }

    if (nvs_commit(handle) != ESP_OK)
    {
        nvs_close(handle);
        return 4;
    }

    nvs_close(handle);
    return 0;
}
