/* READ-ONLY TF/microSD SPI bring-up check for the 2026-12-20 rewire.
 *
 * User wiring (SPI mode):
 *   card DO  -> host MISO = IO40
 *   card DI  -> host MOSI = IO41
 *   card CLK             = IO39
 *   card CS              = IO38
 *
 * DATA-SAFETY CONTRACT: this probe is strictly read-only. The user supplied a
 * temporary card whose existing contents must not be modified or removed.
 * This file contains no file-creation, write, truncate, sync, rename, delete,
 * mkdir, or format call. sdcardInit() mounts with format_if_mount_failed=false.
 * The probe only reads card identification, optional volume statistics and
 * the first root-directory entries via readdir(), then leaves the filesystem
 * mounted. It never opens an existing file and never creates a probe file.
 *
 * A successful run proves the SPI link both ways: card identification and
 * FAT metadata/root-directory blocks were read over the bus. No test file is
 * created and no existing card data is touched. */

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/statvfs.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "sdcard.h"
extern "C" {
#include "sdcard/sdcard_cfg.h"
}

namespace
{
/* Deliberately a short prefix only. The card is on loan with existing audio
 * content; there is no need to walk its whole directory tree to prove reads. */
constexpr uint32_t kMaxListedEntries = 16;

bool printVolumeInfoReadOnly(void)
{
    struct statvfs vfs = {};
    errno = 0;
    const int ret = statvfs(SDCARD_MOUNT_POINT, &vfs);
    const int stat_errno = errno;
    if (ret != 0)
    {
        std::printf("volume[readonly]: path=%s statvfs=%d errno=%d (%s)\n", SDCARD_MOUNT_POINT, ret,
                    stat_errno, std::strerror(stat_errno));
        return false;
    }

    const unsigned long long total_bytes =
        static_cast<unsigned long long>(vfs.f_blocks) * static_cast<unsigned long long>(vfs.f_frsize);
    const unsigned long long free_bytes =
        static_cast<unsigned long long>(vfs.f_bavail) * static_cast<unsigned long long>(vfs.f_frsize);
    std::printf("volume[readonly]: path=%s statvfs=0 block_size=%lu frsize=%lu blocks=%lu "
                "free_blocks=%lu total_bytes=%llu free_bytes=%llu\n",
                SDCARD_MOUNT_POINT, static_cast<unsigned long>(vfs.f_bsize),
                static_cast<unsigned long>(vfs.f_frsize),
                static_cast<unsigned long>(vfs.f_blocks),
                static_cast<unsigned long>(vfs.f_bavail), total_bytes, free_bytes);
    return total_bytes > 0;
}

bool listRootDirectoryReadOnly(void)
{
    errno = 0;
    DIR *dir = opendir(SDCARD_MOUNT_POINT);
    const int open_errno = errno;
    if (dir == nullptr)
    {
        std::printf("root_listing: opendir(%s) failed errno=%d (%s)\n", SDCARD_MOUNT_POINT,
                    open_errno, std::strerror(open_errno));
        return false;
    }

    uint32_t entries = 0;
    uint32_t files = 0;
    uint32_t dirs = 0;
    uint32_t other = 0;
    bool read_error = false;
    bool reached_end = false;

    /* Only enumerate a short prefix with readdir(). Do not stat() or open any
     * entry: on the supplied music card the root directory is large and deep
     * lookups are slow. The early stop is read-only and keeps the probe
     * bounded; it says nothing about the unvisited entries. */
    while (entries < kMaxListedEntries)
    {
        errno = 0;
        const struct dirent *entry = readdir(dir);
        const int read_errno = errno;
        if (entry == nullptr)
        {
            if (read_errno != 0)
            {
                std::printf("root_listing: readdir failed at entry %u errno=%d (%s)\n",
                            static_cast<unsigned>(entries), read_errno,
                            std::strerror(read_errno));
                read_error = true;
            }
            else
            {
                reached_end = true;
            }
            break;
        }

        if (std::strcmp(entry->d_name, ".") == 0 || std::strcmp(entry->d_name, "..") == 0)
        {
            continue;
        }

        ++entries;
        const bool is_dir = entry->d_type == DT_DIR;
        const bool is_reg = entry->d_type == DT_REG;
        if (is_dir)
        {
            ++dirs;
        }
        else if (is_reg)
        {
            ++files;
        }
        else
        {
            ++other;
        }

        const char *type = is_dir ? "dir" : (is_reg ? "file" : "unknown");
        std::printf("root_entry[%02u]: name=%s type=%s (readdir only, not opened)\n",
                    static_cast<unsigned>(entries), entry->d_name, type);
    }

    errno = 0;
    const int close_ret = closedir(dir);
    const int close_errno = errno;
    std::printf("root_listing: opendir=ok scanned=%u files=%u dirs=%u other=%u "
                "reached_end=%d limited=%d read_error=%d closedir=%d(errno=%d)\n",
                static_cast<unsigned>(entries), static_cast<unsigned>(files),
                static_cast<unsigned>(dirs), static_cast<unsigned>(other), reached_end ? 1 : 0,
                (!reached_end && !read_error) ? 1 : 0, read_error ? 1 : 0, close_ret, close_errno);
    return !read_error && close_ret == 0;
}
}  // namespace

extern "C" void sdcardSpiBringupTestRun(void)
{
    std::printf("\n===== TF CARD SPI READ-ONLY BRING-UP TEST =====\n");
    std::printf("safety: read_only=1 write_ops=0 delete_ops=0 rename_ops=0 format_ops=0\n");

    const SDCardAttribute_t *attr = get_sdcard_attr_by_id(SDCARD_ATTR_ID_DEFAULT);
    if (attr == nullptr)
    {
        std::printf("SDCARD_SPI_RESULT: pass=0 stage=config reason=missing_sdcard_config\n");
        std::printf("===== TF CARD SPI READ-ONLY TEST DONE =====\n");
        std::fflush(stdout);
        return;
    }

    std::printf("wiring: CLK=IO%d DI(card-in/host-MOSI)=IO%d DO(card-out/host-MISO)=IO%d CS=IO%d\n",
                attr->clk_pin, attr->mosi_pin, attr->miso_pin, attr->cs_pin);
    std::fflush(stdout);

    const int init_ret = sdcardInit();
    const int mounted = sdcardIsMounted();
    std::printf("sdcardInit[readonly]: ret=%d mounted=%d\n", init_ret, mounted);
    std::fflush(stdout);

    if (init_ret != SDCARD_OK || mounted != 1)
    {
        std::printf("SDCARD_SPI_RESULT: pass=0 stage=init init_ret=%d mounted=%d "
                    "write_ops=0 delete_ops=0 format_ops=0\n",
                    init_ret, mounted);
        std::printf("===== TF CARD SPI READ-ONLY TEST DONE =====\n");
        std::fflush(stdout);
        return;
    }

    const char *mount_point = nullptr;
    const int mount_ret = sdcardGetMountPoint(&mount_point);
    std::printf("mount_point: ret=%d path=%s\n", mount_ret,
                mount_point != nullptr ? mount_point : "(null)");

    const bool volume_ok = printVolumeInfoReadOnly();
    std::fflush(stdout);
    const bool listing_ok = listRootDirectoryReadOnly();
    const bool still_mounted = sdcardIsMounted() == 1;
    /* statvfs is not implemented by this FATFS VFS build (ENOSYS); volume
     * statistics are informational only. Mount + read-only listing prove
     * that card identification and filesystem reads work. */
    const bool pass = listing_ok && still_mounted;

    std::printf("SDCARD_SPI_RESULT: pass=%d init_ret=%d mounted=%d volume=%d root_listing=%d "
                "still_mounted=%d write_ops=0 delete_ops=0 format_ops=0\n",
                pass ? 1 : 0, init_ret, mounted, volume_ok ? 1 : 0, listing_ok ? 1 : 0,
                still_mounted ? 1 : 0);
    std::printf("===== TF CARD SPI READ-ONLY TEST DONE =====\n");
    std::fflush(stdout);
}
