#include <stddef.h>

#include "gnss/default.h"
#include "imu/default.h"
#include "mag/default.h"

#include "sensors.h"

int gnss_dev_init(const enum GNSSDevID dev_id)
{
    switch (dev_id)
    {
        case GNSS_DEV_0:
        {
            return gnss_default_init();
        }
        default:
        {
            return 1;
        }
    }
}

void gnss_dev_deinit(const enum GNSSDevID dev_id)
{
    switch (dev_id)
    {
        case GNSS_DEV_0:
        {
            gnss_default_deinit();
            return;
        }
        default:
        {
            return;
        }
    }
}

int gnss_dev_read_noblock(const enum GNSSDevID dev_id,
                          char *data,
                          const uint32_t data_len)
{
    if (data == NULL)
    {
        return 0;
    }

    switch (dev_id)
    {
        case GNSS_DEV_0:
        {
            return gnss_default_read_unblock(data, data_len);
        }
        default:
        {
            return 0;
        }
    }
}

int imu_dev_init(const enum IMUDevID dev_id)
{
    switch (dev_id)
    {
        case IMU_DEV_0:
        {
            return imu_default_init();
        }
        default:
        {
            return 1;
        }
    }
}

void imu_dev_deinit(const enum IMUDevID dev_id)
{
    switch (dev_id)
    {
        case IMU_DEV_0:
        {
            imu_default_deinit();
            return;
        }
        default:
        {
            return;
        }
    }
}

int imu_dev_read_sample(const enum IMUDevID dev_id,
                        ImuRawSample *sample)
{
    if (sample == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case IMU_DEV_0:
        {
            return imu_default_read_sample(sample);
        }
        default:
        {
            return 2;
        }
    }
}

int mag_dev_init(const enum MagDevID dev_id)
{
    switch (dev_id)
    {
        case MAG_DEV_0:
        {
            return mag_default_init();
        }
        default:
        {
            return 1;
        }
    }
}

void mag_dev_deinit(const enum MagDevID dev_id)
{
    switch (dev_id)
    {
        case MAG_DEV_0:
        {
            mag_default_deinit();
            return;
        }
        default:
        {
            return;
        }
    }
}

int mag_dev_read_sample(const enum MagDevID dev_id,
                        MagRawSample *sample)
{
    if (sample == NULL)
    {
        return 1;
    }

    switch (dev_id)
    {
        case MAG_DEV_0:
        {
            return mag_default_read_sample(sample);
        }
        default:
        {
            return 2;
        }
    }
}
